//! Planar subdivision: the arrangement of profile segments (lines and arcs) in the profile
//! plane that turns the raw spun-profile segments into closed outer profiles.
//!
//! The arrangement keeps its segments in a hierarchy of boxes: a box holding more than 32
//! segments is split into a grid of child boxes, and every segment is listed in each leaf box
//! it touches. Vertices, segments and faces live in arenas and refer to each other by index.

// The kernel's literal constants and negated comparisons are kept as written so rounding and
// NaN handling match it exactly; branches that read alike follow its decision order.
#![allow(
    clippy::approx_constant,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::if_same_then_else
)]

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
    /// Leaf boxes listing this segment, ordered by [`box_less`].
    pub boxes: Vec<BoxId>,
    /// Face on the segment's left.
    pub left_face: Option<FaceId>,
    /// Face on the segment's right.
    pub right_face: Option<FaceId>,
    /// Caller tag the segment was added with; searches can be limited to one tag.
    pub base: Option<usize>,
    /// Caller index paired with the tag.
    pub base_index: i32,
    /// Caller flag the segment was added with.
    pub flag: bool,
}

/// A vertex of the arrangement.
#[derive(Clone, Debug, PartialEq)]
pub struct PsVertex {
    /// Position.
    pub pos: V2,
    /// Segments meeting at the vertex.
    pub segments: Vec<SegId>,
    /// Rank of the vertex as a component root.
    pub mark: i32,
    /// Link towards the root of the vertex's component.
    pub parent: Option<VertId>,
}

/// A face of the arrangement.
#[derive(Clone, Debug, PartialEq)]
pub struct PsFace {
    /// Index in the indexed face list, or -1 when faces are not indexed.
    pub index: i32,
    /// A segment on the face's boundary; `None` for the unbounded root face while empty.
    pub representative: Option<SegId>,
    /// One segment of each component lying loose inside the face, ordered by
    /// [`left_of_segment`].
    pub isolated: Vec<SegId>,
}

/// One connected component, keyed by its representative vertex.
#[derive(Clone, Debug, PartialEq)]
pub struct Component {
    /// Representative vertex (the lexicographically lowest one).
    pub root: VertId,
    /// The component touches the axis, so its extent along the axis is known.
    pub has_extent: bool,
    /// Lowest x where the component touches the axis.
    pub min_x: f64,
    /// Highest x where the component touches the axis.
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
    /// Arc segments, kept for snapping lines onto arcs.
    pub arcs: Vec<SegId>,
    /// Snap new lines onto existing arcs.
    pub snap_to_arcs: bool,
    /// Columns of a box split.
    pub split_columns: i32,
    /// Rows of a box split.
    pub split_rows: i32,
    /// Tolerance.
    pub tolerance: f64,
    /// Do not index faces.
    pub unindexed_faces: bool,
    /// The unbounded face around everything.
    pub root_face: FaceId,
}

impl PlanarSubdivision {
    /// A subdivision covering `[begin, end)` with a single root box and the root face.
    #[must_use]
    pub fn new(begin: V2, end: V2, tolerance: f64, unindexed_faces: bool) -> Self {
        let mut ps = PlanarSubdivision {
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
            arcs: Vec::new(),
            snap_to_arcs: false,
            split_columns: 2,
            split_rows: 2,
            tolerance,
            unindexed_faces,
            root_face: 0,
        };
        ps.root_face = ps.make_new_face(None);
        ps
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
        let on_axis = p[1].abs() < MIN_DIST;
        if on_axis {
            p[1] = 0.0;
        }
        let v = self.vertices.len();
        self.vertices.push(PsVertex {
            pos: p,
            segments: Vec::new(),
            mark: 0,
            parent: None,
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
                has_extent: on_axis,
                min_x: if on_axis { p[0] } else { 0.0 },
                max_x: if on_axis { p[0] } else { 0.0 },
            },
        );
        Some(v)
    }

    /// A new face bounded by `representative`.
    pub fn make_new_face(&mut self, representative: Option<SegId>) -> FaceId {
        let f = self.faces.len();
        self.faces.push(PsFace {
            index: -1,
            representative,
            isolated: Vec::new(),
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

/// The unit vector along `v`, or zero when it is shorter than 1e-9.
#[must_use]
pub fn normalized2(v: V2) -> V2 {
    let l = (v[1] * v[1] + v[0] * v[0]).sqrt();
    if -1e-9 < l && l < 1e-9 {
        return [0.0, 0.0];
    }
    [(1.0 / l) * v[0], (1.0 / l) * v[1]]
}

/// True when `p` lies on the arc from `s` to `e` about `c`: within `tol` (a squared distance)
/// of an end, or on the arc's side of its chord; with `strict` also within the tolerance of
/// the circle.
#[must_use]
pub fn arc_contains_point(s: V2, e: V2, c: V2, p: V2, tol: f64, strict: bool) -> bool {
    if d2(s, p) <= tol {
        return true;
    }
    if tol < d2(e, p) {
        if strict {
            let rs = d2(s, c).sqrt();
            let st = tol.sqrt();
            let dp = (p[1] - c[1]) * (p[1] - c[1]) + (p[0] - c[0]) * (p[0] - c[0]);
            if (rs + st) * (rs + st) < dp || dp < (rs - st) * (rs - st) {
                return false;
            }
        }
        return 0.0 <= (s[0] - e[0]) * (p[1] - s[1]) - (s[1] - e[1]) * (p[0] - s[0]);
    }
    true
}

/// Intersection of the segment `p1 p2` with the arc from `s` to `e` about `c`.
///
/// With `snap_to_segment` the candidate points snap to the segment's ends, otherwise to the
/// arc's. With `prefer_far`, when both candidates qualify and the nearer one is within the
/// minimum distance of the reference end, the farther one is taken.
#[must_use]
pub fn intersect_segment_arc(
    p1: V2,
    p2: V2,
    s: V2,
    e: V2,
    c: V2,
    snap_to_segment: bool,
    prefer_far: bool,
) -> Option<V2> {
    let ms = MIN_DIST_SQ;
    let t1 = (p2[0] - p1[0]) * (e[0] - s[0]) + (p2[1] - p1[1]) * (e[1] - s[1]);
    let (mut a, mut b) = (p2, p1);
    if (p1[0] - p2[0]) * (e[0] - s[0]) + (p1[1] - p2[1]) * (e[1] - s[1]) < t1 {
        a = p1;
        b = p2;
    }
    let u = normalized2([b[0] - a[0], b[1] - a[1]]);
    let proj = (c[1] - a[1]) * u[1] + (c[0] - a[0]) * u[0];
    let fx = u[0] * proj + a[0];
    let fy = u[1] * proj + a[1];
    let r = d2(s, c).sqrt();
    let h2 = (fy - c[1]) * (fy - c[1]) + (fx - c[0]) * (fx - c[0]);
    if (r + MIN_DIST) * (r + MIN_DIST) < h2 {
        return None;
    }
    let k = r * r - h2;
    let m = if 0.0 <= k { k.sqrt() } else { 0.0 };
    let mut c1 = [fx + u[0] * m, fy + u[1] * m];
    let mut c2 = [fx - u[0] * m, fy - u[1] * m];
    if !snap_to_segment && m == 0.0 {
        let n = normalized2([c1[0] - c[0], c1[1] - c[1]]);
        c1 = [r * n[0] + c[0], r * n[1] + c[1]];
        c2 = c1;
    }
    let reference = if snap_to_segment { s } else { p1 };
    let (mut x, mut y) = (c1, c2);
    if d2(reference, c2) <= d2(reference, c1) {
        x = c2;
        y = c1;
    }
    let (lo, hi) = if snap_to_segment { (a, b) } else { (s, e) };
    for q in [&mut x, &mut y] {
        if ms <= d2(*q, hi) {
            if d2(*q, lo) < ms {
                *q = lo;
            }
        } else {
            *q = hi;
        }
    }
    let seg_tol = if snap_to_segment { 0.0 } else { ms };
    let arc_tol = if snap_to_segment { ms } else { 0.0 };
    let ok_x = segment_contains_point(a, b, x, seg_tol, false)
        && arc_contains_point(s, e, c, x, arc_tol, false);
    let ok_y = segment_contains_point(a, b, y, seg_tol, false)
        && arc_contains_point(s, e, c, y, arc_tol, false);
    if ok_x {
        if !ok_y || !prefer_far || ms <= d2(x, reference) {
            return Some(x);
        }
        return Some(y);
    }
    if ok_y {
        return Some(y);
    }
    if snap_to_segment {
        let q = if segment_contains_point(p1, p2, s, ms, true) {
            s
        } else if segment_contains_point(p1, p2, e, ms, true) {
            e
        } else {
            return None;
        };
        let (dx, dy) = (p2[0] - p1[0], p2[1] - p1[1]);
        let t = ((q[0] - p1[0]) * dx + (q[1] - p1[1]) * dy) / (dy * dy + dx * dx);
        let mut out = [t * dx + p1[0], t * dy + p1[1]];
        if ms <= d2(out, a) {
            if d2(out, b) < ms {
                out = b;
            }
        } else {
            out = a;
        }
        if !segment_contains_point(p1, p2, out, 0.0, false) {
            return None;
        }
        return arc_contains_point(s, e, c, out, ms * 4.0, true).then_some(out);
    }
    let q = if arc_contains_point(s, e, c, p1, ms, true) {
        p1
    } else if arc_contains_point(s, e, c, p2, ms, true) {
        p2
    } else {
        return None;
    };
    let n = normalized2([q[0] - c[0], q[1] - c[1]]);
    let mut out = [r * n[0] + c[0], r * n[1] + c[1]];
    if ms <= d2(out, s) {
        if d2(out, e) < ms {
            out = e;
        }
    } else {
        out = s;
    }
    if !arc_contains_point(s, e, c, out, 0.0, false) {
        return None;
    }
    segment_contains_point(a, b, out, ms * 4.0, true).then_some(out)
}

/// True when `p` lies within `tol` (a squared distance) of the line through `a b`; for a
/// degenerate line, when it coincides with the line's midpoint.
#[must_use]
pub fn line_contains_point(a: V2, b: V2, p: V2, tol: f64) -> bool {
    if 1e-18 < d2(a, b) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let t = ((p[1] - a[1]) * dy + (p[0] - a[0]) * dx) / (dy * dy + dx * dx);
        let ey = p[1] - (t * dy + a[1]);
        let ex = p[0] - (t * dx + a[0]);
        ey * ey + ex * ex < tol
    } else {
        let ey = (a[1] + b[1]) * 0.5 - p[1];
        let ex = (a[0] + b[0]) * 0.5 - p[0];
        ey * ey + ex * ex < 1e-18
    }
}

/// True when both `c` and `d` lie within the minimum distance of the line through `a b`.
#[must_use]
pub fn line_contains_segment(a: V2, b: V2, c: V2, d: V2) -> bool {
    line_contains_point(a, b, c, MIN_DIST_SQ) && line_contains_point(a, b, d, MIN_DIST_SQ)
}

/// Distance from `p` to the arc from `s` to `e` about `c`.
#[must_use]
pub fn dist_point_arc(p: V2, s: V2, e: V2, c: V2) -> f64 {
    let r = d2(s, c).sqrt();
    let v = [p[0] - c[0], p[1] - c[1]];
    if MIN_DIST_SQ <= v[1] * v[1] + v[0] * v[0] {
        let n = normalized2(v);
        let q = [r * n[0] + c[0], r * n[1] + c[1]];
        if arc_contains_point(s, e, c, q, 0.0, false) {
            return ((q[1] - p[1]) * (q[1] - p[1]) + (q[0] - p[0]) * (q[0] - p[0])).sqrt();
        }
        let ds = d2(s, p).sqrt();
        let de = d2(e, p).sqrt();
        return if de <= ds { de } else { ds };
    }
    r
}

/// True when the arc from `s` to `e` about `c` has (nearly) equal end radii.
#[must_use]
pub fn arc_is_consistent(s: V2, e: V2, c: V2) -> bool {
    let tol = f64::EPSILON.sqrt();
    let rs = d2(s, c).sqrt();
    let re = d2(e, c).sqrt();
    !(rs - re <= -tol || tol <= rs - re)
}

/// The centre, left of the chord from `a` to `b`, of the circle of squared radius `r2`
/// through both points; the chord's midpoint when the circle is too small.
#[must_use]
pub fn adjusted_center_r2(r2: f64, a: V2, b: V2) -> V2 {
    let q = d2(a, b) * 0.25;
    let h = (r2 - q).max(0.0).sqrt();
    let n = normalized2([-(b[1] - a[1]), b[0] - a[0]]);
    [
        (a[0] + b[0]) * 0.5 + h * n[0],
        h * n[1] + (a[1] + b[1]) * 0.5,
    ]
}

/// The centre of an arc from `a` to `b` about (roughly) `c`, moved so both ends lie on one
/// circle whose radius is the mean of the two end radii.
#[must_use]
pub fn adjusted_center(a: V2, b: V2, c: V2) -> V2 {
    let rb = d2(b, c).sqrt();
    let ra = d2(a, c).sqrt();
    let r = (rb + ra) * 0.5;
    adjusted_center_r2(r * r, a, b)
}

impl PlanarSubdivision {
    /// The root of the component holding `v`, compressing the path on the way.
    pub fn find_component(&mut self, v: VertId) -> VertId {
        match self.vertices[v].parent {
            None => v,
            Some(p) => {
                let root = self.find_component(p);
                self.vertices[v].parent = Some(root);
                root
            }
        }
    }

    /// The root of the component holding `v`, without changing anything.
    #[must_use]
    pub fn find_component_const(&self, v: VertId) -> VertId {
        let mut v = v;
        while let Some(p) = self.vertices[v].parent {
            v = p;
        }
        v
    }

    /// Radius of an arc segment; zero for a line.
    #[must_use]
    pub fn radius_of(&self, s: SegId) -> f64 {
        let seg = &self.segments[s];
        if !seg.is_arc {
            return 0.0;
        }
        d2(self.start_of(s), seg.center).sqrt()
    }

    /// True when some arc of the arc list keeps the segment `p q` within the tolerance:
    /// both ends inside the arc's sector and every probe point near the arc.
    #[must_use]
    pub fn some_arc_contains_segment(&self, p: V2, q: V2) -> bool {
        let ms = MIN_DIST_SQ;
        let in_sector = |c: V2, s: V2, e: V2, x: V2| {
            (line_contains_point(c, s, x, ms)
                || 0.0 <= (x[1] - s[1]) * (s[0] - c[0]) - (s[1] - c[1]) * (x[0] - s[0]))
                && (line_contains_point(c, e, x, ms)
                    || ((c[0] - e[0]) * (x[1] - c[1]) - (c[1] - e[1]) * (x[0] - c[0]))
                        .partial_cmp(&0.0)
                        != Some(std::cmp::Ordering::Less))
        };
        for &a in &self.arcs {
            let seg = &self.segments[a];
            if !seg.is_arc {
                continue;
            }
            let (c, s, e) = (seg.center, self.start_of(a), self.end_of(a));
            if !in_sector(c, s, e, p) || !in_sector(c, s, e, q) {
                continue;
            }
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let t = ((c[1] - p[1]) * dy + (c[0] - p[0]) * dx) / (dy * dy + dx * dx);
            let f = [t * dx + p[0], t * dy + p[1]];
            let (fx, fy) = (p[0] - f[0], p[1] - f[1]);
            let mut m = -1.0;
            if fy * fy + fx * fx <= 0.0
                || d2(q, f) <= 0.0
                || 0.0 <= (f[1] - q[1]) * fy + (f[0] - q[0]) * fx
            {
                m = dist_point_arc(f, s, e, c);
            }
            let dq = dist_point_arc(q, s, e, c);
            let dp = dist_point_arc(p, s, e, c);
            let d = if dp <= dq { dq } else { dp };
            if m <= d {
                m = d;
            }
            if m < self.tolerance {
                return true;
            }
        }
        false
    }
}

/// True unless `a < b`; true when either is NaN.
fn not_less(a: f64, b: f64) -> bool {
    a.partial_cmp(&b) != Some(std::cmp::Ordering::Less)
}

pub(crate) fn is_improper(v: V2) -> bool {
    let s = v[1] * v[1] + v[0] * v[0];
    -1e-18 < s && s < 1e-18
}

/// The crossing of the segments `p1 p2` and `q1 q2`, each end tolerating `tol` (a squared
/// distance).
#[must_use]
pub fn intersect_segment_segment_simple(p1: V2, p2: V2, q1: V2, q2: V2, tol: f64) -> Option<V2> {
    let (ip, _) = super::intersect_line_line(p1, p2, q1, q2)?;
    let within = |a: V2, b: V2| {
        let (ax, ay) = (a[0] - ip[0], a[1] - ip[1]);
        ay * ay + ax * ax <= tol
            || d2(b, ip) <= tol
            || 0.0 <= (ip[1] - b[1]) * ay + (ip[0] - b[0]) * ax
    };
    (within(p1, p2) && within(q1, q2)).then_some(ip)
}

/// The crossings of the segment `p1 p2` with the arc from `s` to `e` about `c`.
#[must_use]
pub fn intersect_segment_arc_simple(p1: V2, p2: V2, s: V2, e: V2, c: V2) -> Vec<V2> {
    let r = d2(s, c).sqrt();
    if is_improper([p1[0] - p2[0], p1[1] - p2[1]]) {
        if r <= -1e-9 || 1e-9 <= r {
            return if arc_contains_point(s, e, c, p1, 1e-18, true) {
                vec![p1]
            } else {
                Vec::new()
            };
        }
        return if is_improper([p1[0] - c[0], p1[1] - c[1]]) {
            vec![c]
        } else {
            Vec::new()
        };
    }
    if -1e-9 < r && r < 1e-9 {
        return if segment_contains_point(p1, p2, c, 1e-18, true) {
            vec![c]
        } else {
            Vec::new()
        };
    }
    let (mut far, mut near) = (p1, p2);
    if (p1[1] - s[1]) * (e[1] - s[1]) + (p1[0] - s[0]) * (e[0] - s[0])
        < (p2[1] - s[1]) * (e[1] - s[1]) + (p2[0] - s[0]) * (e[0] - s[0])
    {
        far = p2;
        near = p1;
    }
    let u = normalized2([far[0] - near[0], far[1] - near[1]]);
    let t = (c[1] - near[1]) * u[1] + (c[0] - near[0]) * u[0];
    let fy = t * u[1] + near[1];
    let fx = t * u[0] + near[0];
    let h2 = (fy - c[1]) * (fy - c[1]) + (fx - c[0]) * (fx - c[0]);
    if r * r < h2 {
        return Vec::new();
    }
    let m = (r * r - h2).sqrt();
    let x1 = [fx + u[0] * m, fy + u[1] * m];
    let x2 = [fx - u[0] * m, fy - u[1] * m];
    let mut out = Vec::new();
    for x in [x1, x2] {
        let (nx, ny) = (near[0] - x[0], near[1] - x[1]);
        let outside = 0.0 < ny * ny + nx * nx
            && 0.0 < d2(far, x)
            && (x[1] - far[1]) * ny + (x[0] - far[0]) * nx < 0.0;
        if outside {
            if x == x1 {
                continue;
            }
            break;
        }
        if arc_contains_point(s, e, c, x, 0.0, false) {
            out.push(x);
        }
    }
    out
}

/// The crossings of the arc `s1 e1` about `c1` with the arc `s2 e2` about `c2`.
#[must_use]
pub fn intersect_arc_arc_simple(s1: V2, e1: V2, c1: V2, s2: V2, e2: V2, c2: V2) -> Vec<V2> {
    let r1sq = d2(s1, c1);
    let r1 = r1sq.sqrt();
    let r2sq = d2(s2, c2);
    let r2 = r2sq.sqrt();
    let big1 = r1 <= -1e-9 || 1e-9 <= r1;
    let big2 = r2 <= -1e-9 || 1e-9 <= r2;
    if big1 && big2 {
        let v = [c1[0] - c2[0], c1[1] - c2[1]];
        let dsq = v[1] * v[1] + v[0] * v[0];
        if (r2 + r1) * (r2 + r1) < dsq || is_improper(v) {
            return Vec::new();
        }
        let d = dsq.sqrt();
        if d + r1 < r2 || d + r2 < r1 {
            return Vec::new();
        }
        let n = normalized2(v);
        let k = ((r1sq - (r2sq + dsq)) / (d * -2.0 * r2)) * r2;
        let fx = k * n[0] + c2[0];
        let fy = k * n[1] + c2[1];
        let h = (r2sq - k * k).max(0.0).sqrt();
        let x1 = [fx + h * n[1], -n[0] * h + fy];
        let x2 = [fx - h * n[1], fy - -n[0] * h];
        let mut out = Vec::new();
        for x in [x1, x2] {
            if arc_contains_point(s1, e1, c1, x, 0.0, false)
                && arc_contains_point(s2, e2, c2, x, 0.0, false)
            {
                out.push(x);
            }
        }
        return out;
    }
    if big1 {
        return if arc_contains_point(s1, e1, c1, c2, 1e-18, true) {
            vec![c2]
        } else {
            Vec::new()
        };
    }
    if big2 {
        return if arc_contains_point(s2, e2, c2, c1, 1e-18, true) {
            vec![c1]
        } else {
            Vec::new()
        };
    }
    if is_improper([c1[0] - c2[0], c1[1] - c2[1]]) {
        vec![c1]
    } else {
        Vec::new()
    }
}

/// Intersection of the arc `s1 e1` about `c1` with the arc `s2 e2` about `c2`.
///
/// Returns the point and whether the arcs lie on one circle and overlap; with `prefer_far`
/// a candidate within the minimum distance of `s2` gives way to another one.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn intersect_arc_arc(
    s1: V2,
    e1: V2,
    c1: V2,
    s2: V2,
    e2: V2,
    c2: V2,
    prefer_far: bool,
) -> Option<(V2, bool)> {
    let ms = MIN_DIST_SQ;
    let md = MIN_DIST;
    let r1sq = d2(s1, c1);
    let r1 = r1sq.sqrt();
    let r2sq = d2(s2, c2);
    let r2 = r2sq.sqrt();
    let v = [c1[0] - c2[0], c1[1] - c2[1]];
    let reach = r2 + r1 + md;
    let dsq = v[1] * v[1] + v[0] * v[0];
    if reach * reach < dsq {
        return None;
    }
    let arc1 = |p: V2, tol: f64, strict: bool| arc_contains_point(s1, e1, c1, p, tol, strict);
    let arc2 = |p: V2, tol: f64, strict: bool| arc_contains_point(s2, e2, c2, p, tol, strict);
    let on_c1 = |q: V2| {
        let n = normalized2([q[0] - c1[0], q[1] - c1[1]]);
        [r1 * n[0] + c1[0], r1 * n[1] + c1[1]]
    };
    if md <= (r2 - r1).abs() || ms <= dsq {
        let d = dsq.sqrt();
        if r1 + d < r2 - md || r2 + d < r1 - md {
            return None;
        }
        let n = normalized2(v);
        let ext = (d - (r2 + r1)).abs();
        let mut out = [0.0, 0.0];
        if ext < md {
            out = [r2 * n[0] + c2[0], r2 * n[1] + c2[1]];
        }
        let inner = ((r2 + d) - r1).abs() < md;
        if inner {
            out = [c2[0] - r2 * n[0], c2[1] - r2 * n[1]];
        }
        if md <= ((r1 + d) - r2).abs() {
            if !inner && md <= ext {
                let k = ((r1sq - (dsq + r2sq)) / (d * -2.0 * r2)) * r2;
                let fx = k * n[0] + c2[0];
                let fy = k * n[1] + c2[1];
                let h = (r2sq - k * k).sqrt();
                let x1 = [n[1] * h + fx, -n[0] * h + fy];
                let x2 = [fx - n[1] * h, fy - -n[0] * h];
                let (mut a, mut b) = (x1, x2);
                if d2(x2, s2) <= d2(x1, s2) {
                    a = x2;
                    b = x1;
                }
                for q in [&mut a, &mut b] {
                    if ms <= d2(*q, e1) {
                        if d2(*q, s1) < ms {
                            *q = s1;
                        }
                    } else {
                        *q = e1;
                    }
                }
                let ok_a = arc1(a, 0.0, false) && arc2(a, ms, false);
                let ok_b = arc1(b, 0.0, false) && arc2(b, ms, false);
                if ok_a {
                    if !ok_b {
                        return Some((a, false));
                    }
                    if prefer_far && d2(a, s2) < ms {
                        return Some((b, false));
                    }
                    return Some((a, false));
                }
                if ok_b {
                    return Some((b, false));
                }
                let q = if arc1(s2, ms, true) {
                    s2
                } else if arc1(e2, ms, true) {
                    e2
                } else {
                    return None;
                };
                let mut out = on_c1(q);
                if ms <= d2(out, s1) {
                    if d2(out, e1) < ms {
                        out = e1;
                    }
                } else {
                    out = s1;
                }
                return (arc1(out, 0.0, false) && arc2(out, ms * 4.0, true))
                    .then_some((out, false));
            }
        } else {
            out = [r2 * n[0] + c2[0], r2 * n[1] + c2[1]];
        }
        if ms <= d2(out, e1) {
            if d2(out, s1) < ms {
                out = s1;
            }
        } else {
            out = e1;
        }
        if arc1(out, 0.0, false) && arc2(out, ms, false) {
            return Some((out, false));
        }
        let b8 = arc2(s1, ms, true);
        let b9 = arc2(e1, ms, true);
        if !b8 {
            if !b9 || (prefer_far && d2(s2, e1) <= ms) {
                return None;
            }
            return Some((e1, false));
        }
        if !b9 {
            if prefer_far && d2(s2, s1) <= ms {
                return None;
            }
            return Some((s1, false));
        }
        let da = d2(s2, s1);
        let db = d2(s2, e1);
        if db <= da {
            if prefer_far && db <= ms {
                return Some((s1, false));
            }
            return Some((e1, false));
        }
        if prefer_far && da <= ms {
            return Some((e1, false));
        }
        return Some((s1, false));
    }
    // One circle: the arcs overlap where either contains an end of the other.
    let b8 = arc2(s1, ms, false);
    let b9 = arc2(e1, ms, false);
    let b10 = arc1(s2, ms, false);
    let b11 = arc1(e2, ms, false);
    let dot = (e1[1] - s2[1]) * (e2[1] - s2[1]) + (e1[0] - s2[0]) * (e2[0] - s2[0]);
    let overlap = b10
        && !matches!(
            dot.partial_cmp(&1e-9),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        );
    if b10 && !prefer_far {
        let da = d2(s2, s1);
        let db = d2(s2, e1);
        if db <= da {
            if db < ms {
                return Some((e1, overlap));
            }
        } else if da < ms {
            return Some((s1, overlap));
        }
        return Some((on_c1(s2), overlap));
    }
    if b8 {
        if b9 {
            let da = d2(s2, s1);
            let db = d2(s2, e1);
            let take_s1 = if db <= da {
                prefer_far && db <= ms
            } else {
                !prefer_far || ms < da
            };
            return Some((if take_s1 { s1 } else { e1 }, overlap));
        }
        if !prefer_far || ms < d2(s1, s2) {
            return Some((s1, overlap));
        }
    } else if b9 && (!prefer_far || ms < d2(e1, s2)) {
        return Some((e1, overlap));
    }
    if !b11 {
        return None;
    }
    if ms <= d2(s1, e2) {
        if ms <= d2(e1, e2) {
            return Some((on_c1(e2), overlap));
        }
        return Some((e1, overlap));
    }
    Some((s1, overlap))
}

/// An input curve: a straight segment or a counter-clockwise arc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InputCurve {
    /// Start point.
    pub start: V2,
    /// End point.
    pub end: V2,
    /// Arc centre (unused for a line).
    pub center: V2,
    /// Arc rather than line.
    pub is_arc: bool,
}

impl InputCurve {
    /// A straight segment.
    #[must_use]
    pub fn line(start: V2, end: V2) -> Self {
        InputCurve {
            start,
            end,
            center: [0.0, 0.0],
            is_arc: false,
        }
    }

    /// An arc; with `adjust`, a centre that does not keep both ends on one circle is moved
    /// so that it does.
    #[must_use]
    pub fn arc(start: V2, end: V2, center: V2, adjust: bool) -> Self {
        let mut c = InputCurve {
            start,
            end,
            center,
            is_arc: true,
        };
        if adjust && !arc_is_consistent(start, end, center) {
            c.center = adjusted_center(start, end, center);
        }
        c
    }
}

impl PlanarSubdivision {
    /// True when segment `s` crosses the part of `curve` between its start and `p`, away from
    /// both ends.
    #[must_use]
    pub fn in_shadow_of(&self, curve: &InputCurve, p: V2, s: SegId) -> bool {
        if curve.start == p {
            return false;
        }
        let seg = &self.segments[s];
        let (ss, se) = (self.start_of(s), self.end_of(s));
        let away = |hits: Vec<V2>| {
            hits.iter()
                .any(|h| MIN_DIST_SQ < d2(*h, curve.start) && MIN_DIST_SQ < d2(*h, p))
        };
        if !curve.is_arc {
            if !seg.is_arc {
                if curve.start == ss || curve.start == se || p == ss || p == se {
                    return false;
                }
                return intersect_segment_segment_simple(curve.start, p, ss, se, 0.0).is_some();
            }
            return away(intersect_segment_arc_simple(
                curve.start,
                p,
                ss,
                se,
                seg.center,
            ));
        }
        let mut c = curve.center;
        if !arc_is_consistent(curve.start, p, c) {
            c = adjusted_center(curve.start, p, c);
        }
        if !seg.is_arc {
            return away(intersect_segment_arc_simple(ss, se, curve.start, p, c));
        }
        away(intersect_arc_arc_simple(
            ss,
            se,
            seg.center,
            curve.start,
            p,
            c,
        ))
    }
}

impl PlanarSubdivision {
    fn parent_of(&self, b: BoxId) -> BoxId {
        self.boxes[b].parent.expect("a non-root box has a parent")
    }

    /// The leaf box left (or right) of `b` at the height of `exit`.
    #[must_use]
    pub fn left_right_neighbour(&self, b: BoxId, right: bool, exit: V2) -> Option<BoxId> {
        let root = &self.boxes[Self::ROOT];
        let ny = self.split_rows;
        let row_at = |n: &PsBox| -> usize {
            let mut j = 0;
            loop {
                let c = &self.boxes[n.children[0][j]];
                if exit[1] < c.ymax || ny - 1 <= j as i32 {
                    return j;
                }
                j += 1;
            }
        };
        let mut n;
        if right {
            if self.boxes[b].xmax == root.xmax {
                return None;
            }
            let mut a = b;
            loop {
                let p = self.parent_of(a);
                if self.boxes[a].column as usize != self.boxes[p].children.len() - 1 {
                    break;
                }
                a = p;
            }
            let p = self.parent_of(a);
            let ab = &self.boxes[a];
            n = self.boxes[p].children[ab.column as usize + 1][ab.row as usize];
            while !self.boxes[n].children.is_empty() {
                let j = row_at(&self.boxes[n]);
                n = self.boxes[n].children[0][j];
            }
        } else {
            if self.boxes[b].xmin == root.xmin {
                return None;
            }
            let mut a = b;
            while self.boxes[a].column == 0 {
                a = self.parent_of(a);
            }
            let p = self.parent_of(a);
            let ab = &self.boxes[a];
            n = self.boxes[p].children[ab.column as usize - 1][ab.row as usize];
            while !self.boxes[n].children.is_empty() {
                let j = row_at(&self.boxes[n]);
                n = self.boxes[n].children.last().expect("split box")[j];
            }
        }
        Some(n)
    }

    /// The leaf box below (or above) `b` at the abscissa of `exit`.
    #[must_use]
    pub fn above_below_neighbour(&self, b: BoxId, above: bool, exit: V2) -> Option<BoxId> {
        let root = &self.boxes[Self::ROOT];
        let nx = self.split_columns;
        let column_at = |n: &PsBox| -> usize {
            let mut i = 0;
            loop {
                let c = &self.boxes[n.children[i][0]];
                if exit[0] < c.xmax || nx - 1 <= i as i32 {
                    return i;
                }
                i += 1;
            }
        };
        let mut n;
        if above {
            if self.boxes[b].ymax == root.ymax {
                return None;
            }
            let mut a = b;
            loop {
                let p = self.parent_of(a);
                if self.boxes[a].row as usize != self.boxes[p].children[0].len() - 1 {
                    break;
                }
                a = p;
            }
            let p = self.parent_of(a);
            let ab = &self.boxes[a];
            n = self.boxes[p].children[ab.column as usize][ab.row as usize + 1];
            while !self.boxes[n].children.is_empty() {
                let i = column_at(&self.boxes[n]);
                n = self.boxes[n].children[i][0];
            }
        } else {
            if self.boxes[b].ymin == root.ymin {
                return None;
            }
            let mut a = b;
            while self.boxes[a].row == 0 {
                a = self.parent_of(a);
            }
            let p = self.parent_of(a);
            let ab = &self.boxes[a];
            n = self.boxes[p].children[ab.column as usize][ab.row as usize - 1];
            while !self.boxes[n].children.is_empty() {
                let i = column_at(&self.boxes[n]);
                n = *self.boxes[n].children[i].last().expect("split box");
            }
        }
        Some(n)
    }

    /// The box the curve enters when it leaves box `b`, and the point where it leaves.
    #[must_use]
    pub fn neighbour(&self, b: BoxId, curve: &InputCurve) -> Option<(BoxId, V2)> {
        let bx = &self.boxes[b];
        let (xmin, xmax, ymin, ymax) = (bx.xmin, bx.xmax, bx.ymin, bx.ymax);
        let bl = [xmin, ymin];
        let tl = [xmin, ymax];
        let br = [xmax, ymin];
        let tr = [xmax, ymax];
        let clamp_y = |mut p: V2, x: f64| {
            p[0] = x;
            if p[1] < ymin {
                p[1] = ymin;
            }
            if ymax < p[1] {
                p[1] = ymax;
            }
            p
        };
        let clamp_x = |mut p: V2, y: f64| {
            p[1] = y;
            if p[0] < xmin {
                p[0] = xmin;
            }
            if xmax < p[0] {
                p[0] = xmax;
            }
            p
        };
        let lr = |right: bool, p: V2| self.left_right_neighbour(b, right, p).map(|n| (n, p));
        let ab = |above: bool, p: V2| self.above_below_neighbour(b, above, p).map(|n| (n, p));
        if curve.is_arc {
            let c = curve.center;
            let tangent = |h: V2| normalized2([-(h[1] - c[1]), h[0] - c[0]]);
            let hit = |q1: V2, q2: V2| {
                intersect_segment_arc(q1, q2, curve.start, curve.end, c, true, true)
            };
            if let Some(h) = hit(tl, bl)
                && tangent(h)[0] < -MIN_DIST
            {
                return lr(false, h);
            }
            if let Some(h) = hit(bl, br)
                && tangent(h)[1] < -MIN_DIST
            {
                return ab(false, h);
            }
            if let Some(h) = hit(br, tr)
                && MIN_DIST < tangent(h)[0]
            {
                return lr(true, h);
            }
            let h = hit(tr, tl)?;
            if tangent(h)[1] <= MIN_DIST {
                return None;
            }
            return ab(true, h);
        }
        let (p1, p2) = (curve.start, curve.end);
        let ss = |q1: V2, q2: V2| intersect_segment_segment_simple(q1, q2, p1, p2, 1e-18);
        if 0.0 <= (tl[0] - bl[0]) * (p2[1] - tl[1]) - (p2[0] - tl[0]) * (tl[1] - bl[1])
            && let Some(x) = ss(bl, tl)
        {
            return lr(false, clamp_y(x, xmin));
        }
        if not_less(
            (bl[0] - br[0]) * (p2[1] - bl[1]) - (p2[0] - bl[0]) * (bl[1] - br[1]),
            0.0,
        ) && let Some(x) = ss(br, bl)
        {
            return ab(false, clamp_x(x, ymin));
        }
        if 0.0 <= (br[0] - tr[0]) * (p2[1] - br[1]) - (p2[0] - br[0]) * (br[1] - tr[1])
            && let Some(x) = ss(tr, br)
        {
            return lr(true, clamp_y(x, xmax));
        }
        if not_less(
            (p2[1] - tr[1]) * (tr[0] - tl[0]) - (p2[0] - tr[0]) * (tr[1] - tl[1]),
            0.0,
        ) && let Some(x) = ss(tl, tr)
        {
            return ab(true, clamp_x(x, ymax));
        }
        let ms = MIN_DIST_SQ;
        let along = |a: V2, b2: V2| {
            line_contains_point(a, b2, p1, ms) && line_contains_point(a, b2, p2, ms)
        };
        if along(tl, bl) {
            if p2[1] <= ymin {
                return ab(false, bl);
            }
            if ymax < p2[1] {
                return ab(true, tl);
            }
        }
        if along(bl, br) {
            if p2[0] <= xmin {
                return lr(false, bl);
            }
            if xmax < p2[0] {
                return lr(true, br);
            }
        }
        if along(br, tr) {
            if p2[1] <= ymin {
                return ab(false, br);
            }
            if ymax < p2[1] {
                return ab(true, tr);
            }
        }
        if along(tr, tl) {
            if p2[0] <= xmin {
                return lr(false, tl);
            }
            if xmax < p2[0] {
                return lr(true, tr);
            }
        }
        for p in [p2, p1] {
            if segment_contains_point(tl, bl, p, ms, true) && p2[0] < p1[0] {
                return lr(false, clamp_y(p, xmin));
            }
            if segment_contains_point(bl, br, p, ms, true) && p2[1] < p1[1] {
                return ab(false, clamp_x(p, ymin));
            }
            if segment_contains_point(br, tr, p, ms, true) && p1[0] < p2[0] {
                return lr(true, clamp_y(p, xmax));
            }
            if segment_contains_point(tr, tl, p, ms, true) && p1[1] < p2[1] {
                return ab(true, clamp_x(p, ymax));
            }
        }
        None
    }
}

/// The four edges of a box in the order the box tests visit them: left, right, bottom, top.
fn box_edges(bx: &PsBox) -> [(V2, V2); 4] {
    [
        ([bx.xmin, bx.ymin], [bx.xmin, bx.ymax]),
        ([bx.xmax, bx.ymin], [bx.xmax, bx.ymax]),
        ([bx.xmin, bx.ymin], [bx.xmax, bx.ymin]),
        ([bx.xmin, bx.ymax], [bx.xmax, bx.ymax]),
    ]
}

/// True when the straight segment `a b` touches the box.
#[must_use]
pub fn line_touches_box(bx: &PsBox, a: V2, b: V2) -> bool {
    let inside = |p: V2| {
        !(p[0] < bx.xmin - MIN_DIST
            || MIN_DIST + bx.xmax <= p[0]
            || p[1] < bx.ymin - MIN_DIST
            || MIN_DIST + bx.ymax <= p[1])
    };
    if inside(a) || inside(b) {
        return true;
    }
    let edges = box_edges(bx);
    if edges
        .iter()
        .any(|&(q1, q2)| intersect_segment_segment(a, b, q1, q2, false).is_some())
    {
        return true;
    }
    edges.iter().any(|&(q1, q2)| {
        let d1 = super::dist_point_segment(q1, a, b);
        let d2 = super::dist_point_segment(q2, a, b);
        let m = if d1 <= d2 { d2 } else { d1 };
        m < MIN_DIST
    })
}

/// True when the arc from `s` to `e` about `c` crosses an edge of the box.
#[must_use]
pub fn arc_crosses_box(bx: &PsBox, s: V2, e: V2, c: V2) -> bool {
    box_edges(bx)
        .iter()
        .any(|&(q1, q2)| intersect_segment_arc(q1, q2, s, e, c, true, false).is_some())
}

impl PlanarSubdivision {
    /// True when segment `s` touches box `b`.
    #[must_use]
    pub fn segment_touches_box(&self, b: BoxId, s: SegId) -> bool {
        let bx = &self.boxes[b];
        let (a, e) = (self.start_of(s), self.end_of(s));
        let seg = &self.segments[s];
        if !seg.is_arc {
            return line_touches_box(bx, a, e);
        }
        bx.contains(a) || bx.contains(e) || arc_crosses_box(bx, a, e, seg.center)
    }

    /// Split box `b` into a grid of child boxes when it holds more than 32 segments and is
    /// at least a thousandth of the root's width, recursively.
    pub fn split_box(&mut self, b: BoxId) {
        let (xmin, xmax, ymin, ymax) = {
            let bx = &self.boxes[b];
            (bx.xmin, bx.xmax, bx.ymin, bx.ymax)
        };
        let root = &self.boxes[Self::ROOT];
        let width = xmax - xmin;
        if !(self.boxes[b].segments.len() > 32 && (root.xmax - root.xmin) * 0.001 <= width) {
            return;
        }
        let parent_segments = self.boxes[b].segments.clone();
        for &s in &parent_segments {
            let mut sb = std::mem::take(&mut self.segments[s].boxes);
            sorted_erase(&mut sb, b, |x, y| box_less(&self.boxes[x], &self.boxes[y]));
            self.segments[s].boxes = sb;
        }
        let (nx, ny) = (self.split_columns, self.split_rows);
        let height = ymax - ymin;
        let mut x0 = xmin;
        for i in 0..nx {
            let x1 = if i < nx - 1 {
                f64::from(i + 1) * (width / f64::from(nx)) + xmin
            } else {
                xmax
            };
            let mut y0 = ymin;
            let mut column = Vec::new();
            for j in 0..ny {
                let y1 = if j < ny - 1 {
                    f64::from(j + 1) * (height / f64::from(ny)) + ymin
                } else {
                    ymax
                };
                let child = self.boxes.len();
                self.boxes.push(PsBox {
                    xmin: x0,
                    xmax: x1,
                    ymin: y0,
                    ymax: y1,
                    parent: Some(b),
                    row: j,
                    column: i,
                    segments: Vec::new(),
                    children: Vec::new(),
                });
                column.push(child);
                for &s in &parent_segments {
                    if self.segment_touches_box(child, s) {
                        self.insert_into_box(child, s);
                        let mut sb = std::mem::take(&mut self.segments[s].boxes);
                        sorted_insert(&mut sb, child, |x, y| {
                            box_less(&self.boxes[x], &self.boxes[y])
                        });
                        self.segments[s].boxes = sb;
                    }
                }
                self.split_box(child);
                y0 = y1;
            }
            self.boxes[b].children.push(column);
            x0 = x1;
        }
        self.boxes[b].segments.clear();
    }
}

/// The first segment a curve meets on its way through the box index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveHit {
    /// The meeting point.
    pub point: V2,
    /// The leaf box the curve continues in from the meeting point.
    pub next_box: BoxId,
    /// The segment met.
    pub segment: SegId,
    /// The curve runs along the segment from the meeting point.
    pub overlap: bool,
}

/// The ordering of a set of boxes: narrower first, then by lower x, then by lower y.
#[must_use]
pub fn box_less(a: &PsBox, b: &PsBox) -> bool {
    let wa = a.xmax - a.xmin;
    let wb = b.xmax - b.xmin;
    if wa < wb {
        return true;
    }
    wa == wb && (a.xmin < b.xmin || (a.xmin == b.xmin && a.ymin < b.ymin))
}

fn dot(a: V2, b: V2) -> f64 {
    a[1] * b[1] + a[0] * b[0]
}

fn sub(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}

impl PlanarSubdivision {
    /// Insert `b` into the box set `set`, kept in [`box_less`] order without duplicates.
    pub fn insert_box(&self, set: &mut Vec<BoxId>, b: BoxId) {
        let at = set.partition_point(|&x| box_less(&self.boxes[x], &self.boxes[b]));
        if let Some(&x) = set.get(at)
            && !box_less(&self.boxes[b], &self.boxes[x])
        {
            return;
        }
        set.insert(at, b);
    }

    /// True when `p` lies inside box `b` widened by the minimum distance (upper bounds
    /// exclusive).
    #[must_use]
    pub fn box_contains_loose(&self, b: BoxId, p: V2) -> bool {
        let bx = &self.boxes[b];
        bx.xmin - MIN_DIST <= p[0]
            && p[0] < MIN_DIST + bx.xmax
            && bx.ymin - MIN_DIST <= p[1]
            && p[1] < MIN_DIST + bx.ymax
    }

    /// True when `p` lies on the boundary of box `b`.
    #[must_use]
    pub fn on_box_boundary(&self, b: BoxId, p: V2) -> bool {
        box_edges(&self.boxes[b])
            .iter()
            .any(|&(a, e)| segment_contains_point(a, e, p, MIN_DIST_SQ, true))
    }

    /// Add to `boxes` the neighbour of `b` that the probe line from `p` along `d` enters,
    /// when it holds `p`.
    fn add_probe_neighbour(&self, boxes: &mut Vec<BoxId>, b: BoxId, p: V2, d: V2) {
        let probe = InputCurve::line(p, [p[0] + d[0], p[1] + d[1]]);
        if let Some((nb, _)) = self.neighbour(b, &probe)
            && self.box_contains_loose(nb, p)
        {
            self.insert_box(boxes, nb);
        }
    }

    /// Walk `curve` from its start through the leaf boxes, starting in `box0`, and find the
    /// first segment it meets. Every box visited is added to `boxes`. With `vprev` (the
    /// vertex the curve starts from), meetings must lie ahead of the start and nearer the
    /// curve's end than `vprev`. With `base`, only segments added with that tag count.
    pub fn find_first_intersecting_segment(
        &self,
        curve: &InputCurve,
        vprev: Option<VertId>,
        box0: BoxId,
        boxes: &mut Vec<BoxId>,
        base: Option<usize>,
    ) -> Option<CurveHit> {
        let p = *curve;
        let ms = MIN_DIST_SQ;
        if self.on_box_boundary(box0, p.start) {
            let d = if p.is_arc {
                [p.start[1] - p.center[1], -(p.start[0] - p.center[0])]
            } else {
                sub(p.start, p.end)
            };
            self.add_probe_neighbour(boxes, box0, p.start, d);
        }
        let vpos = vprev.map(|v| self.vertices[v].pos);
        let ahead = |pt: V2, along: f64| match vpos {
            None => true,
            Some(vp) => 0.0 < along && d2(p.end, pt) < d2(p.end, vp),
        };
        let mut cur = p;
        let mut done = false;
        let mut b = box0;
        loop {
            self.insert_box(boxes, b);
            let mut over: Vec<(SegId, V2)> = Vec::new();
            let mut proper: Vec<(SegId, V2)> = Vec::new();
            for &s in &self.boxes[b].segments {
                let seg = &self.segments[s];
                if base.is_some() && seg.base != base {
                    continue;
                }
                let (ss, se) = (self.start_of(s), self.end_of(s));
                let has_prev = vprev.is_some();
                let on_prev = |ov: bool| {
                    ov && !(has_prev && seg.start != vprev.unwrap() && seg.end != vprev.unwrap())
                };
                let hit = if !seg.is_arc {
                    if p.is_arc {
                        intersect_segment_arc(ss, se, p.start, p.end, p.center, true, has_prev)
                            .map(|pt| (pt, false))
                    } else {
                        intersect_segment_segment(ss, se, p.start, p.end, has_prev)
                            .map(|(pt, ov)| (pt, on_prev(ov)))
                    }
                } else if p.is_arc {
                    intersect_arc_arc(ss, se, seg.center, p.start, p.end, p.center, has_prev)
                        .map(|(pt, ov)| (pt, on_prev(ov)))
                } else {
                    intersect_segment_arc(p.start, p.end, ss, se, seg.center, false, has_prev)
                        .map(|pt| (pt, false))
                };
                if let Some((pt, ov)) = hit {
                    if ov {
                        over.push((s, pt));
                    } else if self.box_contains_loose(b, pt) {
                        proper.push((s, pt));
                    }
                }
            }
            let dir = sub(p.end, p.start);
            let mut best_a: Option<(SegId, V2)> = None;
            let mut da = f64::NEG_INFINITY;
            for &(s, pt) in &over {
                let pr = dot(sub(pt, p.start), dir);
                if da < pr && ahead(pt, pr) {
                    best_a = Some((s, pt));
                    da = pr;
                }
            }
            let mut best_b: Option<(SegId, V2)> = None;
            if da <= 0.0 {
                let mut bd = f64::INFINITY;
                for (i, &(_, pt)) in proper.iter().enumerate() {
                    let shadowed = proper
                        .iter()
                        .enumerate()
                        .any(|(j, &(sj, _))| j != i && self.in_shadow_of(&p, pt, sj))
                        || over.iter().any(|&(sk, _)| self.in_shadow_of(&p, pt, sk));
                    if shadowed {
                        continue;
                    }
                    let d = d2(p.start, pt);
                    if d < bd && ahead(pt, dot(dir, sub(pt, p.start))) {
                        best_b = Some(proper[i]);
                        bd = d;
                    }
                }
            }
            let result = if 0.0 < da {
                best_a.map(|h| (h, true))
            } else if best_a.is_none() {
                best_b.map(|h| (h, false))
            } else {
                match best_b {
                    Some(hb) if vprev.is_some() && 0.0 < dot(dir, sub(hb.1, p.start)) => {
                        Some((hb, false))
                    }
                    _ => best_a.map(|h| (h, true)),
                }
            };
            if let Some(((s, point), overlap)) = result {
                let next_box = if overlap {
                    self.locate_box(point, None)?
                } else {
                    b
                };
                if self.on_box_boundary(next_box, point) {
                    let d = if p.is_arc {
                        [-(point[1] - p.center[1]), point[0] - p.center[0]]
                    } else {
                        let from = if point == p.end { p.start } else { point };
                        sub(p.end, from)
                    };
                    self.add_probe_neighbour(boxes, next_box, point, d);
                }
                return Some(CurveHit {
                    point,
                    next_box,
                    segment: s,
                    overlap,
                });
            }
            if done {
                return None;
            }
            let (nb, exit) = self.neighbour(b, &cur)?;
            cur.start = exit;
            done = d2(exit, p.end) < ms;
            b = nb;
        }
    }
}

/// The largest distance from the arc `s1 e1` about `c1` to the arc `s2 e2` about `c2`, as
/// the kernel measures it.
#[must_use]
pub fn dist_arc_arc(s1: V2, e1: V2, c1: V2, s2: V2, e2: V2, c2: V2) -> f64 {
    let r1 = d2(s1, c1).sqrt();
    let r2 = d2(s2, c2).sqrt();
    let on = |c: V2, r: f64, n: V2| [r * n[0] + c[0], r * n[1] + c[1]];
    if is_improper(sub(c1, c2)) {
        if arc_contains_point(s1, e1, c1, on(c1, r1, normalized2(sub(c2, s2))), 0.0, false)
            || arc_contains_point(s1, e1, c1, on(c1, r1, normalized2(sub(c2, e2))), 0.0, false)
            || arc_contains_point(s2, e2, c2, on(c2, r2, normalized2(sub(c1, s1))), 0.0, false)
            || arc_contains_point(s2, e2, c2, on(c2, r2, normalized2(sub(c1, e1))), 0.0, false)
        {
            return r2 + r1;
        }
        let de = dist_point_arc(e1, s2, e2, c2);
        let ds = dist_point_arc(s1, s2, e2, c2);
        return if ds <= de { de } else { ds };
    }
    let n = normalized2(sub(c2, c1));
    let q1 = [n[0] * r1 + c1[0], n[1] * r1 + c1[1]];
    let a = if arc_contains_point(s1, e1, c1, q1, 0.0, false) {
        dist_point_arc(q1, s2, e2, c2)
    } else {
        -1.0
    };
    let q2 = [c1[0] - n[0] * r1, c1[1] - n[1] * r1];
    let b = if arc_contains_point(s1, e1, c1, q2, 0.0, false) {
        dist_point_arc(q2, s2, e2, c2)
    } else {
        -1.0
    };
    let ds = dist_point_arc(s1, s2, e2, c2);
    let mut m = if a <= b { b } else { a };
    let de = dist_point_arc(e1, s2, e2, c2);
    let d = if ds <= de { de } else { ds };
    if m <= d {
        m = d;
    }
    m
}

/// The largest distance from the arc `s e` about `c` to the segment `a b`, as the kernel
/// measures it.
#[must_use]
pub fn dist_arc_segment(s: V2, e: V2, c: V2, a: V2, b: V2) -> f64 {
    let dps = super::dist_point_segment;
    let r = d2(s, c).sqrt();
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((c[1] - a[1]) * dy + (c[0] - a[0]) * dx) / (dy * dy + dx * dx);
    let f = [t * dx + a[0], t * dy + a[1]];
    let mut res;
    if is_improper(sub(f, c)) {
        let n1 = normalized2([-(a[1] - b[1]), a[0] - b[0]]);
        let q1 = [r * n1[0] + c[0], r * n1[1] + c[1]];
        let n2 = normalized2([a[1] - b[1], -(a[0] - b[0])]);
        let q2 = [r * n2[0] + c[0], r * n2[1] + c[1]];
        let mut x = if arc_contains_point(s, e, c, q1, 0.0, false) {
            dps(q1, a, b)
        } else {
            -1.0
        };
        res = -1.0;
        if arc_contains_point(s, e, c, q2, 0.0, false) {
            let d = dps(q2, a, b);
            if x <= d {
                x = d;
            }
        } else if x <= -1.0 {
            x = -1.0;
        }
        if -1.0 <= x {
            res = x;
        }
    } else {
        let n = normalized2(sub(c, f));
        let q = [r * n[0] + c[0], r * n[1] + c[1]];
        res = if arc_contains_point(s, e, c, q, 0.0, false) {
            dps(q, a, b)
        } else {
            -1.0
        };
    }
    let de = dps(e, a, b);
    let mut d = dps(s, a, b);
    if d <= de {
        d = de;
    }
    if res <= d {
        res = d;
    }
    res
}

/// The largest distance from the segment `a b` to the arc `s e` about `c`, as the kernel
/// measures it.
#[must_use]
pub fn dist_segment_arc(a: V2, b: V2, s: V2, e: V2, c: V2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((c[1] - a[1]) * dy + (c[0] - a[0]) * dx) / (dy * dy + dx * dx);
    let f = [t * dx + a[0], t * dy + a[1]];
    let (ay, ax) = (a[1] - f[1], a[0] - f[0]);
    let outside = 0.0 < ay * ay + ax * ax
        && 0.0 < (b[1] - f[1]) * (b[1] - f[1]) + (b[0] - f[0]) * (b[0] - f[0])
        && (f[1] - b[1]) * ay + (f[0] - b[0]) * ax < 0.0;
    let mut x = if outside {
        -1.0
    } else {
        dist_point_arc(f, s, e, c)
    };
    let db = dist_point_arc(b, s, e, c);
    let mut da = dist_point_arc(a, s, e, c);
    if da <= db {
        da = db;
    }
    if x <= da {
        x = da;
    }
    x
}

/// Direction from `p` along `curve`: towards its end, or towards its start.
#[must_use]
pub fn curve_direction(curve: &InputCurve, p: V2, toward_end: bool) -> V2 {
    if curve.is_arc {
        let (dx, dy) = (p[0] - curve.center[0], p[1] - curve.center[1]);
        return if toward_end { [-dy, dx] } else { [dy, -dx] };
    }
    if toward_end {
        if p == curve.end {
            sub(curve.end, curve.start)
        } else {
            sub(curve.end, p)
        }
    } else if p == curve.start {
        sub(curve.start, curve.end)
    } else {
        sub(curve.start, p)
    }
}

/// A segment as the angular order sees it; `id` is `None` for a probe that is not stored.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegView {
    /// The stored segment, if any.
    pub id: Option<SegId>,
    /// Start vertex.
    pub start: VertId,
    /// End vertex.
    pub end: VertId,
    /// Start position.
    pub sp: V2,
    /// End position.
    pub ep: V2,
    /// Arc rather than line.
    pub is_arc: bool,
    /// Arc centre.
    pub center: V2,
}

/// A vertex id for a probe end that is not stored.
pub const PROBE_VERTEX: VertId = usize::MAX;

fn leaving(v: &SegView, from_start: bool) -> V2 {
    let c = v.center;
    let d = if from_start {
        if v.is_arc {
            [-(v.sp[1] - c[1]), v.sp[0] - c[0]]
        } else {
            sub(v.ep, v.sp)
        }
    } else if v.is_arc {
        [v.ep[1] - c[1], -(v.ep[0] - c[0])]
    } else {
        sub(v.sp, v.ep)
    };
    let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
    if l == 0.0 {
        [0.0, 0.0]
    } else {
        [d[0] * (1.0 / l), (1.0 / l) * d[1]]
    }
}

fn curvature_sign(c: V2, p: V2, d: V2, first: bool) -> f64 {
    let x = (c[1] - (d[1] + p[1])) * ((p[0] + d[0]) - p[0])
        - (c[0] - (p[0] + d[0])) * ((d[1] + p[1]) - p[1]);
    let negative = if first { x < 0.0 } else { !(0.0 <= x) };
    if negative { -1.0 } else { 1.0 }
}

impl PlanarSubdivision {
    /// The view of a stored segment.
    #[must_use]
    pub fn view(&self, s: SegId) -> SegView {
        let seg = &self.segments[s];
        SegView {
            id: Some(s),
            start: seg.start,
            end: seg.end,
            sp: self.start_of(s),
            ep: self.end_of(s),
            is_arc: seg.is_arc,
            center: seg.center,
        }
    }

    /// The order of the segments around the vertex `pivot`: by the angle at which they
    /// leave it, counter-clockwise from the positive x direction; nearly equal directions
    /// of arcs order by signed curvature, equal ones by [`left_of_segment`].
    #[must_use]
    pub fn angular_less(&self, a: &SegView, b: &SegView, pivot: VertId) -> bool {
        if a.id.is_some() && a.id == b.id {
            return false;
        }
        let a_start = pivot == a.start;
        let b_start = pivot == b.start;
        let da = leaving(a, a_start);
        let db = leaving(b, b_start);
        let (ax, ay) = (da[0], da[1]);
        let (bx, by) = (db[0], db[1]);
        let mut less = (0.0 <= ay && (by < 0.0 || (0.0 <= by && bx < ax)))
            || (ay <= 0.0 && by < 0.0 && ax < bx);
        if MIN_DIST_SQ * 1_000_000.0 <= (ay - by) * (ay - by) + (ax - bx) * (ax - bx)
            || (!a.is_arc && !b.is_arc)
        {
            if ax == bx && ay == by {
                less = left_of_segment(
                    (a.sp, a.ep, a.is_arc, a.center),
                    (b.sp, b.ep, b.is_arc, b.center),
                );
            }
            return less;
        }
        let p = if a_start { a.sp } else { a.ep };
        let ka = if a.is_arc {
            (1.0 / d2(a.sp, a.center)) * curvature_sign(a.center, p, da, true)
        } else {
            0.0
        };
        let kb = if b.is_arc {
            (1.0 / d2(b.sp, b.center)) * curvature_sign(b.center, p, da, false)
        } else {
            0.0
        };
        ka < kb
    }

    /// Insert `s` into the angular list of vertex `v`; false when an equal one is there.
    pub fn insert_at_vertex(&mut self, v: VertId, s: SegId) -> bool {
        let sv = self.view(s);
        let list = &self.vertices[v].segments;
        let at = list.partition_point(|&x| self.angular_less(&self.view(x), &sv, v));
        if let Some(&x) = list.get(at)
            && !self.angular_less(&sv, &self.view(x), v)
        {
            return false;
        }
        self.vertices[v].segments.insert(at, s);
        true
    }

    /// Direction from `p` along stored segment `s`: towards its end, or towards its start.
    #[must_use]
    pub fn segment_direction(&self, s: SegId, p: V2, toward_end: bool) -> V2 {
        let seg = &self.segments[s];
        if seg.is_arc {
            let (dx, dy) = (p[0] - seg.center[0], p[1] - seg.center[1]);
            return if toward_end { [-dy, dx] } else { [dy, -dx] };
        }
        let (sp, ep) = (self.start_of(s), self.end_of(s));
        if toward_end { sub(ep, sp) } else { sub(sp, ep) }
    }

    /// True when the part of `curve` on one side of `p` (before `p` with `before`, after it
    /// otherwise) stays within the minimum distance of the part of segment `s` on one side
    /// of `p` (before `p` with `reversed`).
    #[must_use]
    pub fn curve_stays_on_segment(
        &self,
        s: SegId,
        curve: &InputCurve,
        before: bool,
        reversed: bool,
        p: V2,
    ) -> bool {
        let seg = &self.segments[s];
        let (pa, pb) = if reversed {
            (self.start_of(s), p)
        } else {
            (p, self.end_of(s))
        };
        let (ca, cb) = if before {
            (curve.start, p)
        } else {
            (p, curve.end)
        };
        let adj = if curve.is_arc {
            adjusted_center(ca, cb, curve.center)
        } else {
            [0.0, 0.0]
        };
        let d = match (seg.is_arc, curve.is_arc) {
            (false, false) => {
                let d1 = super::dist_point_segment(ca, pa, pb);
                let d2 = super::dist_point_segment(cb, pa, pb);
                if d1 <= d2 { d2 } else { d1 }
            }
            (false, true) => dist_arc_segment(ca, cb, adj, pa, pb),
            (true, false) => dist_segment_arc(ca, cb, pa, pb, seg.center),
            (true, true) => dist_arc_arc(ca, cb, adj, pa, pb, seg.center),
        };
        !(MIN_DIST < d) && MIN_DIST != d
    }

    /// The same test with the roles swapped: the segment part stays within the minimum
    /// distance of the curve part.
    #[must_use]
    pub fn segment_stays_on_curve(
        &self,
        curve: &InputCurve,
        s: SegId,
        p: V2,
        before: bool,
        reversed: bool,
    ) -> bool {
        let seg = &self.segments[s];
        let (sa, sb) = if reversed {
            (self.start_of(s), p)
        } else {
            (p, self.end_of(s))
        };
        let (ca, cb) = if before {
            (curve.start, p)
        } else {
            (p, curve.end)
        };
        let d = match (curve.is_arc, seg.is_arc) {
            (false, false) => {
                let d1 = super::dist_point_segment(sa, ca, cb);
                let d2 = super::dist_point_segment(sb, ca, cb);
                if d1 <= d2 { d2 } else { d1 }
            }
            (false, true) => dist_arc_segment(sa, sb, seg.center, ca, cb),
            (true, false) => dist_segment_arc(sa, sb, ca, cb, curve.center),
            (true, true) => dist_arc_arc(sa, sb, seg.center, ca, cb, curve.center),
        };
        !(MIN_DIST < d) && MIN_DIST != d
    }

    /// True when `curve` leaves `p` in the direction segment `s` does (within one degree)
    /// and the two run together.
    #[must_use]
    pub fn runs_along(
        &self,
        s: SegId,
        curve: &InputCurve,
        before: bool,
        reversed: bool,
        p: V2,
    ) -> bool {
        let ds = self.segment_direction(s, p, !reversed);
        let dc = curve_direction(curve, p, !before);
        let diff = ds[1].atan2(ds[0]) - dc[1].atan2(dc[0]);
        let deg = 0.017453292519943295;
        let two_pi = 6.283185307179586;
        if diff.abs() <= deg || (diff.abs() - two_pi).abs() <= deg {
            self.curve_stays_on_segment(s, curve, before, reversed, p)
                || self.segment_stays_on_curve(curve, s, p, before, reversed)
        } else {
            false
        }
    }

    /// The face that the part of `curve` on one side of `p` (before `p` with `before`, after
    /// it otherwise) runs into where it crosses segment `s` at `p`; `None` when it runs along
    /// a segment.
    #[must_use]
    pub fn decide_face_at_cross(
        &self,
        curve: &InputCurve,
        p: V2,
        s: SegId,
        before: bool,
    ) -> Option<FaceId> {
        let far = if before { curve.start } else { curve.end };
        let mut local = *curve;
        if curve.is_arc {
            if before {
                local.end = p;
            } else {
                local.start = p;
            }
            if !arc_is_consistent(local.start, local.end, local.center) {
                local.center = adjusted_center(local.start, local.end, local.center);
            }
        }
        let seg = &self.segments[s];
        let (ss, se) = (self.start_of(s), self.end_of(s));
        if p == ss || p == se {
            let v1 = if p == ss { seg.start } else { seg.end };
            let vp = self.vertices[v1].pos;
            let probe = SegView {
                id: None,
                start: if before { PROBE_VERTEX } else { v1 },
                end: if before { v1 } else { PROBE_VERTEX },
                sp: if before { far } else { vp },
                ep: if before { vp } else { far },
                is_arc: curve.is_arc,
                center: if curve.is_arc {
                    local.center
                } else {
                    [0.0, 0.0]
                },
            };
            let list = &self.vertices[v1].segments;
            let mut at = list.partition_point(|&x| !self.angular_less(&probe, &self.view(x), v1));
            if at == list.len() {
                at = 0;
            }
            let test = |x: SegId| {
                let rev = self.segments[x].end == v1;
                if before {
                    self.curve_stays_on_segment(x, curve, true, rev, p)
                } else {
                    self.runs_along(x, curve, false, rev, p)
                }
            };
            let next = list[at];
            if test(next) {
                return None;
            }
            let prev = list[if at == 0 { list.len() - 1 } else { at - 1 }];
            if test(prev) {
                return None;
            }
            let n = &self.segments[next];
            return if n.start == v1 {
                n.right_face
            } else {
                n.left_face
            };
        }
        if !seg.is_arc && !curve.is_arc {
            if line_contains_point(ss, se, far, MIN_DIST_SQ) {
                return None;
            }
        } else if seg.is_arc && curve.is_arc {
            let c = local.center;
            if d2(seg.center, c) < MIN_DIST_SQ
                && (d2(ss, seg.center).sqrt() - d2(local.start, c).sqrt()).abs() < MIN_DIST
            {
                return None;
            }
        }
        let d = if seg.is_arc {
            [p[1] - seg.center[1], -(p[0] - seg.center[0])]
        } else {
            sub(ss, se)
        };
        let ns = normalized2(d);
        let nc = normalized2(curve_direction(&local, p, !before));
        let x = (p[0] - (ns[0] + p[0])) * ((nc[1] + p[1]) - p[1])
            - (p[1] - (ns[1] + p[1])) * ((nc[0] + p[0]) - p[0]);
        if x < 0.0 {
            seg.right_face
        } else {
            seg.left_face
        }
    }
}

impl PlanarSubdivision {
    /// The face that `curve`, leaving vertex `v` towards `p`, runs into; `None` when it runs
    /// along a segment at `v`.
    #[must_use]
    pub fn decide_face_from_vertex(&self, curve: &InputCurve, v: VertId, p: V2) -> Option<FaceId> {
        let mut local = *curve;
        if curve.is_arc {
            local.end = p;
            if !arc_is_consistent(local.start, local.end, local.center) {
                local.center = adjusted_center(local.start, local.end, local.center);
            }
        }
        let vp = self.vertices[v].pos;
        let probe = SegView {
            id: None,
            start: v,
            end: PROBE_VERTEX,
            sp: vp,
            ep: p,
            is_arc: curve.is_arc,
            center: if curve.is_arc {
                local.center
            } else {
                [0.0, 0.0]
            },
        };
        let list = &self.vertices[v].segments;
        let mut at = list.partition_point(|&x| !self.angular_less(&probe, &self.view(x), v));
        if at == list.len() {
            at = 0;
        }
        let test = |x: SegId| self.runs_along(x, &local, false, self.segments[x].end == v, vp);
        let next = list[at];
        if test(next) {
            return None;
        }
        let prev = list[if at == 0 { list.len() - 1 } else { at - 1 }];
        if test(prev) {
            return None;
        }
        let n = &self.segments[next];
        if n.start == v {
            n.right_face
        } else {
            n.left_face
        }
    }
}

fn sorted_insert<T: Copy>(list: &mut Vec<T>, x: T, less: impl Fn(T, T) -> bool) -> bool {
    let at = list.partition_point(|&y| less(y, x));
    if let Some(&y) = list.get(at)
        && !less(x, y)
    {
        return false;
    }
    list.insert(at, x);
    true
}

fn sorted_erase<T: Copy>(list: &mut Vec<T>, x: T, less: impl Fn(T, T) -> bool) {
    let lo = list.partition_point(|&y| less(y, x));
    let hi = lo + list[lo..].partition_point(|&y| !less(x, y));
    list.drain(lo..hi);
}

impl PlanarSubdivision {
    /// Drop the component whose root sits where `v` does.
    pub fn erase_component(&mut self, v: VertId) {
        let p = self.vertices[v].pos;
        let verts = &self.vertices;
        let lo = self
            .components
            .partition_point(|c| left_of(verts[c.root].pos, p));
        let hi = lo + self.components[lo..].partition_point(|c| !left_of(p, verts[c.root].pos));
        self.components.drain(lo..hi);
    }

    /// Join the components of `a` and `b` by rank; returns the root of the joined one.
    pub fn make_union_of_components(&mut self, a: VertId, b: VertId) -> VertId {
        let ra = match self.vertices[a].parent {
            Some(p) => {
                let r = self.find_component(p);
                self.vertices[a].parent = Some(r);
                r
            }
            None => a,
        };
        let rb = match self.vertices[b].parent {
            Some(p) => {
                let r = self.find_component(p);
                self.vertices[b].parent = Some(r);
                r
            }
            None => b,
        };
        if ra == rb {
            return ra;
        }
        let (ka, kb) = (self.vertices[ra].mark, self.vertices[rb].mark);
        if ka < kb {
            self.vertices[ra].parent = Some(rb);
            self.erase_component(ra);
            rb
        } else if kb < ka {
            self.vertices[rb].parent = Some(ra);
            self.erase_component(rb);
            ra
        } else {
            self.vertices[ra].parent = Some(rb);
            self.erase_component(ra);
            self.vertices[rb].mark += 1;
            rb
        }
    }

    /// Insert `s` into a list ordered by [`left_of_segment`]; false when an equal one is there.
    pub fn insert_segment_sorted(&self, list: &mut Vec<SegId>, s: SegId) -> bool {
        sorted_insert(list, s, |x, y| self.segment_less(x, y))
    }

    /// Remove from a list ordered by [`left_of_segment`] every entry equal to `s`.
    pub fn erase_segment_sorted(&self, list: &mut Vec<SegId>, s: SegId) {
        sorted_erase(list, s, |x, y| self.segment_less(x, y));
    }

    /// Remove `s` (and any segment equal to it in the angular order) from vertex `v`.
    pub fn erase_at_vertex(&mut self, v: VertId, s: SegId) {
        let mut list = std::mem::take(&mut self.vertices[v].segments);
        sorted_erase(&mut list, s, |x, y| {
            self.angular_less(&self.view(x), &self.view(y), v)
        });
        self.vertices[v].segments = list;
    }

    /// True when stored segment `s` touches box `b` (an arc also when an end lies inside).
    #[must_use]
    pub fn segment_meets_box(&self, b: BoxId, s: SegId) -> bool {
        let (sp, ep) = (self.start_of(s), self.end_of(s));
        let bx = &self.boxes[b];
        if !self.segments[s].is_arc {
            return line_touches_box(bx, sp, ep);
        }
        bx.contains(sp) || bx.contains(ep) || arc_crosses_box(bx, sp, ep, self.segments[s].center)
    }

    /// Store a new segment from `a` to `b` (an arc about `center` when given) carrying the
    /// tag, flag and faces of `like`.
    fn push_piece(&mut self, a: VertId, b: VertId, center: Option<V2>, like: SegId) -> SegId {
        let l = &self.segments[like];
        let seg = PsSegment {
            center: center.unwrap_or([0.0, 0.0]),
            start: a,
            end: b,
            is_arc: center.is_some(),
            boxes: Vec::new(),
            left_face: l.left_face,
            right_face: l.right_face,
            base: l.base,
            base_index: l.base_index,
            flag: l.flag,
        };
        self.segments.push(seg);
        self.segments.len() - 1
    }

    /// Split segment `s` at `p` into two; returns the vertex at `p` (an existing end when `p`
    /// is one).
    pub fn split_segment(&mut self, s: SegId, p: V2) -> VertId {
        let (v1, v2) = (self.segments[s].start, self.segments[s].end);
        let (p1, p2) = (self.vertices[v1].pos, self.vertices[v2].pos);
        if p == p1 {
            return v1;
        }
        if p == p2 {
            return v2;
        }
        let vn = self
            .make_new_component(p)
            .expect("a split point is not the root of another component");
        let is_arc = self.segments[s].is_arc;
        let (s1, s2) = if is_arc {
            let c = self.segments[s].center;
            let c1 = InputCurve::arc(p1, p, c, true).center;
            let c2 = InputCurve::arc(p, p2, c, true).center;
            let s1 = self.push_piece(v1, vn, Some(c1), s);
            let s2 = self.push_piece(vn, v2, Some(c2), s);
            let mut arcs = std::mem::take(&mut self.arcs);
            self.insert_segment_sorted(&mut arcs, s1);
            self.insert_segment_sorted(&mut arcs, s2);
            self.arcs = arcs;
            (s1, s2)
        } else {
            (
                self.push_piece(v1, vn, None, s),
                self.push_piece(vn, v2, None, s),
            )
        };
        for f in [self.segments[s].left_face, self.segments[s].right_face]
            .into_iter()
            .flatten()
        {
            if self.faces[f].representative == Some(s) {
                self.faces[f].representative = Some(s1);
            }
            if let Some(i) = self.faces[f].isolated.iter().position(|&x| x == s) {
                let mut iso = std::mem::take(&mut self.faces[f].isolated);
                iso.remove(i);
                self.insert_segment_sorted(&mut iso, s1);
                self.faces[f].isolated = iso;
            }
        }
        if is_arc {
            let mut arcs = std::mem::take(&mut self.arcs);
            self.erase_segment_sorted(&mut arcs, s);
            self.arcs = arcs;
        }
        self.erase_at_vertex(v1, s);
        self.erase_at_vertex(v2, s);
        self.insert_at_vertex(v1, s1);
        self.insert_at_vertex(vn, s1);
        self.insert_at_vertex(vn, s2);
        self.insert_at_vertex(v2, s2);
        let boxes = self.segments[s].boxes.clone();
        for b in boxes {
            let mut list = std::mem::take(&mut self.boxes[b].segments);
            self.erase_segment_sorted(&mut list, s);
            self.boxes[b].segments = list;
            for t in [s1, s2] {
                if self.segment_meets_box(b, t) {
                    let mut tb = std::mem::take(&mut self.segments[t].boxes);
                    sorted_insert(&mut tb, b, |x, y| box_less(&self.boxes[x], &self.boxes[y]));
                    self.segments[t].boxes = tb;
                    self.insert_into_box(b, t);
                }
            }
        }
        self.make_union_of_components(vn, v1);
        vn
    }
}

impl PlanarSubdivision {
    /// The segment after `s` around its far end from `v`: the next one counter-clockwise
    /// (`succ`) or clockwise in the vertex's angular order, and that far end; `None` when
    /// `s` is not listed there.
    #[must_use]
    pub fn get_next_segment(&self, s: SegId, v: VertId, succ: bool) -> (Option<SegId>, VertId) {
        let seg = &self.segments[s];
        let nv = if seg.start == v { seg.end } else { seg.start };
        let list = &self.vertices[nv].segments;
        let Some(i) = list.iter().position(|&x| x == s) else {
            return (None, nv);
        };
        let n = list.len();
        let j = if succ { (i + 1) % n } else { (i + n - 1) % n };
        (Some(list[j]), nv)
    }

    /// Direction in which the walk arrives at `v` along `s`.
    fn arrival(&self, s: SegId, v: VertId) -> V2 {
        let seg = &self.segments[s];
        let vp = self.vertices[v].pos;
        if seg.is_arc {
            let c = seg.center;
            if v == seg.start {
                [vp[1] - c[1], -(vp[0] - c[0])]
            } else {
                [-(vp[1] - c[1]), vp[0] - c[0]]
            }
        } else if v == seg.start {
            sub(self.start_of(s), self.end_of(s))
        } else {
            sub(self.end_of(s), self.start_of(s))
        }
    }

    /// Direction in which the walk leaves `v` along `s`.
    fn departure(&self, s: SegId, v: VertId) -> V2 {
        let seg = &self.segments[s];
        let vp = self.vertices[v].pos;
        if seg.is_arc {
            let c = seg.center;
            if v == seg.start {
                [-(vp[1] - c[1]), vp[0] - c[0]]
            } else {
                [vp[1] - c[1], -(vp[0] - c[0])]
            }
        } else if v == seg.start {
            sub(self.end_of(s), self.start_of(s))
        } else {
            sub(self.start_of(s), self.end_of(s))
        }
    }

    fn radius_sq(&self, s: SegId) -> f64 {
        let seg = &self.segments[s];
        if !seg.is_arc {
            return 0.0;
        }
        let sp = self.start_of(s);
        let (dx, dy) = (sp[0] - seg.center[0], sp[1] - seg.center[1]);
        dy * dy + dx * dx
    }

    /// True when the side of segment `s` to the left, walking away from `v`, is the interior
    /// of its face: two walks round the boundary (one turning each way) run in turn, and the
    /// first to come back decides by its total turning.
    #[must_use]
    pub fn is_left_side_of_segment_interior(&self, s: SegId, v: VertId) -> bool {
        const TWO_PI: f64 = 6.283185307179586;
        const PI: f64 = 3.141592653589793;
        struct Walk {
            prev: SegId,
            v: VertId,
            next: Option<SegId>,
            sum: f64,
            count: i32,
        }
        let (n0, v0) = self.get_next_segment(s, v, false);
        let mut walks = [
            Walk {
                prev: s,
                v: v0,
                next: n0,
                sum: 0.0,
                count: 0,
            },
            Walk {
                prev: s,
                v,
                next: Some(s),
                sum: 0.0,
                count: 0,
            },
        ];
        if walks[0].next.is_none() {
            return true;
        }
        let mut w = true;
        loop {
            let k = if w { 0 } else { 1 };
            let (p, vv, n) = (walks[k].prev, walks[k].v, walks[k].next.unwrap());
            let t = if n == p {
                TWO_PI
            } else {
                let vp = self.vertices[vv].pos;
                let dp = self.arrival(p, vv);
                let dn = self.departure(n, vv);
                let mut a1 = ((vp[1] - dp[1]) - vp[1]).atan2((vp[0] - dp[0]) - vp[0]);
                if !(a1 >= 0.0) {
                    a1 += TWO_PI;
                }
                let mut a2 = ((dn[1] + vp[1]) - vp[1]).atan2((vp[0] + dn[0]) - vp[0]);
                if !(a2 >= 0.0) {
                    a2 += TWO_PI;
                }
                let mut t = if w {
                    (TWO_PI - a2) - (TWO_PI - a1)
                } else {
                    a2 - a1
                };
                if 0.0 > t {
                    t += TWO_PI;
                }
                if 0.00017453292519943294 > t || t > 6.283010774254387 {
                    let (ps, ns) = (&self.segments[p], &self.segments[n]);
                    // `wide` turns a full circle on the first walk and none on the second;
                    // `narrow` the other way round.
                    let wide = if w { TWO_PI } else { 0.0 };
                    let narrow = if w { 0.0 } else { TWO_PI };
                    if !ps.is_arc {
                        if !ns.is_arc {
                            t
                        } else if ns.start == vv {
                            wide
                        } else {
                            narrow
                        }
                    } else if ps.end == vv {
                        if !ns.is_arc || ns.start == vv {
                            wide
                        } else if self.radius_sq(n) > self.radius_sq(p) {
                            wide
                        } else {
                            narrow
                        }
                    } else if !ns.is_arc || ns.end == vv {
                        narrow
                    } else if self.radius_sq(n) > self.radius_sq(p) {
                        narrow
                    } else {
                        wide
                    }
                } else {
                    t
                }
            };
            let walk = &mut walks[k];
            walk.sum += t;
            walk.count += 1;
            let ns = &self.segments[n];
            if ns.is_arc {
                let c = ns.center;
                let (sp, ep) = (self.start_of(n), self.end_of(n));
                let a = (sp[1] - c[1]).atan2(sp[0] - c[0]);
                let mut e = (ep[1] - c[1]).atan2(ep[0] - c[0]);
                if a > e {
                    e += TWO_PI;
                }
                let sweep = e - a;
                let forward = vv == ns.start;
                let x = if forward != w { sweep + PI } else { PI - sweep };
                walk.sum += x;
                walk.count += 1;
            }
            walk.prev = n;
            if n == s && vv == v {
                let base = f64::from(walk.count) * PI;
                let a = (walk.sum - (base - TWO_PI)).abs();
                let b = (walk.sum - (base + TWO_PI)).abs();
                return if b > a { w } else { !w };
            }
            w = !w;
            let k = if w { 0 } else { 1 };
            let (nn, nv) = self.get_next_segment(walks[k].next.unwrap(), walks[k].v, !w);
            walks[k].next = nn;
            walks[k].v = nv;
            if nn.is_none() {
                return true;
            }
        }
    }
}

impl PlanarSubdivision {
    /// Index of the component whose root sits exactly at `p`.
    #[must_use]
    pub fn component_at(&self, p: V2) -> Option<usize> {
        let at = self
            .components
            .partition_point(|c| left_of(self.vertices[c.root].pos, p));
        self.components
            .get(at)
            .filter(|c| !left_of(p, self.vertices[c.root].pos))
            .map(|_| at)
    }

    /// Make `new` the root of the component rooted at `old`. The component keeps its extent;
    /// it is re-keyed at the new root's position unless a component is already keyed there.
    pub fn change_representative(&mut self, old: VertId, new: VertId) {
        self.vertices[old].parent = Some(new);
        self.vertices[new].parent = None;
        let Some(at) = self.component_at(self.vertices[old].pos) else {
            return;
        };
        let mut c = self.components.remove(at);
        c.root = new;
        if self.component_at(self.vertices[new].pos).is_none() {
            let q = self.vertices[new].pos;
            let pos = self
                .components
                .partition_point(|k| left_of(self.vertices[k.root].pos, q));
            self.components.insert(pos, c);
        }
    }

    /// Replace `old` by `new` as the representative or an isolated segment of `face`;
    /// `new` of `None` only drops `old`.
    pub fn change_face_segment_pointer_if_necessary(
        &mut self,
        old: SegId,
        new: Option<SegId>,
        face: FaceId,
    ) {
        if self.faces[face].representative == Some(old) && new.is_some() {
            self.faces[face].representative = new;
        }
        let Some(i) = self.faces[face].isolated.iter().position(|&x| x == old) else {
            return;
        };
        let mut iso = std::mem::take(&mut self.faces[face].isolated);
        iso.remove(i);
        if let Some(n) = new {
            self.insert_segment_sorted(&mut iso, n);
        }
        self.faces[face].isolated = iso;
    }

    /// Take segment `s` out of the arrangement: off the arc list, its boxes and both end
    /// vertices. With `hint`, a component rooted at an end of `s` is handed to `hint`;
    /// without it, a component whose root end is left with no segment is dropped.
    pub fn remove_segment(&mut self, s: SegId, hint: Option<VertId>) {
        if self.segments[s].is_arc {
            let mut arcs = std::mem::take(&mut self.arcs);
            self.erase_segment_sorted(&mut arcs, s);
            self.arcs = arcs;
        }
        for b in self.segments[s].boxes.clone() {
            let mut list = std::mem::take(&mut self.boxes[b].segments);
            self.erase_segment_sorted(&mut list, s);
            self.boxes[b].segments = list;
        }
        let (a, e) = (self.segments[s].start, self.segments[s].end);
        self.erase_at_vertex(a, s);
        self.erase_at_vertex(e, s);
        let cs = self
            .component_at(self.vertices[a].pos)
            .map(|i| self.components[i].root);
        let ce = self
            .component_at(self.vertices[e].pos)
            .map(|i| self.components[i].root);
        match hint {
            Some(h) => {
                if cs == Some(a) && a != h {
                    self.change_representative(a, h);
                }
                if ce == Some(e) && e != h {
                    self.change_representative(e, h);
                }
            }
            None => {
                if cs == Some(a) && self.vertices[a].segments.is_empty() {
                    self.erase_component(a);
                }
                if ce == Some(e) && self.vertices[e].segments.is_empty() {
                    self.erase_component(e);
                }
            }
        }
    }

    /// Remove every segment of the component holding `v`, vertex by vertex.
    pub fn remove_component(&mut self, v: VertId) {
        let mut stack = vec![v];
        while let Some(v) = stack.pop() {
            let segs = self.vertices[v].segments.clone();
            let mut next = Vec::new();
            for s in segs {
                let o = if self.segments[s].start == v {
                    self.segments[s].end
                } else {
                    self.segments[s].start
                };
                next.push(o);
                self.remove_segment(s, None);
            }
            for o in next.into_iter().rev() {
                stack.push(o);
            }
        }
    }
}

impl PlanarSubdivision {
    /// Walk the boundary cycle that leaves `v` along `s` (turning by successors when `left`,
    /// predecessors otherwise) and give every segment on it `face` on the walked side.
    /// Segments not bordering the root face are appended to `walked`.
    pub fn redefine_containing_face(
        &mut self,
        s: SegId,
        v: VertId,
        left: bool,
        face: FaceId,
        walked: &mut Vec<SegId>,
    ) {
        let (mut cur, mut cv) = (s, v);
        loop {
            let (next, nv) = self.get_next_segment(cur, cv, left);
            let Some(next) = next else {
                return;
            };
            let root = self.root_face;
            let n = &mut self.segments[next];
            if (n.start == nv) == left {
                n.right_face = Some(face);
            } else {
                n.left_face = Some(face);
            }
            if n.left_face != Some(root) && n.right_face != Some(root) {
                walked.push(next);
            }
            if next == s && nv == v {
                return;
            }
            cur = next;
            cv = nv;
        }
    }

    /// True when vertex `rep` lies inside the cycle that leaves `v` along `s`: the summed
    /// turning seen from `rep` is not zero.
    #[must_use]
    pub fn is_representative_contained_in_cycle(
        &self,
        s: SegId,
        v: VertId,
        left: bool,
        rep: VertId,
    ) -> bool {
        let two_pi = 6.283185307179586;
        let p = self.vertices[rep].pos;
        let (mut cur, mut cv) = (s, v);
        let mut n = 0;
        let mut sum = 0.0;
        loop {
            let (next, nv) = self.get_next_segment(cur, cv, left);
            let Some(next) = next else {
                return false;
            };
            let seg = &self.segments[next];
            let far_v = if seg.start == nv { seg.end } else { seg.start };
            let far = self.vertices[far_v].pos;
            let q = self.vertices[nv].pos;
            let (fx, fy) = (far[0] - p[0], far[1] - p[1]);
            let mut a1 = (q[1] - p[1]).atan2(q[0] - p[0]);
            if a1 < 0.0 {
                a1 += two_pi;
            }
            let mut a2 = fy.atan2(fx);
            if a2 < 0.0 {
                a2 += two_pi;
            }
            let mut d;
            if (p[0] - q[0]) * fy - (p[1] - q[1]) * fx < 0.0 {
                d = a2 - a1;
                if d < 0.0 {
                    d += two_pi;
                }
                d = -d;
            } else {
                d = (two_pi - a2) - (two_pi - a1);
                if d < 0.0 {
                    d += two_pi;
                }
            }
            if seg.is_arc {
                let c = seg.center;
                let (qx, qy) = (q[0] - c[0], q[1] - c[1]);
                let (px, py) = (p[0] - c[0], p[1] - c[1]);
                if py * py + px * px < qy * qy + qx * qx {
                    let a = self.vertices[seg.start].pos;
                    let b = self.vertices[seg.end].pos;
                    if 0.0 <= (a[0] - b[0]) * (p[1] - a[1]) - (a[1] - b[1]) * (p[0] - a[0]) {
                        if nv == seg.start {
                            d += -two_pi;
                        } else {
                            d += two_pi;
                        }
                    }
                }
            }
            if 3.141592653589793 <= d.abs() && !seg.is_arc {
                d = 0.0;
            }
            n += 1;
            sum += d;
            if next == s && nv == v {
                return f64::from(n) * 1e-9 <= sum.abs();
            }
            cur = next;
            cv = nv;
        }
    }

    /// Remove `s`, first merging the faces on its two sides into one (the root face when it
    /// is one of them, else the left face). With `hint`, face pointers to `s` move to it.
    pub fn remove_segment_and_handle_faces(&mut self, s: SegId, hint: Option<SegId>) {
        let (lf, rf) = (self.segments[s].left_face, self.segments[s].right_face);
        if lf != rf {
            let root = Some(self.root_face);
            let keep = if lf != root && rf != root { lf } else { root };
            let left = lf == keep;
            let gone = if left { rf } else { lf };
            if let Some(keep) = keep {
                let start = self.segments[s].start;
                let mut walked = Vec::new();
                self.redefine_containing_face(s, start, left, keep, &mut walked);
                if let Some(gone) = gone {
                    let iso = self.faces[gone].isolated.clone();
                    for &i in &iso {
                        let mut w = Vec::new();
                        let st = self.segments[i].start;
                        let side = self.segments[i].right_face == Some(gone);
                        self.redefine_containing_face(i, st, side, keep, &mut w);
                    }
                    let mut kl = std::mem::take(&mut self.faces[keep].isolated);
                    for i in iso {
                        self.insert_segment_sorted(&mut kl, i);
                    }
                    self.faces[keep].isolated = kl;
                }
            }
        }
        let vhint = match hint {
            Some(h) => {
                if let Some(f) = self.segments[s].left_face {
                    self.change_face_segment_pointer_if_necessary(s, Some(h), f);
                }
                Some(self.segments[h].start)
            }
            None => None,
        };
        self.remove_segment(s, vhint);
    }

    /// New segment `s` closed a cycle through `v`: split the face on the `left` (or right)
    /// side into the face kept and a new face bounded by the cycle.
    pub fn split_face_along_edge(&mut self, s: SegId, v: VertId, left: bool) {
        let f = if left {
            self.segments[s].left_face
        } else {
            self.segments[s].right_face
        };
        let Some(f) = f else {
            return;
        };
        let rf = if f == self.root_face {
            None
        } else {
            self.faces[f].representative.map(|r| {
                let st = self.segments[r].start;
                self.find_component(st)
            })
        };
        let rv = self.find_component(v);
        if rf.is_none() || rf != Some(rv) {
            let iso = self.faces[f].isolated.clone();
            for i in iso {
                let st = self.segments[i].start;
                if self.find_component(st) == rv {
                    let mut list = std::mem::take(&mut self.faces[f].isolated);
                    if let Some(k) = list.iter().position(|&x| x == i) {
                        list.remove(k);
                    }
                    self.insert_segment_sorted(&mut list, s);
                    self.faces[f].isolated = list;
                    break;
                }
            }
        } else {
            self.faces[f].representative = Some(s);
        }
        let nf = self.make_new_face(Some(s));
        let mut walked = Vec::new();
        self.redefine_containing_face(s, v, left, nf, &mut walked);
        let iso = self.faces[f].isolated.clone();
        if !self.unindexed_faces {
            for i in iso {
                let st = self.segments[i].start;
                if self.find_component(st) != rv
                    && self.is_representative_contained_in_cycle(s, v, left, st)
                {
                    let mut w = Vec::new();
                    let side = self.segments[i].right_face == Some(f);
                    self.redefine_containing_face(i, st, side, nf, &mut w);
                    let mut nl = std::mem::take(&mut self.faces[nf].isolated);
                    self.insert_segment_sorted(&mut nl, i);
                    self.faces[nf].isolated = nl;
                    let mut fl = std::mem::take(&mut self.faces[f].isolated);
                    if let Some(k) = fl.iter().position(|&x| x == i) {
                        fl.remove(k);
                    }
                    self.faces[f].isolated = fl;
                }
            }
            return;
        }
        for i in iso {
            let st = self.segments[i].start;
            if self.find_component(st) != rv
                && self.is_representative_contained_in_cycle(s, v, left, st)
            {
                let mut fl = std::mem::take(&mut self.faces[f].isolated);
                if let Some(k) = fl.iter().position(|&x| x == i) {
                    fl.remove(k);
                }
                self.faces[f].isolated = fl;
                self.remove_component(st);
            }
        }
        let root = Some(self.root_face);
        let (mut cur, mut cv) = (s, v);
        let hint = loop {
            let (next, nv) = self.get_next_segment(cur, cv, left);
            let Some(next) = next else {
                return;
            };
            if self.segments[next].left_face == root || self.segments[next].right_face == root {
                break next;
            }
            cur = next;
            cv = nv;
        };
        let mut verts = Vec::new();
        for s2 in walked {
            verts.push(self.segments[s2].start);
            verts.push(self.segments[s2].end);
            self.remove_segment_and_handle_faces(s2, Some(hint));
        }
        for v in verts {
            self.check_redundant_vertex(v, MIN_DIST_SQ * 0.01);
        }
    }
}

impl PlanarSubdivision {
    /// True when vertex `v` already holds a segment equal to `s` in its angular order.
    fn holds_at_vertex(&self, v: VertId, s: SegId) -> bool {
        let sv = self.view(s);
        let list = &self.vertices[v].segments;
        let at = list.partition_point(|&x| self.angular_less(&self.view(x), &sv, v));
        list.get(at)
            .is_some_and(|&x| !self.angular_less(&sv, &self.view(x), v))
    }

    /// Store a segment from `v1` to `v2` along `curve`, link it into the arc list, the
    /// vertices and `boxes`, and with `link` either split the face it closes or join the
    /// components it connects. With `check_arcs`, a line lying on an existing arc is not
    /// stored. The new segment is returned even when an equal one was already linked.
    #[allow(clippy::too_many_arguments)]
    pub fn create_segment(
        &mut self,
        v1: VertId,
        v2: VertId,
        curve: &InputCurve,
        boxes: &[BoxId],
        face: Option<FaceId>,
        link: bool,
        check_arcs: bool,
    ) -> Option<SegId> {
        let (p1, p2) = (self.vertices[v1].pos, self.vertices[v2].pos);
        if check_arcs && !curve.is_arc && self.some_arc_contains_segment(p1, p2) {
            return None;
        }
        let mut center = curve.center;
        if curve.is_arc && !arc_is_consistent(p1, p2, center) {
            center = adjusted_center(p1, p2, center);
        }
        let s = self.segments.len();
        self.segments.push(PsSegment {
            center: if curve.is_arc { center } else { [0.0, 0.0] },
            start: v1,
            end: v2,
            is_arc: curve.is_arc,
            boxes: Vec::new(),
            left_face: face,
            right_face: face,
            base: None,
            base_index: 0,
            flag: false,
        });
        if self.holds_at_vertex(v1, s) {
            return Some(s);
        }
        if curve.is_arc {
            let mut arcs = std::mem::take(&mut self.arcs);
            self.insert_segment_sorted(&mut arcs, s);
            self.arcs = arcs;
        }
        if let Some(f) = face
            && self.vertices[v1].segments.is_empty()
            && self.vertices[v2].segments.is_empty()
        {
            let mut iso = std::mem::take(&mut self.faces[f].isolated);
            self.insert_segment_sorted(&mut iso, s);
            self.faces[f].isolated = iso;
        }
        self.insert_at_vertex(v1, s);
        self.insert_at_vertex(v2, s);
        self.segments[s].boxes = boxes.to_vec();
        for &b in boxes {
            let mut list = std::mem::take(&mut self.boxes[b].segments);
            self.insert_segment_sorted(&mut list, s);
            self.boxes[b].segments = list;
            self.split_box(b);
        }
        if link {
            let r1 = self.find_component(v1);
            let r2 = self.find_component(v2);
            if r1 == r2 {
                let left = !self.is_left_side_of_segment_interior(s, v1);
                self.split_face_along_edge(s, v1, left);
            } else {
                self.make_union_of_components_and_handle_extreme_roots(r1, r2, face);
            }
        }
        Some(s)
    }

    /// Join the components rooted at `ra` and `rb` that a new segment in `face` connects:
    /// drop the isolated entry of `face` the join makes redundant, merge the axis extents
    /// and, when the joined extent reaches past both, add the axis line spanning it.
    pub fn make_union_of_components_and_handle_extreme_roots(
        &mut self,
        ra: VertId,
        rb: VertId,
        face: Option<FaceId>,
    ) {
        let rf = face.and_then(|f| self.faces[f].representative).map(|r| {
            let st = self.segments[r].start;
            self.find_component(st)
        });
        if let Some(f) = face {
            let iso = self.faces[f].isolated.clone();
            let roots: Vec<VertId> = iso
                .iter()
                .map(|&i| {
                    let st = self.segments[i].start;
                    self.find_component(st)
                })
                .collect();
            let pair = |x: Option<VertId>, y: Option<VertId>| {
                (x == Some(ra) && y == Some(rb)) || (x == Some(rb) && y == Some(ra))
            };
            let mut drop = Vec::new();
            for k in 0..iso.len() {
                let ri = Some(roots[k]);
                if pair(ri, rf) {
                    drop.push(iso[k]);
                    break;
                }
                if roots[k + 1..].iter().any(|&rj| pair(ri, Some(rj))) {
                    drop.push(iso[k]);
                }
            }
            let mut list = std::mem::take(&mut self.faces[f].isolated);
            for d in drop {
                if let Some(k) = list.iter().position(|&x| x == d) {
                    list.remove(k);
                }
            }
            self.faces[f].isolated = list;
        }
        let extent = |ps: &Self, v: VertId| {
            ps.component_at(ps.vertices[v].pos)
                .map_or((false, 0.0, 0.0), |i| {
                    let c = &ps.components[i];
                    (c.has_extent, c.min_x, c.max_x)
                })
        };
        let (ha, mina, maxa) = extent(self, ra);
        let (hb, minb, maxb) = extent(self, rb);
        let (res, extend, mn, mx) = if !ha || !hb {
            (
                if ha {
                    (ha, mina, maxa)
                } else {
                    (hb, minb, maxb)
                },
                false,
                0.0,
                0.0,
            )
        } else {
            let mn = if mina < minb { mina } else { minb };
            let mx = if maxb < maxa { maxa } else { maxb };
            let inside_a = mina <= mn && mx <= maxa;
            let inside_b = minb < mn || (minb == mn && mx <= maxb);
            ((true, mn, mx), !(inside_a || inside_b), mn, mx)
        };
        let root = self.make_union_of_components(ra, rb);
        if let Some(i) = self.component_at(self.vertices[root].pos) {
            let c = &mut self.components[i];
            c.has_extent = res.0;
            c.min_x = res.1;
            c.max_x = res.2;
        }
        if extend {
            let mut line = InputCurve {
                start: [mn, 0.0],
                end: [mx, 0.0],
                center: [0.0, 0.0],
                is_arc: false,
            };
            self.add_segment(&mut line, None, 0, true);
        }
    }

    /// Merge the two segments meeting at a vertex `v` of degree two into one when they run
    /// on (within `tol_sq`) the same line, or on the same circle within half a turn.
    pub fn check_redundant_vertex(&mut self, v: VertId, tol_sq: f64) {
        if self.vertices[v].segments.len() != 2 {
            return;
        }
        let (s1, s2) = (self.vertices[v].segments[0], self.vertices[v].segments[1]);
        let (a, b) = if self.segments[s1].end == self.segments[s2].start {
            (s1, s2)
        } else {
            (s2, s1)
        };
        let other = |ps: &Self, s: SegId| {
            if ps.segments[s].start == v {
                ps.segments[s].end
            } else {
                ps.segments[s].start
            }
        };
        let (pv, qv) = (other(self, a), other(self, b));
        let (p, q, x) = (
            self.vertices[pv].pos,
            self.vertices[qv].pos,
            self.vertices[v].pos,
        );
        let (sa, sb) = (&self.segments[a], &self.segments[b]);
        if !sa.is_arc {
            if sb.is_arc {
                return;
            }
            let d1 = sub(x, p);
            let d2v = sub(q, x);
            let d = sub(q, p);
            let cos = dot(d2v, d1) / (dot(d2v, d2v).sqrt() * dot(d1, d1).sqrt());
            if cos <= 0.9 {
                return;
            }
            let t = dot(sub(x, p), d) / dot(d, d);
            let f = [d[0] * t + p[0], d[1] * t + p[1]];
            let (ex, ey) = (x[0] - f[0], x[1] - f[1]);
            if tol_sq <= ey * ey + ex * ex {
                return;
            }
        } else {
            if !sb.is_arc {
                return;
            }
            let (ca, cb) = (sa.center, sb.center);
            let (dx, dy) = (ca[0] - cb[0], ca[1] - cb[1]);
            if tol_sq <= dy * dy + dx * dx {
                return;
            }
            let (ra, rb) = (self.radius_of(a), self.radius_of(b));
            if tol_sq <= (ra - rb) * (ra - rb) {
                return;
            }
            let ab = sa.end == sb.start;
            if !ab && sa.start != sb.end {
                return;
            }
            let (first, second) = if ab { (a, b) } else { (b, a) };
            let fs = self.start_of(first);
            let fc = self.segments[first].center;
            let ang1 = (fs[1] - fc[1]).atan2(fs[0] - fc[0]);
            let se = self.end_of(second);
            let sc = self.segments[second].center;
            let mut ang2 = (se[1] - sc[1]).atan2(se[0] - sc[0]);
            if ang2 <= ang1 {
                ang2 += 6.283185307179586;
            }
            if 3.141592653589793 < ang2 - ang1 {
                return;
            }
        }
        let mut boxes = self.segments[a].boxes.clone();
        for bx in self.segments[b].boxes.clone() {
            self.insert_box(&mut boxes, bx);
        }
        self.remove_segment(a, Some(pv));
        self.remove_segment(b, Some(qv));
        let sa = &self.segments[a];
        let curve = InputCurve {
            start: p,
            end: q,
            center: if sa.is_arc { sa.center } else { [0.0, 0.0] },
            is_arc: sa.is_arc,
        };
        let Some(n) = self.create_segment(pv, qv, &curve, &boxes, None, false, false) else {
            return;
        };
        for (old, f) in [
            (a, self.segments[a].left_face),
            (a, self.segments[a].right_face),
            (b, self.segments[b].left_face),
            (b, self.segments[b].right_face),
        ] {
            if let Some(f) = f {
                self.change_face_segment_pointer_if_necessary(old, Some(n), f);
            }
        }
        let (lf, rf) = (self.segments[a].left_face, self.segments[a].right_face);
        if self.segments[a].start == v {
            self.segments[n].right_face = lf;
            self.segments[n].left_face = rf;
        } else {
            self.segments[n].left_face = lf;
            self.segments[n].right_face = rf;
        }
    }

    /// Snap the end of a line within the tolerance of arc `a` onto the arc: onto an arc end
    /// the line passes near, else radially onto the circle.
    fn snap_onto_arc(&self, curve: &InputCurve, a: SegId, p: V2) -> V2 {
        let tol = self.tolerance;
        let (s, e) = (self.start_of(a), self.end_of(a));
        if super::dist_point_segment(s, curve.start, curve.end) < tol {
            return s;
        }
        if super::dist_point_segment(e, curve.start, curve.end) < tol {
            return e;
        }
        let r = self.radius_of(a);
        let c = self.segments[a].center;
        let n = normalized2(sub(p, c));
        [c[0] + r * n[0], c[1] + r * n[1]]
    }

    /// Insert `curve` into the arrangement: split it and the segments it meets at every
    /// meeting point, store the pieces with `base`, `base_index` and `flag`, and maintain
    /// the faces. A line end near an arc snaps onto it when snapping is on.
    pub fn add_segment(
        &mut self,
        curve: &mut InputCurve,
        base: Option<usize>,
        base_index: i32,
        flag: bool,
    ) {
        let rb = &self.boxes[Self::ROOT];
        if !(rb.contains(curve.start) && rb.contains(curve.end)) {
            return;
        }
        if self.snap_to_arcs && !curve.is_arc {
            for k in 0..self.arcs.len() {
                let a = self.arcs[k];
                let (s, e, c) = (self.start_of(a), self.end_of(a), self.segments[a].center);
                let c = if self.segments[a].is_arc {
                    c
                } else {
                    [0.0, 0.0]
                };
                let ds = dist_point_arc(curve.start, s, e, c);
                let de = dist_point_arc(curve.end, s, e, c);
                if ds <= de && ds < self.tolerance {
                    curve.start = self.snap_onto_arc(curve, a, curve.start);
                    break;
                }
                if de < self.tolerance {
                    curve.end = self.snap_onto_arc(curve, a, curve.end);
                    break;
                }
            }
            if self.some_arc_contains_segment(curve.start, curve.end) {
                return;
            }
        }
        if d2(curve.start, curve.end) < MIN_DIST_SQ {
            return;
        }
        let Some(mut bx) = self.locate_box(curve.start, None) else {
            return;
        };
        let root_face = self.root_face;
        let mut touched: Vec<VertId> = Vec::new();
        let touch = |t: &mut Vec<VertId>, v: VertId| {
            if let Err(k) = t.binary_search(&v) {
                t.insert(k, v);
            }
        };
        let mut cur = *curve;
        let mut vprev: Option<VertId> = None;
        let unindexed = self.unindexed_faces;
        let skip = |face: Option<FaceId>| (unindexed || face.is_none()) && face != Some(root_face);
        loop {
            if !self.boxes[bx].children.is_empty() || !self.boxes[bx].contains(cur.start) {
                match self.locate_box(cur.start, Some(bx)) {
                    Some(b) => bx = b,
                    None => return,
                }
            }
            let mut done = false;
            let mut visited = Vec::new();
            let hit = self.find_first_intersecting_segment(&cur, vprev, bx, &mut visited, None);
            let mut point = hit.map_or([0.0, 0.0], |h| h.point);
            let overlap = hit.is_some_and(|h| h.overlap);
            if let Some(h) = hit {
                bx = h.next_box;
            }
            let face: Option<FaceId>;
            // Whether the piece up to the meeting point is considered for storing.
            let mut consider = true;
            if let Some(vp) = vprev {
                face = match hit {
                    None => {
                        let first = self.vertices[vp].segments.first().copied();
                        match first {
                            Some(f) => {
                                self.decide_face_at_cross(&cur, self.vertices[vp].pos, f, false)
                            }
                            None => None,
                        }
                    }
                    Some(_) => self.decide_face_from_vertex(&cur, vp, point),
                };
                if overlap {
                    consider = false;
                }
            } else {
                let mut f = match hit {
                    None => {
                        let rbx = &self.boxes[Self::ROOT];
                        let l = ((rbx.ymax - rbx.ymin) * (rbx.ymax - rbx.ymin)
                            + (rbx.xmax - rbx.xmin) * (rbx.xmax - rbx.xmin))
                            .sqrt();
                        let n = normalized2(sub(cur.end, cur.start));
                        let ray = InputCurve {
                            start: cur.start,
                            end: [l * n[0] + cur.end[0], l * n[1] + cur.end[1]],
                            center: [0.0, 0.0],
                            is_arc: false,
                        };
                        let mut vis2 = Vec::new();
                        match self.find_first_intersecting_segment(&ray, None, bx, &mut vis2, None)
                        {
                            Some(h2) => self.decide_face_at_cross(&ray, h2.point, h2.segment, true),
                            None => Some(root_face),
                        }
                    }
                    Some(_) => None,
                };
                let mut go_b35 = true;
                if let Some(h) = hit {
                    if d2(cur.start, point) <= MIN_DIST_SQ || overlap {
                        f = None;
                        if overlap {
                            go_b35 = false;
                            consider = false;
                        }
                    } else {
                        f = self.decide_face_at_cross(&cur, point, h.segment, true);
                    }
                }
                if go_b35 && !skip(f) {
                    vprev = self.make_new_component(cur.start);
                    if let Some(vp) = vprev {
                        let vpos = self.vertices[vp].pos;
                        if vpos != cur.start {
                            cur.start = vpos;
                            if cur.is_arc && !arc_is_consistent(cur.start, cur.end, cur.center) {
                                cur.center = adjusted_center(cur.start, cur.end, cur.center);
                            }
                        }
                    }
                }
                face = f;
            }
            if consider && !skip(face) {
                let Some(vp) = vprev else {
                    break;
                };
                let vend = match hit {
                    None => match self.make_new_component(cur.end) {
                        Some(v) => v,
                        None => return,
                    },
                    Some(h) => {
                        let v = self.split_segment(h.segment, point);
                        point = self.vertices[v].pos;
                        v
                    }
                };
                touch(&mut touched, vp);
                touch(&mut touched, vend);
                if let Some(s) =
                    self.create_segment(vp, vend, &cur, &visited, face, true, self.snap_to_arcs)
                {
                    self.segments[s].base = base;
                    self.segments[s].base_index = base_index;
                    self.segments[s].flag = flag;
                }
                vprev = Some(vend);
                if self.vertices[vend].segments.is_empty() {
                    let r = match self.vertices[vend].parent {
                        None => vend,
                        Some(p) => {
                            let r = self.find_component(p);
                            self.vertices[vend].parent = Some(r);
                            r
                        }
                    };
                    if r == vend {
                        self.erase_component(vend);
                    }
                    vprev = None;
                    done = true;
                }
            }
            let Some(h) = hit else {
                break;
            };
            let close = d2(point, cur.end) < MIN_DIST_SQ;
            if vprev.is_none_or(|v| self.vertices[v].pos != point) && !done {
                let v = self.split_segment(h.segment, point);
                touch(&mut touched, v);
                point = self.vertices[v].pos;
                vprev = Some(v);
            }
            if close {
                break;
            }
            cur.start = point;
            if cur.is_arc && !arc_is_consistent(cur.start, cur.end, cur.center) {
                cur.center = adjusted_center(cur.start, cur.end, cur.center);
            }
        }
        if self.unindexed_faces {
            for v in touched {
                self.check_redundant_vertex(v, MIN_DIST_SQ * 0.01);
            }
        }
    }
}

/// One entity of an extracted profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProfileEntity {
    /// A straight piece.
    Line {
        /// Start point.
        start: V2,
        /// End point.
        end: V2,
    },
    /// A circular piece about `center`, counter-clockwise unless `clockwise`.
    Arc {
        /// Start point.
        start: V2,
        /// End point.
        end: V2,
        /// Centre.
        center: V2,
        /// Runs clockwise.
        clockwise: bool,
    },
}

impl ProfileEntity {
    /// Start point.
    #[must_use]
    pub fn start(&self) -> V2 {
        match *self {
            ProfileEntity::Line { start, .. } | ProfileEntity::Arc { start, .. } => start,
        }
    }

    /// End point.
    #[must_use]
    pub fn end(&self) -> V2 {
        match *self {
            ProfileEntity::Line { end, .. } | ProfileEntity::Arc { end, .. } => end,
        }
    }
}

/// Signed area of the polygon through the profile's entity end points (counter-clockwise
/// positive); zero with fewer than three entities.
#[must_use]
pub fn profile_signed_area(p: &[ProfileEntity]) -> f64 {
    let n = p.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n - 1 {
        let (a, b) = (p[i].end(), p[i + 1].end());
        sum += b[1] * a[0] - b[0] * a[1];
    }
    let (f, l) = (p[0].end(), p[n - 1].end());
    ((f[1] * l[0] - l[1] * f[0]) + sum) * 0.5
}

/// Reverse a profile: entity order, each entity's ends and each arc's direction.
pub fn reverse_profile(p: &mut [ProfileEntity]) {
    p.reverse();
    for e in p.iter_mut() {
        *e = match *e {
            ProfileEntity::Line { start, end } => ProfileEntity::Line {
                start: end,
                end: start,
            },
            ProfileEntity::Arc {
                start,
                end,
                center,
                clockwise,
            } => ProfileEntity::Arc {
                start: end,
                end: start,
                center,
                clockwise: !clockwise,
            },
        };
    }
}

impl PlanarSubdivision {
    /// Add the mirror image about the axis of every segment listed in the leaves under `b`.
    pub fn add_mirror_of_box(&mut self, b: BoxId) {
        if self.boxes[b].children.is_empty() {
            let segs = self.boxes[b].segments.clone();
            for s in segs {
                let (sp, ep) = (self.start_of(s), self.end_of(s));
                let seg = &self.segments[s];
                let mut curve = if seg.is_arc {
                    InputCurve {
                        start: [ep[0], -ep[1]],
                        end: [sp[0], -sp[1]],
                        center: [seg.center[0], -seg.center[1]],
                        is_arc: true,
                    }
                } else {
                    InputCurve {
                        start: [sp[0], -sp[1]],
                        end: [ep[0], -ep[1]],
                        center: [0.0, 0.0],
                        is_arc: false,
                    }
                };
                self.add_segment(&mut curve, None, 0, true);
            }
        } else {
            for i in 0..self.split_columns {
                for j in 0..self.split_rows {
                    let c = self.boxes[b].children[i as usize][j as usize];
                    self.add_mirror_of_box(c);
                }
            }
        }
    }

    /// Add the mirror image about the axis of the whole arrangement.
    pub fn add_mirrored_segments(&mut self) {
        self.add_mirror_of_box(Self::ROOT);
    }

    /// Add the mirror image about the axis of the arc from `start` to `end` about `center`;
    /// its ends swap so the mirrored arc still runs counter-clockwise.
    pub fn add_mirrored_arc(&mut self, start: V2, end: V2, center: V2) {
        let mut curve = InputCurve {
            start: [end[0], -end[1]],
            end: [start[0], -start[1]],
            center: [center[0], -center[1]],
            is_arc: true,
        };
        self.add_segment(&mut curve, None, 0, true);
    }

    /// Walk the boundary of the component rooted at `r` and merge its redundant vertices.
    pub fn thin_component(&mut self, r: VertId, tol: f64) {
        let Some(&s0) = self.vertices[r].segments.first() else {
            return;
        };
        let root = Some(self.root_face);
        let seg = &self.segments[s0];
        let left =
            (seg.left_face != root && seg.start == r) || (seg.right_face != root && seg.end == r);
        let mut walked = Vec::new();
        let (mut cur, mut cv) = (s0, r);
        loop {
            let (next, nv) = self.get_next_segment(cur, cv, left);
            let Some(next) = next else {
                return;
            };
            walked.push(nv);
            cur = next;
            cv = nv;
            if cur == s0 && cv == r {
                break;
            }
        }
        for v in walked {
            self.check_redundant_vertex(v, tol * tol);
        }
    }

    /// Thin every component (only without face indexing).
    pub fn thin_components(&mut self, tol: f64) {
        if !self.unindexed_faces {
            return;
        }
        let roots: Vec<VertId> = self.components.iter().map(|c| c.root).collect();
        for r in roots {
            if !self.vertices[r].segments.is_empty() {
                self.thin_component(r, tol);
            }
        }
    }

    /// The closed boundary of the component reached from `s0` at `v0`, walked along the
    /// side away from the root face, counter-clockwise.
    #[must_use]
    pub fn profile_from_component(&self, s0: SegId, v0: VertId) -> Vec<ProfileEntity> {
        let mut out = Vec::new();
        let succ = self.segments[s0].right_face != Some(self.root_face);
        let (mut cur, mut cv) = (s0, v0);
        loop {
            let (next, nv) = self.get_next_segment(cur, cv, succ);
            let Some(next) = next else {
                return out;
            };
            let (a, b) = (self.vertices[cv].pos, self.vertices[nv].pos);
            let seg = &self.segments[cur];
            out.push(if seg.is_arc {
                ProfileEntity::Arc {
                    start: a,
                    end: b,
                    center: seg.center,
                    clockwise: cv == seg.end,
                }
            } else {
                ProfileEntity::Line { start: a, end: b }
            });
            cur = next;
            cv = nv;
            if cur == s0 && cv == v0 {
                if profile_signed_area(&out) < 0.0 {
                    reverse_profile(&mut out);
                }
                return out;
            }
        }
    }

    /// The profiles: one per component listed in the root face, empty ones left out.
    #[must_use]
    pub fn get_profiles(&self) -> Vec<Vec<ProfileEntity>> {
        self.faces[self.root_face]
            .isolated
            .iter()
            .map(|&s| self.profile_from_component(s, self.segments[s].start))
            .filter(|p| !p.is_empty())
            .collect()
    }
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
    fn a_crowded_box_splits_into_grids_recursively() {
        let mut ps = PlanarSubdivision::new([0.0, 0.0], [4.0, 4.0], 0.001, true);
        for k in 0..33 {
            let y = 0.05 + f64::from(k) * 0.05;
            let a = ps.vertices.len();
            for x in [0.5, 3.5] {
                ps.vertices.push(PsVertex {
                    pos: [x, y],
                    segments: Vec::new(),
                    mark: 0,
                    parent: None,
                });
            }
            let s = ps.segments.len();
            ps.segments.push(PsSegment {
                center: [0.0, 0.0],
                start: a,
                end: a + 1,
                is_arc: false,
                boxes: vec![0],
                left_face: None,
                right_face: None,
                base: None,
                base_index: 0,
                flag: false,
            });
            ps.insert_into_box(0, s);
        }
        ps.split_box(0);
        // Both lower boxes still hold all 33 segments, so each splits again before the next
        // column is made.
        assert_eq!(ps.boxes[0].children, vec![vec![1, 6], vec![7, 12]]);
        assert_eq!(ps.boxes[1].children, vec![vec![2, 3], vec![4, 5]]);
        assert!(ps.boxes[0].segments.is_empty() && ps.boxes[6].segments.is_empty());
        assert_eq!(ps.segments[0].boxes, vec![2, 4, 8, 10]);
        assert_eq!(ps.locate_box([3.0, 3.0], None), Some(12));
        assert_eq!(ps.locate_box([0.5, 0.5], Some(12)), Some(2));
        // Walking right along y = 0.5 crosses into the sibling, then into the next column of
        // the root, descending to its lower-left leaf.
        let walk = InputCurve::line([0.5, 0.5], [3.5, 0.5]);
        assert_eq!(ps.neighbour(2, &walk), Some((4, [1.0, 0.5])));
        let walk = InputCurve::line([1.5, 0.5], [3.5, 0.5]);
        assert_eq!(ps.neighbour(4, &walk), Some((8, [2.0, 0.5])));
        let up = InputCurve::line([0.5, 0.5], [0.5, 3.5]);
        assert_eq!(ps.neighbour(2, &up), Some((3, [0.5, 1.0])));
        assert_eq!(
            ps.neighbour(3, &InputCurve::line([0.5, 1.5], [0.5, 3.5])),
            Some((6, [0.5, 2.0]))
        );
        assert_eq!(
            ps.neighbour(6, &InputCurve::line([0.5, 2.5], [0.5, 4.5])),
            None
        );
    }

    #[test]
    fn a_segment_through_a_circle_meets_its_arc() {
        // Upper half circle of radius 1 about the origin, run counter-clockwise from (1, 0)
        // to (-1, 0); the vertical segment x = 0 meets it at (0, 1).
        let p = intersect_segment_arc(
            [0.0, -2.0],
            [0.0, 2.0],
            [1.0, 0.0],
            [-1.0, 0.0],
            [0.0, 0.0],
            true,
            false,
        );
        assert_eq!(p, Some([0.0, 1.0]));
    }
    #[test]
    fn a_component_root_position_is_unique_and_snaps_to_the_axis() {
        let mut ps = PlanarSubdivision::new([-1.0, -1.0], [3.0, 3.0], 0.001, true);
        let v = ps.make_new_component([1.0, 5e-7]).unwrap();
        assert_eq!(ps.vertices[v].pos, [1.0, 0.0]);
        assert_eq!(ps.make_new_component([1.0, 0.0]), None);
    }

    fn line(a: V2, b: V2) -> InputCurve {
        InputCurve {
            start: a,
            end: b,
            center: [0.0, 0.0],
            is_arc: false,
        }
    }

    #[test]
    fn a_closed_square_splits_off_one_face_bounded_by_its_four_sides() {
        let mut ps = PlanarSubdivision::new([-1.0, -1.0], [3.0, 3.0], 0.001, false);
        let c = [[0.0, 0.5], [2.0, 0.5], [2.0, 2.0], [0.0, 2.0]];
        for i in 0..4 {
            ps.add_segment(&mut line(c[i], c[(i + 1) % 4]), None, 0, false);
        }
        let live: Vec<SegId> = (0..ps.segments.len())
            .filter(|&s| ps.vertices[ps.segments[s].start].segments.contains(&s))
            .collect();
        assert_eq!(live.len(), 4);
        assert_eq!(ps.faces.len(), 2);
        let inner = 1;
        for s in live {
            let (l, r) = (ps.segments[s].left_face, ps.segments[s].right_face);
            assert!(
                (l == Some(inner) && r == Some(ps.root_face))
                    || (r == Some(inner) && l == Some(ps.root_face))
            );
        }
        assert_eq!(ps.components.len(), 1);
    }

    #[test]
    fn collinear_pieces_merge_back_into_one_segment_without_face_indexing() {
        let mut ps = PlanarSubdivision::new([-1.0, -1.0], [3.0, 3.0], 0.001, true);
        ps.add_segment(&mut line([0.0, 1.0], [1.0, 1.0]), None, 0, false);
        ps.add_segment(&mut line([1.0, 1.0], [2.0, 1.0]), None, 0, false);
        let live: Vec<SegId> = (0..ps.segments.len())
            .filter(|&s| ps.vertices[ps.segments[s].start].segments.contains(&s))
            .collect();
        assert_eq!(live.len(), 1);
        assert_eq!(ps.start_of(live[0]), [0.0, 1.0]);
        assert_eq!(ps.end_of(live[0]), [2.0, 1.0]);
    }

    #[test]
    fn a_square_and_its_mirror_come_out_as_one_counter_clockwise_profile() {
        let mut ps = PlanarSubdivision::new([-3.0, -3.0], [3.0, 3.0], 0.001, true);
        let c = [[0.0, 0.0], [0.0, 1.0], [2.0, 1.0], [2.0, 0.0]];
        for i in 0..3 {
            ps.add_segment(&mut line(c[i], c[i + 1]), None, 0, false);
        }
        ps.add_mirrored_segments();
        ps.thin_components(MIN_DIST);
        let profiles = ps.get_profiles();
        assert_eq!(profiles.len(), 1);
        let p = &profiles[0];
        assert!(profile_signed_area(p) > 0.0);
        let mut corners: Vec<V2> = p.iter().map(ProfileEntity::end).collect();
        corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(
            corners,
            vec![[0.0, -1.0], [0.0, 1.0], [2.0, -1.0], [2.0, 1.0]]
        );
    }
}

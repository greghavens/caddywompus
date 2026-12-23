//! Planar helpers for the loop checks: projection onto a face plane, signed
//! area, point-in-polygon and segment intersection.
//!
//! The planar loop rules work in the face plane's 2D coordinates: a point
//! projects along the plane's U and V directions, loop winding is the sign of
//! the shoelace area, containment is a ray-cast point-in-polygon (boundary
//! counts as outside), intersection is a standard segment test including
//! touching and collinear overlap, and a proper crossing excludes both.

use cw_geom::Plane;
use cw_math::Point3;

/// A 2D point in plane coordinates.
pub type Pt = (f64, f64);

/// Projects a 3D point onto the plane's (U, V) coordinates.
#[must_use]
pub fn project(plane: &Plane, p: Point3) -> Pt {
    let d = p - plane.origin();
    (d.dot(plane.u_direction()), d.dot(plane.v_direction()))
}

/// The signed shoelace area of a polygon (positive counter-clockwise in the
/// (U, V) frame, which is right-handed with the plane normal).
#[must_use]
pub fn signed_area(points: &[Pt]) -> f64 {
    let mut sum = 0.0;
    for i in 0..points.len() {
        let (x0, y0) = points[i];
        let (x1, y1) = points[(i + 1) % points.len()];
        sum += x0 * y1 - x1 * y0;
    }
    sum / 2.0
}

/// True when the point lies on one of the polygon's edges (within `eps` of the
/// segment, and collinear with it). A zero-length edge (two coincident
/// points) contains only the point itself: without this guard the collinearity
/// and extent tests degenerate to equalities every query point satisfies, and
/// the boundary test would accept every point.
fn on_segment(p: Pt, a: Pt, b: Pt, eps: f64) -> bool {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 <= eps * eps {
        // Degenerate edge: "on" it means coincident with the point itself.
        let ex = p.0 - a.0;
        let ey = p.1 - a.1;
        return ex * ex + ey * ey <= eps * eps;
    }
    let cross = dx * (p.1 - a.1) - dy * (p.0 - a.0);
    if cross.abs() > eps {
        return false;
    }
    let dot = (p.0 - a.0) * dx + (p.1 - a.1) * dy;
    if dot < -eps {
        return false;
    }
    dot <= len2 + eps
}

/// True when the point is strictly inside the polygon (ray casting; a point on
/// an edge or at a vertex is outside).
#[must_use]
pub fn point_in_polygon(p: Pt, polygon: &[Pt]) -> bool {
    if polygon.len() < 3 {
        return false;
    }
    let eps = BOUNDARY_EPS;
    for i in 0..polygon.len() {
        if on_segment(p, polygon[i], polygon[(i + 1) % polygon.len()], eps) {
            return false;
        }
    }
    let mut inside = false;
    let mut j = polygon.len() - 1;
    for i in 0..polygon.len() {
        let (xi, yi) = polygon[i];
        let (xj, yj) = polygon[j];
        if (yi > p.1) != (yj > p.1) {
            let x_cross = (xj - xi) * (p.1 - yi) / (yj - yi) + xi;
            if p.0 < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// True when segments `ab` and `cd` intersect, including touching and
/// collinear overlap.
///
/// Non-finite coordinates are rejected before either orientation predicate:
/// a NaN determinant reports collinear and signed zeros hide the touching
/// cases, so garbage could answer "no intersection" and let malformed
/// geometry pass validation. A rejected input is reported as intersecting —
/// the callers read `true` as a problem — so malformed geometry is flagged
/// instead of certified simple.
#[must_use]
pub fn segments_intersect(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    fn finite(p: Pt) -> bool {
        p.0.is_finite() && p.1.is_finite()
    }
    if !finite(a) || !finite(b) || !finite(c) || !finite(d) {
        return true;
    }
    /// Three-way orientation: `1` right, `-1` left, `0` collinear. An exact
    /// zero cross-product must report zero (`f64::signum` maps `+0.0` to `1`
    /// and `-0.0` to `-1`, which would hide the collinear cases from the
    /// fallback branches below).
    fn orient(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> i32 {
        let v = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if v > 0.0 {
            1
        } else if v < 0.0 {
            -1
        } else {
            0
        }
    }
    fn between(a: f64, b: f64, c: f64) -> bool {
        a.min(b) <= c && c <= a.max(b)
    }
    let o1 = orient(a.0, a.1, b.0, b.1, c.0, c.1);
    let o2 = orient(a.0, a.1, b.0, b.1, d.0, d.1);
    let o3 = orient(c.0, c.1, d.0, d.1, a.0, a.1);
    let o4 = orient(c.0, c.1, d.0, d.1, b.0, b.1);
    // Proper crossing: each segment strictly straddles the other's line.
    // Reserved for strict opposite nonzero signs; a zero orientation is a
    // collinear or touching case, which the fallback below decides.
    if ((o1 == 1 && o2 == -1) || (o1 == -1 && o2 == 1))
        && ((o3 == 1 && o4 == -1) || (o3 == -1 && o4 == 1))
    {
        return true;
    }
    (o1 == 0 && between(a.0, b.0, c.0) && between(a.1, b.1, c.1))
        || (o2 == 0 && between(a.0, b.0, d.0) && between(a.1, b.1, d.1))
        || (o3 == 0 && between(c.0, d.0, a.0) && between(c.1, d.1, a.1))
        || (o4 == 0 && between(c.0, d.0, b.0) && between(c.1, d.1, b.1))
}

/// True when segments `ab` and `cd` cross properly: each strictly straddles
/// the other's line, so they meet at one interior point of both. Touching
/// and collinear overlap do not count. Non-finite coordinates count as
/// crossing, so malformed geometry is flagged.
#[must_use]
pub fn segments_cross(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let finite = |p: Pt| p.0.is_finite() && p.1.is_finite();
    if !finite(a) || !finite(b) || !finite(c) || !finite(d) {
        return true;
    }
    let orient = |p: Pt, q: Pt, r: Pt| {
        let v = (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0);
        if v > 0.0 {
            1
        } else if v < 0.0 {
            -1
        } else {
            0
        }
    };
    let (o1, o2) = (orient(a, b, c), orient(a, b, d));
    let (o3, o4) = (orient(c, d, a), orient(c, d, b));
    o1 * o2 == -1 && o3 * o4 == -1
}

/// A closed polygon's edges as segments, tagged with the polygon (`group`)
/// and the edge's position.
fn edges_of(points: &[Pt], group: usize) -> impl Iterator<Item = (usize, usize, Pt, Pt)> + '_ {
    let n = points.len();
    (0..n).map(move |i| (group, i, points[i], points[(i + 1) % n]))
}

/// Whether `test` holds for some pair of segments that `wanted` accepts.
/// The segments are swept in order of their least x and only pairs whose
/// boxes overlap are tested: segments whose boxes are apart (or not
/// finite) never meet.
fn any_meeting_pair(
    segments: Vec<(usize, usize, Pt, Pt)>,
    wanted: impl Fn((usize, usize), (usize, usize)) -> bool,
    test: impl Fn(Pt, Pt, Pt, Pt) -> bool,
) -> bool {
    let boxes: Vec<(f64, f64, f64, f64)> = segments
        .iter()
        .map(|&(_, _, a, b)| (a.0.min(b.0), a.0.max(b.0), a.1.min(b.1), a.1.max(b.1)))
        .collect();
    let mut order: Vec<usize> = (0..segments.len()).collect();
    order.sort_by(|&a, &b| boxes[a].0.total_cmp(&boxes[b].0));
    let mut active: Vec<usize> = Vec::new();
    for &i in &order {
        let (x0, _, y0, y1) = boxes[i];
        active.retain(|&j| boxes[j].1 >= x0);
        let (gi, ki, a, b) = segments[i];
        for &j in &active {
            let (gj, kj, c, d) = segments[j];
            if boxes[j].3 >= y0
                && boxes[j].2 <= y1
                && wanted((gi, ki), (gj, kj))
                && test(a, b, c, d)
            {
                return true;
            }
        }
        active.push(i);
    }
    false
}

/// True when an edge of one closed polygon properly crosses an edge of the
/// other.
#[must_use]
pub fn polygons_cross(a: &[Pt], b: &[Pt]) -> bool {
    if a.len() < 2 || b.len() < 2 {
        return false;
    }
    any_meeting_pair(
        edges_of(a, 0).chain(edges_of(b, 1)).collect(),
        |(g, _), (h, _)| g != h,
        segments_cross,
    )
}

/// True when a closed polygon crosses or touches itself: two non-adjacent
/// edges intersect, including at a shared point (a wire that revisits a
/// vertex self-touches). Adjacent edges only meet at their shared junction.
///
/// Only edge pairs whose bounding boxes overlap can intersect, so the pairs
/// are found with a sweep along U instead of comparing every pair; the answer
/// is the one the all-pairs comparison gives. A non-finite point is reported
/// as an intersection, as [`segments_intersect`] reports it for every pair the
/// point takes part in.
#[must_use]
pub fn polygon_self_intersects(points: &[Pt]) -> bool {
    let n = points.len();
    if n < 4 {
        return false;
    }
    // The first and last edges are adjacent too: they share point 0.
    let adjacent = |i: usize, j: usize| {
        let (lo, hi) = (i.min(j), i.max(j));
        hi - lo < 2 || (lo == 0 && hi == n - 1)
    };
    any_meeting_pair(
        edges_of(points, 0).collect(),
        |(_, i), (_, j)| !adjacent(i, j),
        segments_intersect,
    )
}

/// True when two closed polygons intersect: any edge pair crosses or touches,
/// or one polygon's vertices sit inside the other (a hole nested in another
/// hole, or coincident loops). When no edges meet, each polygon's boundary
/// lies wholly inside or wholly outside the other, so one vertex of each
/// decides.
#[must_use]
pub fn polygons_intersect(a: &[Pt], b: &[Pt]) -> bool {
    if a.len() < 3 || b.len() < 3 {
        return false;
    }
    if any_meeting_pair(
        edges_of(a, 0).chain(edges_of(b, 1)).collect(),
        |(g, _), (h, _)| g != h,
        segments_intersect,
    ) {
        return true;
    }
    point_in_polygon(a[0], b) || point_in_polygon(b[0], a)
}

#[cfg(test)]
mod tests {
    use super::{
        Pt, point_in_polygon, polygon_self_intersects, polygons_cross, polygons_intersect,
        segments_cross, segments_intersect,
    };

    /// Random polygons, some on a coarse grid so edges touch and overlap.
    fn polygons(count: usize) -> Vec<Vec<Pt>> {
        let mut seed: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        (0..count)
            .map(|case| {
                let n = 3 + case % 25;
                (0..n)
                    .map(|i| {
                        let (x, y) = if case % 2 == 0 {
                            let t = std::f64::consts::TAU * i as f64 / n as f64;
                            let r = 0.5 + next();
                            (r * t.cos() + next(), r * t.sin())
                        } else {
                            (next() * 3.0, next() * 3.0)
                        };
                        if case % 3 == 0 {
                            (x.round(), y.round())
                        } else {
                            (x, y)
                        }
                    })
                    .collect()
            })
            .collect()
    }

    fn edge(p: &[Pt], i: usize) -> (Pt, Pt) {
        (p[i], p[(i + 1) % p.len()])
    }

    #[test]
    fn the_sweeps_agree_with_every_pair_compared() {
        let all = polygons(600);
        for (k, p) in all.iter().enumerate() {
            let n = p.len();
            let pairs = n >= 4
                && (0..n).any(|i| {
                    (i + 2..n).any(|j| {
                        !(i == 0 && j == n - 1) && {
                            let ((a, b), (c, d)) = (edge(p, i), edge(p, j));
                            segments_intersect(a, b, c, d)
                        }
                    })
                });
            assert_eq!(polygon_self_intersects(p), pairs, "polygon {k}");
            let q = &all[(k * 7 + 3) % all.len()];
            let cross = (0..n).any(|i| {
                (0..q.len()).any(|j| {
                    let ((a, b), (c, d)) = (edge(p, i), edge(q, j));
                    segments_cross(a, b, c, d)
                })
            });
            assert_eq!(polygons_cross(p, q), cross, "pair {k}");
            let meet = (0..n).any(|i| {
                (0..q.len()).any(|j| {
                    let ((a, b), (c, d)) = (edge(p, i), edge(q, j));
                    segments_intersect(a, b, c, d)
                })
            }) || p.iter().any(|&x| point_in_polygon(x, q))
                || q.iter().any(|&x| point_in_polygon(x, p));
            assert_eq!(polygons_intersect(p, q), meet, "pair {k}");
        }
    }

    /// Exact zero cross-products: the collinear fallback must run. With
    /// `f64::signum` (`+0.0` -> `1`, `-0.0` -> `-1`) these all reported
    /// nonzero and the overlap was missed.
    #[test]
    fn collinear_overlap_is_detected() {
        assert!(segments_intersect(
            (0.0, 0.0),
            (2.0, 0.0),
            (1.0, 0.0),
            (3.0, 0.0)
        ));
        // Collinear and disjoint: no intersection.
        assert!(!segments_intersect(
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (3.0, 0.0)
        ));
    }

    /// An endpoint touching the interior of the other segment.
    #[test]
    fn endpoint_touching_interior_is_detected() {
        assert!(segments_intersect(
            (0.0, 0.0),
            (4.0, 0.0),
            (2.0, 1.0),
            (2.0, 0.0)
        ));
    }

    /// Proper crossings and disjoint segments keep their answers.
    #[test]
    fn proper_crossing_and_disjoint() {
        assert!(segments_intersect(
            (0.0, 0.0),
            (2.0, 2.0),
            (0.0, 2.0),
            (2.0, 0.0)
        ));
        assert!(!segments_intersect(
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (3.0, 1.0)
        ));
    }

    /// Non-finite coordinates are rejected before either predicate: a NaN
    /// determinant reports collinear and would hide the crossing, so a
    /// rejected input is reported as intersecting instead of certifying
    /// simplicity.
    #[test]
    fn non_finite_inputs_are_rejected() {
        assert!(segments_intersect(
            (f64::NAN, 0.0),
            (2.0, 2.0),
            (0.0, 2.0),
            (2.0, 0.0)
        ));
        assert!(segments_intersect(
            (0.0, 0.0),
            (2.0, 2.0),
            (0.0, f64::NAN),
            (2.0, 0.0)
        ));
        assert!(segments_intersect(
            (f64::INFINITY, 0.0),
            (2.0, 2.0),
            (0.0, 2.0),
            (2.0, 0.0)
        ));
    }

    /// A zero-length polygon edge (two coincident points) must not make every
    /// query point count as on the boundary: only points at the duplicated
    /// vertex itself do. Without the guard the collinearity and extent tests
    /// degenerate to equalities every point satisfies.
    #[test]
    fn zero_length_edge_contains_only_its_own_point() {
        let mut polygon = vec![(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
        polygon.push((1.0, 1.0));
        polygon.push((1.0, 1.0)); // the zero-length edge between the last two
        // strictly inside the square, away from the spike edges and vertex
        assert!(point_in_polygon((1.5, 0.5), &polygon));
        // the duplicated vertex itself still counts as on the boundary
        assert!(!point_in_polygon((1.0, 1.0), &polygon));
    }
}

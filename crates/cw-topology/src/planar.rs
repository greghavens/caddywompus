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

/// True when an edge of one closed polygon properly crosses an edge of the
/// other.
#[must_use]
pub fn polygons_cross(a: &[Pt], b: &[Pt]) -> bool {
    if a.len() < 2 || b.len() < 2 {
        return false;
    }
    (0..a.len()).any(|i| {
        let (a0, a1) = (a[i], a[(i + 1) % a.len()]);
        (0..b.len()).any(|j| segments_cross(a0, a1, b[j], b[(j + 1) % b.len()]))
    })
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
    if !all_finite(points) {
        return true;
    }
    let edges = closed_edges(points);
    sweep(&edges, &[], |i, j| {
        let (i, j) = (i.min(j), i.max(j));
        // Adjacent edges share a junction; the first and last share point 0.
        j != i + 1 && !(i == 0 && j == n - 1)
    })
}

/// True when two closed polygons intersect: any edge pair crosses or touches,
/// or one polygon's vertices sit inside the other (a hole nested in another
/// hole, or coincident loops).
///
/// The edge pairs are found with the same bounding-box sweep as
/// [`polygon_self_intersects`]. Once no edge of one touches an edge of the
/// other, each polygon lies wholly inside or wholly outside the other, and
/// the containment tests run against an index of the polygon's edges, so the
/// answer is the one the all-pairs comparison gives.
#[must_use]
pub fn polygons_intersect(a: &[Pt], b: &[Pt]) -> bool {
    if a.len() < 3 || b.len() < 3 {
        return false;
    }
    if !all_finite(a) || !all_finite(b) {
        return true;
    }
    if sweep(&closed_edges(a), &closed_edges(b), |_, _| true) {
        return true;
    }
    let index_b = PolygonIndex::new(b);
    if a.iter().any(|&p| index_b.contains(p)) {
        return true;
    }
    let index_a = PolygonIndex::new(a);
    b.iter().any(|&p| index_a.contains(p))
}

/// True when every point of `inner` is strictly inside `outer` and no edge of
/// `inner` crosses or touches an edge of `outer`. Either polygon with fewer
/// than three points, or any non-finite point, answers `false`.
///
/// This is the all-pairs rule (every inner vertex tested with
/// [`point_in_polygon`], every edge pair with [`segments_intersect`]) with the
/// pairs found by a bounding-box sweep and the vertex tests run against an
/// index of the outer polygon's edges.
#[must_use]
pub fn polygon_inside(outer: &[Pt], inner: &[Pt]) -> bool {
    if inner.len() < 3 || outer.len() < 3 {
        return false;
    }
    if !all_finite(outer) || !all_finite(inner) {
        return false;
    }
    let index = PolygonIndex::new(outer);
    if !inner.iter().all(|&p| index.contains(p)) {
        return false;
    }
    !sweep(&closed_edges(inner), &closed_edges(outer), |_, _| true)
}

fn all_finite(points: &[Pt]) -> bool {
    points.iter().all(|p| p.0.is_finite() && p.1.is_finite())
}

/// The closing edges of a polygon: edge `i` runs from point `i` to point `i + 1`.
fn closed_edges(points: &[Pt]) -> Vec<(Pt, Pt)> {
    (0..points.len())
        .map(|i| (points[i], points[(i + 1) % points.len()]))
        .collect()
}

/// Whether any pair of edges whose closed bounding boxes overlap intersects.
///
/// With `second` empty the pairs are taken within `first`, filtered by
/// `allowed(i, j)`; otherwise every pair is one edge of `first` and one of
/// `second`, filtered by `allowed(index in first, index in second)`. Two
/// segments that [`segments_intersect`] reports as meeting always have
/// overlapping closed boxes (inputs are finite), so skipping the other pairs
/// leaves the answer unchanged.
fn sweep(first: &[(Pt, Pt)], second: &[(Pt, Pt)], allowed: impl Fn(usize, usize) -> bool) -> bool {
    struct Item {
        set: usize,
        index: usize,
        min: Pt,
        max: Pt,
    }
    let within = second.is_empty();
    let mut items: Vec<Item> = Vec::with_capacity(first.len() + second.len());
    for (set, edges) in [first, second].into_iter().enumerate() {
        for (index, &(p, q)) in edges.iter().enumerate() {
            items.push(Item {
                set,
                index,
                min: (p.0.min(q.0), p.1.min(q.1)),
                max: (p.0.max(q.0), p.1.max(q.1)),
            });
        }
    }
    items.sort_by(|x, y| x.min.0.total_cmp(&y.min.0));
    let mut active: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for (k, item) in items.iter().enumerate() {
        for list in &mut active {
            list.retain(|&o| items[o].max.0 >= item.min.0);
        }
        let other = if within { item.set } else { 1 - item.set };
        for &o in &active[other] {
            let o = &items[o];
            if o.max.1 < item.min.1 || item.max.1 < o.min.1 {
                continue;
            }
            let (i, j) = if within || item.set == 0 {
                (item.index, o.index)
            } else {
                (o.index, item.index)
            };
            if !allowed(i, j) {
                continue;
            }
            let (a, b) = if item.set == 0 {
                first[item.index]
            } else {
                second[item.index]
            };
            let (c, d) = if o.set == 0 {
                first[o.index]
            } else {
                second[o.index]
            };
            if segments_intersect(a, b, c, d) {
                return true;
            }
        }
        active[item.set].push(k);
    }
    false
}

/// A polygon's edges binned by V, so that [`point_in_polygon`] can be answered
/// from the few edges near the query point's V coordinate.
///
/// Both parts of the point test read only edges whose V range, widened by the
/// reach of the boundary test, holds the point's V: the on-boundary test
/// accepts points within `eps / length` of an edge (its tolerance is on the
/// cross and dot products, not on distance), and a ray-cast crossing needs the
/// edge to straddle the point's V. Every such edge is in the point's bin, so
/// the answer is the one the scan over every edge gives.
struct PolygonIndex<'a> {
    polygon: &'a [Pt],
    v_min: f64,
    v_max: f64,
    bin_height: f64,
    bins: Vec<Vec<usize>>,
}

/// The boundary tolerance of [`point_in_polygon`].
const BOUNDARY_EPS: f64 = 1e-12;

impl<'a> PolygonIndex<'a> {
    fn new(polygon: &'a [Pt]) -> Self {
        let n = polygon.len();
        let ranges: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let (a, b) = (polygon[i], polygon[(i + 1) % n]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let len = (dx * dx + dy * dy).sqrt();
                // How far from the edge's box the on-boundary test can reach,
                // with one tolerance to spare for rounding.
                let reach = if len > BOUNDARY_EPS {
                    2.0 * BOUNDARY_EPS / len + BOUNDARY_EPS
                } else {
                    2.0 * BOUNDARY_EPS
                };
                (a.1.min(b.1) - reach, a.1.max(b.1) + reach)
            })
            .collect();
        let v_min = ranges.iter().map(|r| r.0).fold(f64::INFINITY, f64::min);
        let v_max = ranges.iter().map(|r| r.1).fold(f64::NEG_INFINITY, f64::max);
        let count = n.max(1);
        let span = v_max - v_min;
        let bin_height = if span > 0.0 { span / count as f64 } else { 1.0 };
        let mut bins = vec![Vec::new(); count];
        for (i, &(lo, hi)) in ranges.iter().enumerate() {
            let first = Self::bin_of(v_min, bin_height, count, lo);
            let last = Self::bin_of(v_min, bin_height, count, hi);
            for bin in &mut bins[first..=last] {
                bin.push(i);
            }
        }
        PolygonIndex {
            polygon,
            v_min,
            v_max,
            bin_height,
            bins,
        }
    }

    fn bin_of(v_min: f64, bin_height: f64, count: usize, v: f64) -> usize {
        let k = ((v - v_min) / bin_height).floor();
        if k.is_nan() || k < 0.0 {
            0
        } else {
            (k as usize).min(count - 1)
        }
    }

    /// [`point_in_polygon`] for this polygon.
    fn contains(&self, p: Pt) -> bool {
        let polygon = self.polygon;
        let n = polygon.len();
        if n < 3 {
            return false;
        }
        if !(p.1 >= self.v_min && p.1 <= self.v_max) {
            // Outside the widened V range: no edge is near the point and the
            // ray crosses none, so the scan would answer "outside" too.
            return false;
        }
        let bin = &self.bins[Self::bin_of(self.v_min, self.bin_height, self.bins.len(), p.1)];
        let mut inside = false;
        for &i in bin {
            let (a, b) = (polygon[i], polygon[(i + 1) % n]);
            if on_segment(p, a, b, BOUNDARY_EPS) {
                return false;
            }
            // The ray-cast step of `point_in_polygon` for the edge from
            // point `i + 1` back to point `i` (its `i`/`j` pair).
            let (xi, yi) = b;
            let (xj, yj) = a;
            if (yi > p.1) != (yj > p.1) {
                let x_cross = (xj - xi) * (p.1 - yi) / (yj - yi) + xi;
                if p.0 < x_cross {
                    inside = !inside;
                }
            }
        }
        inside
    }
}

#[cfg(test)]
mod tests {
    use super::{
        Pt, point_in_polygon, polygon_inside, polygon_self_intersects, polygons_intersect,
        segments_intersect,
    };

    /// The all-pairs forms of the swept checks, kept as the reference the swept
    /// ones must agree with.
    fn self_intersects_all_pairs(points: &[Pt]) -> bool {
        let n = points.len();
        if n < 4 {
            return false;
        }
        for i in 0..n {
            for j in i + 2..n {
                if i == 0 && j == n - 1 {
                    continue;
                }
                if segments_intersect(
                    points[i],
                    points[(i + 1) % n],
                    points[j],
                    points[(j + 1) % n],
                ) {
                    return true;
                }
            }
        }
        false
    }

    fn intersect_all_pairs(a: &[Pt], b: &[Pt]) -> bool {
        if a.len() < 3 || b.len() < 3 {
            return false;
        }
        for i in 0..a.len() {
            for j in 0..b.len() {
                if segments_intersect(a[i], a[(i + 1) % a.len()], b[j], b[(j + 1) % b.len()]) {
                    return true;
                }
            }
        }
        a.iter().any(|&p| point_in_polygon(p, b)) || b.iter().any(|&p| point_in_polygon(p, a))
    }

    fn inside_all_pairs(outer: &[Pt], inner: &[Pt]) -> bool {
        if inner.len() < 3 || outer.len() < 3 {
            return false;
        }
        if !inner.iter().all(|&p| point_in_polygon(p, outer)) {
            return false;
        }
        for i in 0..inner.len() {
            for j in 0..outer.len() {
                let (a, b) = (inner[i], inner[(i + 1) % inner.len()]);
                let (c, d) = (outer[j], outer[(j + 1) % outer.len()]);
                if segments_intersect(a, b, c, d) {
                    return false;
                }
            }
        }
        true
    }

    /// A small deterministic generator, so the comparison covers many shapes.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
        }
    }

    /// Star-shaped polygons around a centre, some on a coarse grid so that
    /// touching and collinear cases occur, some with spikes that cross.
    fn polygon(rng: &mut Lcg, centre: Pt, scale: f64, grid: bool) -> Vec<Pt> {
        let n = 3 + (rng.next() * 9.0) as usize;
        let mut angles: Vec<f64> = (0..n).map(|_| rng.next() * std::f64::consts::TAU).collect();
        if rng.next() < 0.7 {
            angles.sort_by(f64::total_cmp);
        }
        angles
            .into_iter()
            .map(|t| {
                let r = scale * (0.3 + rng.next());
                let p = (centre.0 + r * t.cos(), centre.1 + r * t.sin());
                if grid {
                    ((p.0 * 4.0).round() / 4.0, (p.1 * 4.0).round() / 4.0)
                } else {
                    p
                }
            })
            .collect()
    }

    #[test]
    fn swept_checks_agree_with_all_pairs() {
        let mut rng = Lcg(7);
        for k in 0..4000 {
            let grid = k % 2 == 0;
            let a = polygon(&mut rng, (0.0, 0.0), 2.0, grid);
            let c = (rng.next() * 3.0 - 1.5, rng.next() * 3.0 - 1.5);
            let s = 0.3 + rng.next();
            let b = polygon(&mut rng, c, s, grid);
            assert_eq!(
                polygon_self_intersects(&a),
                self_intersects_all_pairs(&a),
                "{a:?}"
            );
            assert_eq!(
                polygons_intersect(&a, &b),
                intersect_all_pairs(&a, &b),
                "{a:?} {b:?}"
            );
            assert_eq!(
                polygon_inside(&a, &b),
                inside_all_pairs(&a, &b),
                "{a:?} {b:?}"
            );
        }
    }

    /// A point a hair off a very short edge counts as on it (the boundary
    /// tolerance is on the cross product), and the indexed test must see that.
    #[test]
    fn short_edge_reach_is_kept() {
        let outer = vec![
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 4.0),
            (2.0, 4.0),
            (2.0 - 1e-9, 4.0),
            (0.0, 4.0),
        ];
        let inner = vec![(1.0, 1.0), (3.0, 1.0), (2.0 - 5e-10, 4.0 - 1e-5)];
        assert_eq!(
            polygon_inside(&outer, &inner),
            inside_all_pairs(&outer, &inner)
        );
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

//! Planar helpers for the loop checks: projection onto a face plane, signed
//! area, point-in-polygon and segment intersection.
//!
//! The inner/outer loop rules work in the face plane's 2D coordinates: a point
//! projects along the plane's U and V directions, loop winding is the sign of
//! the shoelace area, containment is a ray-cast point-in-polygon (boundary
//! counts as outside: touching loops are rejected), and crossing is a standard
//! segment intersection test including collinear overlap.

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
    let eps = 1e-12;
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

/// True when a closed polygon crosses or touches itself: two non-adjacent
/// edges intersect, including at a shared point (a wire that revisits a
/// vertex self-touches). Adjacent edges only meet at their shared junction.
#[must_use]
pub fn polygon_self_intersects(points: &[Pt]) -> bool {
    let n = points.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        for j in i + 2..n {
            // The first and last edges are adjacent: they share point 0.
            if i == 0 && j == n - 1 {
                continue;
            }
            let a = points[i];
            let b = points[(i + 1) % n];
            let c = points[j];
            let d = points[(j + 1) % n];
            if segments_intersect(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

/// True when two closed polygons intersect: any edge pair crosses or touches,
/// or one polygon's vertices sit inside the other (a hole nested in another
/// hole, or coincident loops).
#[must_use]
pub fn polygons_intersect(a: &[Pt], b: &[Pt]) -> bool {
    if a.len() < 3 || b.len() < 3 {
        return false;
    }
    for i in 0..a.len() {
        let (a0, a1) = (a[i], a[(i + 1) % a.len()]);
        for j in 0..b.len() {
            let (b0, b1) = (b[j], b[(j + 1) % b.len()]);
            if segments_intersect(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    a.iter().any(|&p| point_in_polygon(p, b)) || b.iter().any(|&p| point_in_polygon(p, a))
}

#[cfg(test)]
mod tests {
    use super::{point_in_polygon, segments_intersect};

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

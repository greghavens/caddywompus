//! Where a curve's derivatives jump: the interior knots of a NURBS curve at
//! which the curve's direction, curvature or the rate of change of its
//! curvature differ from one side to the other.

use cw_geom::{Curve3D, NurbsCurve3};
use cw_math::Vector3;

use super::function::{RESABS, RESNOR};

/// Knots closer than this are one knot.
const KNOT_TOL: f64 = 1e-10;

/// The highest order of discontinuity looked for.
const MAX_ORDER: usize = 3;

/// The parameters where `curve` is discontinuous to third order or lower,
/// in order. Only NURBS curves have any.
#[must_use]
pub fn of_curve(curve: &Curve3D) -> Vec<f64> {
    match curve {
        Curve3D::Nurbs(n) => of_nurbs(n),
        _ => Vec::new(),
    }
}

/// The derivatives of `n` up to `order` at `t`, from below (`left`) or above.
fn one_sided(n: &NurbsCurve3, t: f64, order: usize, left: bool) -> Option<[Vector3; 3]> {
    let (below, above) = n.split_at(t).ok()?;
    let piece = if left { below } else { above };
    let d = piece.eval_at(t, order);
    let v = |i: usize| Vector3::new(d[i][0], d[i][1], d[i][2]);
    Some([v(1), v(2), v(3)])
}

/// The NURBS curve's discontinuities: at each distinct interior knot, the
/// order the one-sided derivatives first differ at (where they differ),
/// raised to the order the knot's multiplicity allows; those of third order
/// or lower.
fn of_nurbs(n: &NurbsCurve3) -> Vec<f64> {
    let degree = n.degree();
    let knots = n.knots();
    let order = MAX_ORDER.min(degree);
    let mut found = Vec::new();
    let mut i = if n.is_periodic() { 0 } else { degree + 1 };
    let mut repeats = 0;
    while i + degree + 1 < knots.len() {
        let (k, next) = (knots[i], knots[i + 1]);
        if KNOT_TOL < (k - next).abs() {
            if let (Some(l), Some(r)) =
                (one_sided(n, k, order, true), one_sided(n, k, order, false))
            {
                let test = test_discontinuity(&l, &r, order, [RESNOR * 100.0; 3]);
                if 0 < test {
                    let level = test.max(degree.saturating_sub(repeats));
                    if level <= MAX_ORDER {
                        found.push(k);
                    }
                }
            }
            repeats = 0;
        } else {
            repeats += 1;
        }
        i += 1;
    }
    found
}

/// The lowest order at which the derivatives `a` and `b` (first, second,
/// third) of a curve from either side of a point describe different
/// geometry: 1 where the directions differ, 2 the curvatures, 3 the rates
/// of change of curvature; 0 where they agree up to order `n`.
fn test_discontinuity(a: &[Vector3], b: &[Vector3], n: usize, tol: [f64; 3]) -> usize {
    if n < 1 {
        return 0;
    }
    let za = a[0].length() <= RESABS;
    let zb = b[0].length() <= RESABS;
    if za != zb {
        return 1;
    }
    if za {
        let inner = test_discontinuity(&a[1..], &b[1..], n - 1, [tol[1], tol[2], tol[2]]);
        return if inner < 1 { inner } else { inner + 1 };
    }
    let (p, q) = (a[0], b[0]);
    let c = q.cross(p);
    let pp = p.dot(p);
    let qq = q.dot(q);
    if !(c.dot(c) <= tol[0] * tol[0] * pp * qq && 0.0 <= p.dot(q)) {
        return 1;
    }
    if n < 2 {
        return 0;
    }
    let ka = -a[1].dot(p) / (pp * pp);
    let kb = -b[1].dot(q) / (qq * qq);
    let curv = (p * ka + a[1] / pp) - (q * kb + b[1] / qq);
    let t1 = tol[1];
    let outside = |v: Vector3, t: f64| {
        t < v.x || v.x < -t || t < v.y || v.y < -t || t < v.z || v.z < -t || t * t < v.dot(v)
    };
    if outside(curv, t1) {
        return 2;
    }
    if n < 3 {
        return 0;
    }
    let sa = 1.0 / pp.sqrt();
    let sb = 1.0 / qq.sqrt();
    let ra = (ka * 4.0 * ka) / sa - ((a[1].dot(a[1]) + a[2].dot(p)) * sa) / (pp * pp);
    let rb = (kb * 4.0 * kb) / sb - ((b[2].dot(q) + b[1].dot(b[1])) * sb) / (qq * qq);
    let third = ((a[2] / pp + a[1] * (ka * 3.0)) * sa + p * ra)
        - ((b[2] / qq + b[1] * (kb * 3.0)) * sb + q * rb);
    if outside(third, tol[2]) { 3 } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::test_discontinuity;
    use cw_math::Vector3;

    #[test]
    fn a_kink_is_a_first_order_discontinuity() {
        let a = [Vector3::new(1.0, 0.0, 0.0), Vector3::ZERO, Vector3::ZERO];
        let b = [Vector3::new(0.0, 1.0, 0.0), Vector3::ZERO, Vector3::ZERO];
        assert_eq!(test_discontinuity(&a, &b, 3, [1e-8; 3]), 1);
    }

    #[test]
    fn a_curvature_jump_is_a_second_order_discontinuity() {
        let a = [Vector3::new(1.0, 0.0, 0.0), Vector3::ZERO, Vector3::ZERO];
        let b = [
            Vector3::new(2.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::ZERO,
        ];
        assert_eq!(test_discontinuity(&a, &b, 3, [1e-8; 3]), 2);
    }

    #[test]
    fn a_reparameterised_line_is_continuous() {
        let a = [Vector3::new(1.0, 0.0, 0.0), Vector3::ZERO, Vector3::ZERO];
        let b = [
            Vector3::new(3.0, 0.0, 0.0),
            Vector3::new(2.0, 0.0, 0.0),
            Vector3::ZERO,
        ];
        assert_eq!(test_discontinuity(&a, &b, 3, [1e-8; 3]), 0);
    }
}

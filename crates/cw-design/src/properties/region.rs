//! The area moments of a planar region bounded by curves (design-structure.md §14.2).
//!
//! A region is given by the curves of its boundary in any order and orientation (the
//! curves of a sketch profile, the edges of a planar face). The curves are chained into
//! closed loops; the loop enclosing the largest area is the outer boundary and every other
//! loop is a hole. The moments come from Green's theorem along the loops, each curve
//! integrated with Gauss–Legendre quadrature on more and more sub-intervals until the
//! integrals settle to the requested relative tolerance.

use cw_geom::Curve3D;
use cw_math::CurveEvaluator;

use crate::construction::geometry::{CurveGeometry, PlaneFrame, pa, va};
use crate::properties::solid::{add, dot, scale, sub};

/// How close two curve ends must be to be joined (cm).
pub const JOIN_TOLERANCE: f64 = 1e-6;

/// The most sub-intervals one curve is split into.
const MAX_SEGMENTS: usize = 4096;

/// The five-point Gauss–Legendre nodes on [−1, 1].
const NODES: [f64; 5] = [
    -0.906_179_845_938_664,
    -0.538_469_310_105_683,
    0.0,
    0.538_469_310_105_683,
    0.906_179_845_938_664,
];

/// The matching weights.
const WEIGHTS: [f64; 5] = [
    0.236_926_885_056_189,
    0.478_628_670_499_366,
    0.568_888_888_888_889,
    0.478_628_670_499_366,
    0.236_926_885_056_189,
];

/// The area integrals of a region in the coordinates of its plane (`x` along U, `y`
/// along V, from the plane origin).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RegionMoments {
    /// `∫ dA` (cm²).
    pub area: f64,
    /// `∫ x dA` (cm³).
    pub sx: f64,
    /// `∫ y dA` (cm³).
    pub sy: f64,
    /// `∫ x² dA` (cm⁴).
    pub sxx: f64,
    /// `∫ y² dA` (cm⁴).
    pub syy: f64,
    /// `∫ x·y dA` (cm⁴).
    pub sxy: f64,
    /// The total length of the boundary (cm).
    pub perimeter: f64,
}

impl RegionMoments {
    fn integrals(&self) -> [f64; 6] {
        [self.area, self.sx, self.sy, self.sxx, self.syy, self.sxy]
    }

    fn from_integrals(v: [f64; 6], perimeter: f64) -> Self {
        Self {
            area: v[0],
            sx: v[1],
            sy: v[2],
            sxx: v[3],
            syy: v[4],
            sxy: v[5],
            perimeter,
        }
    }

    /// The sum of two regions in the same plane.
    #[must_use]
    pub fn add(&self, o: &Self) -> Self {
        let (a, b) = (self.integrals(), o.integrals());
        Self::from_integrals(
            std::array::from_fn(|k| a[k] + b[k]),
            self.perimeter + o.perimeter,
        )
    }

    /// The centroid in plane coordinates; `None` for a zero area.
    #[must_use]
    pub fn centroid(&self) -> Option<[f64; 2]> {
        (self.area != 0.0).then(|| [self.sx / self.area, self.sy / self.area])
    }

    /// The same region measured in another plane with the same normal: the coordinates are
    /// moved to `to`'s origin and turned to its axes.
    #[must_use]
    pub fn in_plane(&self, from: &PlaneFrame, to: &PlaneFrame) -> Self {
        // x' = a + c·x + d·y, y' = b + e·x + f·y.
        let o = sub(from.origin, to.origin);
        let (a, b) = (dot(o, to.u_direction), dot(o, to.v_direction));
        let (c, d) = (
            dot(from.u_direction, to.u_direction),
            dot(from.v_direction, to.u_direction),
        );
        let (e, f) = (
            dot(from.u_direction, to.v_direction),
            dot(from.v_direction, to.v_direction),
        );
        let m = self;
        let sx = a * m.area + c * m.sx + d * m.sy;
        let sy = b * m.area + e * m.sx + f * m.sy;
        // ∫(a + c x + d y)² = a²A + 2a(c Sx + d Sy) + c² Sxx + 2cd Sxy + d² Syy.
        let sxx = a * a * m.area
            + 2.0 * a * (c * m.sx + d * m.sy)
            + c * c * m.sxx
            + 2.0 * c * d * m.sxy
            + d * d * m.syy;
        let syy = b * b * m.area
            + 2.0 * b * (e * m.sx + f * m.sy)
            + e * e * m.sxx
            + 2.0 * e * f * m.sxy
            + f * f * m.syy;
        let sxy = a * b * m.area
            + a * (e * m.sx + f * m.sy)
            + b * (c * m.sx + d * m.sy)
            + c * e * m.sxx
            + (c * f + d * e) * m.sxy
            + d * f * m.syy;
        Self {
            area: m.area,
            sx,
            sy,
            sxx,
            syy,
            sxy,
            perimeter: m.perimeter,
        }
    }

    /// The world integrals `∫ p_i·p_j dA` (cm⁴) and `∫ p dA` (cm³) of the region lying in
    /// `plane`.
    #[must_use]
    pub fn world(&self, plane: &PlaneFrame) -> ([f64; 3], [[f64; 3]; 3]) {
        let (o, u, v) = (plane.origin, plane.u_direction, plane.v_direction);
        let first = add(
            scale(o, self.area),
            add(scale(u, self.sx), scale(v, self.sy)),
        );
        let second = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                o[i] * o[j] * self.area
                    + o[i] * (u[j] * self.sx + v[j] * self.sy)
                    + o[j] * (u[i] * self.sx + v[i] * self.sy)
                    + u[i] * u[j] * self.sxx
                    + (u[i] * v[j] + v[i] * u[j]) * self.sxy
                    + v[i] * v[j] * self.syy
            })
        });
        (first, second)
    }
}

/// One curve of a loop, walked forwards or backwards.
#[derive(Clone, Debug)]
struct Oriented {
    curve: Curve3D,
    reversed: bool,
}

fn ends(c: &Curve3D) -> Option<([f64; 3], [f64; 3])> {
    let r = c.parameter_range();
    Some((pa(c.point_at(r.start).ok()?), pa(c.point_at(r.end).ok()?)))
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    let d = sub(a, b);
    dot(d, d).sqrt() <= JOIN_TOLERANCE
}

/// Chains curves into closed loops. `None` when a curve does not evaluate or the curves
/// do not close up.
fn chain_loops(curves: &[CurveGeometry]) -> Option<Vec<Vec<Oriented>>> {
    let mut pending: Vec<(Curve3D, [f64; 3], [f64; 3])> = Vec::new();
    for g in curves {
        let c = g.curve()?;
        let (s, e) = ends(&c)?;
        pending.push((c, s, e));
    }
    let mut loops = Vec::new();
    while !pending.is_empty() {
        let (c, start, mut end) = pending.remove(0);
        let mut lp = vec![Oriented {
            curve: c,
            reversed: false,
        }];
        while !near(start, end) {
            let next = pending
                .iter()
                .position(|(_, s, e)| near(*s, end) || near(*e, end))?;
            let (c, s, e) = pending.remove(next);
            let reversed = !near(s, end);
            end = if reversed { s } else { e };
            lp.push(Oriented { curve: c, reversed });
        }
        loops.push(lp);
    }
    Some(loops)
}

/// The six Green integrands at one point: `x dy − y dx` halved and the moment terms.
fn integrand(x: f64, y: f64, dx: f64, dy: f64) -> [f64; 6] {
    [
        0.5 * (x * dy - y * dx),
        0.5 * x * x * dy,
        -0.5 * y * y * dx,
        x * x * x * dy / 3.0,
        -y * y * y * dx / 3.0,
        0.5 * x * x * y * dy,
    ]
}

/// The integrals along one curve over `n` equal parameter sub-intervals.
fn curve_integrals(c: &Curve3D, plane: &PlaneFrame, n: usize) -> Option<[f64; 6]> {
    let r = c.parameter_range();
    let (a, b) = (r.start, r.end);
    let h = (b - a) / n as f64;
    let mut out = [0.0; 6];
    for k in 0..n {
        let mid = a + h * (k as f64 + 0.5);
        for (node, w) in NODES.iter().zip(WEIGHTS) {
            let t = mid + 0.5 * h * node;
            let p = sub(pa(c.point_at(t).ok()?), plane.origin);
            let d = va(c.first_derivative(t).ok()?);
            let (x, y) = (dot(p, plane.u_direction), dot(p, plane.v_direction));
            let (dx, dy) = (dot(d, plane.u_direction), dot(d, plane.v_direction));
            let f = integrand(x, y, dx, dy);
            for (o, v) in out.iter_mut().zip(f) {
                *o += v * w * 0.5 * h;
            }
        }
    }
    Some(out)
}

/// The integrals along one curve, refined until they settle to `tolerance`.
fn settled_integrals(c: &Curve3D, plane: &PlaneFrame, tolerance: f64) -> Option<[f64; 6]> {
    let r = c.parameter_range();
    let length = c.length_between(r.start, r.end).ok()?;
    // The size of the integrals: the length times the distance from the origin raised to
    // the power each integrand grows with.
    let (s, e) = ends(c)?;
    let reach = [s, e, pa(c.point_at(0.5 * (r.start + r.end)).ok()?)]
        .iter()
        .map(|p| {
            let d = sub(*p, plane.origin);
            dot(d, d).sqrt()
        })
        .fold(length, f64::max)
        .max(f64::MIN_POSITIVE);
    let size = [
        length * reach,
        length * reach * reach,
        length * reach * reach,
        length * reach.powi(3),
        length * reach.powi(3),
        length * reach.powi(3),
    ];
    let goal = tolerance * 1e-3;
    let mut n = 4;
    let mut last = curve_integrals(c, plane, n)?;
    while n < MAX_SEGMENTS {
        n *= 2;
        let next = curve_integrals(c, plane, n)?;
        let settled = (0..6).all(|k| (next[k] - last[k]).abs() <= goal * size[k]);
        last = next;
        if settled {
            break;
        }
    }
    Some(last)
}

/// The moments of the region bounded by `curves` in `plane`, integrated to the relative
/// `tolerance`. `None` when the curves do not evaluate or do not form closed loops.
#[must_use]
pub fn region_moments(
    plane: &PlaneFrame,
    curves: &[CurveGeometry],
    tolerance: f64,
) -> Option<RegionMoments> {
    let loops = chain_loops(curves)?;
    let mut per_loop: Vec<[f64; 6]> = Vec::new();
    let mut perimeter = 0.0;
    for lp in &loops {
        let mut sum = [0.0; 6];
        for o in lp {
            let v = settled_integrals(&o.curve, plane, tolerance)?;
            let sign = if o.reversed { -1.0 } else { 1.0 };
            for (s, x) in sum.iter_mut().zip(v) {
                *s += sign * x;
            }
            let r = o.curve.parameter_range();
            perimeter += o.curve.length_between(r.start, r.end).ok()?;
        }
        per_loop.push(sum);
    }
    // The outer loop counts positively and every other loop is a hole.
    let outer = per_loop
        .iter()
        .enumerate()
        .max_by(|a, b| a.1[0].abs().total_cmp(&b.1[0].abs()))
        .map(|(i, _)| i)?;
    let mut total = [0.0; 6];
    for (i, v) in per_loop.iter().enumerate() {
        let sign = if (i == outer) == (v[0] >= 0.0) {
            1.0
        } else {
            -1.0
        };
        for (t, x) in total.iter_mut().zip(v) {
            *t += sign * x;
        }
    }
    Some(RegionMoments::from_integrals(total, perimeter))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(a: [f64; 3], b: [f64; 3]) -> CurveGeometry {
        CurveGeometry::Line { start: a, end: b }
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<CurveGeometry> {
        vec![
            line([x0, y0, 0.0], [x1, y0, 0.0]),
            // Out of order and reversed: chaining fixes both.
            line([x0, y1, 0.0], [x1, y1, 0.0]),
            line([x1, y0, 0.0], [x1, y1, 0.0]),
            line([x0, y0, 0.0], [x0, y1, 0.0]),
        ]
    }

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol * b.abs().max(1.0)
    }

    #[test]
    fn a_rectangle_gives_its_exact_moments_whatever_the_curve_order() {
        let m = region_moments(&PlaneFrame::XY, &rect(1.0, 2.0, 3.0, 4.0), 0.01).unwrap();
        assert!(close(m.area, 4.0, 1e-12));
        assert!(close(m.sx, 8.0, 1e-12));
        assert!(close(m.sy, 12.0, 1e-12));
        // ∫x² over [1,3]×[2,4] = 2·(27 − 1)/3.
        assert!(close(m.sxx, 2.0 * 26.0 / 3.0, 1e-12));
        assert!(close(m.syy, 2.0 * 56.0 / 3.0, 1e-12));
        assert!(close(m.sxy, 4.0 * 6.0, 1e-12));
        assert!(close(m.perimeter, 8.0, 1e-12));
        let c = m.centroid().unwrap();
        assert!(close(c[0], 2.0, 1e-12) && close(c[1], 3.0, 1e-12));
    }

    #[test]
    fn a_disc_with_a_square_hole_subtracts_the_hole() {
        let circle = CurveGeometry::Circle {
            center: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            reference: [1.0, 0.0, 0.0],
            radius: 2.0,
        };
        let mut curves = rect(-0.5, -0.5, 0.5, 0.5);
        curves.push(circle);
        let m = region_moments(&PlaneFrame::XY, &curves, 1e-4).unwrap();
        let pi = std::f64::consts::PI;
        assert!(close(m.area, 4.0 * pi - 1.0, 1e-9));
        assert!(m.sx.abs() < 1e-9 && m.sy.abs() < 1e-9);
        // Disc: πr⁴/4; square hole of side 1: 1/12.
        assert!(close(m.sxx, pi * 16.0 / 4.0 - 1.0 / 12.0, 1e-9));
        assert!(close(m.perimeter, 4.0 * pi + 4.0, 1e-9));
    }

    #[test]
    fn open_curves_do_not_form_a_region() {
        let mut curves = rect(0.0, 0.0, 1.0, 1.0);
        curves.pop();
        assert!(region_moments(&PlaneFrame::XY, &curves, 0.01).is_none());
    }

    #[test]
    fn moving_the_measuring_plane_shifts_the_moments_by_the_parallel_axis_rule() {
        let m = region_moments(&PlaneFrame::XY, &rect(1.0, 2.0, 3.0, 4.0), 0.01).unwrap();
        let shifted =
            PlaneFrame::from_axes([1.0, 2.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let s = m.in_plane(&PlaneFrame::XY, &shifted);
        assert!(close(s.sx, 4.0, 1e-12) && close(s.sy, 4.0, 1e-12));
        assert!(close(s.sxx, 2.0 * 8.0 / 3.0, 1e-12));
        assert!(close(s.sxy, 4.0, 1e-12));
        // Turning the axes by 90°: x' = y, y' = −x.
        let turned = PlaneFrame::from_axes([0.0; 3], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]).unwrap();
        let t = m.in_plane(&PlaneFrame::XY, &turned);
        assert!(close(t.sx, 12.0, 1e-12) && close(t.sy, -8.0, 1e-12));
        assert!(close(t.sxx, m.syy, 1e-12) && close(t.sxy, -m.sxy, 1e-12));
    }

    #[test]
    fn the_world_integrals_place_the_region_in_space() {
        let m = region_moments(&PlaneFrame::XY, &rect(1.0, 2.0, 3.0, 4.0), 0.01).unwrap();
        let lifted =
            PlaneFrame::from_axes([0.0, 0.0, 5.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let (first, second) = m.world(&lifted);
        assert!(close(first[2], 20.0, 1e-12));
        assert!(close(second[2][2], 100.0, 1e-12));
        assert!(close(second[0][2], 40.0, 1e-12));
        assert!(close(second[0][1], m.sxy, 1e-12));
    }
}

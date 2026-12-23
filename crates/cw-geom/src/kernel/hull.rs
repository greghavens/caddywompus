//! The kernel's span hulls: six planes bounding a span of a curve, used to cut the parts of
//! another curve that can come close to it.

use super::bbox::Bbox;
use super::curve::KernelCurve;
use super::cvec::normalise;
use super::span::SpanTree;

/// Six planes, each a point and a unit normal pointing out of the hull.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Hull {
    pub p: [[f64; 3]; 6],
    pub n: [[f64; 3]; 6],
}

fn neg(a: [f64; 3]) -> [f64; 3] {
    [-a[0], -a[1], -a[2]]
}

/// The kernel's unit vector perpendicular to `v`: zero in the component after the one
/// following `v`'s largest, the largest and the one following it swapped with a sign change,
/// over the largest's size; `(0, 0, 1)` when `v` is no longer than `1e-11`.
pub(crate) fn orthogonal(v: [f64; 3]) -> [f64; 3] {
    let a = [v[0].abs(), v[1].abs(), v[2].abs()];
    let mut k = usize::from(a[0] <= a[1]);
    if a[k] <= a[2] {
        k = 2;
    }
    let m = a[k];
    let mut r = [0.0; 3];
    if 1e-11 < m {
        let j = if k > 1 { k - 2 } else { k + 1 };
        let l = if j > 1 { j - 2 } else { j + 1 };
        r[l] = 0.0;
        r[j] = -v[k] / m;
        r[k] = v[j] / m;
    } else {
        r = [0.0, 0.0, 1.0];
    }
    normalise(r)
}

impl Hull {
    /// The hull of span `s` of `tree`; `None` for a spline, whose spans have none here.
    pub(crate) fn of_span(tree: &mut SpanTree, s: usize) -> Option<Self> {
        let (lo, hi, mid) = (tree.spans[s].lo, tree.spans[s].hi, tree.spans[s].mid);
        match tree.curve {
            KernelCurve::Straight { direction, .. } => {
                let d = [direction.x, direction.y, direction.z];
                let o = orthogonal(d);
                let pl = tree.points[lo].p();
                let ph = tree.points[hi].p();
                let w = normalise([
                    d[1] * o[2] - d[2] * o[1],
                    d[2] * o[0] - d[0] * o[2],
                    d[0] * o[1] - d[1] * o[0],
                ]);
                Some(Self {
                    p: [pl, ph, pl, pl, pl, pl],
                    n: [neg(d), d, neg(o), o, neg(w), w],
                })
            }
            KernelCurve::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => {
                let c = [centre.x, centre.y, centre.z];
                let n = [normal.x, normal.y, normal.z];
                let m = [major.x, major.y, major.z];
                let (tl, th) = (tree.points[lo].t, tree.points[hi].t);
                let span = super::interval::Interval::new(tl, th);
                let mut h = Self {
                    p: [c; 6],
                    n: [n, neg(n), [0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]],
                };
                if span.length() < 4.71238898038469 {
                    let pl = tree.points[lo].p();
                    let ph = tree.points[hi].p();
                    let (dx, dy, dz) = (ph[0] - pl[0], ph[1] - pl[1], ph[2] - pl[2]);
                    let n2 = normalise([
                        n[1] * dz - n[2] * dy,
                        n[2] * dx - n[0] * dz,
                        n[0] * dy - n[1] * dx,
                    ]);
                    let pm = tree.points[mid].p();
                    let side = |d: [f64; 3]| {
                        normalise([
                            n[2] * d[1] - d[2] * n[1],
                            d[2] * n[0] - n[2] * d[0],
                            d[0] * n[1] - n[0] * d[1],
                        ])
                    };
                    let dl = tree.points[lo].d(1);
                    let dh = tree.points[hi].d(1);
                    h.p[2] = pl;
                    h.n[2] = n2;
                    h.p[3] = pm;
                    h.n[3] = neg(n2);
                    h.p[4] = pl;
                    h.n[4] = side(dl);
                    h.p[5] = ph;
                    h.n[5] = side(dh);
                } else {
                    let mm = [
                        (m[2] * n[1] - m[1] * n[2]) * ratio,
                        (m[0] * n[2] - m[2] * n[0]) * ratio,
                        (m[1] * n[0] - m[0] * n[1]) * ratio,
                    ];
                    let u = normalise(m);
                    h.p[2] = [m[0] + c[0], c[1] + m[1], c[2] + m[2]];
                    h.n[2] = u;
                    h.p[3] = [c[0] - m[0], c[1] - m[1], c[2] - m[2]];
                    h.n[3] = neg(u);
                    let w = normalise(mm);
                    h.p[4] = [mm[0] + c[0], mm[1] + c[1], mm[2] + c[2]];
                    h.n[4] = w;
                    h.p[5] = [c[0] - mm[0], c[1] - mm[1], c[2] - mm[2]];
                    h.n[5] = neg(w);
                }
                Some(h)
            }
            KernelCurve::Spline { .. } => None,
        }
    }

    /// Whether the box comes within `tol` of the inside of every plane.
    pub(crate) fn clash_box(&self, b: &Bbox, tol: f64) -> bool {
        for i in 0..6 {
            let (p, n) = (self.p[i], self.n[i]);
            let pick = |k: usize| if n[k] > 0.0 { b.lo[k] } else { b.hi[k] };
            let mut s = n[0] * (pick(0) - p[0]);
            s += 0.0;
            s += n[1] * (pick(1) - p[1]);
            s += n[2] * (pick(2) - p[2]);
            if s > tol {
                return false;
            }
        }
        true
    }

    /// Whether the point lies within `tol` of the inside of every plane.
    pub(crate) fn clash_point(&self, x: [f64; 3], tol: f64) -> bool {
        for i in 0..6 {
            let (p, n) = (self.p[i], self.n[i]);
            let s = (x[1] - p[1]) * n[1] + (x[0] - p[0]) * n[0] + (x[2] - p[2]) * n[2];
            if tol < s {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::interval::Interval;
    use cw_math::{Point3, Vector3};

    #[test]
    fn orthogonal_swaps_the_largest_two() {
        assert_eq!(orthogonal([0.0, 0.0, 1.0]), [-1.0, 0.0, 0.0]);
        assert_eq!(orthogonal([1.0, 0.0, 0.0]), [0.0, -1.0, 0.0]);
        assert_eq!(orthogonal([0.0, 1.0, 0.0]), [0.0, 0.0, -1.0]);
        assert_eq!(orthogonal([0.0, 0.0, 0.0]), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn a_segment_hull_holds_the_segment_and_nothing_beside_it() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let mut t = SpanTree::new(&l, &Interval::new(0.0, 2.0));
        let h = Hull::of_span(&mut t, 0).unwrap();
        assert!(h.clash_point([1.0, 0.0, 0.0], 1e-6));
        assert!(!h.clash_point([1.0, 0.1, 0.0], 1e-6));
        assert!(!h.clash_point([3.0, 0.0, 0.0], 1e-6));
        let b = Bbox::from_points([0.5, -1.0, -1.0], [0.6, 1.0, 1.0]);
        assert!(h.clash_box(&b, 1e-6));
        let far = Bbox::from_points([0.5, 0.5, -1.0], [0.6, 1.0, 1.0]);
        assert!(!h.clash_box(&far, 1e-6));
    }

    #[test]
    fn an_arc_hull_holds_the_arc() {
        let c = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        };
        let mut t = SpanTree::new(&c, &Interval::new(0.0, 1.0));
        let h = Hull::of_span(&mut t, 0).unwrap();
        let q = [0.5f64.cos(), 0.5f64.sin(), 0.0];
        assert!(h.clash_point(q, 1e-9));
        assert!(!h.clash_point([0.0, 0.0, 0.0], 1e-9));
        assert!(!h.clash_point([2.0, 0.0, 0.0], 1e-9));
        // A whole turn is bounded by the square about it.
        let mut w = SpanTree::new(&c, &Interval::new(-3.0, 3.0));
        let hw = Hull::of_span(&mut w, 0).unwrap();
        assert!(hw.clash_point([0.0, 0.0, 0.0], 1e-9));
        assert!(!hw.clash_point([1.5, 0.0, 0.0], 1e-9));
    }
}

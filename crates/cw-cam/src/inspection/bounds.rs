//! The bounded forms of fitted planes and circles: the plane is turned to the smallest-area
//! box around the probe centres and given their extents; the circle becomes an arc when the
//! probe centres leave a gap of 120° or more.

use super::cylinder::Angle;
use super::fitting::{
    FittedCircle, FittedPlane, MeasuredPoints, V, add, arr, cross, dot, scale, sub, unit,
};

/// The in-plane X direction of a plane frame: world X with its normal part removed (world Y
/// when that is exactly zero), normalised.
fn in_plane_hint(n: V) -> V {
    let d = dot([1.0, 0.0, 0.0], n);
    let u = sub([1.0, 0.0, 0.0], scale(n, d));
    if dot(u, u) <= 0.0 {
        [0.0, 1.0, 0.0]
    } else {
        unit(u)
    }
}

/// A frame on a plane: origin, X, Y and the normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneFrame {
    /// Origin.
    pub origin: V,
    /// X axis.
    pub x: V,
    /// Y axis.
    pub y: V,
    /// Normal.
    pub normal: V,
}

impl PlaneFrame {
    fn new(origin: V, n: V) -> Self {
        let u = in_plane_hint(n);
        let x = unit(cross(u, n));
        let y = unit(cross(n, x));
        PlaneFrame {
            origin,
            x,
            y,
            normal: n,
        }
    }

    fn local(&self, p: V) -> [f64; 2] {
        let d = sub(p, self.origin);
        [
            d[1] * self.x[1] + d[0] * self.x[0] + d[2] * self.x[2],
            d[1] * self.y[1] + d[0] * self.y[0] + d[2] * self.y[2],
        ]
    }

    /// The frame turned about its normal by `a`.
    fn rotated(&self, a: Angle) -> Self {
        let x = add(scale(self.x, a.c), scale(self.y, a.s));
        let y = add(scale(self.y, a.c), scale(self.x, -a.s));
        PlaneFrame { x, y, ..*self }
    }
}

/// An angle from a sine and cosine, clamped the way the product builds difference angles.
fn clamped(s: f64, c: f64) -> Angle {
    if c.abs() > 1.0 {
        return Angle {
            s: 0.0,
            c: if c <= 0.0 { -1.0 } else { 1.0 },
        };
    }
    if s.abs() > 1.0 {
        return Angle {
            s: if s <= 0.0 { -1.0 } else { 1.0 },
            c: 0.0,
        };
    }
    Angle { s, c }
}

fn direction_angle(x: f64, y: f64) -> Angle {
    let h = (y * y + x * x).sqrt();
    if h == 0.0 {
        Angle { s: 0.0, c: 1.0 }
    } else {
        Angle { s: y / h, c: x / h }
    }
}

fn less(a: Angle, b: Angle) -> bool {
    !(a.s == b.s && a.c == b.c) && !a.greater_than(b)
}

/// A bounded plane: its turned frame and the extents of the probe centres along X and Y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundedPlane {
    /// Frame (origin at the fitted plane point).
    pub frame: PlaneFrame,
    /// Lowest and highest X of the centres.
    pub u_range: (f64, f64),
    /// Lowest and highest Y of the centres.
    pub v_range: (f64, f64),
}

/// The pseudo-angle (0..360, monotone in the true angle) of `p` seen from `o`.
fn pseudo_angle(o: [f64; 2], p: [f64; 2]) -> f64 {
    let dy = p[1] - o[1];
    let dx = p[0] - o[0];
    let s = dy.abs() + dx.abs();
    let t = if s == 0.0 { 0.0 } else { dy / s };
    if dx >= 0.0 {
        (if dy < 0.0 { t + 4.0 } else { t }) * 90.0
    } else {
        (2.0 - t) * 90.0
    }
}

/// The turn test of the hull scan: 1 when `c` is to the left of `a → b`, or on the line
/// beyond `b`; −1 otherwise.
fn turn(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> i32 {
    let (dy, dx) = (c[1] - a[1], b[0] - a[0]);
    let (by, cx) = (b[1] - a[1], c[0] - a[0]);
    let k = dy * dx - cx * by;
    if k > 0.0 {
        return 1;
    }
    if k >= 0.0 && cx * dx >= 0.0 && dy * by >= 0.0 {
        return i32::from((by * by + dx * dx) - (dy * dy + cx * cx) < 0.0);
    }
    -1
}

/// The convex hull of 2D points by the product's scan: pivot at the lowest point (the
/// rightmost of those), the rest sorted by pseudo-angle then distance, near-duplicates
/// (1e-12) dropped, then the stack scan.
fn hull(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut p = points.to_vec();
    if p.is_empty() {
        return p;
    }
    let mut pivot = 0;
    for i in 1..p.len() {
        let d = p[i][1] - p[pivot][1];
        if d < 0.0 || (d == 0.0 && p[pivot][0] < p[i][0]) {
            pivot = i;
        }
    }
    p.swap(0, pivot);
    let o = p[0];
    p[1..].sort_by(|a, b| {
        let d = pseudo_angle(o, *a) - pseudo_angle(o, *b);
        if d > 0.0 {
            return std::cmp::Ordering::Greater;
        }
        if d < 0.0 {
            return std::cmp::Ordering::Less;
        }
        let da = (o[1] - a[1]) * (o[1] - a[1]) + (o[0] - a[0]) * (o[0] - a[0]);
        let db = (o[1] - b[1]) * (o[1] - b[1]) + (o[0] - b[0]) * (o[0] - b[0]);
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut i = 1;
    while i < p.len() {
        if (p[i - 1][0] - p[i][0]).abs() <= 1e-12 && (p[i - 1][1] - p[i][1]).abs() <= 1e-12 {
            p.remove(i);
        } else {
            i += 1;
        }
    }
    let n = p.len();
    if n <= 3 {
        return p;
    }
    let wrap = |k: isize| -> usize {
        #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
        if k < 0 {
            (k + n as isize) as usize
        } else {
            k as usize % n
        }
    };
    let mut m: isize = 2;
    for i in 3..n {
        let mut top = m;
        while m >= 0 {
            let r = turn(p[wrap(m)], p[wrap(m - 1)], p[i]);
            top = m;
            if r < 0 {
                break;
            }
            top = m - 1;
            m -= 1;
        }
        m = top + 1;
        #[allow(clippy::cast_sign_loss)]
        {
            p[m as usize] = p[i];
        }
    }
    #[allow(clippy::cast_sign_loss)]
    p.truncate((m + 1) as usize);
    p
}

/// The bounded plane of a fitted plane and its points.
#[must_use]
pub fn bounded_plane(points: &MeasuredPoints, plane: &FittedPlane) -> BoundedPlane {
    let base = PlaneFrame::new(plane.point, plane.normal);
    let local: Vec<[f64; 2]> = points
        .points()
        .iter()
        .map(|m| base.local(arr(m.centre)))
        .collect();
    let h = hull(&local);
    let frame = if h.len() < 2 {
        base
    } else {
        let mut best = f64::MAX;
        let mut best_angle = Angle { s: 0.0, c: 1.0 };
        for i in 0..h.len() {
            let a = h[i];
            let b = h[(i + 1) % h.len()];
            let e = direction_angle(b[0] - a[0], b[1] - a[1]);
            let r = clamped(-e.s, e.c);
            let (mut lo, mut hi) = ([f64::MAX; 2], [-f64::MAX; 2]);
            for q in &h {
                let x = q[0] * r.c - q[1] * r.s;
                let y = q[0] * r.s + q[1] * r.c;
                lo = [lo[0].min(x), lo[1].min(y)];
                hi = [hi[0].max(x), hi[1].max(y)];
            }
            let area = (hi[1] - lo[1]) * (hi[0] - lo[0]);
            if area < best {
                best = area;
                best_angle = e;
            }
        }
        base.rotated(best_angle)
    };
    let (mut lo, mut hi) = ([f64::MAX; 2], [-f64::MAX; 2]);
    for m in points.points() {
        let q = frame.local(arr(m.centre));
        lo = [lo[0].min(q[0]), lo[1].min(q[1])];
        hi = [hi[0].max(q[0]), hi[1].max(q[1])];
    }
    BoundedPlane {
        frame,
        u_range: (lo[0], hi[0]),
        v_range: (lo[1], hi[1]),
    }
}

/// A bounded circle: its frame (X turned to the start of the arc) and its sweep in radians
/// (0 for a full circle).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundedCircle {
    /// Frame (origin at the circle centre).
    pub frame: PlaneFrame,
    /// Radius.
    pub radius: f64,
    /// Sweep from X in radians, 0 for a full circle.
    pub sweep: f64,
}

/// The bounded circle of a fitted circle and its points; `None` without points.
#[must_use]
pub fn bounded_circle(points: &MeasuredPoints, circle: &FittedCircle) -> Option<BoundedCircle> {
    if points.points().is_empty() {
        return None;
    }
    let base = PlaneFrame::new(circle.centre, circle.normal);
    let mut angles: Vec<Angle> = points
        .points()
        .iter()
        .map(|m| {
            let q = base.local(arr(m.centre));
            direction_angle(q[0], q[1])
        })
        .collect();
    angles.sort_by(|a, b| {
        if less(*a, *b) {
            std::cmp::Ordering::Less
        } else if less(*b, *a) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    let first = angles[0];
    let last = angles[angles.len() - 1];
    let mut gaps = vec![clamped(
        first.s * last.c - last.s * first.c,
        first.s * last.s + last.c * first.c,
    )];
    for w in angles.windows(2) {
        let (p, c) = (w[0], w[1]);
        gaps.push(clamped(c.s * p.c - p.s * c.c, p.s * c.s + p.c * c.c));
    }
    let mut best = 0;
    for k in 1..gaps.len() {
        if less(gaps[best], gaps[k]) {
            best = k;
        }
    }
    let (rotation, sweep) = if less(gaps[best], Angle::degrees(120.0)) {
        let q = base.local(circle.normal);
        (direction_angle(q[0], q[1]), Angle { s: 0.0, c: 1.0 })
    } else {
        let (start, end) = if best == 0 {
            (first, last)
        } else {
            (angles[best], angles[best - 1])
        };
        (
            start,
            clamped(
                start.c * end.s - start.s * end.c,
                start.c * end.c + start.s * end.s,
            ),
        )
    };
    let mut sweep_rad = sweep.s.atan2(sweep.c);
    if sweep_rad < 0.0 {
        sweep_rad += std::f64::consts::TAU;
    }
    Some(BoundedCircle {
        frame: base.rotated(rotation),
        radius: circle.radius,
        sweep: sweep_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspection::fitting::fit_circle;
    use cw_math::Point3;

    #[test]
    fn a_quarter_of_probes_bounds_an_arc() {
        let mut m = MeasuredPoints::new();
        for k in 0..4 {
            let a = f64::from(k) * 30.0_f64.to_radians();
            m.add(
                Point3::new(4.0 * a.cos(), 4.0 * a.sin(), 0.0),
                [-a.cos(), -a.sin(), 0.0],
                1.0,
            )
            .unwrap();
        }
        let c = fit_circle(&m, [0.0; 3], [0.0, 0.0, 1.0], 2).unwrap();
        let b = bounded_circle(&m, &c).unwrap();
        assert!((b.sweep - 90.0_f64.to_radians()).abs() < 1e-6);
    }

    #[test]
    fn hulls_drop_inner_and_collinear_points() {
        let h = hull(&[
            [0.0, 0.0],
            [2.0, 0.0],
            [1.0, 1.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [1.0, 0.0],
        ]);
        assert_eq!(h.len(), 4);
    }
}

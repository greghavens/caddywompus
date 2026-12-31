//! Angles and directions between steps of an outline.

use super::super::math::atan2f;
use super::inter::equal_within;
use super::layout::CONSTS;
use super::{Engine, Ptr};

/// Below this a direction's y counts as zero when ordering directions.
const FLAT: f32 = 1.0e-7;
/// How near two directions' y must be for their x to decide their order.
const SAME_Y: f32 = 1.0e-4;
/// Arc sweeps smaller than this count as full circles.
const TINY_SWEEP: f32 = 0.001;

/// The quadrant of direction (`x`, `y`): 1 to 4 counterclockwise from +x, the +x axis
/// falling in 4 and the +y axis in 2.
pub(crate) fn quadrant(x: f32, y: f32) -> i32 {
    if x > 0.0 {
        if y > 0.0 { 1 } else { 4 }
    } else if y > 0.0 {
        2
    } else {
        3
    }
}

/// Whether direction (`x1`, `y1`) lies at or past (`x2`, `y2`) counterclockwise from +x.
/// Directions just above the +x axis (y below [`FLAT`]) count as past all others; within
/// a quadrant the y decides, or the x when the y are within [`SAME_Y`] and the x differ
/// more.
pub(crate) fn turns_past(x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
    let mut q1 = quadrant(x1, y1);
    if q1 == 1 && FLAT > y1 {
        q1 = 5;
    }
    let mut q2 = quadrant(x2, y2);
    if q2 == 1 && FLAT > y2 {
        q2 = 5;
    }
    if q1 != q2 {
        return q1 > q2;
    }
    let x_decides = equal_within(y1, y2, SAME_Y) && (x1 - x2).abs() > (y1 - y2).abs();
    if q1 != 1 && q1 <= 3 {
        if x_decides {
            return if q1 == 3 { x1 >= x2 } else { x2 >= x1 };
        }
        y2 >= y1
    } else {
        if x_decides {
            return if q1 == 4 { x1 >= x2 } else { x2 >= x1 };
        }
        y1 >= y2
    }
}

/// The unit bisector of the turn from direction (`x1`, `y1`) to (`x2`, `y2`) seen from
/// the left, or (`x2`, `y2`) when the two cancel out (`tol` the length tolerance).
pub(crate) fn bisector(x1: f32, y1: f32, x2: f32, y2: f32, tol: f32) -> (f32, f32) {
    let bx = y2 + y1;
    let by = -x1 - x2;
    let len = (bx * bx + by * by).sqrt();
    if tol * tol >= len {
        return (x2, y2);
    }
    (bx / len, by / len)
}

/// The dot and cross products of directions (`x1`, `y1`) and (`x2`, `y2`) for a step of
/// kind `kind`: for a plain step (0) the first reversed, for a clockwise arc (1) the
/// cross product taken the other way.
pub(crate) fn dot_cross(x1: f32, y1: f32, x2: f32, y2: f32, kind: i16) -> (f32, f32) {
    if kind == 0 {
        return (-(y1 * y2) - x1 * x2, x1 * y2 - y1 * x2);
    }
    let dot = y1 * y2 + x1 * x2;
    if kind == 1 {
        return (dot, y1 * x2 - y2 * x1);
    }
    (dot, x1 * y2 - y1 * x2)
}

/// The distance from point `c` to the line through `a` and `b` (in three dimensions),
/// or from `a` to `b` when `c` lies within `tol` of `a`.
pub(crate) fn line_distance(a: [f32; 3], b: [f32; 3], c: [f32; 3], tol: f32) -> f32 {
    let u = [
        f64::from(b[0] - a[0]),
        f64::from(b[1] - a[1]),
        f64::from(b[2] - a[2]),
    ];
    let v = [
        f64::from(c[0] - a[0]),
        f64::from(c[1] - a[1]),
        f64::from(c[2] - a[2]),
    ];
    let vv = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if f64::from(tol * tol) > vv {
        return (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt() as f32;
    }
    let uv = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
    let cross = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]) * vv - uv * uv;
    if 0.0 >= cross {
        return 0.0;
    }
    (cross / vv).sqrt() as f32
}

impl Engine {
    /// π less the counterclockwise turn from direction (`x1`, `y1`) to (`x2`, `y2`),
    /// brought into (0, 2π]: the angle between the two seen from the right.
    pub(crate) fn sweep(&self, x1: f32, y1: f32, x2: f32, y2: f32) -> f32 {
        let a = atan2f(y2 * x1 - x2 * y1, -(y2 * y1) - x1 * x2);
        if 0.0 >= a {
            return a + self.f(CONSTS + 0x20);
        }
        a
    }

    /// The signed area under the `n` points `xs`, `ys` (`f32`, kinds `kinds`, `i16`)
    /// taken as an open run, arcs counted with the segment their sweep adds.
    pub(crate) fn run_area(&self, xs: Ptr, ys: Ptr, kinds: Ptr, n: i32) -> f32 {
        let mut area = 0.0f32;
        let (mut px, mut py) = (0.0f32, 0.0f32);
        for i in 2..=n {
            let at = i as Ptr - 1;
            let dx = self.f(xs + 4 * at) - self.f(xs + 4 * (at - 1));
            let (y, yp) = (self.f(ys + 4 * at), self.f(ys + 4 * (at - 1)));
            let dy = y - yp;
            area += (y + yp) * 0.5 * dx;
            if self.h(kinds + 2 * at) == 0 {
                let s = self.h(kinds + 2 * (at - 1));
                if s.wrapping_abs() == 1 {
                    let mut a = if s > 0 {
                        self.sweep(px, py, dx, dy)
                    } else {
                        self.sweep(dx, dy, px, py)
                    };
                    if TINY_SWEEP > a.abs() {
                        a = self.f(CONSTS + 0x20);
                    }
                    area += (dx * dx + dy * dy) * a * f32::from(s) * 0.5;
                }
            }
            px = dx;
            py = dy;
        }
        area
    }
}

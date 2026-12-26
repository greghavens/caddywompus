//! Bounding boxes of a shape under a fan of rotations.
//!
//! Two box sets are kept while a part is loaded: one per rotation step of the part's
//! orientation set (rotating the points incrementally), and a symmetric fan around the
//! unrotated pose (rotating each point afresh). Boxes are `[max x, max y, min x, min y]`.

use super::math::{atan2_d, sincos_d};
use super::mem::Block;

/// Rotation step of the orientation set: the step angle and its cosine and sine.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Step {
    pub(crate) angle: f64,
    pub(crate) cos: f64,
    pub(crate) sin: f64,
}

/// Double-precision angle constants: π, π/2 and 2π.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Angles {
    pub(crate) pi: f64,
    pub(crate) half_pi: f64,
    pub(crate) two_pi: f64,
}

/// Starts every box of the step set at the point, rotating it by one step per box.
pub(crate) fn step_init(x: f32, y: f32, boxes: &mut [f32], count: i32, st: Step) {
    let mut px = f64::from(x);
    let mut py = f64::from(y);
    for b in boxes
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .take(usize::try_from(count.max(0)).unwrap_or(0))
    {
        b[0] = px as f32;
        b[1] = py as f32;
        b[2] = px as f32;
        b[3] = py as f32;
        let t = st.sin * py;
        py = py * st.cos + px * st.sin;
        px = st.cos * px - t;
    }
}

/// Grows every box of the step set by the point, rotating it by one step per box.
pub(crate) fn step_point(x: f32, y: f32, boxes: &mut [f32], count: i32, st: Step) {
    let mut px = f64::from(x);
    let mut py = f64::from(y);
    for b in boxes
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .take(usize::try_from(count.max(0)).unwrap_or(0))
    {
        if px <= f64::from(b[0]) {
            if px < f64::from(b[2]) {
                b[2] = px as f32;
            }
        } else {
            b[0] = px as f32;
        }
        if py <= f64::from(b[1]) {
            if py < f64::from(b[3]) {
                b[3] = py as f32;
            }
        } else {
            b[1] = py as f32;
        }
        let t = st.sin * py;
        py = py * st.cos + px * st.sin;
        px = st.cos * px - t;
    }
}

/// `true` when angle `a` (moved up a turn when below `lo`) lies strictly inside `(lo, hi)`.
fn arc_covers(hi: f64, lo: f64, a: &mut f64, pi: f64) -> bool {
    if *a < lo {
        *a = *a + pi + pi;
    }
    lo < *a && *a < hi
}

/// Start and end angles of an arc from `(x0, y0)` to `(x1, y1)` about `(cx, cy)`, ordered so
/// that the sweep runs from the second to the first, and the radius.
fn arc_span(x: [f32; 2], y: [f32; 2], cx: f32, cy: f32, dir: i32, a: Angles) -> (f64, f64, f64) {
    let dx0 = f64::from(x[0] - cx);
    let dy0 = f64::from(y[0] - cy);
    let ex = f64::from(x[1] - cx);
    let ey = f64::from(y[1] - cy);
    let r = (dx0 * dx0 + dy0 * dy0).sqrt();
    let (mut hi, mut lo) = if dir == 1 {
        (atan2_d(dy0, dx0), atan2_d(ex, ey))
    } else {
        (atan2_d(ex, ey), atan2_d(dy0, dx0))
    };
    if hi < 0.0 {
        hi += a.two_pi;
    }
    if lo < 0.0 {
        lo += a.two_pi;
    }
    if hi < lo || (hi - lo).abs() < f64::from(0.01_f32) {
        hi += a.two_pi;
    }
    (hi, lo, r)
}

/// Grows every box of the step set by the arc's extreme points, turning the arc's angles by
/// one step per box.
#[allow(clippy::too_many_arguments)]
pub(crate) fn step_arc(
    x: [f32; 2],
    y: [f32; 2],
    cx: f32,
    cy: f32,
    dir: i32,
    boxes: &mut [f32],
    count: i32,
    st: Step,
    a: Angles,
) {
    let (mut hi, mut lo, r) = arc_span(x, y, cx, cy, dir, a);
    let mut east = 0.0_f64;
    let mut west = a.pi;
    let mut north = a.half_pi;
    let mut south = a.half_pi + a.pi;
    let cxd = f64::from(cx);
    let cyd = f64::from(cy);
    for b in boxes
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .take(usize::try_from(count.max(0)).unwrap_or(0))
    {
        if f64::from(b[0]) < cxd + r && arc_covers(hi, lo, &mut east, a.pi) {
            b[0] = (cxd + r) as f32;
        }
        if cxd - r < f64::from(b[2]) && arc_covers(hi, lo, &mut west, a.pi) {
            b[2] = (cxd - r) as f32;
        }
        if f64::from(b[1]) < cyd + r && arc_covers(hi, lo, &mut north, a.pi) {
            b[1] = (cyd + r) as f32;
        }
        if cyd - r < f64::from(b[3]) && arc_covers(hi, lo, &mut south, a.pi) {
            b[3] = (cyd - r) as f32;
        }
        hi += st.angle;
        lo += st.angle;
    }
}

/// Box of an arc segment, its end points included.
fn arc_box(x: [f32; 2], y: [f32; 2], cx: f32, cy: f32, dir: i32, a: Angles) -> [f32; 4] {
    let (hi, lo, r) = arc_span(x, y, cx, cy, dir, a);
    let mut east = 0.0_f64;
    let mut west = a.pi;
    let mut north = a.half_pi;
    let mut south = a.half_pi + a.pi;
    let mut out = [
        if x[0] <= x[1] { x[1] } else { x[0] },
        if y[0] <= y[1] { y[1] } else { y[0] },
        if x[1] <= x[0] { x[1] } else { x[0] },
        if y[1] <= y[0] { y[1] } else { y[0] },
    ];
    let cxd = f64::from(cx);
    let cyd = f64::from(cy);
    if f64::from(out[0]) < cxd + r && arc_covers(hi, lo, &mut east, a.pi) {
        out[0] = (cxd + r) as f32;
    }
    if cxd - r < f64::from(out[2]) && arc_covers(hi, lo, &mut west, a.pi) {
        out[2] = (cxd - r) as f32;
    }
    if f64::from(out[1]) < cyd + r && arc_covers(hi, lo, &mut north, a.pi) {
        out[1] = (cyd + r) as f32;
    }
    if cyd - r < f64::from(out[3]) && arc_covers(hi, lo, &mut south, a.pi) {
        out[3] = (cyd - r) as f32;
    }
    out
}

/// The symmetric rotation fan: a step in degrees, an odd count of poses centred on zero, and
/// one box per pose.
pub(crate) struct Fan<'a> {
    pub(crate) blk: &'a mut Block,
}

const FAN_STEP: isize = 516;
const FAN_COUNT: isize = 520;
const FAN_BOXES: isize = 524;

impl Fan<'_> {
    fn poses(&self) -> std::ops::RangeInclusive<i32> {
        let half = (self.blk.i(FAN_COUNT) - 1) / 2;
        -half..=half
    }

    fn slot(&self, pose: i32) -> isize {
        let half = (self.blk.i(FAN_COUNT) - 1) / 2;
        FAN_BOXES + isize::try_from(pose + half).expect("pose") * 16
    }

    fn turn(&self, pose: i32, pi: f64) -> (f64, f64) {
        let step = f64::from(self.blk.f(FAN_STEP));
        sincos_d(((f64::from(pose) * step) / 180.0) * pi)
    }

    /// Starts every pose's box at the point.
    pub(crate) fn init(&mut self, x: f32, y: f32, pi: f64) {
        for pose in self.poses() {
            let (s, c) = self.turn(pose, pi);
            let rx = (f64::from(x) * c - f64::from(y) * s) as f32;
            let ry = (s * f64::from(x) + c * f64::from(y)) as f32;
            let o = self.slot(pose);
            self.blk.set_f(o, rx);
            self.blk.set_f(o + 4, ry);
            self.blk.set_f(o + 8, rx);
            self.blk.set_f(o + 12, ry);
        }
    }

    /// Grows every pose's box by a point (`dir` 0) or by the arc from `(x[0], y[0])` to
    /// `(x[1], y[1])` about `(cx, cy)`.
    pub(crate) fn expand(
        &mut self,
        x: [f32; 2],
        y: [f32; 2],
        cx: f32,
        cy: f32,
        dir: i32,
        a: Angles,
    ) {
        for pose in self.poses() {
            let (s, c) = self.turn(pose, a.pi);
            let rot = |px: f32, py: f32| {
                (
                    (f64::from(px) * c - f64::from(py) * s) as f32,
                    (f64::from(px) * s + f64::from(py) * c) as f32,
                )
            };
            let (x0, y0) = rot(x[0], y[0]);
            let b = if dir == 0 {
                [x0, y0, x0, y0]
            } else {
                let (x1, y1) = rot(x[1], y[1]);
                let (rcx, rcy) = rot(cx, cy);
                arc_box([x0, x1], [y0, y1], rcx, rcy, dir, a)
            };
            let o = self.slot(pose);
            let cur = self.blk.f(o);
            if cur <= b[0] && b[0] != cur {
                self.blk.set_f(o, b[0]);
            }
            let cur = self.blk.f(o + 4);
            if cur <= b[1] && b[1] != cur {
                self.blk.set_f(o + 4, b[1]);
            }
            if b[2] < self.blk.f(o + 8) {
                self.blk.set_f(o + 8, b[2]);
            }
            if b[3] < self.blk.f(o + 12) {
                self.blk.set_f(o + 12, b[3]);
            }
        }
    }
}

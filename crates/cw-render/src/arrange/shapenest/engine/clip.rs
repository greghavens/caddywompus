//! Clipping outline steps to boxes.

use super::{CONSTS, Engine, Ptr};

/// How a step with extent `[sx min, sx max] x [sy min, sy max]` lies against the box
/// `[x min, x max] x [y min, y max]`: -1 apart (or the box empty), 1 inside, 0 across.
#[allow(clippy::too_many_arguments)]
pub(crate) fn box_vs_box(
    xmax: f32,
    xmin: f32,
    ymax: f32,
    ymin: f32,
    sxmax: f32,
    sxmin: f32,
    symax: f32,
    symin: f32,
) -> i32 {
    if xmin > sxmax || sxmin > xmax || ymin > symax || symin > ymax || xmin > xmax || ymin > ymax {
        return -1;
    }
    i32::from(xmax >= sxmax && sxmin >= xmin && ymax >= symax && symin >= ymin)
}

/// How the span `[s min, s max]` lies against `[min, max]`: -1 apart, 1 inside, 0 across.
pub(crate) fn span_vs_span(max: f32, min: f32, smax: f32, smin: f32) -> i32 {
    if min > smax || smin > max {
        return -1;
    }
    i32::from(max >= smax && smin >= min)
}

impl Engine {
    /// Moves the end (`*p`, `*q`) of the step `xs`/`ys` (a line of 2 points, or an arc of
    /// start, centre and end when `*n` is 3) to where the step meets `p = *lim`.
    pub(crate) fn clip_end(&mut self, xs: Ptr, ys: Ptr, lim: Ptr, p: Ptr, q: Ptr, n: Ptr) {
        let tol = self.f(CONSTS + 36);
        if self.i(n) == 2 {
            let x0 = self.f(xs);
            let d = self.f(xs + 4) - x0;
            if d.abs() > tol {
                let y0 = self.f(ys);
                let t = (self.f(lim) - x0) / d * (self.f(ys + 4) - y0) + y0;
                self.set_f(q, t);
            }
        } else {
            let cx = self.f(xs + 4);
            let a = self.f(xs) - cx;
            let y0 = self.f(ys);
            let cy = self.f(ys + 4);
            let b = y0 - cy;
            let c = self.f(lim) - cx;
            let rest = (a * a + b * b) - c * c;
            let h = if 0.0 > rest {
                0.0
            } else if y0 + self.f(ys + 8) > cy + cy {
                rest.sqrt()
            } else {
                -rest.sqrt()
            };
            self.set_f(q, cy + h);
        }
        let v = self.f(lim);
        self.set_f(p, v);
    }

    /// Clips the step `xs`/`ys` of `*n` points (2 for a line, 3 for an arc) to the box
    /// `[*xmin, *xmax] x [*ymin, *ymax]`: -1 when it lies outside (or the box is empty), 1
    /// when inside, 0 when it was cut back to the box, -2 when it was cut in x and found
    /// outside in y.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_step(
        &mut self,
        xmax: Ptr,
        xmin: Ptr,
        ymax: Ptr,
        ymin: Ptr,
        xs: Ptr,
        ys: Ptr,
        n: Ptr,
    ) -> i32 {
        let k = self.i(n) as Ptr;
        if self.f(xmin) > self.f(xmax) || self.f(ymin) > self.f(ymax) {
            return -1;
        }
        let last = 4 * (k - 1);
        let (iymax, iymin) = if self.f(ys) > self.f(ys + last) {
            (0, last)
        } else {
            (last, 0)
        };
        let (ixmax, ixmin) = if self.f(xs) > self.f(xs + last) {
            (0, last)
        } else {
            (last, 0)
        };
        let r = box_vs_box(
            self.f(xmax),
            self.f(xmin),
            self.f(ymax),
            self.f(ymin),
            self.f(xs + ixmax),
            self.f(xs + ixmin),
            self.f(ys + iymax),
            self.f(ys + iymin),
        );
        if r != 0 {
            return r;
        }
        if self.f(xs + ixmax) > self.f(xmax) {
            self.clip_end(xs, ys, xmax, xs + ixmax, ys + ixmax, n);
        }
        if self.f(xmin) > self.f(xs + ixmin) {
            self.clip_end(xs, ys, xmin, xs + ixmin, ys + ixmin, n);
        }
        let r = span_vs_span(
            self.f(ymax),
            self.f(ymin),
            self.f(ys + iymax),
            self.f(ys + iymin),
        );
        if r != 0 {
            return r - 1;
        }
        if self.f(ys + iymax) > self.f(ymax) {
            self.clip_end(ys, xs, ymax, ys + iymax, xs + iymax, n);
        }
        if self.f(ymin) > self.f(ys + iymin) {
            self.clip_end(ys, xs, ymin, ys + iymin, xs + iymin, n);
        }
        0
    }
}

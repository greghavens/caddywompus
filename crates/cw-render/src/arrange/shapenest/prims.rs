//! Planar primitives shared by the nester: tolerant comparisons, distances, angles and
//! segment intersection.

use super::arcs::Consts;
use super::math::atan2f;
use super::mem::near;

/// Whether `v` lies between `a` and `b` (either order) with slack `tol`.
pub(crate) fn between_tol(v: f32, a: f32, b: f32, tol: f32) -> bool {
    if b <= a {
        -tol < v - b && -tol < a - v
    } else {
        -tol < v - a && -tol < b - v
    }
}

/// Whether box `a` and box `b`, each given by its low and high corners, overlap. The
/// comparisons keep the order and sense the nester uses, which matters for NaN.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rect_overlap(
    a_lo_x: f32,
    a_lo_y: f32,
    a_hi_x: f32,
    a_hi_y: f32,
    b_lo_x: f32,
    b_lo_y: f32,
    b_hi_x: f32,
    b_hi_y: f32,
) -> bool {
    if a_hi_x < b_lo_x {
        false
    } else if a_lo_x <= b_hi_x {
        if a_hi_y < b_lo_y {
            false
        } else {
            a_lo_y <= b_hi_y
        }
    } else {
        false
    }
}

/// [`rect_overlap`] of a box against a [`seg_box`] result.
fn overlaps_seg_box(lo_x: f32, lo_y: f32, hi_x: f32, hi_y: f32, b: &[f32; 4]) -> bool {
    rect_overlap(lo_x, lo_y, hi_x, hi_y, b[2], b[3], b[0], b[1])
}

/// The box of segment `(x0, y0)`–`(x1, y1)` grown by the tolerance: `(max x, max y, min x,
/// min y)`.
pub(crate) fn seg_box(k: &Consts, x0: f32, y0: f32, x1: f32, y1: f32) -> [f32; 4] {
    let (lo_x, hi_x) = if x1 < x0 { (x1, x0) } else { (x0, x1) };
    let (lo_y, hi_y) = if y1 < y0 { (y1, y0) } else { (y0, y1) };
    [hi_x + k.tol, hi_y + k.tol, lo_x - k.tol, lo_y - k.tol]
}

/// Distance from `b` to the line through `a` and `c` (or to `a` when `a` and `c` coincide),
/// evaluated in double precision.
pub(crate) fn dist_to_line(a: (f32, f32), b: (f32, f32), c: (f32, f32), tol: f32) -> f32 {
    let vx = f64::from(b.0 - a.0);
    let vy = f64::from(b.1 - a.1);
    let vz = 0.0_f64;
    let wx = f64::from(c.0 - a.0);
    let wy = f64::from(c.1 - a.1);
    let wz = 0.0_f64;
    let ww = wx * wx + wy * wy + wz * wz;
    if f64::from(tol * tol) <= ww {
        let vw = wx * vx + wy * vy + wz * vz;
        let num = (vx * vx + vy * vy + vz * vz) * ww - vw * vw;
        if 0.0 < num {
            (num / ww).sqrt() as f32
        } else {
            0.0
        }
    } else {
        (vx * vx + vy * vy + vz * vz).sqrt() as f32
    }
}

/// The angle at `o` from `a` to `b`, in `(0, 2π]`; `ccw` selects the turning sense.
pub(crate) fn angle_at(k: &Consts, a: (f32, f32), b: (f32, f32), o: (f32, f32), ccw: bool) -> f32 {
    let ax = a.0 - o.0;
    let ay = a.1 - o.1;
    let bx = b.0 - o.0;
    let by = b.1 - o.1;
    let v = if ccw {
        atan2f(ay * bx - ax * by, ay * by + ax * bx)
    } else {
        atan2f(ax * by - ay * bx, ay * by + bx * ax)
    };
    if v <= 0.0 { v + k.two_pi } else { v }
}

/// Moves endpoint `which` (0 or 1) of `out` onto the matching end of segment `(sx, sy)` when
/// it lies within the segment's slack box. Returns whether it was inside.
fn fix_end(
    k: &Consts,
    out_x: &mut [f32; 2],
    out_y: &mut [f32; 2],
    sx: [f32; 2],
    sy: [f32; 2],
    which: usize,
) -> bool {
    let t = k.tol + k.tol;
    if between_tol(out_x[which], sx[0], sx[1], t) && between_tol(out_y[which], sy[0], sy[1], t) {
        return true;
    }
    let pick;
    if between_tol(sx[0], out_x[0], out_x[1], t) && between_tol(sy[0], out_y[0], out_y[1], t) {
        if between_tol(sx[1], out_x[0], out_x[1], t) && between_tol(sy[1], out_y[0], out_y[1], t) {
            let fx = out_x[which];
            let fy = out_y[which];
            let d0x = sx[0] - fx;
            let d0y = sy[0] - fy;
            let d1x = sx[1] - fx;
            let d1y = sy[1] - fy;
            pick = if d1x * d1x + d1y * d1y <= d0x * d0x + d0y * d0y {
                1
            } else {
                0
            };
        } else {
            pick = 0;
        }
    } else if between_tol(sx[1], out_x[0], out_x[1], t) && between_tol(sy[1], out_y[0], out_y[1], t)
    {
        pick = 1;
    } else {
        return false;
    }
    out_x[which] = sx[pick];
    out_y[which] = sy[pick];
    true
}

/// Intersection of segments `(x1, y1)` and `(x2, y2)` (each two points). With `lines` set the
/// segments are treated as infinite lines and no bounding test is made. Returns
/// `(hit, count)`, writing `count` points (0, 1, or 2 for an overlap) into `xs` and `ys`; the
/// outputs are left untouched wherever the nester leaves them.
#[allow(clippy::too_many_arguments)]
pub(crate) fn intersect(
    k: &Consts,
    x1: [f32; 2],
    y1: [f32; 2],
    x2: [f32; 2],
    y2: [f32; 2],
    lines: bool,
    xs: &mut [f32; 2],
    ys: &mut [f32; 2],
) -> (bool, i32) {
    let bounded = !lines;
    let mut hit = true;
    let b1 = seg_box(k, x1[0], y1[0], x1[1], y1[1]);
    let b2 = seg_box(k, x2[0], y2[0], x2[1], y2[1]);
    if bounded {
        if !overlaps_seg_box(b1[2], b1[3], b1[0], b1[1], &b2) {
            return (false, 0);
        }
        hit = false;
    }
    let ax = x1[0];
    let dx1 = x1[1] - ax;
    let ay = y1[0];
    let dy1 = y1[1] - ay;
    let l1 = (dx1 * dx1 + dy1 * dy1).sqrt();
    let bx = x2[0];
    let dx2 = x2[1] - bx;
    let by = y2[0];
    let dy2 = y2[1] - by;
    let l2 = (dx2 * dx2 + dy2 * dy2).sqrt();
    if l1 <= k.tol {
        if k.tol < l2 {
            if bounded {
                hit = ((dx2 / l2) * (ay - by) - (dy2 / l2) * (ax - bx)).abs() < k.tol;
            }
            xs[0] = ax;
            ys[0] = ay;
            return (hit, 1);
        }
        xs[0] = ax;
        ys[0] = ay;
        return (true, 1);
    }
    let ox = bx - ax;
    let oy = by - ay;
    if l2 <= k.tol {
        if bounded {
            hit = ((dx1 / l1) * oy - (dy1 / l1) * ox).abs() < k.tol;
        }
        xs[0] = bx;
        ys[0] = by;
        return (hit, 1);
    }
    let p = dy1 * dx2;
    let q = dx1 * dy2;
    let slack = (k.tol + k.tol) * (l1 + l2);
    if !near(p, q, slack) {
        let ux2 = dx2 / l2;
        let uy2 = dy2 / l2;
        let ux1 = dx1 / l1;
        let uy1 = dy1 / l1;
        if !bounded {
            let t = (oy * ux1 - ox * uy1) / (uy1 * ux2 - ux1 * uy2);
            xs[0] = ux2 * t + x2[0];
            ys[0] = t * uy2 + y2[0];
            return (true, 1);
        }
        let den = ux2 * uy1 - uy2 * ux1;
        let t = (oy * ux2 - uy2 * ox) / den;
        if between_tol(t, 0.0, l1, k.tol) {
            let t = (ux1 * oy - uy1 * ox) / den;
            if between_tol(t, 0.0, l2, k.tol) {
                xs[0] = ux2 * t + x2[0];
                ys[0] = t * uy2 + y2[0];
                return (true, 1);
            }
        }
        // Near-miss: accept an endpoint that lies on the other segment.
        let mut best = k.tol * 0.5;
        let mut res = false;
        let mut count = 0;
        for e in 0..2 {
            let lim = best;
            let (px, py) = (x1[e], y1[e]);
            if overlaps_seg_box(px - lim, py - lim, px + lim, py + lim, &b2) {
                let d = ((py - y2[0]) * dx2 - (px - x2[0]) * dy2) / l2;
                if d.abs() < lim {
                    xs[0] = px;
                    ys[0] = py;
                    count = 1;
                    best = d;
                    res = true;
                }
            }
            let lim = best;
            let (px, py) = (x2[e], y2[e]);
            if overlaps_seg_box(px - lim, py - lim, px + lim, py + lim, &b1) {
                let d = ((py - y1[0]) * dx1 - (px - x1[0]) * dy1) / l1;
                if d.abs() < lim {
                    xs[0] = px;
                    ys[0] = py;
                    count = 1;
                    best = d;
                    res = true;
                }
            }
        }
        return (res, count);
    }
    // Parallel: clip the first segment to the strip of the second.
    let ux2 = dx2 / l2;
    let uy2 = dy2 / l2;
    let s0 = (y1[0] - y2[0]) * ux2 - (x1[0] - x2[0]) * uy2;
    let s1 = ux2 * (y1[1] - y2[0]) - uy2 * (x1[1] - x2[0]);
    *xs = [x1[0], x1[1]];
    *ys = [y1[0], y1[1]];
    let a0 = s0.abs();
    let t = k.tol + k.tol;
    let mut tail = false;
    if t <= a0 {
        if (0.0 < s0) != (0.0 < s1) {
            if t < s1.abs() {
                let f = (a0 + t) / (s0 - s1).abs();
                xs[1] = f * dx1 + ax;
                ys[1] = f * dy1 + ay;
            }
            if t < a0 {
                let f = (s1.abs() + t) / (s1 - s0).abs();
                xs[0] = x1[1] - dx1 * f;
                ys[0] = y1[1] - f * dy1;
            }
        } else if s1.abs() < t {
            let f = (a0 - t) / (s0 - s1).abs();
            xs[0] = x1[1] - dx1 * f;
            ys[0] = y1[1] - f * dy1;
        } else if bounded {
            return (false, 0);
        }
    } else if !(s1.abs() < t) {
        if (0.0 < s1) != (0.0 < s0) {
            if t < s1.abs() {
                let f = (a0 + t) / (s0 - s1).abs();
                xs[1] = f * dx1 + ax;
                ys[1] = f * dy1 + ay;
            }
            if t < a0 {
                let f = (s1.abs() + t) / (s1 - s0).abs();
                xs[0] = x1[1] - dx1 * f;
                ys[0] = y1[1] - f * dy1;
            }
        } else {
            tail = true;
        }
    }
    if tail {
        let f = (s1.abs() - t) / (s1 - s0).abs();
        xs[1] = dx1 * f + ax;
        ys[1] = f * dy1 + ay;
    }
    let ok = fix_end(k, xs, ys, x1, y1, 0)
        && fix_end(k, xs, ys, x1, y1, 1)
        && fix_end(k, xs, ys, x2, y2, 0)
        && fix_end(k, xs, ys, x2, y2, 1);
    if !ok {
        return (false, 0);
    }
    (true, 2)
}

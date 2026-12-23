//! Arc flattening: arcs become polylines that stay outside outer contours and inside holes.

use super::geo::{Geo, KIND_SPLINE, is_contour, is_nesting};
use super::math::{asin_f, atan2f, atanf, cosf, sinf};
use super::mem::near;

/// Run-time constants of the nester.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Consts {
    /// π in single precision.
    pub(crate) pi: f32,
    /// 2π in single precision.
    pub(crate) two_pi: f32,
    /// Coincident-point tolerance.
    pub(crate) tol: f32,
    /// Base length of the flattening tolerances.
    pub(crate) unit: f32,
}

/// Unit direction from `(cx, cy)` to `(x, y)` and its length; `(1, 0)` for a too-short vector.
pub(crate) fn unit_dir(k: &Consts, cx: f32, cy: f32, x: f32, y: f32, turn: i32) -> (f32, f32, f32) {
    let dx = x - cx;
    let dy = y - cy;
    let len = (dx * dx + dy * dy).sqrt();
    if k.tol < len {
        if turn.wrapping_abs() == 1 {
            let t = turn as f32;
            ((-((dy * t) / len)), (dx * t) / len, len)
        } else {
            (dx / len, dy / len, len)
        }
    } else {
        (1.0, 0.0, len)
    }
}

/// Angle from direction `(ax, ay)` to `(bx, by)` counter-clockwise, in `(0, 2π]`.
pub(crate) fn turn_angle(k: &Consts, ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    let s = by * ax - bx * ay;
    let c = -(by * ay) - ax * bx;
    let a = atan2f(s, c);
    if a <= 0.0 { a + k.two_pi } else { a }
}

fn sweep(k: &Consts, ux1: f32, uy1: f32, ux2: f32, uy2: f32, dir: i32, same: bool) -> f32 {
    let mut a = if dir == 1 {
        turn_angle(k, -ux1, -uy1, ux2, uy2)
    } else {
        turn_angle(k, ux2, uy2, -ux1, -uy1)
    };
    if a <= 0.001 && same {
        a += k.two_pi;
    }
    a
}

fn round_count(n: f32) -> i32 {
    let mut c = n as i32;
    if c > 2 {
        let u = if c + 3 < 0 { c + 6 } else { c + 3 };
        c = u & !3;
    }
    c
}

/// Flattens the arc from `(x0, y0)` around `(cx, cy)` to `(x1, y1)` (direction `dir`) into
/// points on or outside the arc; returns the points.
pub(crate) fn flatten_outside(
    k: &Consts,
    tolsq: f32,
    (x0, y0): (f32, f32),
    (cx, cy): (f32, f32),
    (x1, y1): (f32, f32),
    dir: i32,
) -> Vec<(f32, f32)> {
    let tol = tolsq.sqrt() * k.unit * 0.05;
    let (mut ux, mut uy, _) = unit_dir(k, cx, cy, x0, y0, 0);
    let (ux2, uy2, r) = unit_dir(k, cx, cy, x1, y1, 0);
    let same = near(x0, x1, k.tol) && near(y0, y1, k.tol);
    let ang = sweep(k, ux, uy, ux2, uy2, dir, same);
    let n = if tol + tol < r {
        let t = ((r + r + tol) * tol).sqrt() / r;
        let a = atanf(t);
        ang / (a + a) + 1.0
    } else {
        let v = (ang * 4.0) / k.two_pi;
        if v > 2.0 { v } else { 2.0 }
    };
    let cnt = round_count(n);
    let step = ang / ((cnt.wrapping_mul(dir)).wrapping_neg() as f32);
    let half = step * 0.5;
    let c = cosf(half);
    let s = sinf(half);
    let rx = ux * c - s * uy;
    let ry = s * ux + uy * c;
    ux = rx;
    uy = ry;
    let rr = r / c;
    let c2 = cosf(step);
    let s2 = sinf(step);
    let mut out = Vec::with_capacity(usize::try_from(cnt.max(0)).unwrap_or(0));
    for _ in 0..cnt.max(0) {
        out.push((ux * rr + cx, uy * rr + cy));
        let t = s2 * uy;
        uy = uy * c2 + ux * s2;
        ux = ux * c2 - t;
    }
    out
}

/// Flattens an arc into points on or inside it (chord points); returns the points.
pub(crate) fn flatten_inside(
    k: &Consts,
    tolsq: f32,
    (x0, y0): (f32, f32),
    (cx, cy): (f32, f32),
    (x1, y1): (f32, f32),
    dir: i32,
) -> Vec<(f32, f32)> {
    let tol = tolsq.sqrt() * k.unit * 0.005;
    let (mut ux, mut uy, _) = unit_dir(k, cx, cy, x0, y0, 0);
    let (ux2, uy2, r) = unit_dir(k, cx, cy, x1, y1, 0);
    let same = near(x0, x1, k.tol) && near(y0, y1, k.tol);
    let ang = sweep(k, ux, uy, ux2, uy2, dir, same);
    let n = if tol + tol < r {
        let a = asin_f(((r + r - tol) * tol).sqrt() / r);
        ang / (a + a) + 1.0
    } else {
        let v = (ang * 4.0) / k.two_pi;
        if v > 2.0 { v } else { 2.0 }
    };
    let cnt = round_count(n);
    let step = ang / ((cnt.wrapping_mul(dir)).wrapping_neg() as f32);
    let c = cosf(step);
    let s = sinf(step);
    let cnt = cnt - 1;
    let mut out = Vec::with_capacity(usize::try_from(cnt.max(0)).unwrap_or(0));
    for _ in 0..cnt.max(0) {
        let nx = ux * c - s * uy;
        uy = uy * c + ux * s;
        ux = nx;
        out.push((r * ux + cx, r * uy + cy));
    }
    out
}

impl Geo {
    /// Flattens the arcs of every polyline and arc segment of outline and contour shapes.
    /// `tolsq` receives the squared size measure the flattening tolerance is based on.
    pub(crate) fn flatten_arcs(&mut self, k: &Consts, tolsq: &mut f32) {
        let n_spl = self.n_splines();
        let n_cp = i32::from(self.sp_start(n_spl + 1)) - 1;
        let shift = if n_cp < 1 {
            0x7fbc
        } else {
            let mut l = n_cp;
            while l > 0 {
                let d = 32_700 - n_cp + l;
                self.move_cp(d, l);
                l -= 1;
            }
            0x7fbd - (n_cp + 1)
        };
        let n = self.n_shapes();
        let mut start = 1;
        let mut w = 1;
        for spl in 1..=n_spl {
            // The segment using this spline and its shape.
            let mut shape = n;
            let mut seg = 1;
            'find: for j in 1..=n {
                let a = i32::from(self.hb(0, j));
                let b = i32::from(self.hb(0, j + 1));
                for s in a..b {
                    if self.kind(s) == KIND_SPLINE && i32::from(self.sref(s)) == spl {
                        shape = j;
                        seg = s;
                        break 'find;
                    }
                }
            }
            let code = i32::from(self.code(seg));
            let outline = is_nesting(code) || is_contour(code);
            let h = self.sbox(shape, 1) - self.sbox(shape, 3);
            let wd = self.sbox(shape, 0) - self.sbox(shape, 2);
            let m = if h <= wd { wd } else { h };
            *tolsq = m * m;
            if n_spl == spl {
                if *tolsq < 100.0 {
                    *tolsq = 100.0;
                }
            } else if *tolsq < 4000.0 {
                *tolsq = 4000.0;
            }
            let end = i32::from(self.sp_start(spl + 1));
            let mut last_w = w;
            if start < end {
                let first_cp = start + shift;
                let mut cur = first_cp;
                let mut at = w;
                loop {
                    let kind = self.cp_kind(cur);
                    let prev = if cur == first_cp {
                        (self.px(2 * seg - 1), self.py(2 * seg - 1))
                    } else {
                        (self.cp_x(cur - 1), self.cp_y(cur - 1))
                    };
                    let next = if cur == shift - 1 + end {
                        (self.px(2 * seg), self.py(2 * seg))
                    } else {
                        (self.cp_x(cur + 1), self.cp_y(cur + 1))
                    };
                    let centre = (self.cp_x(cur), self.cp_y(cur));
                    let z = self.cp_z(cur);
                    let (count, out_kind) = if i32::from(kind) == 1 && outline {
                        let pts = flatten_outside(k, *tolsq, prev, centre, next, 1);
                        for (q, &(x, y)) in pts.iter().enumerate() {
                            self.set_cp_xy(at + q as i32, x, y);
                        }
                        (pts.len() as i32, 0)
                    } else if !outline || i32::from(kind) != -1 {
                        let (x, y) = centre;
                        self.set_cp_xy(at, x, y);
                        self.set_cp_z(at, z);
                        (1, kind)
                    } else {
                        let pts = flatten_inside(k, *tolsq, prev, centre, next, -1);
                        for (q, &(x, y)) in pts.iter().enumerate() {
                            self.set_cp_xy(at + q as i32, x, y);
                        }
                        (pts.len() as i32, 0)
                    };
                    last_w = at + count;
                    for q in at..last_w {
                        self.set_cp_kind(q, out_kind);
                        self.set_cp_z(q, z);
                    }
                    cur += 1;
                    if end + shift <= cur {
                        break;
                    }
                    at = last_w;
                }
            }
            start = i32::from(self.sp_start(spl + 1));
            self.set_sp_start(spl + 1, last_w as i16);
            w = last_w;
        }
        // Arc segments of outline shapes become polylines of their own.
        let mut top = i32::from(self.sp_start(self.n_splines() + 1));
        for j in 1..=n {
            let a = i32::from(self.hb(0, j));
            let b = i32::from(self.hb(0, j + 1));
            let c0 = i32::from(self.code(a));
            let c1 = i32::from(self.code(b - 1));
            if !(is_nesting(c0) || is_contour(c0) || is_nesting(c1) || is_contour(c1)) {
                continue;
            }
            for s in a..b {
                let kind = i32::from(self.kind(s));
                if kind.wrapping_abs() != 1 {
                    continue;
                }
                let c = i32::from(self.sref(s));
                let p0 = (self.px(2 * s - 1), self.py(2 * s - 1));
                let p1 = (self.px(2 * s), self.py(2 * s));
                let centre = (self.acx(c), self.acy(c));
                let pts = if kind == 1 {
                    flatten_outside(k, *tolsq, p0, centre, p1, kind)
                } else {
                    flatten_inside(k, *tolsq, p0, centre, p1, kind)
                };
                for (q, &(x, y)) in pts.iter().enumerate() {
                    self.set_cp_xy(top + q as i32, x, y);
                }
                let end = top + pts.len() as i32;
                let zc = self.acx(c);
                for q in top..end {
                    self.set_cp_kind(q, 0);
                    self.set_cp_z(q, zc);
                }
                let ns = self.n_splines() + 1;
                self.set_n_splines(ns);
                self.set_sp_start(ns + 1, end as i16);
                self.set_sref(s, ns as i16);
                self.set_kind(s, KIND_SPLINE);
                top = end;
            }
        }
    }
}

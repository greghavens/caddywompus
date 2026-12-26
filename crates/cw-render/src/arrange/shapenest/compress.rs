//! Spline simplification: each flattened spline is reduced to the fewest points that stay
//! within a tolerance scaled from its shape's size.

use super::arcs::Consts;
use super::geo::{Geo, KIND_SPLINE, is_contour, is_nesting};
use super::mem::near;
use super::prims::{angle_at, between_tol, dist_to_line, intersect};

/// Working view of one simplification: input points start at control point `base`, output
/// points at control point `out`, both one-based within the spline table.
struct Run<'a> {
    g: &'a mut Geo,
    k: Consts,
    base: i32,
    out: i32,
    /// Points written to the output.
    count: i32,
    /// Index links of inserted points (zero-based by link slot).
    links: Vec<i16>,
}

impl Run<'_> {
    fn x(&self, i: i32) -> f32 {
        self.g.cp_x(self.base + i - 1)
    }
    fn y(&self, i: i32) -> f32 {
        self.g.cp_y(self.base + i - 1)
    }
    fn p(&self, i: i32) -> (f32, f32) {
        (self.x(i), self.y(i))
    }
    fn set(&mut self, i: i32, x: f32, y: f32) {
        self.g.set_cp_xy(self.base + i - 1, x, y);
    }
    fn link(&self, slot: i32) -> i16 {
        self.links[usize::try_from(slot).expect("link slot")]
    }
    fn set_link(&mut self, slot: i32, v: i16) {
        self.links[usize::try_from(slot).expect("link slot")] = v;
    }
    fn coincident(&self, a: i32, b: i32) -> bool {
        near(self.x(a), self.x(b), self.k.tol) && near(self.y(a), self.y(b), self.k.tol)
    }

    /// Emits point `*anchor` and moves the anchor to `next`.
    fn emit(&mut self, anchor: &mut i32, next: i32) {
        let (x, y) = self.p(*anchor);
        self.g.set_cp_xy(self.out + self.count, x, y);
        self.count += 1;
        *anchor = next;
    }

    /// Whether any point strictly between `from` and `to` lies farther than `limit` from the
    /// chord `from`–`to`; `dmax` is the deviation already known for the chord.
    fn deviates(&self, from: i32, to: i32, limit: f32, mut dmax: f32, n: i32) -> bool {
        if !(dmax <= limit) {
            return true;
        }
        let mut i = from + 1;
        if n < from {
            i = i32::from(self.link(from));
        }
        let a = self.p(from);
        let c = self.p(to);
        while i < to {
            let d = dist_to_line(a, self.p(i), c, self.k.tol);
            if dmax <= d && d != dmax {
                dmax = d;
                if limit <= d && d != limit {
                    return true;
                }
            }
            i += 1;
        }
        false
    }

    /// Simplifies points `1..=n` (with spare slots up to `cap`) within `limit`, keeping
    /// corners sharper than the tolerance `corner`.
    fn simplify(&mut self, n: i32, cap: i32, limit: f32, corner: f32) {
        let k = self.k;
        let mut anchor = 1;
        let mut cur = 2;
        self.count = 0;
        let (mut xmax, mut ymax) = self.p(1);
        let (mut xmin, mut ymin) = (xmax, ymax);
        if 1 < n {
            let (mut hx, mut lx, mut hy, mut ly) = (xmax, xmax, ymax, ymax);
            for i in 2..=n {
                let (x, y) = self.p(i);
                if hx < x {
                    hx = x;
                } else if x < lx {
                    lx = x;
                }
                if hy < y {
                    hy = y;
                } else if y < ly {
                    ly = y;
                }
            }
            xmax = hx;
            xmin = lx;
            ymax = hy;
            ymin = ly;
        }
        if 3 <= n {
            let mut sign = 1;
            let mut p = 3;
            loop {
                let start_cur = cur;
                if !self.coincident(cur, p) {
                    let a = anchor;
                    if self.coincident(a, cur) {
                        cur = p;
                    } else {
                        let ang = angle_at(&k, self.p(a), self.p(p), self.p(cur), true);
                        let d = dist_to_line(self.p(a), self.p(cur), self.p(p), k.tol);
                        if ang <= k.pi {
                            if self.deviates(a, p, limit, d, n) {
                                self.emit(&mut anchor, cur);
                            }
                            cur = p;
                        } else if n - 2 == p - 2 {
                            if corner <= d && d != corner {
                                self.emit(&mut anchor, cur);
                            }
                            cur = p;
                        } else {
                            let q = p + 1;
                            if self.coincident(p, q) {
                                let (x, y) = self.p(p);
                                self.set(q, x, y);
                            } else {
                                let ang2 = angle_at(&k, self.p(cur), self.p(q), self.p(p), true);
                                if ang2 <= k.pi {
                                    let d2 = dist_to_line(self.p(cur), self.p(p), self.p(q), k.tol);
                                    if self.deviates(cur, q, limit, d2, n) {
                                        self.emit(&mut anchor, cur);
                                        cur = p;
                                    }
                                } else if (ang + ang2) - k.two_pi <= k.pi - 0.01 {
                                    let mut ix = [0.0_f32; 2];
                                    let mut iy = [0.0_f32; 2];
                                    let (_, hits) = intersect(
                                        &k,
                                        [self.x(a), self.x(cur)],
                                        [self.y(a), self.y(cur)],
                                        [self.x(p), self.x(q)],
                                        [self.y(p), self.y(q)],
                                        true,
                                        &mut ix,
                                        &mut iy,
                                    );
                                    let dev = match hits {
                                        2 => dist_to_line(self.p(a), self.p(cur), self.p(p), k.tol),
                                        0 => limit * 10.0,
                                        _ => dist_to_line(
                                            self.p(cur),
                                            (ix[0], iy[0]),
                                            self.p(p),
                                            k.tol,
                                        ),
                                    };
                                    if limit < dev
                                        || !between_tol(ix[0], xmax, xmin, k.tol)
                                        || !between_tol(iy[0], ymax, ymin, k.tol)
                                    {
                                        self.emit(&mut anchor, cur);
                                        cur = p;
                                    } else {
                                        if start_cur <= n {
                                            cur = sign + cap;
                                            let t = cur - 1;
                                            sign = -sign;
                                            if p != t {
                                                cur = t;
                                            }
                                            if a == cur {
                                                cur += 1;
                                            }
                                        }
                                        self.set(cur, ix[0], iy[0]);
                                        self.set_link(cur - 1, 0);
                                        self.set_link(cur, i16::try_from(p).expect("point index"));
                                    }
                                } else {
                                    if corner <= d && d != corner {
                                        self.emit(&mut anchor, cur);
                                    }
                                    cur = p;
                                }
                            }
                        }
                    }
                }
                if p == n {
                    break;
                }
                p += 1;
            }
        }
        if !self.coincident(anchor, cur) {
            let keep = anchor;
            self.emit(&mut anchor, keep);
        }
        let (x, y) = self.p(cur);
        self.g.set_cp_xy(self.out + self.count, x, y);
        self.count += 1;
    }
}

impl Geo {
    /// Copies `n` control points from `src` to `dst`, one at a time in ascending order.
    fn copy_cps(&mut self, src: i32, dst: i32, n: i32) {
        for i in 0..n.max(0) {
            let (x, y) = (self.cp_x(src + i), self.cp_y(src + i));
            self.set_cp_xy(dst + i, x, y);
        }
    }

    /// Simplifies every spline of a nesting contour. The last shape uses `outer`/`outer_corner`,
    /// all others `inner`/`inner_corner`, each scaled by the shape's size.
    pub(crate) fn compress_splines(
        &mut self,
        k: &Consts,
        outer: f32,
        outer_corner: f32,
        inner: f32,
        inner_corner: f32,
    ) {
        let n_splines = self.n_splines();
        let top = i32::from(self.sp_start(n_splines + 1));
        let n_shapes = self.n_shapes();
        let mut cur_start = i32::from(self.sp_start(1));
        for sk in 1..=n_splines {
            let next = self.sp_start(sk + 1);
            let count = i32::from(next) - cur_start;
            // The shape holding this spline and the spline's segment.
            let mut shape = 1;
            let mut seg = 1;
            let mut found = false;
            if 1 <= n_shapes {
                'shapes: loop {
                    seg = shape + 1;
                    let lo = i32::from(self.hb(0, shape));
                    let hi = i32::from(self.hb(0, shape + 1));
                    let mut s = lo;
                    while s < hi {
                        if self.kind(s) == KIND_SPLINE && i32::from(self.sref(s)) == sk {
                            seg = s;
                            found = true;
                            break 'shapes;
                        }
                        s += 1;
                    }
                    shape = seg;
                    if n_shapes < seg {
                        break;
                    }
                }
            }
            if !found {
                seg = i32::from(self.hb(0, seg + 1)) - 1;
                shape = n_shapes;
            }
            let first = i32::from(self.code(i32::from(self.hb(0, shape))));
            let last = i32::from(self.code(i32::from(self.hb(0, shape + 1)) - 1));
            let marked =
                is_nesting(first) || is_contour(first) || is_nesting(last) || is_contour(last);
            if marked && 0 < count {
                let h = self.sbox(shape, 1) - self.sbox(shape, 3);
                let w = self.sbox(shape, 0) - self.sbox(shape, 2);
                let mut size = if h <= w { w } else { h };
                if size <= 5.0 {
                    size = 5.0;
                }
                size *= 5.0;
                if 150.0 <= size {
                    size = 150.0;
                }
                let (sx, sy) = (self.px(2 * seg - 1), self.py(2 * seg - 1));
                self.set_cp_xy(top, sx, sy);
                self.copy_cps(cur_start, top + 1, count);
                let end = count + top;
                let (ex, ey) = (self.px(2 * seg), self.py(2 * seg));
                self.set_cp_xy(end + 1, ex, ey);
                let (limit, corner) = if n_shapes == shape {
                    (size * outer, outer_corner)
                } else {
                    (size * inner, inner_corner)
                };
                let mut run = Run {
                    g: self,
                    k: *k,
                    base: top,
                    out: end + 12,
                    count: 0,
                    links: vec![0; 32_768],
                };
                run.simplify(count + 2, count + 8, limit, corner);
                let kept = run.count;
                let dst = i32::from(self.sp_start(sk));
                self.copy_cps(end + 13, dst, kept - 2);
                let new_next = i16::try_from(dst - 2 + kept).expect("spline index");
                self.set_sp_start(sk + 1, new_next);
            }
            cur_start = i32::from(next);
        }
    }
}

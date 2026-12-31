//! How well a part's box fits a free box at a candidate position.

use super::layout::{CONSTS, FIT_EDGE_MODE, FIT_STRICT, FIT_TOUCH_ONLY, WARNING};
use super::{Engine, Ptr};

/// The larger of `a` and `b`, `b` when they are unordered (the processor's maximum).
pub(crate) fn max_ss(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

/// The smaller of `a` and `b`, `b` when they are unordered (the processor's minimum).
pub(crate) fn min_ss(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

/// The score given to a position that cannot be used.
const UNUSABLE: f32 = 1e12;

impl Engine {
    /// Scores the part box `part` (x high, y high, x low, y low) placed with its origin at
    /// each end of the stretch `xs`, `ys` (two points) against the free box `free`, by the
    /// fit rule `*rule` (3 and 4 favour hugging the box's x or y side, 5 and 6 minimise the
    /// overhang by distance or by area), and returns the best end at `ox`, `oy` with its
    /// score at `score`. `tx`, `ty` is the point the part should come close to, offset by
    /// `dx`, `dy`. With the strict fit in force every rule scores box hugging alone.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn score_fit(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        free: Ptr,
        tx: Ptr,
        ty: Ptr,
        part: Ptr,
        dx: Ptr,
        dy: Ptr,
        ox: Ptr,
        oy: Ptr,
        score: Ptr,
        rule: Ptr,
    ) {
        let kind = self.i(rule);
        let hug = (kind.wrapping_sub(3) as u32) <= 1;
        let (w1, w2) = if hug {
            (0.3f32, 0.4f32)
        } else {
            (0.025f32, 0.025f32)
        };
        let tol = self.f(CONSTS + 36);
        let b0 = self.f(free);
        let b1 = self.f(free + 4);
        let b2 = self.f(free + 8);
        let b3 = self.f(free + 12);
        let c0 = self.f(part);
        let c1 = self.f(part + 4);
        let c2 = self.f(part + 8);
        let c3 = self.f(part + 12);
        let mut x0 = self.f(xs);
        let mut y0 = self.f(ys);
        let x1 = self.f(xs + 4);
        let y1 = self.f(ys + 4);
        let hx0 = c0 + x0;
        let lx0 = x0 + c2;
        let d1 = max_ss(hx0, b0) - min_ss(lx0, b2);
        let hy0 = c1 + y0;
        let ly0 = c3 + y0;
        let d2 = max_ss(hy0, b1) - min_ss(ly0, b3);
        let hx1 = c0 + x1;
        let lx1 = c2 + x1;
        let d3 = max_ss(hx1, b0) - min_ss(lx1, b2);
        let hy1 = y1 + c1;
        let ly1 = c3 + y1;
        let d4 = max_ss(hy1, b1) - min_ss(ly1, b3);
        let cw = c0 - c2;
        let ch = c1 - c3;
        let bw = b0 - b2;
        let bh = b1 - b3;
        let diag = (bw * bw + bh * bh).sqrt();
        let strict = self.i(FIT_STRICT) != 0;
        let (mut s1, mut s2, mut s3): (f32, f32, f32);
        if hug || strict {
            let d1 = d1 - bw;
            let d3 = d3 - bw;
            let d2 = d2 - bh;
            let d4 = d4 - bh;
            let mode = self.i(FIT_EDGE_MODE);
            let (e1, e2, a_in, b_in);
            if (mode.wrapping_sub(2) as u32) <= 1 {
                let t1 = (b0 - c2) - x0;
                let a = ((b2 - c2) - x0).abs();
                e1 = if t1 / cw > w1 { a } else { min_ss(a, t1.abs()) };
                a_in = hx0 > b0;
                let t2 = (b0 - c2) - x1;
                let a = ((b2 - c2) - x1).abs();
                e2 = if t2 / cw > w1 { a } else { min_ss(t2.abs(), a) };
                b_in = hx1 > b0;
            } else {
                let t1 = (b2 - c0) - x0;
                let a = ((b0 - c0) - x0).abs();
                e1 = if -w1 > t1 / cw {
                    a
                } else {
                    min_ss(a, t1.abs())
                };
                a_in = b2 > lx0;
                let t2 = (b2 - c0) - x1;
                let a = ((b0 - c0) - x1).abs();
                e2 = if -w1 > t2 / cw {
                    a
                } else {
                    min_ss(t2.abs(), a)
                };
                b_in = b2 > lx1;
            }
            let (f1, f2, c_in, d_in);
            if (mode.wrapping_sub(3) as u32) <= 1 {
                let u1 = (b1 - c3) - y0;
                let a = ((b3 - c3) - y0).abs();
                f1 = if u1 / ch > w1 { a } else { min_ss(a, u1.abs()) };
                c_in = hy0 > b1;
                let u2 = (b1 - c3) - y1;
                let a = ((b3 - c3) - y1).abs();
                f2 = if u2 / ch > w1 { a } else { min_ss(a, u2.abs()) };
                d_in = hy1 > b1;
            } else {
                let u1 = (b3 - c1) - y0;
                let a = ((b1 - c1) - y0).abs();
                f1 = if -w1 > u1 / ch {
                    a
                } else {
                    min_ss(a, u1.abs())
                };
                c_in = b3 > ly0;
                let u2 = (b3 - c1) - y1;
                let a = ((b1 - c1) - y1).abs();
                f2 = if -w1 > u2 / ch {
                    a
                } else {
                    min_ss(a, u2.abs())
                };
                d_in = b3 > ly1;
            }
            if strict {
                let touch_only = self.i(FIT_TOUCH_ONLY) != 0;
                let bump = |s: f32, d: f32, inside: bool| {
                    if d > tol {
                        if !touch_only || inside {
                            s + 1.0
                        } else {
                            UNUSABLE
                        }
                    } else {
                        s
                    }
                };
                s1 = UNUSABLE;
                if tol > e1 || tol > f1 {
                    s1 = ((d1 / bw + d2 / bh) + e1 / bw) + f1 / bh;
                    s1 = bump(s1, d1, a_in);
                    s1 = bump(s1, d2, c_in);
                }
                s2 = UNUSABLE;
                if tol > e2 || tol > f2 {
                    s2 = ((d3 / bw + d4 / bh) + e2 / bw) + f2 / bh;
                    s2 = bump(s2, d3, b_in);
                    s2 = bump(s2, d4, d_in);
                }
                s3 = UNUSABLE;
                self.pick_fit(xs, ys, x0, y0, s1, s2, s3, ox, oy, score);
                return;
            }
            let e2m = min_ss(cw + cw, e2);
            let f2m = min_ss(ch + ch, f2);
            let e1m = min_ss(cw + cw, e1);
            let f1m = min_ss(ch + ch, f1);
            if kind == 3 {
                s1 = ((d2 / ch * w2 + d1 / cw) + f1m / ch * w1) + e1m / cw * 0.15;
                s2 = ((d4 / ch * w2 + d3 / cw) + f2m / ch * w1) + e2m / cw * 0.15;
            } else {
                s1 = ((d1 / cw * w2 + d2 / ch) + e1m / cw * w1) + f1m / ch * 0.15;
                s2 = ((d3 / cw * w2 + d4 / ch) + e2m / cw * w1) + f2m / ch * 0.15;
            }
            s3 = max_ss(s1, s2) + 1.0;
        } else if (kind.wrapping_sub(5) as u32) <= 1 {
            let sx = x1 - x0;
            let sy = y1 - y0;
            let len = (sx * sx + sy * sy).sqrt();
            let (g1, g2) = if tol > len {
                (0.0f32, 0.0f32)
            } else {
                ((d3 - d1) / len, (d4 - d2) / len)
            };
            let area = bh * bw;
            let mut t = 0.0f32;
            if kind == 5 {
                s1 = (d1 * d1 + d2 * d2).sqrt() - diag;
                s2 = (d3 * d3 + d4 * d4).sqrt() - diag;
                if !(tol > g1 && tol > g2) {
                    t = -((d1 * g1 + d2 * g2) / (g1 * g1 + g2 * g2));
                }
            } else {
                s1 = d2 * d1 - area;
                s2 = d3 * d4 - area;
                if !(tol > g1) && !(tol > g2) {
                    t = -((d1 * g2 + d2 * g1) / ((g1 + g1) * g2));
                }
            }
            if t > tol {
                if len > t {
                    x0 += sx * t;
                    y0 += t * sy;
                    let dxp = max_ss(c0 + x0, b0) - min_ss(c2 + x0, b2);
                    let dyp = max_ss(c1 + y0, b1) - min_ss(c3 + y0, b3);
                    if kind == 5 {
                        s3 = (dxp * dxp + dyp * dyp).sqrt() - diag;
                    } else {
                        s3 = dxp * dyp - area;
                    }
                } else {
                    s3 = max_ss(s1, s2) + 1.0;
                }
            } else {
                s3 = max_ss(s1, s2) + 1.0;
            }
            if kind == 6 {
                s1 = if s1 > 0.0 { s1.sqrt() } else { 0.0 };
                s2 = if s2 > 0.0 { s2.sqrt() } else { 0.0 };
                s3 = if s3 > 0.0 { s3.sqrt() } else { 0.0 };
            }
        } else {
            // An unknown rule: the nester scores with whatever its registers held; the
            // warning stops the run.
            self.set_i(WARNING, 1);
            s1 = 0.0;
            s2 = 0.0;
            s3 = 0.0;
        }
        let px = self.f(tx);
        let py = self.f(ty);
        let ax = self.f(dx);
        let ay = self.f(dy);
        let dist = |x: f32, y: f32| {
            let u = px - (ax + x);
            let v = py - (ay + y);
            (u * u + v * v).sqrt()
        };
        let r1 = dist(self.f(xs), self.f(ys));
        let r2 = dist(self.f(xs + 4), self.f(ys + 4));
        let r3 = dist(x0, y0);
        let kind = self.i(rule);
        if (kind.wrapping_sub(3) as u32) <= 1 {
            let m = if kind == 3 { cw } else { ch };
            let l = (cw + diag) + ch;
            let cap = l + l;
            let r1 = min_ss(cap, r1);
            let r3 = min_ss(cap, r3);
            let r2 = min_ss(cap, r2);
            s1 = (s1 + (r1 * 0.1) / l) * m;
            s2 = (s2 + (r2 * 0.1) / l) * m;
            s3 = ((r3 * 0.1) / l + s3) * m;
        } else {
            let h = diag * 0.5;
            s1 += (r1 - h) * w1;
            s2 += (r2 - h) * w1;
            s3 += (r3 - h) * w1;
        }
        self.pick_fit(xs, ys, x0, y0, s1, s2, s3, ox, oy, score);
    }

    /// Stores the best of the three scores and its position: the stretch's start, its
    /// end, or the point `x`, `y` between them.
    #[allow(clippy::too_many_arguments)]
    fn pick_fit(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        x: f32,
        y: f32,
        s1: f32,
        s2: f32,
        s3: f32,
        ox: Ptr,
        oy: Ptr,
        score: Ptr,
    ) {
        let (s, px, py) = if s1 > s2 {
            if s2 > s3 {
                (s3, x, y)
            } else {
                (s2, self.f(xs + 4), self.f(ys + 4))
            }
        } else if s1 > s3 {
            (s3, x, y)
        } else {
            (s1, self.f(xs), self.f(ys))
        };
        self.set_f(score, s);
        self.set_f(ox, px);
        self.set_f(oy, py);
    }
}

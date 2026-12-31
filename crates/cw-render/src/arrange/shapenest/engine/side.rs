//! Choosing between two candidate positions of a part against the sheet's filled region.

use super::fit::{max_ss, min_ss};
use super::layout::{SHEET, SHEET_PLACED, START_CORNER};
use super::{Engine, Ptr};

impl Engine {
    /// Compares the part box `part` (four values) at the positions `(*x1, *y1)` and
    /// `(*x2, *y2)` against the region box `region` and keeps the better: its position goes
    /// to `ox`, `oy`, its score to `score`, and its side scores to `sx`, `sy`. `*i` and `*j`
    /// pick the box's x and y sides, `*k` and `*l` the region sides measured from;
    /// `(*qx, *qy)` is the point aimed at and `(*rx, *ry)` its offset, weighed `*wa` against
    /// `*wb`. `*eq` is the tolerance for equal spans and `*tol` the length tolerance;
    /// `*by_x` set scores along x.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn best_of_two(
        &mut self,
        ox: Ptr,
        oy: Ptr,
        score: Ptr,
        x1: Ptr,
        y1: Ptr,
        x2: Ptr,
        y2: Ptr,
        region: Ptr,
        part: Ptr,
        i: Ptr,
        j: Ptr,
        k: Ptr,
        l: Ptr,
        qx: Ptr,
        qy: Ptr,
        rx: Ptr,
        ry: Ptr,
        wa: Ptr,
        wb: Ptr,
        eq: Ptr,
        tol_p: Ptr,
        by_x: Ptr,
        sx: Ptr,
        sy: Ptr,
    ) {
        let sheet = self.i(SHEET) as Ptr;
        let mut lim = [0.0f32; 4];
        if 0 < self.i(SHEET_PLACED + 4 * sheet) {
            for (n, v) in lim.iter_mut().enumerate() {
                *v = self.f(region + 4 * n as Ptr);
            }
        } else {
            let corner = self.i(START_CORNER);
            let y = if corner > 2 {
                self.f(region + 12)
            } else {
                self.f(region + 4)
            };
            lim[1] = y;
            lim[3] = y;
            let x = if corner == 1 || corner == 4 {
                self.f(region)
            } else {
                self.f(region + 8)
            };
            lim[0] = x;
            lim[2] = x;
        }
        let i = self.i(i) as usize;
        let j = self.i(j) as usize;
        let mut h = [0.0f32; 4];
        let mut g = [0.0f32; 4];
        let px = |e: &Self, n: usize| e.f(part + 4 * n as Ptr);
        let a = px(self, i - 1);
        let vx = self.f(x1);
        h[i - 1] = max_ss(a + vx, lim[i - 1]);
        let b = px(self, i + 1);
        h[i + 1] = min_ss(vx + b, lim[i + 1]);
        let c = px(self, j - 1);
        let vy = self.f(y1);
        h[j - 1] = max_ss(vy + c, lim[j - 1]);
        let d = px(self, j + 1);
        h[j + 1] = min_ss(vy + d, lim[j + 1]);
        let vx2 = self.f(x2);
        g[i - 1] = max_ss(vx2 + a, lim[i - 1]);
        g[i + 1] = min_ss(vx2 + b, lim[i + 1]);
        let vy2 = self.f(y2);
        g[j - 1] = max_ss(vy2 + c, lim[j - 1]);
        g[j + 1] = min_ss(vy2 + d, lim[j + 1]);
        let lw = lim[i - 1] - lim[i + 1];
        let lh = lim[j - 1] - lim[j + 1];
        let aw = a - b;
        let ah = c - d;
        let area = aw * ah;
        let wa = self.f(wa);
        let wb = self.f(wb);
        let sum = wa + wb;
        let tol = self.f(tol_p);
        let q1 = self.f(qx);
        let q2 = self.f(qy);
        let (ax1, ax2, ay1, ay2);
        if tol > sum {
            ax1 = q1;
            ax2 = q1;
            ay1 = q2;
            ay2 = q2;
        } else {
            let r3 = self.f(rx);
            let r4 = self.f(ry);
            let m1 = wa * q1;
            ax1 = ((vx + r3) * wb + m1) / sum;
            ax2 = ((r3 + vx2) * wb + m1) / sum;
            let m2 = wa * q2;
            ay1 = ((vy + r4) * wb + m2) / sum;
            ay2 = (wb * (r4 + vy2) + m2) / sum;
        }
        let mut dx1 = h[i - 1] - h[i + 1];
        let dx2 = g[i - 1] - g[i + 1];
        let dy1 = h[j - 1] - h[j + 1];
        let dy2 = g[j - 1] - g[j + 1];
        let keep = |v: f32| if tol > v { 0.0 } else { v };
        let e1 = keep((aw - dx1) + lw);
        let e2 = keep((aw - dx2) + lw);
        let f1 = keep((ah - dy1) + lh);
        let f2 = keep((ah - dy2) + lh);
        let p = e1 * f1;
        let (k1, k1c);
        let mut k2 = 1.0f32;
        let mut second = true;
        if p > area {
            k1 = 1.0f32 * 0.1;
            k1c = 1.0 - k1;
        } else if tol > area {
            k1 = 0.1f32;
            k1c = 0.9f32;
            second = false;
        } else {
            k1 = (p / area) * 0.1;
            k1c = 1.0 - k1;
        }
        if second {
            let p2 = e2 * f2;
            if !(p2 > area) {
                k2 = if tol > area { 1.0 } else { p2 / area };
            }
        }
        let k2 = k2 * 0.1;
        let k2c = 1.0 - k2;
        let q3 = self.f(rx);
        let kk = self.i(k) as usize;
        let near = (q1 - lim[kk - 1]).abs();
        let s23 = ((vx + q3) - q1).abs() - lw;
        let s23 = s23 * k1 + ((ax1 - h[kk - 1]).abs() - near) * k1c;
        self.set_f(sx, s23);
        let alt_x = (((vx2 + q3) - q1).abs() - lw) * k2 + ((ax2 - g[kk - 1]).abs() - near) * k2c;
        let q4 = self.f(ry);
        let q2 = self.f(qy);
        let ll = self.i(l) as usize;
        let near = (q2 - lim[ll - 1]).abs();
        let s24 = (((vy + q4) - q2).abs() - lh) * k1 + ((ay1 - h[ll - 1]).abs() - near) * k1c;
        self.set_f(sy, s24);
        let alt_y = (((vy2 + q4) - q2).abs() - lh) * k2 + ((ay2 - g[ll - 1]).abs() - near) * k2c;
        let take_second;
        if (dx1 - dx2).abs() <= self.f(eq) {
            dx1 = min_ss(dx1, dx2);
            let v2 = self.f(x2);
            let v1 = self.f(x1);
            take_second = if self.f(tol_p) > (v2 - v1).abs() {
                self.f(sy) > alt_y
            } else {
                self.f(sx) > alt_x
            };
        } else {
            take_second = !(dx2 > dx1);
            if take_second {
                dx1 = dx2;
            }
        }
        let dy = if take_second {
            self.set_f(sy, alt_y);
            self.set_f(sx, alt_x);
            let v = self.f(x2);
            self.set_f(ox, v);
            let v = self.f(y2);
            self.set_f(oy, v);
            dy2
        } else {
            let v = self.f(x1);
            self.set_f(ox, v);
            let v = self.f(y1);
            self.set_f(oy, v);
            dy1
        };
        let v = if self.i(by_x) != 0 {
            (((dx1 - lw) / aw + ((dy - lh) * 0.2) / ah)
                - ((0.5 * self.f(sy) + self.f(sx)) * 0.1) / (0.5 * ah + aw))
                * aw
        } else {
            ((((dx1 - lw) * 0.2) / aw + (dy - lh) / ah)
                - ((0.5 * self.f(sx) + self.f(sy)) * 0.1) / (0.5 * aw + ah))
                * ah
        };
        self.set_f(score, v);
    }
}

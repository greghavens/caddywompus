//! The best position for a part against one stretch of the filled region's outline.

use super::fit::max_ss;
use super::layout::{CONSTS, FIT_STRICT, WARNING};
use super::{Engine, Ptr};

impl Engine {
    /// Tries the part box `part` against the stretch `xs`, `ys` (a segment, or an arc of
    /// three points when `*arc` is set) on the free box `free`, by the slide direction
    /// `*dir` (1 along x, 2 along y, 3 and up by the box-fit rules), and keeps the result
    /// in `best` (score), `bx`, `by` (position) and `sx`, `sy` (side scores) when it beats
    /// them. `(*tx, *ty)` is the point aimed at, `(*rx, *ry)` its offset and `*wa`, `*wb`
    /// their weights; `*fine` set uses the plain length tolerance instead of one scaled by
    /// the part's size; `*corner` is the start corner.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn best_on_segment(
        &mut self,
        free: Ptr,
        tx: Ptr,
        ty: Ptr,
        part: Ptr,
        rx: Ptr,
        ry: Ptr,
        wa: Ptr,
        wb: Ptr,
        bx: Ptr,
        by: Ptr,
        best: Ptr,
        sx: Ptr,
        sy: Ptr,
        dir: Ptr,
        xs: Ptr,
        ys: Ptr,
        arc: Ptr,
        fine: Ptr,
        corner: Ptr,
    ) {
        let mark = self.mark();
        let m = self.int(if self.i(arc) == 0 { 2 } else { 3 });
        let k = (self.i(m) - 1) as Ptr;
        let dx = self.real(self.f(xs + 4 * k) - self.f(xs));
        let dy = self.real(self.f(ys + 4 * k) - self.f(ys));
        let unit = self.f(CONSTS + 36);
        let t = if self.i(fine) == 0 {
            let w = self.f(part) - self.f(part + 8);
            let h = self.f(part + 4) - self.f(part + 12);
            max_ss(w, h) * unit * 10.0
        } else {
            unit
        };
        let tol = self.real(t);
        let adx = self.f(dx).abs();
        let ady = self.f(dy).abs();
        let flat_x = t >= adx;
        let mode = self.i(dir);
        let along_x = self.int(i32::from(mode == 1));
        let along_y = self.int(i32::from(mode == 2));
        let c1 = self.alloc(4);
        let c2 = self.alloc(4);
        self.corner_next(corner, c1, c2);
        let score = self.alloc(4);
        let ox = self.alloc(4);
        let oy = self.alloc(4);
        let s1 = self.alloc(4);
        let s2 = self.alloc(4);
        let one = self.int(1);
        let two = self.int(2);
        let strict = |e: &Self| e.i(FIT_STRICT) != 0;
        enum Go {
            AlongX,
            AlongY,
            Boxes,
            Warn,
        }
        let dispatch = |e: &Self, mode: i32| -> Go {
            if mode == 2 {
                if strict(e) { Go::Boxes } else { Go::AlongY }
            } else if mode == 1 {
                if t >= adx {
                    if strict(e) { Go::Boxes } else { Go::AlongY }
                } else if strict(e) {
                    Go::Boxes
                } else {
                    Go::Warn
                }
            } else if mode > 2 || strict(e) {
                Go::Boxes
            } else {
                Go::Warn
            }
        };
        let go = if (!flat_x && mode == 1) || (t >= ady && mode == 2) {
            if strict(self) {
                dispatch(self, self.i(dir))
            } else {
                Go::AlongX
            }
        } else {
            dispatch(self, self.i(dir))
        };
        match go {
            Go::AlongX => self.best_on_stretch(
                xs,
                ys,
                dx,
                dy,
                arc,
                m,
                free,
                part,
                one,
                [
                    two,
                    c1,
                    c2,
                    tx,
                    ty,
                    rx,
                    ry,
                    wa,
                    wb,
                    tol,
                    CONSTS + 36,
                    along_x,
                ],
                score,
                ox,
                oy,
                s1,
                s2,
            ),
            Go::AlongY => self.best_on_stretch(
                ys,
                xs,
                dy,
                dx,
                arc,
                m,
                free,
                part,
                two,
                [
                    one,
                    c2,
                    c1,
                    ty,
                    tx,
                    ry,
                    rx,
                    wa,
                    wb,
                    tol,
                    CONSTS + 36,
                    along_y,
                ],
                score,
                oy,
                ox,
                s2,
                s1,
            ),
            Go::Warn => {
                self.set_i(WARNING, 1);
                self.set_f(score, 1e12);
            }
            Go::Boxes => {
                if self.i(arc) != 0 {
                    self.release(mark);
                    return;
                }
                let px = self.alloc(4 * 28);
                let py = self.alloc(4 * 28);
                let cnt = self.alloc(4);
                self.chop_segment(xs, ys, arc, part, free, px, py, cnt);
                let n = self.i(cnt);
                if n > 1 {
                    for q in 0..(n - 1) as Ptr {
                        self.score_fit(
                            px + 4 * q,
                            py + 4 * q,
                            free,
                            tx,
                            ty,
                            part,
                            rx,
                            ry,
                            ox,
                            oy,
                            score,
                            dir,
                        );
                        let s = self.f(score);
                        if self.f(best) > s {
                            self.set_f(best, s);
                            let v = self.f(ox);
                            self.set_f(bx, v);
                            let v = self.f(oy);
                            self.set_f(by, v);
                        }
                    }
                }
            }
        }
        if self.i(dir) <= 2 {
            self.keep_better(
                best, bx, by, sx, sy, score, ox, oy, s1, s2, tol, adx, ady, along_x, along_y,
            );
        }
        self.release(mark);
    }

    /// Takes the candidate (`score`, `ox`, `oy`, `s1`, `s2`) over the best so far when its
    /// score is lower, or, when the scores tie, when its side score along the slide is.
    #[allow(clippy::too_many_arguments)]
    fn keep_better(
        &mut self,
        best: Ptr,
        bx: Ptr,
        by: Ptr,
        sx: Ptr,
        sy: Ptr,
        score: Ptr,
        ox: Ptr,
        oy: Ptr,
        s1: Ptr,
        s2: Ptr,
        tol: Ptr,
        adx: f32,
        ady: f32,
        along_x: Ptr,
        along_y: Ptr,
    ) {
        let t = self.f(tol);
        let same = |e: &Self, a: Ptr, b: Ptr| (e.f(a) - e.f(b)).abs() <= e.f(tol);
        let take = if !same(self, best, score) {
            self.f(best) > self.f(score)
        } else {
            #[derive(PartialEq)]
            enum At {
                X,
                Y,
                Y2,
            }
            let at = if self.i(along_x) == 0 {
                if self.i(along_y) == 0 {
                    return;
                }
                At::Y2
            } else if t >= adx {
                if self.i(along_y) != 0 { At::Y2 } else { At::Y }
            } else {
                At::X
            };
            let at = if at == At::Y2 {
                if t >= ady { At::X } else { At::Y }
            } else {
                at
            };
            match at {
                At::X => {
                    if same(self, bx, ox) && self.f(sy) > self.f(s2) {
                        true
                    } else if same(self, bx, ox) {
                        false
                    } else {
                        self.f(sx) > self.f(s1)
                    }
                }
                _ => {
                    if same(self, by, oy) && self.f(sx) > self.f(s1) {
                        true
                    } else if same(self, by, oy) {
                        false
                    } else {
                        self.f(sy) > self.f(s2)
                    }
                }
            }
        };
        if take {
            let v = self.f(score);
            self.set_f(best, v);
            let v = self.f(ox);
            self.set_f(bx, v);
            let v = self.f(oy);
            self.set_f(by, v);
            let v = self.f(s2);
            self.set_f(sy, v);
            let v = self.f(s1);
            self.set_f(sx, v);
        }
    }
}

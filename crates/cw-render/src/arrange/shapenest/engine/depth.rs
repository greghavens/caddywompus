//! Nesting depths of the shapes of two stores' groups: which outline lies inside which.

use super::layout::{CONSTS, REGION_HEAD};
use super::region::{group_first, group_last};
use super::{Engine, Ptr};

/// The place of `v` among the first `n` entries of the `i16` list at `list` (from 1), or
/// `n + 1` when it is not there.
pub(crate) fn list_place(e: &Engine, v: i16, list: Ptr, n: i32) -> i32 {
    for k in 1..=n {
        if v == e.h(list + 2 * (k as Ptr - 1)) {
            return k;
        }
    }
    n + 1
}

/// One store's side of [`Engine::shape_depths`]: its window points, shape page fields and
/// store number.
pub(crate) struct DepthSide {
    /// Window x, y and kind of the points.
    pub(crate) xs: Ptr,
    pub(crate) ys: Ptr,
    pub(crate) kinds: Ptr,
    /// Shape page: area, box, depth, first point, first point's x and y.
    pub(crate) area: Ptr,
    pub(crate) bx: Ptr,
    pub(crate) depth: Ptr,
    pub(crate) first: Ptr,
    pub(crate) fx: Ptr,
    pub(crate) fy: Ptr,
    /// The store (`i32`).
    pub(crate) b: Ptr,
}

impl Engine {
    /// Works out the depths (`i16`, on each shape page) of the shapes of group `*g` in
    /// store `one` once the same group of store `two` is merged into it. First the
    /// shapes of `one` are renumbered: a shape whose area is below the tolerance gets
    /// depth -1 and drops out, a chain of parents through such shapes is followed to a
    /// real one (or to none, depth 0), and the remaining depths shift past the group of
    /// `two`. Then, depth by depth from 0 (a stack of depths still to visit at `stack`),
    /// every pair of shapes at the depth being visited is tested: a shape of `two`
    /// inside one of `one` takes that shape's new number, a shape of `one` inside one
    /// of `two` takes that one's number, and each new depth is stacked once. `depths`,
    /// `order` (`i16`) and `areas` (`f32`) are scratch by shape of the group, `list`
    /// scratch for the inside tests.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn shape_depths(
        &mut self,
        one: &DepthSide,
        two: &DepthSide,
        g: Ptr,
        list: Ptr,
        stack: Ptr,
        depths: Ptr,
        order: Ptr,
        areas: Ptr,
    ) {
        let gv = self.i(g);
        let b1 = self.i(one.b);
        let b2 = self.i(two.b);
        let first1 = self.i(group_first(b1, gv));
        let last1 = self.i(group_last(b1, gv));
        let first2 = self.i(group_first(b2, gv));
        let last2 = self.i(group_last(b2, gv));
        let span = ((last2 as i16).wrapping_sub(first2 as i16)).wrapping_add(1);
        let tol = self.f(CONSTS + 0x24);
        let mark = self.mark();
        let s = self.alloc(4);
        let slot = self.alloc(4);
        let t = self.alloc(4);
        let slot2 = self.alloc(4);
        let np1 = self.alloc(4);
        let np2 = self.alloc(4);
        if first1 <= last1 {
            let mut n: Ptr = 0;
            self.set_i(s, first1);
            loop {
                self.shape_slot(s, slot, one.b);
                let sl = self.i(slot) as Ptr - 1;
                let v = self.h(one.depth + 2 * sl);
                self.set_h(depths + 2 * n, v);
                let v = self.i(one.area + 4 * sl);
                self.set_i(areas + 4 * n, v);
                n += 1;
                let v = self.i(s) + 1;
                self.set_i(s, v);
                if v > last1 {
                    break;
                }
            }
            let small = |e: &Self, k: Ptr| tol > e.f(areas + 4 * k).abs();
            let mut dropped: i32 = 0;
            for i in 1..=n {
                let at = depths + 2 * (i - 1);
                let mut sv = self.h(at);
                while 0 < sv && small(self, sv as Ptr - 1) {
                    if Ptr::from(sv) == i {
                        self.set_h(at, 0);
                        break;
                    }
                    sv = self.h(depths + 2 * (sv as Ptr - 1));
                    self.set_h(at, sv);
                }
                if small(self, i - 1) {
                    dropped += 1;
                }
                self.set_h(order + 2 * (i - 1), (i as i32 - dropped) as i16);
            }
            self.set_i(s, first1);
            let mut k: Ptr = 0;
            loop {
                self.shape_slot(s, slot, one.b);
                let at = one.depth + 2 * (self.i(slot) as Ptr - 1);
                if tol > self.f(areas + 4 * k).abs() {
                    self.set_h(at, -1);
                } else {
                    let d = self.h(depths + 2 * k);
                    if d <= 0 {
                        self.set_h(at, d);
                    } else {
                        let v = span.wrapping_add(self.h(order + 2 * (d as Ptr - 1)));
                        self.set_h(at, v);
                    }
                }
                self.set_i(REGION_HEAD + 0x3cc + 4 * self.i(one.b) as Ptr, 1);
                k += 1;
                let v = self.i(s) + 1;
                self.set_i(s, v);
                if v > last1 {
                    break;
                }
            }
        }
        self.set_h(stack, 0);
        let mut count: i32 = 1;
        while 0 < count {
            let depth = self.h(stack + 2 * (count as Ptr - 1));
            count -= 1;
            self.set_i(s, first1);
            while self.i(s) <= last1 {
                self.shape_slot(s, slot, one.b);
                let sl1 = self.i(slot) as Ptr;
                let d1 = one.depth + 2 * (sl1 - 1);
                if self.h(d1) == depth {
                    self.set_i(t, first2);
                    while self.i(t) <= last2 {
                        self.shape_slot(t, slot2, two.b);
                        let sl2 = self.i(slot2) as Ptr;
                        let d2 = two.depth + 2 * (sl2 - 1);
                        if self.h(d2) == depth {
                            let p1 = self.h(one.first + 2 * (sl1 - 1));
                            let v = i32::from(self.h(one.first + 2 * sl1)) - i32::from(p1);
                            self.set_i(np1, v);
                            let q1 = p1 as Ptr - 1;
                            let a1 = one.area + 4 * (sl1 - 1);
                            let x1 = one.bx + 16 * (sl1 - 1);
                            let a2 = two.area + 4 * (sl2 - 1);
                            let x2 = two.bx + 16 * (sl2 - 1);
                            let inner = self.holds(
                                one.xs + 4 * q1,
                                one.ys + 4 * q1,
                                one.kinds + 2 * q1,
                                np1,
                                a1,
                                x1,
                                two.fx + 4 * (sl2 - 1),
                                two.fy + 4 * (sl2 - 1),
                                a2,
                                x2,
                                list,
                            );
                            if inner {
                                let k = (self.i(s) - first1) as Ptr;
                                let v = span.wrapping_add(self.h(order + 2 * k));
                                self.set_h(d2, v);
                                self.set_i(REGION_HEAD + 0x3cc + 4 * self.i(two.b) as Ptr, 1);
                                let v = self.h(d2);
                                if count < list_place(self, v, stack, count) {
                                    count += 1;
                                    self.set_h(stack + 2 * (count as Ptr - 1), v);
                                }
                            } else {
                                let p2 = self.h(two.first + 2 * (sl2 - 1));
                                let v = i32::from(self.h(two.first + 2 * sl2)) - i32::from(p2);
                                self.set_i(np2, v);
                                let q2 = p2 as Ptr - 1;
                                let outer = self.holds(
                                    two.xs + 4 * q2,
                                    two.ys + 4 * q2,
                                    two.kinds + 2 * q2,
                                    np2,
                                    a2,
                                    x2,
                                    one.fx + 4 * (sl1 - 1),
                                    one.fy + 4 * (sl1 - 1),
                                    a1,
                                    x1,
                                    list,
                                );
                                if outer {
                                    let v = (self.i(t) as i16)
                                        .wrapping_add(1)
                                        .wrapping_sub(first2 as i16);
                                    self.set_h(d1, v);
                                    self.set_i(REGION_HEAD + 0x3cc + 4 * self.i(one.b) as Ptr, 1);
                                    if count < list_place(self, v, stack, count) {
                                        count += 1;
                                        self.set_h(stack + 2 * (count as Ptr - 1), v);
                                    }
                                    break;
                                }
                            }
                        }
                        let v = self.i(t) + 1;
                        self.set_i(t, v);
                    }
                }
                let v = self.i(s) + 1;
                self.set_i(s, v);
            }
        }
        self.release(mark);
    }

    /// Settles the depths (`i16` at `depth`, by shape page slot) of group `*g` of store
    /// `*b` after a merge, the areas at `area`. Starting from depth 0 at level `*level`,
    /// each shape inside one being visited gets that one's level plus one when its area
    /// is positive and minus one otherwise; tiny shapes, and with `*flag` set any shape
    /// below the top, get -2. Shapes whose level does not suit the sign of their area
    /// (a positive outline must sit at level 1, a hole at level 0) are dropped: they get
    /// depth -1 and the others are renumbered past them, their parents followed past any
    /// dropped one. `levels`, `depths` (`i16`), `list` (`i16`) and `areas` (`f32`) are
    /// scratch by shape of the group.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn drop_bad_shapes(
        &mut self,
        b: Ptr,
        g: Ptr,
        area: Ptr,
        depth: Ptr,
        levels: Ptr,
        depths: Ptr,
        list: Ptr,
        areas: Ptr,
        flag: Ptr,
        level: Ptr,
    ) {
        let mut lev = self.i(level);
        let bv = self.i(b);
        let gv = self.i(g);
        let first = self.i(group_first(bv, gv));
        let last = self.i(group_last(bv, gv));
        let tol = self.f(CONSTS + 0x24);
        let mark = self.mark();
        let s = self.alloc(4);
        let slot = self.alloc(4);
        let count = self.alloc(4);
        let mut n: i16 = 0;
        if first <= last {
            self.set_i(s, first);
            loop {
                n = n.wrapping_add(1);
                self.shape_slot(s, slot, b);
                let sl = self.i(slot) as Ptr - 1;
                let at = Ptr::from(n) - 1;
                let v = self.h(depth + 2 * sl);
                self.set_h(depths + 2 * at, v);
                let v = self.i(area + 4 * sl);
                self.set_i(areas + 4 * at, v);
                let v = self.i(s) + 1;
                self.set_i(s, v);
                if last < v {
                    break;
                }
            }
        }
        let total = i32::from(n);
        let mut top: i32 = 1;
        let mut d: i32 = 0;
        loop {
            if 0 < total {
                let up = lev.wrapping_add(1);
                let down = lev.wrapping_sub(1);
                for i in 1..=total {
                    let ip = i as Ptr - 1;
                    if i32::from(self.h(depths + 2 * ip)) != d {
                        continue;
                    }
                    self.set_h(list + 2 * (top as Ptr - 1), i as i16);
                    top += 1;
                    let v = if self.i(flag) != 0 && d != 0 {
                        -2
                    } else {
                        let a = self.f(areas + 4 * ip);
                        if tol > a.abs() {
                            -2
                        } else if a > 0.0 {
                            up
                        } else {
                            down
                        }
                    };
                    self.set_h(levels + 2 * ip, v as i16);
                }
            }
            top -= 1;
            if top < 1 {
                break;
            }
            d = i32::from(self.h(list + 2 * (top as Ptr - 1)));
            lev = i32::from(self.h(levels + 2 * (d as Ptr - 1)));
        }
        self.set_i(count, top);
        if 0 < total {
            let mut dropped: i32 = 0;
            let mut any = false;
            let mut c = top;
            for i in 1..=total {
                let ip = i as Ptr - 1;
                let a = self.f(areas + 4 * ip);
                let lv = self.h(levels + 2 * ip);
                let bad = (0.0 > a) == (lv != 0) || (a >= 0.0) == (lv != 1);
                if bad {
                    self.set_h(list + 2 * c as Ptr, i as i16);
                    dropped += 1;
                    c += 1;
                    any = true;
                }
                self.set_h(levels + 2 * ip, (i - dropped) as i16);
            }
            if any {
                self.set_i(count, c);
            }
            for i in 1..=total {
                let at = depths + 2 * (i as Ptr - 1);
                loop {
                    let v = self.h(at);
                    let n = self.i(count);
                    if list_place(self, v, list, n) > n {
                        break;
                    }
                    let up = self.h(depths + 2 * (v as Ptr - 1));
                    self.set_h(at, up);
                }
            }
        }
        if first <= last {
            let mut k: i16 = 0;
            self.set_i(s, first);
            loop {
                k = k.wrapping_add(1);
                self.shape_slot(s, slot, b);
                let at = depth + 2 * (self.i(slot) as Ptr - 1);
                let n = self.i(count);
                if list_place(self, k, list, n) > n {
                    let dv = self.h(depths + 2 * (Ptr::from(k) - 1));
                    if dv <= 0 {
                        self.set_h(at, dv);
                    } else {
                        let v = self.h(levels + 2 * (dv as Ptr - 1));
                        self.set_h(at, v);
                    }
                } else {
                    self.set_h(at, -1);
                }
                self.set_i(REGION_HEAD + 0x3cc + 4 * self.i(b) as Ptr, 1);
                let v = self.i(s) + 1;
                self.set_i(s, v);
                if last < v {
                    break;
                }
            }
        }
        self.release(mark);
    }

    /// Settles which shapes of group `*g` of store `*b` lie inside which: a shape lying
    /// inside another of the same depth (`i16` at `depth`, by shape page slot) takes the
    /// place of that other in the group (from 1) as its depth. The outlines are `xs`,
    /// `ys`, `kinds` from `starts` (`i16`, by slot, the next slot's start ending them),
    /// with areas `area` (`f32`), boxes `boxes` (four `f32`) and first points `fx`, `fy`
    /// (`f32`) by slot; `list` is scratch for [`Self::holds`].
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn contain_depths(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        area: Ptr,
        boxes: Ptr,
        depth: Ptr,
        starts: Ptr,
        fx: Ptr,
        fy: Ptr,
        list: Ptr,
        g: Ptr,
        b: Ptr,
    ) {
        let bv = self.i(b);
        let gv = self.i(g);
        let first = self.i(group_first(bv, gv));
        let last = self.i(group_last(bv, gv));
        let mark = self.mark();
        let s = self.alloc(4);
        let t = self.alloc(4);
        let slot = self.alloc(4);
        let n = self.alloc(4);
        let a = self.alloc(4);
        let bx = self.alloc(16);
        for sv in first..=last {
            self.set_i(s, sv);
            self.shape_slot(s, slot, b);
            let at = self.i(slot) as Ptr - 1;
            let v = self.i(area + 4 * at);
            self.set_i(a, v);
            for k in 0..4 {
                let v = self.i(boxes + 16 * at + 4 * k);
                self.set_i(bx + 4 * k, v);
            }
            let st = self.h(starts + 2 * at);
            self.set_i(n, i32::from(self.h(starts + 2 * (at + 1))) - i32::from(st));
            let d = self.h(depth + 2 * at);
            let from = Ptr::from(st) - 1;
            for tv in first..=last {
                self.set_i(t, tv);
                self.shape_slot(t, slot, b);
                if tv == sv {
                    continue;
                }
                let other = self.i(slot) as Ptr - 1;
                if self.h(depth + 2 * other) != d {
                    continue;
                }
                if self.holds(
                    xs + 4 * from,
                    ys + 4 * from,
                    kinds + 2 * from,
                    n,
                    a,
                    bx,
                    fx + 4 * other,
                    fy + 4 * other,
                    area + 4 * other,
                    boxes + 16 * other,
                    list,
                ) {
                    self.set_h(depth + 2 * other, (sv + 1 - first) as i16);
                    self.set_i(REGION_HEAD + 0x3cc + 4 * self.i(b) as Ptr, 1);
                }
            }
        }
        self.release(mark);
    }
}

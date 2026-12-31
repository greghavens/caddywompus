//! Nesting depths of the shapes of two stores' groups: which outline lies inside which.

use super::layout::{CONSTS, REGION_HEAD};
use super::region::{group_first, group_last};
use super::{Engine, Ptr};

/// The place of `v` among the first `n` entries of the `i16` list at `list` (from 1), or
/// `n + 1` when it is not there.
fn list_place(e: &Engine, v: i16, list: Ptr, n: i32) -> i32 {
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
}

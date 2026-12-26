//! The faceter's working mesh in parameter space: a set of half-edges ("uses"), each
//! starting at a point of the face, with the next use around its loop or triangle and
//! its mate on the other side of the same edge.
//!
//! Uses are kept in creation order; the face's loops are rebuilt by walking them in that
//! order, so the order is part of the result.

use cw_math::{Point2, Point3};

/// Index of a use in its set.
pub type UseId = usize;

/// The low bits of a use's flag word: its creation number.
pub const INDEX_MASK: u32 = 0x7ffff;
/// Marks a use already reached by a ring walk.
pub const VISITED: u32 = 0x80000;
/// A use that starts at a vertex of the face.
pub const AT_VERTEX: u32 = 0x100000;
/// A use on the outside of the face's boundary (the mate side of a boundary edge).
pub const OUTSIDE: u32 = 0x200000;
/// A use whose edge lies on the parameter box (a box or seam edge the faceter added).
pub const ON_BOX: u32 = 0x400000;
/// Copied to new uses like [`ON_BOX`].
pub const BIT23: u32 = 0x800000;
/// A use on a seam edge whose partner runs in the same loop.
pub const SEAM_SIDE: u32 = 0x1000000;
/// Copied to new uses like [`ON_BOX`].
pub const BIT25: u32 = 0x2000000;
/// The kernel's scratch mark: a use already reached by a vertex walk, or an edge waiting
/// in a queue. Passes that use it clear it on the live uses first.
pub const MARK: u32 = 0x4000000;
/// A use that starts at a singular point of the surface (a pole).
pub const SINGULAR: u32 = 0x20000000;
/// A deleted use.
pub const DELETED: u32 = 0x40000000;
/// A use on a seam of a swept surface.
pub const SWEEP_SEAM: u32 = 0x80000000;

/// What a use is tied to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Link {
    /// Nothing.
    #[default]
    None,
    /// A coedge of the face (index in the face's coedge order).
    Coedge(usize),
    /// A point of an edge's polyline: the edge's index and the point's index.
    EdgePoint(usize, usize),
}

/// One half-edge.
#[derive(Clone, Debug)]
pub struct Use {
    /// The next use around its loop or triangle.
    pub next: UseId,
    /// The use on the other side of the same edge.
    pub mate: UseId,
    /// Its start in parameter space (on the outside of an edge: 0 and the edge parameter).
    pub uv: Point2,
    /// Whether the position must be recomputed from the parameters.
    pub position_stale: bool,
    /// A second state byte, cleared with the first.
    pub state2: bool,
    /// Its start in model space.
    pub position: Point3,
    /// The flag word: creation number and the flags above.
    pub flags: u32,
    /// What it is tied to.
    pub link: Link,
}

impl Use {
    /// Whether all of `bits` are set.
    pub fn has(&self, bits: u32) -> bool {
        self.flags & bits == bits
    }

    /// Sets parameters and marks the position stale (the kernel writes the two state
    /// bytes as one short of 1).
    pub fn set_uv(&mut self, uv: Point2) {
        self.uv = uv;
        self.position_stale = true;
        self.state2 = false;
    }
}

/// The working mesh of one face.
#[derive(Clone, Debug, Default)]
pub struct UseSet {
    /// Every use, in creation order.
    pub uses: Vec<Use>,
    /// Uses that start at vertices, in the order recorded.
    pub vertex_uses: Vec<UseId>,
    /// Whether model positions are kept up to date through the flips: set once the
    /// edges with no model length have been flagged (see
    /// [`mark_short_edges`](super::degenerate::mark_short_edges)). A flip then takes each
    /// moved use's position from another use of its new vertex
    /// ([`refresh_from_vertex`](super::degenerate::refresh_from_vertex)).
    pub positions_kept: bool,
}

impl UseSet {
    /// A new use, its own next and mate, at the origin.
    pub fn new_use(&mut self) -> UseId {
        let id = self.uses.len();
        self.uses.push(Use {
            next: id,
            mate: id,
            uv: Point2::new(0.0, 0.0),
            position_stale: true,
            state2: false,
            position: Point3::new(0.0, 0.0, 0.0),
            flags: (id as u32) & INDEX_MASK,
            link: Link::None,
        });
        id
    }

    /// The use with this id.
    pub fn get(&self, id: UseId) -> &Use {
        &self.uses[id]
    }

    /// The use with this id, to change.
    pub fn get_mut(&mut self, id: UseId) -> &mut Use {
        &mut self.uses[id]
    }

    /// Sets or clears `bits` on a use.
    pub fn set_flag(&mut self, id: UseId, bits: u32, on: bool) {
        let f = &mut self.uses[id].flags;
        if on {
            *f |= bits;
        } else {
            *f &= !bits;
        }
    }

    /// Adds an edge after `cur` in its ring: a new use `a` follows `cur`, and its mate
    /// `b` is spliced into the mate ring. With no current use, starts a new two-sided
    /// ring. Returns `(a, b)` and makes `a` current.
    pub fn add_edge(&mut self, cur: &mut Option<UseId>) -> (UseId, UseId) {
        let a = self.new_use();
        let b = self.new_use();
        match *cur {
            None => {
                self.uses[a].next = a;
                self.uses[b].next = b;
                self.uses[a].mate = b;
                self.uses[b].mate = a;
                *cur = Some(a);
                self.set_flag(a, OUTSIDE, false);
                self.set_flag(b, OUTSIDE, true);
            }
            Some(c) => {
                let old = self.uses[c].next;
                let side = self.uses[old].mate;
                let after = self.uses[side].next;
                let c_link = self.uses[c].link;
                if c_link != Link::None && self.uses[old].link == c_link {
                    self.uses[a].link = c_link;
                }
                let s_link = self.uses[side].link;
                if s_link != Link::None && self.uses[after].link == s_link {
                    self.uses[b].link = s_link;
                }
                self.uses[c].next = a;
                self.uses[a].next = old;
                self.uses[a].mate = b;
                self.uses[side].next = b;
                self.uses[b].next = after;
                self.uses[b].mate = a;
                let fc = self.uses[c].flags;
                let fo = self.uses[old].flags;
                let fs = self.uses[side].flags;
                let fa = self.uses[after].flags;
                let sing =
                    |x: u32, y: u32| x & ON_BOX != 0 && x & SINGULAR != 0 && y & SINGULAR != 0;
                if sing(fc, fo) || sing(fs, fa) {
                    self.uses[a].flags |= SINGULAR;
                    self.uses[b].flags |= SINGULAR;
                }
                const COPIED: u32 = OUTSIDE | BIT25 | ON_BOX | BIT23 | SEAM_SIDE | SWEEP_SEAM;
                let ua = &mut self.uses[a].flags;
                *ua = (*ua & !COPIED) | (fc & COPIED);
                let ub = &mut self.uses[b].flags;
                *ub = (*ub & !COPIED) | (fs & COPIED);
            }
        }
        (a, b)
    }

    /// The use before `u` around its loop.
    pub fn prev(&self, u: UseId) -> UseId {
        self.uses[self.uses[self.uses[u].mate].next].mate
    }

    /// The kernel's copy of a point onto a use: the parameters, the outside and singular
    /// flags, the link when the source has one, and the sweep-seam flag; the position goes
    /// stale.
    pub fn copy_point(&mut self, to: UseId, from: UseId) {
        let src = self.uses[from].clone();
        let d = &mut self.uses[to];
        d.uv = src.uv;
        d.flags = (d.flags & !OUTSIDE) | (src.flags & OUTSIDE);
        if src.link != Link::None {
            d.link = src.link;
        }
        d.flags = (d.flags & !SINGULAR) | (src.flags & SINGULAR);
        d.flags = (d.flags & !SWEEP_SEAM) | (src.flags & SWEEP_SEAM);
        d.position_stale = true;
        d.state2 = false;
    }

    /// Records a vertex use (only uses flagged [`AT_VERTEX`] are recorded).
    pub fn record_vertex(&mut self, id: UseId) -> bool {
        if self.uses[id].flags & AT_VERTEX == 0 {
            return false;
        }
        self.vertex_uses.push(id);
        true
    }

    /// Records an outside use with nothing tied to it whose mate is off the box (a split
    /// on the outside the grid must reach). Returns whether it was recorded.
    pub fn record_outside(&mut self, id: UseId) -> bool {
        let u = &self.uses[id];
        if u.flags & OUTSIDE == 0 || u.link != Link::None || self.uses[u.mate].flags & ON_BOX != 0 {
            return false;
        }
        self.vertex_uses.push(id);
        true
    }

    /// How many uses are in use (made and not deleted).
    pub fn live_count(&self) -> usize {
        self.uses.iter().filter(|u| u.flags & DELETED == 0).count()
    }

    /// The uses of the ring starting at `start`.
    pub fn ring(&self, start: UseId) -> Vec<UseId> {
        let mut out = vec![start];
        let mut v = self.uses[start].next;
        while v != start {
            out.push(v);
            v = self.uses[v].next;
        }
        out
    }

    /// Rebuilds the face's loops: one use of every inside ring, in creation order.
    pub fn loops(&mut self) -> Vec<UseId> {
        for u in &mut self.uses {
            if u.flags & DELETED == 0 {
                u.flags &= !VISITED;
            }
        }
        let mut out = Vec::new();
        for id in 0..self.uses.len() {
            let f = self.uses[id].flags;
            if f & DELETED != 0 || f & VISITED != 0 {
                continue;
            }
            for r in self.ring(id) {
                self.uses[r].flags |= VISITED;
            }
            if f & OUTSIDE == 0 {
                out.push(id);
            }
        }
        out
    }

    /// The signed area the loops enclose in parameter space.
    pub fn area(&self, loops: &[UseId]) -> f64 {
        let mut total = 0.0;
        for &l in loops {
            let mut a = 0.0;
            let mut p = l;
            loop {
                let q = self.uses[p].next;
                a -= (self.uses[q].uv.y + self.uses[p].uv.y)
                    * (self.uses[q].uv.x - self.uses[p].uv.x);
                p = q;
                if q == l {
                    break;
                }
            }
            total += a * 0.5;
        }
        total
    }

    /// Whether every use of every loop lies on the box.
    pub fn all_on_box(&self, loops: &[UseId]) -> bool {
        loops.iter().all(|&l| {
            self.ring(l)
                .into_iter()
                .all(|v| self.uses[v].flags & ON_BOX != 0)
        })
    }

    /// The parameter box of the loops; `None` when they hold no use.
    pub fn uv_box(&self, loops: &[UseId]) -> Option<(f64, f64, f64, f64)> {
        let mut b: Option<(f64, f64, f64, f64)> = None;
        for &l in loops {
            for v in self.ring(l) {
                let (u, w) = (self.uses[v].uv.x, self.uses[v].uv.y);
                b = Some(match b {
                    None => (u, w, u, w),
                    Some((u0, v0, u1, v1)) => (
                        if u < u0 { u } else { u0 },
                        if w < v0 { w } else { v0 },
                        if u1 < u { u } else { u1 },
                        if v1 < w { w } else { v1 },
                    ),
                });
            }
        }
        b
    }
}

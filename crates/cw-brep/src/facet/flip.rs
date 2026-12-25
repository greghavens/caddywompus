//! Flipping a triangulated face's diagonals the way the kernel's faceter does: every
//! inside edge between two triangles is stacked, then taken off the stack (last in,
//! first out) and flipped when the other diagonal of its two triangles gives them a
//! better worst aspect ratio, measured in the face's square-cell parameters, by more than
//! the normal resolution. A flip stacks the four outer edges again. Edges on the box, on
//! a seam or on the outside are never flipped, nor, when the grid is kept, grid-line edges.

use super::boundary::RESNOR;
use super::degenerate::{PositionFn, mark_short_edges};
use super::mesh::{BIT23, BIT25, DELETED, MARK, OUTSIDE, SEAM_SIDE, UseId, UseSet};
use super::seam::splice;

/// Flags that keep an edge from flipping.
const FIXED: u32 = SEAM_SIDE | BIT23 | OUTSIDE;

/// The aspect-ratio normaliser: the ratio of an equilateral triangle.
const EQUILATERAL: f64 = 0.288675134;

/// The worst aspect ratio of the two triangles on each diagonal of the quadrilateral
/// `p1`, `p2`, `p3`, `p4`: first with the diagonal `p1`–`p3`, then with `p2`–`p4`. Each
/// triangle's ratio is twice its area over the sum of its squared sides, 0 when that sum
/// is below the normal resolution, divided by the equilateral ratio.
#[must_use]
pub fn aspect_ratios(p1: (f64, f64), p2: (f64, f64), p3: (f64, f64), p4: (f64, f64)) -> (f64, f64) {
    let (d1, d2) = p1;
    let (d18, d3) = p2;
    let (d4, d5) = p4;
    let (d6, d7) = p3;
    let d8 = d1 - d4;
    let d9 = d18 - d1;
    let d10 = d3 - d2;
    let d12 = d2 - d5;
    let d19 = d5 - d7;
    let d13 = d4 - d6;
    let e1 = d6 - d1;
    let e6 = d6 - d18;
    let e2 = d7 - d2;
    let e7 = d7 - d3;
    let s12 = d10 * d10 + d9 * d9;
    let s24 = (d5 - d3) * (d5 - d3) + (d4 - d18) * (d4 - d18);
    let s23 = e7 * e7 + e6 * e6;
    let s34 = d19 * d19 + d13 * d13;
    let s14 = d12 * d12 + d8 * d8;
    let s13 = e2 * e2 + e1 * e1;
    let t = RESNOR;
    let q = |num: f64, sum: f64| if t <= sum { num / sum } else { 0.0 };
    let q1 = q(e7 * d9 - e6 * d10, s23 + s12 + s13);
    let q2 = q(e1 * d19 - e2 * d13, s13 + s34 + s14);
    let q3 = q(d8 * d10 - d12 * d9, s14 + s12 + s24);
    let q4 = if t <= s24 + s23 + s34 {
        (d19 * e6 - d13 * e7) / (s24 + s23 + s34)
    } else {
        0.0
    };
    let before = if q2 <= q1 { q2 } else { q1 };
    let after = if q4 <= q3 { q4 } else { q3 };
    (before / EQUILATERAL, after / EQUILATERAL)
}

struct Flipper<'a> {
    mesh: &'a mut UseSet,
    keep_grid: bool,
    scale: (f64, f64),
    stack: Vec<UseId>,
}

impl Flipper<'_> {
    fn partner(&self, u: UseId) -> UseId {
        self.mesh.get(self.mesh.get(u).next).mate
    }

    fn map(&self, u: UseId) -> (f64, f64) {
        let p = self.mesh.get(u).uv;
        let x = if self.scale.0 != 0.0 {
            p.x / self.scale.0
        } else {
            p.x
        };
        let y = if self.scale.1 != 0.0 {
            p.y / self.scale.1
        } else {
            p.y
        };
        (x, y)
    }

    /// Stacks the edge of `u` when it may flip and is not stacked already.
    fn push(&mut self, u: UseId) {
        let e = self.partner(u);
        let (fu, fe) = (self.mesh.get(u).flags, self.mesh.get(e).flags);
        if fu & FIXED != 0 || fe & FIXED != 0 || (fu | fe) & MARK != 0 {
            return;
        }
        if self.keep_grid && (fu & BIT25 != 0 || fe & BIT25 != 0) {
            return;
        }
        self.mesh.set_flag(u, MARK, true);
        self.mesh.set_flag(e, MARK, true);
        self.stack.push(u);
    }

    /// Flips the edge of `u` when the kernel would. Returns whether it did.
    fn try_flip(&mut self, u: UseId, min_len2: f64) -> bool {
        let m = &*self.mesh;
        let n = m.get(u).next;
        let e = m.get(n).mate;
        let n2 = m.get(n).next;
        let e1 = m.get(e).next;
        let e2 = m.get(e1).next;
        if m.get(e2).next != e
            || m.get(n2).next != u
            || m.get(u).flags & FIXED != 0
            || m.get(e).flags & FIXED != 0
        {
            return false;
        }
        if 0.0 < min_len2 {
            let d = |a: UseId, b: UseId| {
                let (p, q) = (m.get(a).position, m.get(b).position);
                (p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)
            };
            if d(u, e) < min_len2 && min_len2 < d(e2, n2) {
                self.flip([e, e1, e2, u, n, n2]);
                return true;
            }
        }
        let (before, after) = aspect_ratios(self.map(u), self.map(e2), self.map(e), self.map(n2));
        if RESNOR + before < after {
            self.flip([e, e1, e2, u, n, n2]);
            true
        } else {
            false
        }
    }

    /// The kernel's flip of the edge shared by the triangles `u, n, n2` and `e, e1, e2`.
    fn flip(&mut self, [e, e1, e2, u, n, n2]: [UseId; 6]) {
        splice(self.mesh, e, n);
        splice(self.mesh, e1, u);
        splice(self.mesh, u, n2);
        splice(self.mesh, e, e2);
        self.mesh.copy_point(u, n2);
        self.mesh.copy_point(e, e2);
        self.push(n);
        self.push(e1);
        self.push(n2);
        self.push(e2);
    }
}

/// Flips the face's diagonals (see the module notes). `scale` is the face grid's
/// square-cell scale (parameters are divided by it; a zero factor leaves its parameter
/// alone); `keep_grid` keeps grid-line edges; `min_edge` is the refinement's minimum edge
/// length, which, when positive, flips an edge shorter than it whose other diagonal is
/// longer, by the uses' model-space positions. `position`, given for a working face's
/// flips, is the surface point at a use's parameters: the kernel then brings every
/// position up to date and flags the edges with no model length after stacking the
/// edges (see [`mark_short_edges`]); a bare use set's flips have none. Returns the number
/// of flips.
pub fn flip_triangles(
    mesh: &mut UseSet,
    keep_grid: bool,
    scale: (f64, f64),
    min_edge: f64,
    position: Option<PositionFn>,
) -> u32 {
    let n = mesh.uses.len();
    let mut f = Flipper {
        mesh,
        keep_grid,
        scale,
        stack: Vec::new(),
    };
    for u in 0..n {
        if f.mesh.get(u).flags & DELETED == 0 {
            f.mesh.set_flag(u, MARK, false);
        }
    }
    for u in 0..n {
        if f.mesh.get(u).flags & DELETED == 0 {
            f.push(u);
        }
    }
    if let Some(p) = position {
        mark_short_edges(f.mesh, p);
    }
    let rounds = 4 * f.stack.len();
    let min_len2 = min_edge * min_edge;
    let mut flips = 0;
    for _ in 0..rounds {
        let Some(u) = f.stack.pop() else {
            break;
        };
        let e = f.partner(u);
        f.mesh.set_flag(u, MARK, false);
        f.mesh.set_flag(e, MARK, false);
        if f.try_flip(u, min_len2) {
            flips += 1;
        }
    }
    flips
}

//! Flipping a triangulated face's diagonals the way the kernel's faceter does: every
//! inside edge between two triangles is stacked, then taken off the stack (last in,
//! first out) and flipped when the other diagonal of its two triangles gives them a
//! better worst aspect ratio, measured in the face's square-cell parameters, by more than
//! the normal resolution. A flip stacks the four outer edges again. Edges on the box, on
//! a seam or on the outside are never flipped, nor, when the grid is kept, grid-line edges.

use cw_math::{Point2, Vector3};

use super::boundary::{RESABS, RESNOR};
use super::degenerate::{PositionFn, mark_short_edges, refresh_from_vertex};
use super::mesh::{
    BIT23, BIT25, DELETED, MARK, ON_BOX, OUTSIDE, SEAM_SIDE, SINGULAR, UseId, UseSet,
};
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

/// The surface normal at a use's parameters.
pub type NormalFn<'a> = &'a dyn Fn(Point2) -> Vector3;

/// What a working face's flips read besides the parameters.
#[allow(missing_debug_implementations)]
pub struct FaceFlip<'a> {
    /// The surface point at a use's parameters.
    pub position: PositionFn<'a>,
    /// The surface normal at a use's parameters.
    pub normal: NormalFn<'a>,
    /// Whether the face is planar: its normals never decide a flip, and its diagonals are
    /// first flipped as a bare use set's are.
    pub planar: bool,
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

    /// Flips the edge of `u` when the kernel's working-face rule would (see
    /// [`flip_face_triangles`]). Returns whether it did.
    fn try_flip_face(&mut self, u: UseId, min_len2: f64, face: &FaceFlip<'_>) -> bool {
        let m = &*self.mesh;
        let n = m.get(u).next;
        let e = m.get(n).mate;
        let n2 = m.get(n).next;
        let e1 = m.get(e).next;
        let e2 = m.get(e1).next;
        let fl = |x: UseId| m.get(x).flags;
        if m.get(e2).next != e || m.get(n2).next != u || fl(u) & FIXED != 0 || fl(e) & FIXED != 0 {
            return false;
        }
        let singular = |x: UseId| fl(x) & SINGULAR != 0;
        let old_singular = singular(u) || singular(e);
        let new_singular = singular(n2) || singular(e2);
        if old_singular && new_singular {
            return false;
        }
        if [n, n2, e1, e2, u, e].iter().any(|&x| fl(x) & ON_BOX != 0) {
            return false;
        }
        let quad = [e, e1, e2, u, n, n2];
        if 0.0 < min_len2 {
            let d = |a: UseId, b: UseId| {
                let (p, q) = (m.get(a).position, m.get(b).position);
                (p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)
            };
            if d(u, e) < min_len2 && min_len2 < d(e2, n2) {
                self.flip(quad);
                return true;
            }
        }
        let (before, after) = aspect_ratios(self.map(u), self.map(e2), self.map(e), self.map(n2));
        if after < RESNOR && RESNOR + after < before {
            return false;
        }
        if before < RESNOR && RESNOR + before < after {
            self.flip(quad);
            return true;
        }
        let better = RESNOR + before < after;
        if old_singular || new_singular {
            // A singular corner weighs its diagonal's ratio twice.
            let w_old = if old_singular { 2.0 } else { 1.0 };
            let w_new = if new_singular { 2.0 } else { 1.0 };
            if w_old * after < w_new * before {
                return false;
            }
            if w_new * before < w_old * after {
                self.flip(quad);
                return true;
            }
            if !better {
                return false;
            }
        } else {
            if !better {
                return false;
            }
            // A triangle with two sides on the boundary flips at once only when the other
            // diagonal is more than 128 times better.
            let outside = |x: UseId| fl(self.partner(x)) & OUTSIDE != 0;
            let corner = (outside(n) && outside(n2)) || (outside(e1) && outside(e2));
            if corner && before * 128.0 < after {
                self.flip(quad);
                return true;
            }
        }
        if !face.planar {
            // The new diagonal's ends must lie off each other's tangent planes no more than
            // the old diagonal's do.
            let pos = |x: UseId| m.get(x).position;
            let off = |a: UseId, b: UseId, at: UseId| {
                let (p, q, nn) = (pos(a), pos(b), (face.normal)(m.get(at).uv));
                (p.x - q.x) * nn.x + (p.y - q.y) * nn.y + (p.z - q.z) * nn.z
            };
            let (a, b) = (off(n2, e2, e2), off(n2, e2, n2));
            let new = if a.abs() <= b.abs() { b.abs() } else { a.abs() };
            let old = off(u, e, e).abs().max(off(u, e, u).abs());
            if new >= RESABS + old {
                return false;
            }
        }
        self.flip(quad);
        true
    }

    /// The kernel's flip of the edge shared by the triangles `u, n, n2` and `e, e1, e2`.
    fn flip(&mut self, [e, e1, e2, u, n, n2]: [UseId; 6]) {
        splice(self.mesh, e, n);
        splice(self.mesh, e1, u);
        splice(self.mesh, u, n2);
        splice(self.mesh, e, e2);
        self.mesh.copy_point(u, n2);
        if self.mesh.positions_kept {
            refresh_from_vertex(self.mesh, u);
        }
        self.mesh.copy_point(e, e2);
        if self.mesh.positions_kept {
            refresh_from_vertex(self.mesh, e);
        }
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

/// Flips a working face's diagonals the way the kernel's faceter does for a face: a planar
/// face's are first flipped as a bare use set's are ([`flip_triangles`]); then every inside
/// edge between two triangles is stacked again, the positions are brought up to date and
/// the edges with no model length flagged (see [`mark_short_edges`]), and each edge taken
/// off the stack flips under the working-face rule. That rule adds to the bare one: no
/// flip when a side of either triangle has no model length (its uses flagged [`ON_BOX`]
/// by that marking), or when both diagonals have a singular end; a singular end weighs its diagonal's ratio twice; a triangle with two
/// sides on the boundary flips when the other diagonal is more than 128 times better; and
/// on a curved face the new diagonal's ends must lie off each other's tangent planes no
/// more than the old diagonal's do. (The kernel's further checks for a working face that refines at its
/// vertices are not used: the render's faces do not.) Returns the number of flips.
pub fn flip_face_triangles(
    mesh: &mut UseSet,
    keep_grid: bool,
    scale: (f64, f64),
    min_edge: f64,
    face: &FaceFlip<'_>,
) -> u32 {
    let mut flips = 0;
    if face.planar {
        flips += flip_triangles(mesh, keep_grid, scale, min_edge, None);
    }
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
    mark_short_edges(f.mesh, face.position);
    let rounds = 4 * f.stack.len();
    let min_len2 = min_edge * min_edge;
    for _ in 0..rounds {
        let Some(u) = f.stack.pop() else {
            break;
        };
        let e = f.partner(u);
        f.mesh.set_flag(u, MARK, false);
        f.mesh.set_flag(e, MARK, false);
        if f.try_flip_face(u, min_len2, face) {
            flips += 1;
        }
    }
    flips
}

//! Taking the grid's splits back off a face's boundary once the face is triangulated.
//!
//! The boundary update splits a face's boundary edges where grid lines cross them. A
//! split point that lands on an edge's chord, rather than on one of the edge's own
//! points, has no edge point behind it: its outside use carries no link. After
//! triangulation the kernel takes every such point off the boundary again, so the
//! face's boundary matches the polylines its edges share with their other faces. Each
//! edge running into the point is either deleted or turned to the opposite diagonal,
//! the point is removed, and a face left with more than three corners is fanned.
//!
//! Only the pass for a face with neither the single-node flag nor the recorded-outside
//! flag, and the recorded-outside pass, are here; a single-node face's pass (which first
//! straightens boundary uses on constant-parameter pcurves) is not ported. The kernel
//! runs the pass only when its check after triangulation is asked for and a kernel
//! option allows it; the render's meshes show both.
//!
//! A vertex is the ring of uses that start at it (linked by `mate`); a loop is linked by
//! `next`. The points are visited in creation order, so the order is part of the result.

use cw_math::{Point2, Point3};

use super::boundary::{RESABS, RESNOR};
use super::mesh::{BIT23, BIT25, DELETED, Link, ON_BOX, OUTSIDE, UseId, UseSet};
use super::seam::{join, splice};

/// Which of the working face's lists the loose points come from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LooseSource {
    /// Every outside use of the mesh, in creation order (a face with neither the
    /// single-node flag nor the recorded-outside flag).
    Mesh,
    /// The outside uses recorded while the boundary was split (the working face's
    /// recorded-outside flag), in the order they were recorded; the list is emptied.
    Recorded,
}

/// The cap on the edges one point's removal may delete, and on the edges it may turn.
const MAX_STEPS: u32 = 100_000;

/// Twice the signed area of the triangle `a`, `b`, `c` (positive anticlockwise).
fn area2(a: Point2, b: Point2, c: Point2) -> f64 {
    (c.y - b.y) * (b.x - a.x) - (b.y - a.y) * (c.x - b.x)
}

fn uv(mesh: &UseSet, u: UseId) -> Point2 {
    mesh.get(u).uv
}

fn has(mesh: &UseSet, u: UseId, bits: u32) -> bool {
    mesh.get(u).flags & bits != 0
}

/// Deletes everything reachable from `p` through `next` and `mate`: an edge pair or a
/// vertex that has been cut loose from the mesh.
pub fn delete_component(mesh: &mut UseSet, p: UseId) {
    let mut stack = vec![p];
    while let Some(q) = stack.pop() {
        let m = mesh.get(q).mate;
        if !has(mesh, m, DELETED) {
            stack.push(m);
        }
        let n = mesh.get(q).next;
        if !has(mesh, n, DELETED) {
            stack.push(n);
        }
        mesh.set_flag(q, DELETED, true);
    }
}

/// Removes the vertex of `p` when it has exactly two uses, joining the two edges that
/// meet there into one.
pub fn remove_vertex(mesh: &mut UseSet, p: UseId) {
    let q = mesh.get(p).mate;
    if mesh.get(q).mate != p {
        return;
    }
    let l2 = mesh.get(q).next;
    let p3 = mesh.get(mesh.get(p).next).mate;
    let pn = mesh.get(p).next;
    let ml2 = mesh.get(l2).mate;
    mesh.get_mut(ml2).next = pn;
    mesh.get_mut(p3).next = l2;
    mesh.get_mut(p).next = q;
    mesh.get_mut(q).next = p;
    mesh.get_mut(p).mate = p;
    mesh.get_mut(q).mate = q;
    delete_component(mesh, p);
}

/// Collapses the two-sided inside loop of `p` into a single edge, handing a link on to
/// the inside use that takes an outside neighbour's place. Returns whether it did.
pub fn collapse_two_gon(mesh: &mut UseSet, p: UseId) -> bool {
    if has(mesh, p, DELETED) {
        return false;
    }
    let q = mesh.get(p).next;
    if has(mesh, q, DELETED)
        || mesh.get(q).next != p
        || has(mesh, p, OUTSIDE)
        || has(mesh, q, OUTSIDE)
    {
        return false;
    }
    let p2 = mesh.get(q).mate;
    let u3 = mesh.get(p).mate;
    let u4 = mesh.get(p2).next;
    if mesh.get(u4).mate != p {
        return false;
    }
    let p5 = mesh.get(u3).next;
    if mesh.get(p5).mate != q || u4 == u3 || p5 == p2 {
        return false;
    }
    if has(mesh, u4, OUTSIDE) && mesh.get(p).link != Link::None && !has(mesh, u3, OUTSIDE) {
        mesh.get_mut(u3).link = mesh.get(p).link;
    }
    if has(mesh, p5, OUTSIDE) && mesh.get(q).link != Link::None && !has(mesh, p2, OUTSIDE) {
        mesh.get_mut(p2).link = mesh.get(q).link;
    }
    let (pm, qm) = (mesh.get(p).mate, mesh.get(q).mate);
    mesh.get_mut(u4).mate = pm;
    mesh.get_mut(p5).mate = qm;
    mesh.get_mut(p).mate = p;
    mesh.get_mut(q).mate = q;
    delete_component(mesh, p);
    true
}

/// Whether `u` is an outside use that no edge point backs (a split on a chord) whose
/// mate is off the box.
pub fn is_loose(mesh: &UseSet, u: UseId) -> bool {
    has(mesh, u, OUTSIDE) && mesh.get(u).link == Link::None && !has(mesh, mesh.get(u).mate, ON_BOX)
}

/// The uses of `u`'s loop that are off the box.
fn corner_count(mesh: &UseSet, u: UseId) -> usize {
    mesh.ring(u)
        .into_iter()
        .filter(|&x| !has(mesh, x, ON_BOX))
        .count()
}

/// Whether the loop turns clockwise at the corner after `p`.
fn turns_clockwise_after(mesh: &UseSet, p: UseId) -> bool {
    let n = mesh.get(p).next;
    let nn = mesh.get(n).next;
    let (a, b, c) = (uv(mesh, p), uv(mesh, n), uv(mesh, nn));
    (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x) < 0.0
}

/// Whether two model points are within the absolute resolution of each other.
fn coincident(a: Point3, b: Point3) -> bool {
    let (dx, dy, dz) = (a.x - b.x, a.y - b.y, a.z - b.z);
    dx.abs() <= RESABS
        && dy.abs() <= RESABS
        && dz.abs() <= RESABS
        && dx * dx + dy * dy + dz * dz <= RESABS * RESABS
}

/// Fans the loop of `face` from its one clockwise corner (or from `face` when it has
/// none). A loop of three corners or fewer is left alone; one of more than ten, or with
/// more than one clockwise corner, is not fanned. Returns `false` when the loop still
/// needs triangulating: always for more than ten corners, and for several clockwise
/// corners unless `position` is given and the loop has an edge shorter than the
/// absolute resolution in the model.
pub fn fan_face(
    mesh: &mut UseSet,
    face: UseId,
    position: Option<&dyn Fn(Point2) -> Point3>,
) -> bool {
    let mut count = 0;
    let mut clockwise = 0;
    let mut last = face;
    let mut x = face;
    loop {
        if turns_clockwise_after(mesh, x) {
            clockwise += 1;
            last = x;
        }
        count += 1;
        let n = mesh.get(x).next;
        if n == face {
            break;
        }
        if count >= 10 {
            return false;
        }
        x = n;
    }
    if count < 4 {
        return true;
    }
    if clockwise > 1 {
        let Some(position) = position else {
            return false;
        };
        let mut x = face;
        loop {
            let n = mesh.get(x).next;
            if coincident(position(uv(mesh, x)), position(uv(mesh, n))) {
                return true;
            }
            x = n;
            if x == face {
                return false;
            }
        }
    }
    let mut s = last;
    if clockwise != 0 {
        s = mesh.get(s).next;
    }
    let mut t = mesh.get(s).next;
    if t == s {
        return true;
    }
    let end = mesh.prev(s);
    if t == end {
        return true;
    }
    t = mesh.get(t).next;
    while t != end {
        let (a, _) = join(mesh, s, t);
        s = a;
        t = mesh.get(t).next;
    }
    true
}

/// The kernel's upkeep of the wrapped-edge flag on a use whose edge has no outside side:
/// set when the edge is longer than the normal resolution in parameter space.
fn refresh_wrap_flag(mesh: &mut UseSet, p: UseId) {
    let m = mesh.get(mesh.get(p).next).mate;
    if has(mesh, p, OUTSIDE) || has(mesh, m, OUTSIDE) {
        return;
    }
    let a = uv(mesh, p);
    let b = uv(mesh, mesh.get(m).next);
    let (dx, dy) = (a.x - b.x, a.y - b.y);
    let short = dx.abs() <= RESNOR && dy.abs() <= RESNOR && dx * dx + dy * dy <= RESNOR * RESNOR;
    mesh.set_flag(p, BIT23, !short);
}

/// Takes the loose point of outside use `p` off the boundary. `fan_more` fans the
/// merged loop when it has more than three corners (the kernel's conversion mode 3, or
/// triangulation mode 1). Returns whether the face needs triangulating again.
fn remove_loose(
    mesh: &mut UseSet,
    p: UseId,
    fan_more: bool,
    position: Option<&dyn Fn(Point2) -> Point3>,
) -> bool {
    let mut retriangulate = false;
    let mut deleted = 0u32;
    let mut turned = 0u32;
    let mut l11 = mesh.get(p).mate;
    let mut l14 = mesh.get(l11).mate;
    while l14 != p {
        if p == mesh.get(p).next || deleted > MAX_STEPS || turned > MAX_STEPS {
            break;
        }
        let l2 = mesh.get(l14).next;
        let l3 = mesh.get(l2).mate;
        let l4 = mesh.get(l2).next;
        let l5 = mesh.get(mesh.get(mesh.get(l3).mate).next).mate;
        if has(mesh, l14, BIT23) {
            let to = uv(mesh, mesh.get(l3).next);
            let from = uv(mesh, l14);
            let (du, dv) = (to.x - from.x, to.y - from.y);
            let mut x = l14;
            loop {
                let w = uv(mesh, x);
                mesh.get_mut(x).set_uv(Point2::new(du + w.x, dv + w.y));
                refresh_wrap_flag(mesh, x);
                let xm = mesh.get(x).mate;
                refresh_wrap_flag(mesh, xm);
                x = mesh.get(x).next;
                if x == l14 {
                    break;
                }
            }
        }
        let d15 = area2(uv(mesh, l14), uv(mesh, l2), uv(mesh, l4));
        let d16 = area2(uv(mesh, l5), uv(mesh, l3), uv(mesh, l11));
        splice(mesh, l11, l14);
        splice(mesh, l3, l2);
        let d17 = area2(uv(mesh, l5), uv(mesh, l2), uv(mesh, l4));
        let d18 = area2(uv(mesh, l11), uv(mesh, l5), uv(mesh, l4));
        let tol = (d16 + d15) * 0.0001;
        if d15 <= 0.0 || d16 <= 0.0 || d17 <= tol || d18 <= tol {
            delete_component(mesh, l14);
            deleted += 1;
        } else {
            mesh.copy_point(l14, l4);
            mesh.copy_point(l3, l5);
            mesh.set_flag(l14, BIT25, false);
            mesh.set_flag(l3, BIT25, false);
            splice(mesh, l14, l4);
            splice(mesh, l3, l5);
            turned += 1;
        }
        l11 = mesh.get(p).mate;
        l14 = mesh.get(l11).mate;
    }
    let l4 = mesh.get(p).next;
    let mut face = mesh.get(l11).next;
    let u6 = mesh.get(l4).mate;
    let l5 = mesh.get(face).mate;
    remove_vertex(mesh, p);
    if mesh.get(face).next == u6
        && mesh.get(u6).next == face
        && (!is_loose(mesh, l5) || !is_loose(mesh, l4))
    {
        if has(mesh, face, BIT23) {
            let m = mesh.get(u6).mate;
            mesh.set_flag(m, BIT23, false);
        }
        collapse_two_gon(mesh, face);
        face = mesh.get(mesh.get(l4).mate).next;
    }
    if fan_more && corner_count(mesh, face) > 3 && !fan_face(mesh, face, position) {
        retriangulate = true;
    }
    if deleted > 1 && !fan_face(mesh, face, position) {
        retriangulate = true;
    }
    retriangulate
}

/// Takes every loose split point off the face's boundary (see the module notes).
/// `position` maps working parameters to the model, for the short-edge test of a loop
/// with several clockwise corners (the kernel passes it only for [`LooseSource::Mesh`]).
/// Returns whether the face needs triangulating again.
pub fn remove_loose_splits(
    mesh: &mut UseSet,
    source: LooseSource,
    fan_more: bool,
    position: &dyn Fn(Point2) -> Point3,
) -> bool {
    let mut retriangulate = false;
    match source {
        LooseSource::Mesh => {
            let mut id = 0;
            while id < mesh.uses.len() {
                let u = mesh.get(id);
                if u.flags & DELETED == 0
                    && u.flags & OUTSIDE != 0
                    && !has(mesh, u.mate, ON_BOX)
                    && u.link == Link::None
                    && remove_loose(mesh, id, fan_more, Some(position))
                {
                    retriangulate = true;
                }
                id += 1;
            }
        }
        LooseSource::Recorded => {
            let list = std::mem::take(&mut mesh.vertex_uses);
            for u in list {
                if remove_loose(mesh, u, fan_more, None) {
                    retriangulate = true;
                }
            }
        }
    }
    retriangulate
}

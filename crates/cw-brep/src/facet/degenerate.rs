//! The faceter's model-space bookkeeping on the working mesh: bringing the uses' model
//! positions up to date and flagging the edges that collapse to a point in model space
//! (at a pole, say). The flips run the first pass after stacking their edges, and the
//! face's mesh runs both before it is handed on.

use cw_math::{Point2, Point3};

use super::boundary::RESABS;
use super::mesh::{DELETED, ON_BOX, OUTSIDE, SINGULAR, UseId, UseSet, VISITED};

/// The surface point at a use's parameters.
pub type PositionFn<'a> = &'a dyn Fn(Point2) -> Point3;

/// Whether `a` and `b` are within the kernel's absolute resolution of each other: every
/// coordinate within it, then the distance.
fn coincident(a: Point3, b: Point3) -> bool {
    let (dx, dy, dz) = (a.x - b.x, a.y - b.y, a.z - b.z);
    let r = RESABS;
    -r <= dx
        && dx <= r
        && -r <= dy
        && dy <= r
        && -r <= dz
        && dz <= r
        && dy * dy + dx * dx + dz * dz <= r * r
}

fn clear_visited(mesh: &mut UseSet) {
    for id in 0..mesh.uses.len() {
        if mesh.get(id).flags & DELETED == 0 {
            mesh.set_flag(id, VISITED, false);
        }
    }
}

/// The use whose parameters give `u`'s model position: `u` itself when it is inside the
/// face, otherwise the first inside use around its vertex (an outside use carries an
/// edge parameter, not a surface point).
fn evaluated_use(mesh: &UseSet, u: UseId) -> UseId {
    if mesh.get(u).flags & OUTSIDE == 0 {
        return u;
    }
    let mut v = mesh.get(u).mate;
    while v != u {
        if mesh.get(v).flags & OUTSIDE == 0 {
            return v;
        }
        v = mesh.get(v).mate;
    }
    u
}

/// `u`'s model position, computed when stale and kept on every stale use of its vertex.
pub fn current_position(mesh: &mut UseSet, position: PositionFn, u: UseId) -> Point3 {
    if !mesh.get(u).position_stale {
        return mesh.get(u).position;
    }
    let src = evaluated_use(mesh, u);
    let p = if src != u && !mesh.get(src).position_stale {
        mesh.get(src).position
    } else {
        position(mesh.get(src).uv)
    };
    let m = mesh.get_mut(u);
    m.position = p;
    m.position_stale = false;
    let mut v = mesh.get(u).mate;
    while v != u {
        if mesh.get(v).position_stale {
            let w = mesh.get_mut(v);
            w.position = p;
            w.position_stale = false;
        }
        v = mesh.get(v).mate;
    }
    p
}

/// Marks every use of `u`'s vertex singular when `u` is an outside use at a singular
/// point.
fn spread_singular(mesh: &mut UseSet, u: UseId) {
    let f = mesh.get(u).flags;
    if f & SINGULAR == 0 || f & OUTSIDE == 0 {
        return;
    }
    let mut v = u;
    loop {
        mesh.set_flag(v, SINGULAR, true);
        v = mesh.get(v).mate;
        if v == u {
            break;
        }
    }
}

/// The kernel's pass over every edge once, in creation order of its first use: both
/// ends' model positions are brought up to date, both sides are flagged [`ON_BOX`] when
/// the edge has no model-space length and unflagged otherwise, and an outside side at a
/// singular point marks its whole vertex singular. Leaves every position current.
pub fn mark_short_edges(mesh: &mut UseSet, position: PositionFn) {
    clear_visited(mesh);
    for u in 0..mesh.uses.len() {
        let f = mesh.get(u).flags;
        if f & DELETED != 0 || f & VISITED != 0 {
            continue;
        }
        let n = mesh.get(u).next;
        let pu = current_position(mesh, position, u);
        let pn = current_position(mesh, position, n);
        let e = mesh.get(n).mate;
        current_position(mesh, position, e);
        let short = coincident(pu, pn);
        mesh.set_flag(u, ON_BOX, short);
        mesh.set_flag(e, ON_BOX, short);
        spread_singular(mesh, u);
        spread_singular(mesh, e);
        mesh.set_flag(u, VISITED, true);
        mesh.set_flag(e, VISITED, true);
    }
    clear_visited(mesh);
}

/// The kernel's pass before the face's mesh is handed on: every inside triangle has each
/// use whose edge is shorter than the absolute resolution in model space flagged
/// [`ON_BOX`]. Positions must be current
/// ([`mark_short_edges`] leaves them so).
pub fn mark_degenerate_loops(mesh: &mut UseSet) {
    clear_visited(mesh);
    let r2 = RESABS * RESABS;
    for u in 0..mesh.uses.len() {
        if mesh.get(u).flags & DELETED != 0 {
            continue;
        }
        let n = mesh.get(u).next;
        if mesh.get(mesh.get(n).next).next != u {
            continue;
        }
        let f = mesh.get(u).flags;
        if f & VISITED != 0 || f & OUTSIDE != 0 {
            continue;
        }
        let mut v = u;
        loop {
            mesh.set_flag(v, VISITED, true);
            let n = mesh.get(v).next;
            let (a, b) = (mesh.get(v).position, mesh.get(n).position);
            let d = (a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2);
            if d < r2 {
                mesh.set_flag(v, ON_BOX, true);
            }
            v = n;
            if v == u {
                break;
            }
        }
    }
    clear_visited(mesh);
}

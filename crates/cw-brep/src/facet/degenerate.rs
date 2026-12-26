//! The faceter's model-space bookkeeping on the working mesh: bringing the uses' model
//! positions up to date and flagging the edges that collapse to a point in model space
//! (at a pole, say). The flips run the first pass after stacking their edges, and the
//! face's mesh runs both before it is handed on.

use cw_math::{Point2, Point3};

use super::boundary::{RESABS, RESNOR};
use super::mesh::{DELETED, Link, ON_BOX, OUTSIDE, SINGULAR, UseId, UseSet, VISITED};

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

/// The last outside use around `u`'s vertex in ring order, `u` itself when it is outside;
/// `None` when the vertex has none.
pub(crate) fn last_outside_use(mesh: &UseSet, u: UseId) -> Option<UseId> {
    if mesh.get(u).flags & OUTSIDE != 0 {
        return Some(u);
    }
    let mut found = None;
    let mut v = mesh.get(u).mate;
    while v != u {
        if mesh.get(v).flags & OUTSIDE != 0 {
            found = Some(v);
        }
        v = mesh.get(v).mate;
    }
    found
}

/// Whether `u`'s vertex is a point of an edge's polyline: its (last) outside use is linked
/// to one. Such a vertex is at the edge's point, not at the surface point of its
/// parameters.
pub(crate) fn at_edge_point(mesh: &UseSet, u: UseId) -> bool {
    last_outside_use(mesh, u).is_some_and(|o| matches!(mesh.get(o).link, Link::EdgePoint(..)))
}

/// `u`'s model position, computed when stale and kept on every stale use of its vertex.
/// A vertex whose (last) outside use is linked to a point of an edge's polyline is at
/// that point, as the kernel takes it; any other is evaluated on the surface.
pub fn current_position(mesh: &mut UseSet, position: PositionFn, u: UseId) -> Point3 {
    if !mesh.get(u).position_stale {
        return mesh.get(u).position;
    }
    if at_edge_point(mesh, u)
        && let Some(o) = last_outside_use(mesh, u)
    {
        let link = mesh.get(o).link;
        // The edge point's position, as its use was given it when the boundary was built.
        let mut known = None;
        let mut v = u;
        loop {
            let w = mesh.get(v);
            if w.link == link && !w.position_stale {
                known = Some(w.position);
                break;
            }
            v = w.mate;
            if v == u {
                break;
            }
        }
        if let Some(p) = known {
            for x in [u, o] {
                if mesh.get(x).position_stale {
                    let w = mesh.get_mut(x);
                    w.position = p;
                    w.position_stale = false;
                }
            }
            return p;
        }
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
    mesh.positions_kept = true;
}

/// Gives a stale inside use the model position of another use of its vertex that has a
/// current one, is not outside and sits at the same parameters (within the normal
/// resolution, coordinate by coordinate and then in distance), taking that use's
/// singular flag with it, as the kernel's flip does for the two uses it moves. Returns
/// whether `u`'s position is current afterwards; an outside use, or one with no such
/// partner, is left stale.
pub fn refresh_from_vertex(mesh: &mut UseSet, u: UseId) -> bool {
    if !mesh.get(u).position_stale {
        return true;
    }
    if mesh.get(u).flags & OUTSIDE != 0 {
        return false;
    }
    let at = mesh.get(u).uv;
    let r = RESNOR;
    let mut v = mesh.get(u).mate;
    loop {
        let w = mesh.get(v);
        if !w.position_stale && w.flags & OUTSIDE == 0 {
            let du = at.x - w.uv.x;
            let dv = at.y - w.uv.y;
            if -r <= du && du <= r && -r <= dv && dv <= r && dv * dv + du * du <= r * r {
                let (p, singular) = (w.position, w.flags & SINGULAR);
                let m = mesh.get_mut(u);
                m.position = p;
                m.position_stale = false;
                m.flags = (m.flags & !SINGULAR) | singular;
                return true;
            }
        }
        v = w.mate;
        if v == u {
            return false;
        }
    }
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

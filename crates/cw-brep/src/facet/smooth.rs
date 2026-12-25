//! The faceter's passes between triangulation and output: moving interior vertices to
//! the area-weighted centroid of the triangles around them, and splitting the four-sided
//! loops triangulation left.
//!
//! A vertex is the ring of uses that start at it (linked by `mate`); a loop is linked by
//! `next`. The passes walk uses in creation order, so the order is part of the result.

use cw_math::{Point2, Point3};

use super::boundary::RESNOR;
use super::flip::flip_triangles;
use super::mesh::{BIT25, DELETED, ON_BOX, OUTSIDE, UseId, UseSet, VISITED};
use super::seam::join;

/// The marker the boundary smoothing sets on a vertex it has collected.
const COLLECTED: u32 = super::mesh::MARK;

/// The step below which a vertex is left where it is, and the change below which the
/// passes stop.
pub const SMOOTH_STEP: f64 = 0.002;

/// What the smoothing needs of the face's surface.
pub trait SmoothSurface {
    /// The model-space point at parameters `uv`.
    fn position(&self, uv: Point2) -> Point3;
    /// The foot of `p` on the surface, from a parameter guess when given.
    fn foot(&self, p: Point3, guess: Option<Point2>) -> Point3;
    /// Whether the foot search takes a parameter guess.
    fn takes_guess(&self) -> bool;
}

/// The model-space point of a use, computed when stale and kept on every use of its
/// vertex that is stale too (the kernel's lazy evaluation).
fn position(mesh: &mut UseSet, s: &dyn SmoothSurface, u: UseId) -> Point3 {
    if !mesh.get(u).position_stale {
        return mesh.get(u).position;
    }
    let p = s.position(mesh.get(u).uv);
    let m = mesh.get_mut(u);
    m.position = p;
    m.position_stale = false;
    m.state2 = true;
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

fn sub(a: Point3, b: Point3) -> [f64; 3] {
    [a.x - b.x, a.y - b.y, a.z - b.z]
}

fn mid(a: Point3, b: Point3) -> Point3 {
    Point3::new(
        a.x * 0.5 + b.x * 0.5,
        a.y * 0.5 + b.y * 0.5,
        a.z * 0.5 + b.z * 0.5,
    )
}

fn len_sq(v: [f64; 3]) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

/// Half the length of the cross product of `(c - b)` and `(b - a)` (the kernel's operand
/// order): the area of triangle `a b c`.
fn area3(a: Point3, b: Point3, c: Point3) -> f64 {
    let d = sub(c, b);
    let e = sub(b, a);
    let x = [
        d[2] * e[1] - d[1] * e[2],
        d[0] * e[2] - d[2] * e[0],
        d[1] * e[0] - d[0] * e[1],
    ];
    len_sq(x).sqrt() * 0.5
}

/// The area-weighted centroid of the fan of `u`'s loop from `u`, and twice its unsigned
/// area. A loop of no area gives `u`'s own point.
pub fn fan_centroid(mesh: &UseSet, u: UseId) -> (Point2, f64) {
    let p = mesh.get(u).uv;
    let mut w = 0.0;
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut q = mesh.get(u).next;
    let mut r = mesh.get(q).next;
    while r != u {
        let (qp, rp) = (mesh.get(q).uv, mesh.get(r).uv);
        let dx = qp.x - p.x;
        let dy = qp.y - p.y;
        let c = ((rp.y - p.y) - dy) * dx - ((rp.x - p.x) - dx) * dy;
        let a = c.abs();
        w += a;
        sx += (((rp.x - p.x) + dx) / 3.0) * a;
        sy += (((rp.y - p.y) + dy) / 3.0) * a;
        q = r;
        r = mesh.get(r).next;
    }
    if w == 0.0 {
        (p, 0.0)
    } else {
        (Point2::new(sx / w + p.x, sy / w + p.y), w)
    }
}

/// The signed area of `u`'s loop.
fn loop_area(mesh: &UseSet, u: UseId) -> f64 {
    mesh.area(&[u])
}

/// How many uses of `u`'s loop are off the parameter box.
fn off_box_count(mesh: &UseSet, u: UseId) -> usize {
    mesh.ring(u)
        .into_iter()
        .filter(|&v| mesh.get(v).flags & ON_BOX == 0)
        .count()
}

/// The uses of `u`'s vertex.
fn vertex(mesh: &UseSet, u: UseId) -> Vec<UseId> {
    let mut out = vec![u];
    let mut v = mesh.get(u).mate;
    while v != u {
        out.push(v);
        v = mesh.get(v).mate;
    }
    out
}

fn near(a: Point2, b: Point2, tol: f64) -> bool {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    !(tol < dx || dx < -tol || tol < dy || dy < -tol || tol * tol < dx * dx + dy * dy)
}

/// Whether `u`'s vertex is inside the face: no outside use, every use at the same point.
pub fn is_interior(mesh: &UseSet, u: UseId) -> bool {
    let p = mesh.get(u).uv;
    vertex(mesh, u)
        .into_iter()
        .all(|v| mesh.get(v).flags & OUTSIDE == 0 && near(p, mesh.get(v).uv, RESNOR))
}

/// The loops within `depth` steps of the boundary: first every inside loop at a vertex
/// with an outside use off the parameter box, and every inside loop with an edge that is
/// not a grid line and has no outside side, then their neighbours across an edge, and so
/// on. In the order first reached. (The kernel starts from the second kind only when a
/// kernel option allows it; the render's meshes show that it does.)
pub fn loops_near_boundary(mesh: &UseSet, depth: usize) -> Vec<UseId> {
    let mut level = vec![0usize; mesh.uses.len()];
    let mut out = Vec::new();
    fn reach(
        mesh: &UseSet,
        u: UseId,
        l: usize,
        depth: usize,
        level: &mut [usize],
        out: &mut Vec<UseId>,
    ) {
        if depth < l || mesh.get(u).flags & OUTSIDE != 0 {
            return;
        }
        if level[u] == 0 {
            out.push(u);
        } else if level[u] <= l {
            return;
        }
        let ring = mesh.ring(u);
        for &v in &ring {
            level[v] = l;
        }
        for &v in &ring {
            let across = mesh.get(mesh.get(v).next).mate;
            reach(mesh, across, l + 1, depth, level, out);
        }
    }
    for id in 0..mesh.uses.len() {
        let f = mesh.get(id).flags;
        if f & DELETED != 0 {
            continue;
        }
        if f & OUTSIDE == 0 || f & ON_BOX != 0 {
            // An inside edge that is not a grid line (a loop's own edge, or a piece of a
            // split grid line that lost the flag) starts the flood too.
            let across = mesh.get(mesh.get(id).next).mate;
            if f & OUTSIDE == 0 && mesh.get(across).flags & OUTSIDE == 0 && f & BIT25 == 0 {
                reach(mesh, id, 1, depth, &mut level, &mut out);
            }
            continue;
        }
        for v in vertex(mesh, id) {
            if mesh.get(v).flags & OUTSIDE == 0 {
                reach(mesh, v, 1, depth, &mut level, &mut out);
            }
        }
    }
    out
}

/// One pass of the boundary smoothing over `verts`. Returns the largest squared move
/// divided by the vertex's total weight.
fn smooth_pass(
    mesh: &mut UseSet,
    s: &dyn SmoothSurface,
    verts: &[UseId],
    surtol: f64,
    step: f64,
) -> f64 {
    let tol2 = surtol * surtol;
    let mut change = 0.0f64;
    for &v0 in verts {
        if mesh.get(v0).flags & OUTSIDE != 0 || !is_interior(mesh, v0) {
            continue;
        }
        let old = mesh.get(v0).uv;
        let here = position(mesh, s, v0);
        let ring = vertex(mesh, v0);
        let mut min_area = 1e18f64;
        let mut max_dev = 0.0f64;
        let mut all_triangles = true;
        let mut moved_apart = false;
        let mut outside = false;
        let mut w = 0.0;
        let mut cx = 0.0;
        let mut cy = 0.0;
        for &u in &ring {
            if mesh.get(u).flags & OUTSIDE != 0 {
                outside = true;
                continue;
            }
            if off_box_count(mesh, u) != 3 {
                all_triangles = false;
            }
            if !near(old, mesh.get(u).uv, RESNOR) {
                moved_apart = true;
            }
            let n = mesh.get(u).next;
            let nn = mesh.get(n).next;
            let pn = position(mesh, s, n);
            let pnn = position(mesh, s, nn);
            min_area = min_area.min(area3(here, pn, pnn));
            let m = mid(pn, here);
            let guess = s.takes_guess().then(|| {
                let a = mesh.get(n).uv;
                Point2::new(a.x * 0.5 + old.x * 0.5, a.y * 0.5 + old.y * 0.5)
            });
            let f = s.foot(m, guess);
            max_dev = max_dev.max(len_sq(sub(m, f)));
            let (c, a) = fan_centroid(mesh, u);
            w += a;
            cx += c.x * a;
            cy += c.y * a;
        }
        if outside || moved_apart || !all_triangles || w <= 0.0 {
            continue;
        }
        let c = Point2::new(cx / w, cy / w);
        let new = s.position(c);
        let mut ok = true;
        let mut positive = true;
        for &u in &ring {
            let n = mesh.get(u).next;
            let nn = mesh.get(n).next;
            let (a, b) = (mesh.get(n).uv, mesh.get(nn).uv);
            let signed = (((a.y - b.y) * c.x - (a.x - b.x) * c.y) + (b.y * a.x - b.x * a.y)) * 0.5;
            if signed <= 0.0 {
                positive = false;
            }
            let pn = position(mesh, s, n);
            let pnn = position(mesh, s, nn);
            if area3(new, pn, pnn) < min_area {
                positive = false;
                ok = false;
                break;
            }
            let m1 = mid(pn, new);
            let m2 = mid(pnn, new);
            let (g1, g2) = if s.takes_guess() {
                (
                    Some(Point2::new(a.x * 0.5 + c.x * 0.5, a.y * 0.5 + c.y * 0.5)),
                    Some(Point2::new(b.x * 0.5 + c.x * 0.5, b.y * 0.5 + c.y * 0.5)),
                )
            } else {
                (None, None)
            };
            let d1 = len_sq(sub(m1, s.foot(m1, g1)));
            if tol2 < d1 && max_dev < d1 {
                ok = false;
            }
            let d2 = len_sq(sub(m2, s.foot(m2, g2)));
            if tol2 < d2 && max_dev < d2 {
                ok = false;
            }
        }
        if !(ok && positive) {
            continue;
        }
        if near(old, c, step) {
            continue;
        }
        let mut bad = 0;
        for &u in &ring {
            mesh.get_mut(u).set_uv(c);
            if loop_area(mesh, u) <= 0.0 {
                bad += 1;
            }
        }
        if bad < 1 {
            let d = ((c.y - old.y) * (c.y - old.y) + (c.x - old.x) * (c.x - old.x)) / w;
            change = change.max(d);
            position(mesh, s, v0);
        } else {
            for &u in &ring {
                mesh.get_mut(u).set_uv(old);
            }
        }
    }
    change
}

/// The kernel's smoothing of the vertices next to the boundary: up to five passes over
/// the inside vertices of the loops at the boundary, while a pass still moves a vertex
/// by more than [`SMOOTH_STEP`] relative to its weight.
pub fn smooth_near_boundary(mesh: &mut UseSet, s: &dyn SmoothSurface, surtol: f64) {
    let faces = loops_near_boundary(mesh, 1);
    for &f in &faces {
        for u in mesh.ring(f) {
            for v in vertex(mesh, u) {
                mesh.set_flag(v, COLLECTED, false);
            }
        }
    }
    let mut verts = Vec::new();
    for &f in &faces {
        for u in mesh.ring(f) {
            if mesh.get(u).flags & COLLECTED != 0 {
                continue;
            }
            for v in vertex(mesh, u) {
                mesh.set_flag(v, COLLECTED, true);
            }
            if is_interior(mesh, u) {
                verts.push(u);
            }
        }
    }
    for &f in &faces {
        for u in mesh.ring(f) {
            for v in vertex(mesh, u) {
                mesh.set_flag(v, COLLECTED, false);
            }
        }
    }
    let mut change = 1.0;
    let mut pass = 0;
    while pass < 5 && SMOOTH_STEP < change {
        change = smooth_pass(mesh, s, &verts, surtol, SMOOTH_STEP);
        pass += 1;
    }
}

/// The vertices the plain smoothing moves: one use of every vertex, in creation order,
/// that has no grid-line or seam-side use (unless `with_grid`) and an inside use and no
/// outside one.
fn smoothing_vertices(mesh: &mut UseSet, with_grid: bool) -> Vec<UseId> {
    use super::mesh::{BIT25, SEAM_SIDE};
    for u in &mut mesh.uses {
        u.flags &= !VISITED;
    }
    let mut out = Vec::new();
    for id in 0..mesh.uses.len() {
        let f = mesh.get(id).flags;
        if f & DELETED != 0 || f & VISITED != 0 {
            continue;
        }
        let mut inside = None;
        let mut outside = None;
        let mut fixed = 0;
        for v in vertex(mesh, id) {
            let g = mesh.get(v).flags;
            mesh.set_flag(v, VISITED, true);
            if g & OUTSIDE == 0 {
                inside = Some(v);
            } else {
                outside = Some(v);
            }
            if g & BIT25 != 0 {
                fixed += 1;
            }
            if g & SEAM_SIDE != 0 {
                fixed += 1;
            }
        }
        if (with_grid || fixed < 1)
            && outside.is_none()
            && let Some(v) = inside
        {
            out.push(v);
        }
    }
    for u in &mut mesh.uses {
        u.flags &= !VISITED;
    }
    out
}

/// The kernel's plain smoothing: up to five rounds of moving every inside vertex to the
/// area-weighted centroid of its triangles, each followed by a flip pass, while a round
/// still moves a vertex by more than [`SMOOTH_STEP`] relative to its weight.
pub fn smooth(mesh: &mut UseSet, with_grid: bool, scale: (f64, f64)) {
    let mut verts = smoothing_vertices(mesh, with_grid);
    let mut change = 1.0;
    let mut round = 0;
    while SMOOTH_STEP < change {
        change = 0.0;
        for &v0 in &verts {
            let ring = vertex(mesh, v0);
            let mut w = 0.0;
            let mut dx = 0.0;
            let mut dy = 0.0;
            for &u in &ring {
                let (c, a) = fan_centroid(mesh, u);
                let p = mesh.get(u).uv;
                dx += (c.x - p.x) * a;
                dy += (c.y - p.y) * a;
                w += a;
            }
            if w <= 0.0 {
                continue;
            }
            let dx = dx / w;
            let dy = dy / w;
            // The kernel measures the offset less the position, not the offset alone.
            let p = mesh.get(v0).uv;
            let d = ((dx - p.x) * (dx - p.x) + (dy - p.y) * (dy - p.y)) / w;
            change = change.max(d);
            let mut bad = 0;
            for &u in &ring {
                let q = mesh.get(u).uv;
                mesh.get_mut(u).set_uv(Point2::new(dx + q.x, dy + q.y));
                if loop_area(mesh, u) <= 0.0 {
                    bad += 1;
                }
            }
            if bad > 0 {
                for &u in &ring {
                    let q = mesh.get(u).uv;
                    mesh.get_mut(u).set_uv(Point2::new(q.x - dx, q.y - dy));
                }
            }
        }
        if flip_triangles(mesh, !with_grid, scale, 0.0, None) != 0 {
            verts = smoothing_vertices(mesh, with_grid);
        }
        round += 1;
        if round >= 5 {
            break;
        }
    }
}

/// The sine of the turn at `next(u)`: the cross product of the unit directions into and
/// out of it.
fn corner_sine(mesh: &UseSet, u: UseId) -> f64 {
    let n = mesh.get(u).next;
    let nn = mesh.get(n).next;
    let (p, q, r) = (mesh.get(u).uv, mesh.get(n).uv, mesh.get(nn).uv);
    let unit = |x: f64, y: f64| {
        let l = (x * x + y * y).sqrt();
        if l == 0.0 { (0.0, 0.0) } else { (x / l, y / l) }
    };
    let a = unit(q.x - p.x, q.y - p.y);
    let b = unit(r.x - q.x, r.y - q.y);
    b.1 * a.0 - b.0 * a.1
}

/// Splits every inside loop that is not a triangle (a quadrilateral) along the diagonal
/// through the pair of opposite corners whose smaller turn sine is smaller (a corner that
/// is nearly straight, or folded back); on a tie, the diagonal not through its first use.
pub fn split_quads(mesh: &mut UseSet) {
    for id in 0..mesh.uses.len() {
        let f = mesh.get(id).flags;
        if f & DELETED != 0 || f & OUTSIDE != 0 {
            continue;
        }
        let p1 = mesh.get(id).next;
        let p2 = mesh.get(p1).next;
        let p3 = mesh.get(p2).next;
        if p1 == id || p2 == id || p3 == id {
            continue;
        }
        let a = corner_sine(mesh, p2).min(corner_sine(mesh, id));
        let b = corner_sine(mesh, p3).min(corner_sine(mesh, p1));
        if b < a {
            join(mesh, id, p2);
        } else {
            join(mesh, p1, p3);
        }
    }
}

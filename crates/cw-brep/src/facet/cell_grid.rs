//! Grid lines for a spline face, laid by refining a grid of surface points.
//!
//! The face's parameter box starts with lines from the control net (where the net bends)
//! and its discontinuities. Every grid edge is then tested; an edge that strays from the
//! surface, turns its normal too far, runs too long or spans a twisted cell is halved, and
//! the new line runs across the whole face. Columns and rows take turns until no new
//! column appears (at most five rounds). The lines are the grid's rows and columns; the
//! largest model length per unit parameter over the edges kept is the grid's scale.

use cw_math::Point2;
use cw_math::eval::SurfaceEvaluator;
use cw_nurbs::NurbsSurface;

const RESABS: f64 = 1e-6;
const RESNOR: f64 = 1e-10;
/// The knot tolerance lines are told apart by.
const KNOT_TOL: f64 = 1e-10;
/// The parameter nudge used where the surface normal vanishes.
const NUDGE: f64 = 1.0 / 65536.0;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len_sq(a: V3) -> f64 {
    dot(a, a)
}
fn unit(a: V3) -> V3 {
    let l = len_sq(a).sqrt();
    if l < RESABS * RESABS {
        [0.0; 3]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}
fn lerp(a: V3, b: V3, wa: f64, wb: f64) -> V3 {
    [
        a[0] * wa + b[0] * wb,
        a[1] * wa + b[1] * wb,
        a[2] * wa + b[2] * wb,
    ]
}
fn is_zero(a: V3, tol: f64) -> bool {
    a.iter().all(|c| c.abs() < tol)
}
fn parallel(a: V3, b: V3) -> bool {
    len_sq(cross(a, b)) < RESNOR * RESNOR
}

/// What a direction's lines must satisfy.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellGridOptions {
    /// The surface (chord) tolerance.
    pub surface_tolerance: f64,
    /// The longest grid edge; 0 for no limit.
    pub max_edge_length: f64,
    /// The normal tolerance in degrees.
    pub normal_tolerance: f64,
    /// The most lines in either direction.
    pub max_lines: f64,
    /// The volume of the body's box, which sets how sharp a bend in the control net must
    /// be to mark a starting line.
    pub body_volume: f64,
}

/// A spline face's grid lines and the parameter scales the triangulation evens out.
#[derive(Debug, Clone, PartialEq)]
pub struct CellGrid {
    /// U lines, ascending.
    pub u: Vec<f64>,
    /// V lines, ascending.
    pub v: Vec<f64>,
    /// The largest model length per unit u over the grid edges kept.
    pub scale_u: f64,
    /// The largest model length per unit v over the grid edges kept.
    pub scale_v: f64,
}

/// A grid point: its parameters, surface point and unit normal, the squared length of
/// the surface's cross derivative, and its neighbours.
#[derive(Debug, Clone, Copy, Default)]
struct Node {
    u: f64,
    v: f64,
    p: V3,
    n: V3,
    area: f64,
    left: Option<usize>,
    right: Option<usize>,
    down: Option<usize>,
    up: Option<usize>,
}

/// A sorted map from a line's parameter to one of its nodes; inserting a key that is
/// already there keeps the first node.
#[derive(Debug, Default, Clone)]
struct Lines(Vec<(f64, usize)>);

impl Lines {
    fn insert(&mut self, key: f64, node: usize) {
        match self.0.binary_search_by(|e| e.0.total_cmp(&key)) {
            Ok(_) => {}
            Err(i) => self.0.insert(i, (key, node)),
        }
    }
    /// The first entry after `key`.
    fn after(&self, key: f64) -> Option<(f64, usize)> {
        let i = self.0.partition_point(|e| e.0 <= key);
        self.0.get(i).copied()
    }
}

struct Opts {
    tol: f64,
    max_lines: f64,
    max_edge2: f64,
    cos: f64,
    tol2: f64,
}

impl Opts {
    fn new(o: &CellGridOptions) -> Self {
        Self {
            tol: o.surface_tolerance,
            max_lines: o.max_lines,
            max_edge2: o.max_edge_length * o.max_edge_length,
            cos: (o.normal_tolerance * std::f64::consts::PI / 180.0).cos(),
            tol2: o.surface_tolerance * o.surface_tolerance,
        }
    }
}

struct Builder<'a> {
    s: &'a NurbsSurface,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    poles_u: usize,
    poles_v: usize,
    /// Largest model length per unit parameter, u and v.
    scale_u: f64,
    scale_v: f64,
    /// The finest and coarsest line spacings, u and v.
    gmin_u: f64,
    gmin_v: f64,
    gmax_u: f64,
    gmax_v: f64,
    /// The largest squared cross derivative over three samples.
    area: f64,
    disc_u: Vec<f64>,
    disc_v: Vec<f64>,
    pending_u: Lines,
    pending_v: Lines,
    nodes: Vec<Node>,
    root: Option<usize>,
    vlines: Lines,
    ulines: Lines,
    ou: Opts,
    ov: Opts,
}

/// The node at `(u, v)`; `None` when the surface cannot be evaluated there.
struct Eval {
    u: f64,
    v: f64,
    p: V3,
    n: V3,
    area: f64,
}

impl Builder<'_> {
    fn point(&self, u: f64, v: f64) -> Option<(V3, V3, V3)> {
        let d = self.s.evaluate(Point2::new(u, v), 1).ok()?;
        let p = [d.point.x, d.point.y, d.point.z];
        let su = [d.du.x, d.du.y, d.du.z];
        let sv = [d.dv.x, d.dv.y, d.dv.z];
        Some((p, su, sv))
    }

    fn eval(&self, u: f64, v: f64) -> Eval {
        let (p, su, sv) = self.point(u, v).unwrap_or(([0.0; 3], [0.0; 3], [0.0; 3]));
        let c = cross(su, sv);
        let mut n = unit(c);
        if is_zero(n, RESABS) {
            let mut du = 0.0;
            let mut dv = 0.0;
            if self.poles_u != 0 {
                du = if KNOT_TOL <= (u - self.u0).abs() {
                    -NUDGE
                } else {
                    NUDGE
                };
            }
            if self.poles_v != 0 {
                dv = if KNOT_TOL <= (v - self.v0).abs() {
                    -NUDGE
                } else {
                    NUDGE
                };
            }
            if self.poles_u == 0 && self.poles_v == 0 {
                if KNOT_TOL <= (u - self.u0).abs() {
                    if (u - self.u1).abs() < KNOT_TOL {
                        du = -NUDGE;
                    }
                } else {
                    du = NUDGE;
                }
                if KNOT_TOL <= (v - self.v0).abs() {
                    if (v - self.v1).abs() < KNOT_TOL {
                        dv = -NUDGE;
                    }
                } else {
                    dv = NUDGE;
                }
            }
            if let Some((_, su, sv)) = self.point(u + du, v + dv) {
                n = unit(cross(su, sv));
            }
        }
        Eval {
            u,
            v,
            p,
            n,
            area: len_sq(c),
        }
    }

    fn pos(&self, u: f64, v: f64) -> V3 {
        self.point(u, v).map_or([0.0; 3], |e| e.0)
    }

    fn make(&mut self, e: &Eval) -> usize {
        self.nodes.push(Node {
            u: e.u,
            v: e.v,
            p: e.p,
            n: e.n,
            area: e.area,
            ..Node::default()
        });
        self.nodes.len() - 1
    }

    fn root_node(&mut self, e: &Eval) -> usize {
        let r = self.make(e);
        self.root = Some(r);
        self.vlines.insert(e.v, r);
        self.ulines.insert(e.u, r);
        r
    }

    /// A node above `p` at `e`, linked into its row.
    fn insert_above(&mut self, p: usize, e: &Eval) -> Option<usize> {
        let root = self.root?;
        if (self.nodes[p].v - e.v).abs() < KNOT_TOL {
            return None;
        }
        let up = self.nodes[p].up;
        let left = self.nodes[p].left;
        if let Some(l) = left
            && self.nodes[l].up.is_none()
        {
            return None;
        }
        let n = self.make(e);
        if let Some(up) = up {
            self.nodes[n].up = Some(up);
            self.nodes[up].down = Some(n);
        }
        self.nodes[n].down = Some(p);
        self.nodes[p].up = Some(n);
        let nv = self.nodes[n].v;
        let right_up = |b: &Self| {
            let r = b.nodes[p].right?;
            let ru = b.nodes[r].up?;
            ((b.nodes[ru].v - nv).abs() < KNOT_TOL).then_some(ru)
        };
        if KNOT_TOL <= (self.nodes[root].u - self.nodes[n].u).abs() {
            if self.nodes[n].left.is_none()
                && let Some(l) = left
            {
                let lu = self.nodes[l].up.expect("checked above");
                if (self.nodes[lu].v - nv).abs() < KNOT_TOL {
                    if let Some(r) = self.nodes[lu].right.or_else(|| right_up(self)) {
                        self.nodes[n].right = Some(r);
                        self.nodes[r].left = Some(n);
                    }
                    self.nodes[n].left = Some(lu);
                    self.nodes[lu].right = Some(n);
                    return Some(n);
                }
                if let Some(r) = right_up(self) {
                    self.nodes[n].right = Some(r);
                    self.nodes[r].left = Some(n);
                    return Some(n);
                }
            }
        } else {
            if let Some(r) = right_up(self) {
                self.nodes[n].right = Some(r);
                self.nodes[r].left = Some(n);
            }
            self.vlines.insert(nv, n);
        }
        Some(n)
    }

    /// A node to the right of `p` at `e`, linked into its column.
    fn insert_right(&mut self, p: usize, e: &Eval) -> Option<usize> {
        let root = self.root?;
        if (self.nodes[p].u - e.u).abs() < KNOT_TOL {
            return None;
        }
        let right = self.nodes[p].right;
        let down = self.nodes[p].down;
        if let Some(d) = down
            && self.nodes[d].right.is_none()
        {
            return None;
        }
        let n = self.make(e);
        if let Some(r) = right {
            self.nodes[n].right = Some(r);
            self.nodes[r].left = Some(n);
        }
        self.nodes[n].left = Some(p);
        self.nodes[p].right = Some(n);
        let nu = self.nodes[n].u;
        let up_right = |b: &Self| {
            let u = b.nodes[p].up?;
            let ur = b.nodes[u].right?;
            ((b.nodes[ur].u - nu).abs() < KNOT_TOL).then_some(ur)
        };
        if KNOT_TOL <= (self.nodes[root].v - self.nodes[n].v).abs() {
            if self.nodes[n].down.is_none()
                && let Some(d) = down
            {
                let dr = self.nodes[d].right.expect("checked above");
                if (self.nodes[dr].u - nu).abs() < KNOT_TOL {
                    if let Some(u) = self.nodes[dr].up.or_else(|| up_right(self)) {
                        self.nodes[n].up = Some(u);
                        self.nodes[u].down = Some(n);
                    }
                    self.nodes[n].down = Some(dr);
                    self.nodes[dr].up = Some(n);
                    return Some(n);
                }
                if let Some(u) = up_right(self) {
                    self.nodes[n].up = Some(u);
                    self.nodes[u].down = Some(n);
                    return Some(n);
                }
            }
        } else {
            if let Some(u) = up_right(self) {
                self.nodes[n].up = Some(u);
                self.nodes[u].down = Some(n);
            }
            self.ulines.insert(nu, n);
        }
        Some(n)
    }

    /// Records a grid edge that is kept: the smallest gap and the largest model length per
    /// unit parameter in its direction.
    fn keep(&mut self, a: usize, b: usize) {
        let (na, nb) = (self.nodes[a], self.nodes[b]);
        let du = nb.u - na.u;
        let dv = nb.v - na.v;
        let l = len_sq(sub(nb.p, na.p)).sqrt();
        if du <= dv {
            if self.gmin_v <= dv + 1e-11 && KNOT_TOL <= dv.abs() {
                let r = l / KNOT_TOL.max(dv);
                if self.scale_v < r {
                    self.scale_v = r;
                }
            }
        } else if self.gmin_u <= du + 1e-11 && KNOT_TOL <= du.abs() {
            let r = l / KNOT_TOL.max(du);
            if self.scale_u < r {
                self.scale_u = r;
            }
        }
    }

    /// Whether the edge from `a` to `b` must be halved; the midpoint comes back with it.
    fn split(&mut self, a: usize, b: usize, v_edge_opts: bool) -> (bool, Eval) {
        let (na, nb) = (self.nodes[a], self.nodes[b]);
        let o = if v_edge_opts { &self.ov } else { &self.ou };
        let (tol, cos, tol2, max_edge2) = (o.tol, o.cos, o.tol2, o.max_edge2);
        let du = nb.u - na.u;
        let dv = nb.v - na.v;
        let big = du.max(dv);
        let along_v = du <= dv;
        let (gmax, gmin, range, d) = if along_v {
            (self.gmax_v, self.gmin_v, self.v1 - self.v0, dv)
        } else {
            (self.gmax_u, self.gmin_u, self.u1 - self.u0, du)
        };
        let mut thin = range <= gmin * 0.0625 + d * 4.0;
        let mid = self.eval(na.u + du * 0.5, na.v + dv * 0.5);
        if big < gmin + gmin {
            self.keep(a, b);
            return (false, mid);
        }
        let r2 = RESABS * RESABS * 361.0;
        let t2 = ((tol + tol) - RESABS).powi(2).max(r2);
        let ma = sub(mid.p, na.p);
        let mb = sub(nb.p, mid.p);
        let (mut degen, mut fa, mut fb) = (false, false, false);
        if len_sq(ma) < t2 || len_sq(mb) < t2 {
            if len_sq(ma) < r2 || len_sq(mb) < r2 {
                self.keep(a, b);
                return (false, mid);
            }
            thin = false;
            degen = true;
            fa = na.area * 100.0 < self.area;
            fb = nb.area * 100.0 < self.area;
        }
        let ab = sub(nb.p, na.p);
        let c = unit(ab);
        let m1 = unit(ma);
        let m2 = unit(mb);
        let chord2 = len_sq(ab);
        let mut dev2 = if degen {
            0.0
        } else {
            len_sq(sub(mid.p, lerp(na.p, nb.p, 0.5, 0.5)))
        };
        let sin2 = 1.0 - cos * cos;
        let mut n_ab = if fa || fb { 1.0 } else { dot(na.n, nb.n) };
        let e_a = if fa {
            0.0
        } else {
            dot(m1, na.n).powi(2).max(dot(c, na.n).powi(2))
        };
        let e_b = if fb {
            0.0
        } else {
            dot(m2, nb.n).powi(2).max(dot(c, nb.n).powi(2))
        };
        let kink = dot(m2, m1);
        if n_ab < cos && (parallel(na.n, mid.n) || parallel(nb.n, mid.n)) {
            n_ab = 1.0;
        }
        if thin {
            let p1 = self.pos(na.u + du * 0.381, na.v + dv * 0.381);
            let d1 = len_sq(sub(p1, lerp(nb.p, na.p, 0.381, 0.619)));
            let d1 = if d1 <= dev2 { dev2 } else { d1 };
            let p2 = self.pos(na.u + du * 0.619, na.v + dv * 0.619);
            let d2 = len_sq(sub(p2, lerp(na.p, nb.p, 0.381, 0.619)));
            dev2 = if d2 <= d1 { d1 } else { d2 };
        }
        let yes = (0.0 < tol2 && tol2 < dev2)
            || gmax + 1e-11 < big
            || n_ab < 0.0
            || kink < 0.866_025_403_784_438_6
            || (0.0 < cos && (n_ab < cos || sin2 < e_a || sin2 < e_b))
            || chord2 <= dev2 + 1e-11
            || (0.0 < max_edge2 && max_edge2 + 1e-11 < chord2);
        if yes {
            return (true, mid);
        }
        if self.twisted(&na, &nb, along_v, tol2, big, range, d) {
            return (true, mid);
        }
        self.keep(a, b);
        (false, mid)
    }

    /// The test on the cell beside the edge from `a` to `b` (to its left for an edge along
    /// v, below it for one along u): whether the surface at the cell's middle strays from
    /// the cell's diagonal.
    #[allow(clippy::too_many_arguments)]
    fn twisted(
        &self,
        a: &Node,
        b: &Node,
        along_v: bool,
        tol2: f64,
        big: f64,
        range: f64,
        d: f64,
    ) -> bool {
        if tol2 < RESABS * RESABS * 100.0 {
            return false;
        }
        if d * 16.0 + 1e-11 < range {
            return false;
        }
        let (c, dn) = if along_v {
            (a.left, b.left)
        } else {
            (a.down, b.down)
        };
        let (Some(c), Some(dn)) = (c, dn) else {
            return false;
        };
        let (c, dn) = (self.nodes[c], self.nodes[dn]);
        let m1 = sub(lerp(dn.p, b.p, 0.5, 0.5), lerp(c.p, a.p, 0.5, 0.5));
        let m2 = sub(lerp(dn.p, c.p, 0.5, 0.5), lerp(a.p, b.p, 0.5, 0.5));
        if len_sq(m1) * 16.0 < len_sq(m2) {
            return false;
        }
        if big + 1e-11 <= range {
            let (lo, hi, x) = if along_v {
                let h = a.u - c.u;
                (
                    a.v * h,
                    b.v * h,
                    (a.u - self.u0) * (b.v - a.v) + h * self.v0,
                )
            } else {
                let h = a.v - c.v;
                (
                    a.u * h,
                    b.u * h,
                    (a.v - self.v0) * (b.u - a.u) + h * self.u0,
                )
            };
            // Outside the range, or not a number.
            let beyond = matches!(
                x.partial_cmp(&(hi + 1e-11)),
                None | Some(std::cmp::Ordering::Greater)
            );
            if x + 1e-11 < lo || beyond {
                return false;
            }
            let diag1 = sub(dn.p, a.p);
            let diag2 = sub(c.p, b.p);
            let t4 = tol2 * 4.0;
            let d5 = dot(dn.n, a.n);
            let d6 = dot(c.n, b.n);
            let wide = if len_sq(diag1) * (1.0 - d5.abs()) < (d5.abs() + 1.0) * t4 {
                (d6.abs() + 1.0) * t4 <= len_sq(diag2) * (1.0 - d6.abs())
            } else {
                true
            };
            if !wide {
                return false;
            }
        }
        let centre = lerp(b.p, c.p, 0.5, 0.5);
        let (pu, pv) = if along_v {
            ((a.u - c.u) * 0.5 + c.u, (b.v - a.v) * 0.5 + a.v)
        } else {
            ((b.u - a.u) * 0.5 + a.u, (a.v - c.v) * 0.5 + c.v)
        };
        let s = self.pos(pu, pv);
        tol2 < len_sq(sub(s, centre))
    }

    /// Halves the column edge from `a` up to `b` as long as it needs it; every halving
    /// lays a new row from the first column to `a`'s.
    fn refine_column(&mut self, a: usize, b: usize) -> usize {
        let (yes, mid) = self.split(a, b, true);
        if !yes {
            return 0;
        }
        let Some(n) = self.insert_above(a, &mid) else {
            return 1;
        };
        let nv = self.nodes[n].v;
        let mut last = n;
        let mut l = self.nodes[a].left;
        while let Some(li) = l {
            let e = self.eval(self.nodes[li].u, nv);
            match self.insert_above(li, &e) {
                Some(x) => last = x,
                None => return 1,
            }
            l = self.nodes[li].left;
        }
        self.pending_v.insert(nv, last);
        let r = self.refine_column(a, n);
        r + 1 + self.refine_column(n, b)
    }

    /// The row counterpart of [`refine_column`](Self::refine_column).
    fn refine_row(&mut self, a: usize, b: usize) -> usize {
        let (yes, mid) = self.split(a, b, false);
        if !yes {
            return 0;
        }
        let Some(n) = self.insert_right(a, &mid) else {
            return 1;
        };
        let nu = self.nodes[n].u;
        let mut last = n;
        let mut d = self.nodes[a].down;
        while let Some(di) = d {
            let e = self.eval(nu, self.nodes[di].v);
            match self.insert_right(di, &e) {
                Some(x) => last = x,
                None => return 1,
            }
            d = self.nodes[di].down;
        }
        self.pending_u.insert(nu, last);
        let r = self.refine_row(a, n);
        r + 1 + self.refine_row(n, b)
    }

    /// Lays the starting rows (`list`, the discontinuities, the top) up the first column.
    fn start_rows(&mut self, list: &[f64], it: &mut usize, cur: &mut usize, target: f64) -> bool {
        if *it < list.len() {
            let mut v = list[*it];
            let mut th = self.gmin_v * 16.0;
            while v < target - th {
                if th + self.nodes[*cur].v <= v {
                    let e = self.eval(self.u0, v);
                    let n = self.insert_above(*cur, &e);
                    if let Some(n) = n {
                        self.pending_v.insert(v, n);
                    }
                    match n {
                        Some(n) => *cur = n,
                        None => return false,
                    }
                }
                *it += 1;
                if *it == list.len() {
                    break;
                }
                v = list[*it];
                th = self.gmin_v * 16.0;
            }
        }
        let e = self.eval(self.u0, target);
        let n = self.insert_above(*cur, &e);
        if let Some(n) = n {
            self.pending_v.insert(target, n);
            *cur = n;
            true
        } else {
            false
        }
    }

    /// Lays the starting columns along the first row.
    fn start_columns(
        &mut self,
        list: &[f64],
        it: &mut usize,
        cur: &mut usize,
        target: f64,
    ) -> bool {
        if *it < list.len() {
            let mut u = list[*it];
            let mut th = self.gmin_u * 16.0;
            while u < target - th {
                if th + self.nodes[*cur].u <= u {
                    let e = self.eval(u, self.v0);
                    let n = self.insert_right(*cur, &e);
                    if let Some(n) = n {
                        self.pending_u.insert(u, n);
                    }
                    match n {
                        Some(n) => *cur = n,
                        None => return false,
                    }
                }
                *it += 1;
                if *it == list.len() {
                    break;
                }
                u = list[*it];
                th = self.gmin_u * 16.0;
            }
        }
        let e = self.eval(target, self.v0);
        let n = self.insert_right(*cur, &e);
        if let Some(n) = n {
            self.pending_u.insert(target, n);
            *cur = n;
            true
        } else {
            false
        }
    }

    fn start(&mut self, ulist: &[f64], vlist: &[f64]) -> bool {
        let e = self.eval(self.u0, self.v0);
        let root = self.root_node(&e);
        self.pending_u.insert(self.u0, root);
        self.pending_v.insert(self.v0, root);
        let mut cur = root;
        let mut it = 0;
        for d in self.disc_v.clone() {
            if self.gmin_v + self.v0 <= d {
                if self.v1 - self.gmin_v < d {
                    break;
                }
                if self.gmin_v < (d - self.nodes[cur].v).abs()
                    && !self.start_rows(vlist, &mut it, &mut cur, d)
                {
                    return false;
                }
            }
        }
        if !self.start_rows(vlist, &mut it, &mut cur, self.v1) {
            return false;
        }
        let mut cur = root;
        let mut it = 0;
        for d in self.disc_u.clone() {
            if self.gmin_u + self.u0 <= d {
                if self.u1 - self.gmin_u < d {
                    break;
                }
                if self.gmin_u < (d - self.nodes[cur].u).abs()
                    && !self.start_columns(ulist, &mut it, &mut cur, d)
                {
                    return false;
                }
            }
        }
        self.start_columns(ulist, &mut it, &mut cur, self.u1)
    }

    /// Fills and tests every pending column, bottom to top.
    fn walk_columns(&mut self) -> bool {
        let pending = std::mem::take(&mut self.pending_u);
        for &(u, base) in &pending.0 {
            let mut cur = base;
            let mut up = self.nodes[cur].up;
            let Some(&(first, _)) = self.vlines.0.first() else {
                continue;
            };
            let mut key = self.vlines.after(first);
            while let Some((k, _)) = key {
                let next = match up {
                    Some(x) if (self.nodes[x].v - k).abs() < KNOT_TOL => x,
                    _ => {
                        let e = self.eval(u, k);
                        let Some(n) = self.insert_above(cur, &e) else {
                            return false;
                        };
                        if self.nodes[n].left.is_none()
                            && KNOT_TOL <= (u - self.u0).abs()
                            && !self.fill_row(cur, n)
                        {
                            return false;
                        }
                        n
                    }
                };
                self.refine_column(cur, next);
                cur = next;
                up = self.nodes[next].up;
                key = self.vlines.after(k);
            }
        }
        true
    }

    /// Lays the row of a new node `n` (above `cur`) from the nearest column to its left
    /// that has the row.
    fn fill_row(&mut self, cur: usize, n: usize) -> bool {
        let nv = self.nodes[n].v;
        let mut l = self.nodes[cur].left;
        let found = loop {
            let Some(li) = l else {
                return false;
            };
            if let Some(lu) = self.nodes[li].up
                && (nv - self.nodes[lu].v).abs() < KNOT_TOL
            {
                break lu;
            }
            l = self.nodes[li].left;
        };
        let Some(d) = self.nodes[found].down else {
            return false;
        };
        let mut p = self.nodes[d].right;
        while let Some(pi) = p {
            if pi == cur {
                break;
            }
            let e = self.eval(self.nodes[pi].u, nv);
            if self.insert_above(pi, &e).is_none() {
                if let Some(pl) = self.nodes[pi].left
                    && let Some(plu) = self.nodes[pl].up
                {
                    self.nodes[plu].right = Some(n);
                    self.nodes[n].left = Some(plu);
                }
                return false;
            }
            p = self.nodes[pi].right;
        }
        true
    }

    /// Fills and tests every pending row, left to right.
    fn walk_rows(&mut self) -> bool {
        let pending = std::mem::take(&mut self.pending_v);
        for &(v, base) in &pending.0 {
            let mut cur = base;
            let mut right = self.nodes[cur].right;
            let Some(&(first, _)) = self.ulines.0.first() else {
                continue;
            };
            let mut key = self.ulines.after(first);
            while let Some((k, _)) = key {
                let next = match right {
                    Some(x) if (self.nodes[x].u - k).abs() < KNOT_TOL => x,
                    _ => {
                        let e = self.eval(k, v);
                        let Some(n) = self.insert_right(cur, &e) else {
                            return false;
                        };
                        if self.nodes[n].down.is_none()
                            && KNOT_TOL <= (v - self.v0).abs()
                            && !self.fill_column(cur, n)
                        {
                            return false;
                        }
                        n
                    }
                };
                self.refine_row(cur, next);
                cur = next;
                right = self.nodes[next].right;
                key = self.ulines.after(k);
            }
        }
        true
    }

    /// The column counterpart of [`fill_row`](Self::fill_row).
    fn fill_column(&mut self, cur: usize, n: usize) -> bool {
        let nu = self.nodes[n].u;
        let mut d = self.nodes[cur].down;
        let found = loop {
            let Some(di) = d else {
                return false;
            };
            if let Some(dr) = self.nodes[di].right
                && (nu - self.nodes[dr].u).abs() < KNOT_TOL
            {
                break dr;
            }
            d = self.nodes[di].down;
        };
        let Some(l) = self.nodes[found].left else {
            return false;
        };
        let mut p = self.nodes[l].up;
        while let Some(pi) = p {
            if pi == cur {
                break;
            }
            let e = self.eval(nu, self.nodes[pi].v);
            if self.insert_right(pi, &e).is_none() {
                if let Some(pd) = self.nodes[pi].down
                    && let Some(pdr) = self.nodes[pd].right
                {
                    self.nodes[pdr].up = Some(n);
                    self.nodes[n].down = Some(pdr);
                }
                return false;
            }
            p = self.nodes[pi].up;
        }
        true
    }

    fn refine(&mut self) -> bool {
        if self.pending_u.0.is_empty() {
            return true;
        }
        let mut pass = 0;
        loop {
            if 4 < pass {
                break;
            }
            pass += 1;
            if !self.walk_columns() || !self.walk_rows() {
                return false;
            }
            if self.pending_u.0.is_empty() {
                break;
            }
        }
        true
    }
}

/// The starting lines of one direction from the control net: the ends, the Greville
/// points of control points where rows of the net bend or turn, and (on a net of fewer
/// than eight points along the direction) a weighted middle before each.
struct NetLines<'a> {
    cps: &'a [V3],
    nv: usize,
    /// Count along the direction and across it.
    m: usize,
    rows: usize,
    deg: usize,
    knots: Vec<f64>,
    along_u: bool,
    marks: Vec<f64>,
    cnt: Vec<i32>,
}

impl NetLines<'_> {
    fn idx(&self, row: usize, k: usize) -> usize {
        if self.along_u {
            k * self.nv + row
        } else {
            row * self.nv + k
        }
    }

    /// Marks where the control row `row` bends (curvature changes or flips) or turns.
    fn walk_row(&mut self, row: usize, normal_deg: f64, tol: f64) {
        let mut maxang = normal_deg * std::f64::consts::PI / 180.0;
        if maxang < RESABS {
            maxang = 0.52;
        }
        let pt = |s: &Self, k: usize| s.cps[s.idx(row, k)];
        let mut d0 = sub(pt(self, 1), pt(self, 0));
        let mut l0 = len_sq(d0).sqrt();
        if RESABS <= l0 {
            if l0 != 0.0 {
                d0 = [d0[0] / l0, d0[1] / l0, d0[2] / l0];
            }
        } else {
            l0 = 0.0;
        }
        let mut prev_curv_mark = RESABS;
        let mut prev_curv = 0.0;
        let mut cur_cross = [0.0; 3];
        let mut prev_cross = [0.0; 3];
        if self.m < 3 {
            return;
        }
        for k in 0..self.m - 2 {
            let mut d1 = sub(pt(self, k + 2), pt(self, k + 1));
            let mut l1 = len_sq(d1).sqrt();
            if l1 < RESABS {
                l1 = 0.0;
            }
            let mut ang = std::f64::consts::PI;
            let curv;
            if l0 == 0.0 || l1 == 0.0 {
                ang = 0.0;
                curv = RESABS;
            } else {
                let mut ch = sub(pt(self, k + 2), pt(self, k));
                let t = dot(d0, ch);
                ch = [ch[0] - t * d0[0], ch[1] - t * d0[1], ch[2] - t * d0[2]];
                let mut c =
                    len_sq(ch).sqrt() * (self.deg as f64 - 1.0) / (self.deg as f64 * l0 * l0);
                if k != 0 {
                    c = (c + prev_curv) * 0.5;
                }
                curv = if RESABS <= c { c } else { RESABS };
                d1 = [d1[0] / l1, d1[1] / l1, d1[2] / l1];
                let dd = dot(d0, d1);
                if 0.999_999 <= dd || dd <= -0.999_999 {
                    ang = 0.0;
                } else {
                    if dd <= 1.0 {
                        if -1.0 <= dd {
                            ang = dd.acos();
                        }
                    } else {
                        ang = 0.0;
                    }
                    let z = |x: f64| if x.abs() < RESABS { 0.0 } else { x };
                    cur_cross = [
                        z(d1[2] * d0[1] - d1[1] * d0[2]),
                        z(d1[0] * d0[2] - d1[2] * d0[0]),
                        z(d1[1] * d0[0] - d1[0] * d0[1]),
                    ];
                }
                prev_curv = curv;
            }
            let mut cv = curv;
            if curv == RESABS && l1 + l0 != 0.0 {
                cv = curv / (l1 + l0);
            }
            let flip = !(k == 0
                || is_zero(cur_cross, 0.01)
                || is_zero(prev_cross, 0.01)
                || -0.01 <= dot(prev_cross, cur_cross));
            if tol < 1.0 / cv {
                self.mark(row, k, cv, ang, maxang, flip, &mut prev_curv_mark);
            }
            d0 = d1;
            l0 = l1;
            prev_cross = cur_cross;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn mark(
        &mut self,
        row: usize,
        k: usize,
        curv: f64,
        ang: f64,
        maxang: f64,
        flip: bool,
        prev: &mut f64,
    ) {
        if curv == 0.0 || *prev == 0.0 {
            return;
        }
        let r = (ang / maxang).abs();
        let q = curv / *prev;
        let i0 = self.idx(row, 0);
        if self.marks[i0] == 0.0 {
            *prev = curv;
            self.marks[i0] = curv;
            self.cnt[0] += 1;
        }
        if flip && 0.15 < r {
            *prev = curv;
            let i = self.idx(row, k + 1);
            self.marks[i] = curv;
            self.cnt[k + 1] += if 1.5 < r { 2 } else { 1 };
        }
        if k != 0 && RESABS * 100.0 < (curv - *prev).abs() && (2.0 < q || q < 0.5) {
            *prev = curv;
            let i = self.idx(row, k);
            self.marks[i] = curv;
            self.cnt[k] += 1;
        }
        if k + 3 == self.m {
            *prev = curv;
            let i = self.idx(row, k + 2);
            self.marks[i] = curv;
            self.cnt[k + 2] += 1;
        }
    }

    fn nonzero_in_row(&self, row: usize) -> usize {
        (0..self.m)
            .filter(|&k| self.marks[self.idx(row, k)] != 0.0)
            .count()
    }

    /// The mean of control point `j`'s marks over the rows; its count becomes the row
    /// whose mark is nearest that mean.
    fn weight(&mut self, j: usize) -> f64 {
        if self.cnt[j] == 0 {
            self.cnt[j] = -1;
            return 0.0;
        }
        let vals: Vec<f64> = (0..self.rows)
            .map(|i| self.marks[self.idx(i, j)])
            .filter(|&x| x != 0.0)
            .collect();
        let m = if vals.is_empty() {
            0.0
        } else {
            vals.iter().sum::<f64>() / vals.len() as f64
        };
        let mut best = 1.0 / RESABS;
        for i in 0..self.rows {
            let x = self.marks[self.idx(i, j)];
            if x != 0.0 && (m - x).abs() < best {
                best = (m - x).abs();
                self.cnt[j] = i as i32;
            }
        }
        m
    }

    fn step(&self) -> usize {
        if 8 < self.rows { self.rows / 8 + 1 } else { 1 }
    }

    fn lines(mut self, normal_deg: f64, tol: f64, period: f64) -> Vec<f64> {
        let step = self.step();
        let mut row = 0;
        while row < self.rows {
            self.walk_row(row, normal_deg, tol);
            row += step;
        }
        let m = self.m;
        if 2 < m {
            let mut any = 0;
            let mut multi = false;
            for &c in &self.cnt[1..m - 1] {
                if 0 < c {
                    any += 1;
                }
                if 1 < c {
                    multi = true;
                    break;
                }
            }
            if !multi && 0 < any {
                let mut r = 0;
                while r < self.rows {
                    if 3 < self.nonzero_in_row(r) {
                        for j in 1..m - 1 {
                            if self.marks[self.idx(r, j)] != 0.0 {
                                self.cnt[j] += 1;
                            }
                        }
                    }
                    r += step;
                }
            }
        }
        let deg = self.deg;
        let (inc, f, first) = {
            let k = &self.knots;
            (
                0.0 < k[k.len() - 1] - k[0],
                usize::from(k[deg] == k[deg - 1]),
                k[deg - 1],
            )
        };
        let small = m < 8;
        let w_prev = if small { self.weight(0) } else { 0.0 };
        let mut out = vec![first];
        // A line `g` after `last`: (on a short net) the weighted middle, then `g`, each
        // subdivided when the gap from `last` exceeds a quarter period.
        let push = |out: &mut Vec<f64>, last: f64, g: f64, w: f64| {
            let gap = g - last;
            let fits = period <= 0.0 || gap <= period;
            if small {
                let mid = if w_prev == 0.0 || w == 0.0 {
                    gap * 0.5 + last
                } else {
                    (last * w_prev + w * g) / (w + w_prev)
                };
                if fits {
                    out.push(mid);
                } else {
                    subdivide(out, last, mid, period);
                }
            }
            if fits {
                out.push(g);
            } else {
                let l = out[out.len() - 1];
                subdivide(out, l, g, period);
            }
        };
        for j in 1..m {
            if 1 < self.cnt[j] {
                let w = if small { self.weight(j) } else { w_prev };
                let k = &self.knots;
                let g = k[f + j..f + j + deg].iter().sum::<f64>() / deg as f64;
                let last = out[out.len() - 1];
                let ahead = if inc {
                    last < g
                } else {
                    g < last && RESABS < (last - g).abs()
                };
                if ahead {
                    push(&mut out, last, g, w);
                }
            }
        }
        if -1 < self.cnt[m - 1] {
            let last = out[out.len() - 1];
            let end = self.knots[self.knots.len() - deg];
            if last != end {
                push(&mut out, last, end, w_prev);
            }
        }
        out
    }
}

/// Pushes equal steps from `a` to `b`, none longer than `period`, ending at `b`.
fn subdivide(out: &mut Vec<f64>, a: f64, b: f64, period: f64) {
    if !(a <= b && RESABS <= period) {
        return;
    }
    if a + period < b {
        let n = ((b - a) / period + 1e-11).floor() as i32 + 1;
        if 0 < n {
            for i in 1..n {
                out.push(f64::from(i) * ((b - a) / f64::from(n)) + a);
            }
            out.push(b);
        }
    } else {
        out.push(b);
    }
}

/// Knots without the first and last of the full vector.
fn reduced(full: &[f64]) -> Vec<f64> {
    full[1..full.len() - 1].to_vec()
}

/// Interior knots up to `hi` where the surface's first derivative along the direction
/// jumps: knots of multiplicity at least the degree whose derivatives from either side
/// differ. (The kernel reads these from the surface's discontinuity record; a lofted
/// surface's triple knots, where the surface stays smooth, are not in it.)
fn discontinuities(s: &NurbsSurface, along_u: bool, hi: f64) -> Vec<f64> {
    let (full, deg) = if along_u {
        (s.evaluation_knots_u(), s.degree_u())
    } else {
        (s.evaluation_knots_v(), s.degree_v())
    };
    let (other0, other1) = if along_u {
        let k = s.evaluation_knots_v();
        (k[s.degree_v()], k[k.len() - 1 - s.degree_v()])
    } else {
        let k = s.evaluation_knots_u();
        (k[s.degree_u()], k[k.len() - 1 - s.degree_u()])
    };
    let derivative = |t: f64, w: f64| {
        let p = if along_u {
            Point2::new(t, w)
        } else {
            Point2::new(w, t)
        };
        s.evaluate(p, 1).ok().map(|d| {
            let x = if along_u { d.du } else { d.dv };
            [x.x, x.y, x.z]
        })
    };
    let mut out = Vec::new();
    let mut i = deg + 1;
    while i + deg + 1 < full.len() {
        let t = full[i];
        let mut j = i;
        while j < full.len() && full[j] == t {
            j += 1;
        }
        if deg <= j - i && t <= hi {
            let h = (full[j] - t).min(t - full[i - 1]) * 1e-6;
            let jumps = [0.0, 0.5, 1.0].iter().any(|&f| {
                let w = other0 + (other1 - other0) * f;
                match (derivative(t - h, w), derivative(t + h, w)) {
                    (Some(a), Some(b)) => {
                        let scale = len_sq(a).max(len_sq(b)).sqrt();
                        len_sq(sub(a, b)).sqrt() > scale * 1e-4
                    }
                    _ => false,
                }
            });
            if jumps {
                out.push(t);
            }
        }
        i = j;
    }
    out
}

/// How many ends of each direction collapse to a point.
fn poles(s: &NurbsSurface) -> (usize, usize) {
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let same = |pts: &[cw_math::Point3]| {
        pts.windows(2)
            .all(|w| (w[0] - w[1]).length_squared() < RESABS * RESABS)
    };
    let col = |i: usize| (0..nv).map(|j| s.control_point(i, j)).collect::<Vec<_>>();
    let row = |j: usize| (0..nu).map(|i| s.control_point(i, j)).collect::<Vec<_>>();
    let pu = usize::from(same(&col(0))) + usize::from(same(&col(nu - 1)));
    let pv = usize::from(same(&row(0))) + usize::from(same(&row(nv - 1)));
    (pu, pv)
}

/// The grid of a spline face over its parameter box `ru × rv`; `None` when the box is
/// degenerate or the grid cannot be laid.
#[must_use]
pub fn cell_grid(
    s: &NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    o: &CellGridOptions,
) -> Option<CellGrid> {
    let (u0, u1, v0, v1) = (ru.0, ru.1, rv.0, rv.1);
    let du = u1 - u0;
    let dv = v1 - v0;
    if du.abs() < KNOT_TOL || dv.abs() < KNOT_TOL {
        return None;
    }
    let opts = Opts::new(o);
    let lines = if 1.0 <= opts.max_lines {
        opts.max_lines
    } else {
        1.0
    };
    let gmin_u = (du / lines).max(KNOT_TOL);
    let gmin_v = (dv / lines).max(KNOT_TOL);
    // A closed or periodic direction's lines are at most a quarter of its range apart.
    let quarter = |f: &[f64], d: usize| (f[f.len() - 1 - d] - f[d]) * 0.25 + 1e-11;
    let mut gmax_u = 1e6_f64.max(du + 1e-11);
    let mut gmax_v = 1e6_f64.max(dv + 1e-11);
    if s.is_periodic_u() || s.is_closed_u() {
        let q = quarter(s.evaluation_knots_u(), s.degree_u());
        if q < du {
            gmax_u = q;
        }
    }
    if s.is_periodic_v() || s.is_closed_v() {
        let q = quarter(s.evaluation_knots_v(), s.degree_v());
        if q < dv {
            gmax_v = q;
        }
    }
    let (poles_u, poles_v) = poles(s);
    let fu = s.evaluation_knots_u().to_vec();
    let fv = s.evaluation_knots_v().to_vec();
    let mut b = Builder {
        s,
        u0,
        u1,
        v0,
        v1,
        poles_u,
        poles_v,
        scale_u: 0.0,
        scale_v: 0.0,
        gmin_u,
        gmin_v,
        gmax_u,
        gmax_v,
        area: 1e-11,
        disc_u: discontinuities(s, true, u1),
        disc_v: discontinuities(s, false, v1),
        pending_u: Lines::default(),
        pending_v: Lines::default(),
        nodes: Vec::new(),
        root: None,
        vlines: Lines::default(),
        ulines: Lines::default(),
        ov: Opts::new(o),
        ou: opts,
    };
    let mut t = 0.2;
    while t < 1.0 {
        if let Some((_, su, sv)) = b.point(u0 + t * du, v0 + t * dv) {
            let a = len_sq(cross(su, sv));
            if b.area < a {
                b.area = a;
            }
        }
        t += 0.3;
    }
    let cps: Vec<V3> = s.control_points().iter().map(|p| [p.x, p.y, p.z]).collect();
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let vol = if o.body_volume <= 1e-11 {
        1.0
    } else {
        o.body_volume
    };
    let tol = RESABS.max(vol.powf(0.33) * 0.001);
    let net = |along_u: bool| NetLines {
        cps: &cps,
        nv,
        m: if along_u { nu } else { nv },
        rows: if along_u { nv } else { nu },
        deg: if along_u { s.degree_u() } else { s.degree_v() },
        knots: reduced(if along_u { &fu } else { &fv }),
        along_u,
        marks: vec![0.0; nu * nv],
        cnt: vec![0; if along_u { nu } else { nv }],
    };
    let period = |along_u: bool| {
        let (periodic, f, d) = if along_u {
            (s.is_periodic_u(), &fu, s.degree_u())
        } else {
            (s.is_periodic_v(), &fv, s.degree_v())
        };
        if periodic {
            (f[f.len() - 1 - d] - f[d]) * 0.25
        } else {
            0.0
        }
    };
    let ulist = net(true).lines(o.normal_tolerance, tol, period(true));
    let vlist = net(false).lines(o.normal_tolerance, tol, period(false));
    if !b.start(&ulist, &vlist) || !b.refine() {
        return None;
    }
    if b.ulines.0.len() < 2 || b.vlines.0.len() < 2 {
        return None;
    }
    Some(CellGrid {
        u: b.ulines.0.iter().map(|e| e.0).collect(),
        v: b.vlines.0.iter().map(|e| e.0).collect(),
        scale_u: b.scale_u,
        scale_v: b.scale_v,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// P(u, v) = (u, 2v, u²): a single span each way, bent along u.
    fn parabolic_sheet() -> NurbsSurface {
        let cps: Vec<cw_math::Point3> = [
            [0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.5, 2.0, 0.0],
            [1.0, 0.0, 1.0],
            [1.0, 2.0, 1.0],
        ]
        .iter()
        .map(|p| cw_math::Point3::new(p[0], p[1], p[2]))
        .collect();
        NurbsSurface::create(
            2,
            1,
            3,
            2,
            &cps,
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            cw_nurbs::properties::NurbsSurfaceProperties::NONE,
            cw_nurbs::properties::NurbsSurfaceProperties::NONE,
        )
        .expect("sheet")
    }

    /// The lines halve spans: on a single-span sheet every line is a dyadic fraction of
    /// the range, the lines run from end to end, no span's chord is longer than the
    /// maximum edge, and the scales are the model lengths per unit parameter the split
    /// tests met (exactly 2 along the straight v).
    #[test]
    fn a_single_span_sheet_is_halved_to_the_edge_length() {
        let o = CellGridOptions {
            surface_tolerance: 1e-3,
            max_edge_length: 0.3,
            normal_tolerance: 30.0,
            max_lines: 512.0,
            body_volume: 2.0,
        };
        let s = parabolic_sheet();
        let g = cell_grid(&s, (0.0, 1.0), (0.0, 1.0), &o).expect("grid");
        let at = |u: f64, v: f64| s.evaluate(cw_math::Point2::new(u, v), 0).expect("on").point;
        for (lines, chord) in [
            (
                &g.u,
                &(|a: f64, b: f64| at(a, 0.0).distance_to(at(b, 0.0))) as &dyn Fn(f64, f64) -> f64,
            ),
            (&g.v, &|a: f64, b: f64| at(1.0, a).distance_to(at(1.0, b))),
        ] {
            assert_eq!((lines[0], lines[lines.len() - 1]), (0.0, 1.0));
            for w in lines.windows(2) {
                assert!(w[0] < w[1], "{lines:?}");
                assert!(chord(w[0], w[1]) <= o.max_edge_length, "{lines:?}");
            }
            for &x in lines.iter() {
                let scaled = x * f64::from(1u32 << 20);
                assert_eq!(scaled, scaled.round(), "{x} in {lines:?}");
            }
            assert!(4 < lines.len());
        }
        assert_eq!(g.scale_v, 2.0);
        assert!((2.0..=5f64.sqrt()).contains(&g.scale_u), "{}", g.scale_u);
    }
}

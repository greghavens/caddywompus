//! Initial grid lines for a spline face.
//!
//! The surface is cut into Bezier patches over the face's parameter box. Each patch gets
//! a starting line count from its control net (how far the net turns and how much it
//! bends), which is then checked and refined against sample grids: the chord deviation
//! of every grid triangle edge, the turn of the normal along the edges, and the edge
//! lengths. The per-patch counts are merged into one count per span row and column,
//! capped at the grid limit, laid out as equally spaced lines inside each span, and
//! finally lines at span breaks that the neighbouring spans do not need are dropped.

use cw_math::Point2;
use cw_math::eval::SurfaceEvaluator;
use cw_nurbs::{Direction, NurbsSurface};

use super::cell_grid::{CellGridOptions, cell_grid};
use super::stdsort;

const RESNOR: f64 = 1e-10;
const PAR_TOL: f64 = 1e-11;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V3, b: V3) -> f64 {
    a[1] * b[1] + a[0] * b[0] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len_sq(a: V3) -> f64 {
    a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
}
fn len(a: V3) -> f64 {
    len_sq(a).sqrt()
}
/// Unit vector, or the null vector when the squared length is below `1e-20`.
fn unit(a: V3) -> V3 {
    let l2 = len_sq(a);
    if l2 >= 1e-20 {
        let l = l2.sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}
fn is_null(a: V3) -> bool {
    a[0] == 0.0 && a[1] == 0.0 && a[2] == 0.0
}
/// Angle between two vectors in radians; 0 when both the cross and dot products are tiny.
fn angle_between(a: V3, b: V3) -> f64 {
    let c = len(cross(a, b));
    let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    if c > RESNOR || d.abs() > RESNOR {
        c.atan2(d)
    } else {
        0.0
    }
}
/// Angle in degrees between two unit normals; 0 when either is null.
fn normal_angle(a: V3, b: V3) -> f64 {
    if is_null(a) || is_null(b) {
        return 0.0;
    }
    (dot(a, b).clamp(-1.0, 1.0)).acos() * 180.0 / std::f64::consts::PI
}
fn to3(p: impl Into<[f64; 3]>) -> V3 {
    p.into()
}

/// Settings for a spline face's grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GridOptions {
    /// Largest distance between the surface and the facets.
    pub surface_tolerance: f64,
    /// Largest angle in degrees between surface normals across a facet.
    pub normal_tolerance: f64,
    /// Spans shorter than this along their grid direction are merged into a neighbour.
    pub min_edge_length: f64,
    /// Largest facet edge length; 0 for none.
    pub max_edge_length: f64,
    /// Most grid lines in either direction.
    pub max_lines: i32,
    /// Smallest parameter spacing between grid lines.
    pub min_spacing: f64,
}

/// The grid lines of a spline face and the parameter scales across them.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineGrid {
    /// U lines, ascending, including both ends of the box.
    pub u: Vec<f64>,
    /// V lines, ascending, including both ends of the box.
    pub v: Vec<f64>,
    /// Largest model length per unit u parameter seen across the patches.
    pub scale_u: f64,
    /// Largest model length per unit v parameter seen across the patches.
    pub scale_v: f64,
}

/// A surface region being sampled: the surface, its u and v ranges, and which of the
/// region's four boundaries (low u, high u, low v, high v) collapse to a point.
struct Region<'a> {
    surface: &'a NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    singular: [bool; 4],
}

#[derive(Clone, Copy, Default)]
struct Sample {
    u: f64,
    v: f64,
    p: V3,
    su: V3,
    sv: V3,
    n: V3,
    dnu: V3,
    dnv: V3,
    sing_u: bool,
    sing_v: bool,
}

fn sample(r: &Region<'_>, u: f64, v: f64) -> Sample {
    let sing_u = (r.singular[0] && (u - r.ru.0).abs() <= PAR_TOL)
        || (r.singular[1] && (u - r.ru.1).abs() <= PAR_TOL);
    let sing_v = (r.singular[2] && (v - r.rv.0).abs() <= PAR_TOL)
        || (r.singular[3] && (v - r.rv.1).abs() <= PAR_TOL);
    let mut s = Sample {
        u,
        v,
        sing_u,
        sing_v,
        ..Sample::default()
    };
    let Ok(d) = r.surface.evaluate(Point2::new(u, v), 2) else {
        return s;
    };
    s.p = to3(d.point);
    s.su = to3(d.du);
    s.sv = to3(d.dv);
    let (suu, suv, svv) = (to3(d.duu), to3(d.duv), to3(d.dvv));
    if !sing_u && !sing_v {
        let big_n = cross(s.su, s.sv);
        s.n = unit(big_n);
        if is_null(s.n) {
            return s;
        }
        let l = len(big_n);
        let nu = add(cross(suu, s.sv), cross(s.su, suv));
        let nv = add(cross(suv, s.sv), cross(s.su, svv));
        let (ku, kv) = (dot(s.n, nu), dot(s.n, nv));
        s.dnu = [
            (nu[0] - ku * s.n[0]) / l,
            (nu[1] - ku * s.n[1]) / l,
            (nu[2] - ku * s.n[2]) / l,
        ];
        s.dnv = [
            (nv[0] - kv * s.n[0]) / l,
            (nv[1] - kv * s.n[1]) / l,
            (nv[2] - kv * s.n[2]) / l,
        ];
    } else if sing_u {
        let sg = if (r.ru.1 + r.ru.0) * 0.5 < u {
            -1.0
        } else {
            1.0
        };
        s.n = unit(scale(cross(s.su, suv), sg));
    } else {
        let sg = if (r.rv.1 + r.rv.0) * 0.5 < v {
            -1.0
        } else {
            1.0
        };
        s.n = unit(scale(cross(suv, s.sv), sg));
    }
    s
}

/// A sample grid over a region with its measures.
#[derive(Default)]
struct Grid {
    nu: usize,
    nv: usize,
    rows: Vec<Vec<Sample>>,
    weight: Vec<f64>,
    total_weight: f64,
    dist: f64,
    dist_u: f64,
    dist_v: f64,
    normal: f64,
    normal_u: f64,
    normal_v: f64,
    min_u: f64,
    min_v: f64,
    max_u: f64,
    max_v: f64,
    total_u: f64,
    total_v: f64,
    flipped: bool,
    region_sing: [bool; 4],
}

impl Grid {
    fn new(r: &Region<'_>, nu: usize, nv: usize) -> Self {
        let rows = (0..=nu)
            .map(|i| {
                let u = (1.0 - i as f64 / nu as f64) * r.ru.0 + (i as f64 / nu as f64) * r.ru.1;
                (0..=nv)
                    .map(|j| {
                        let t = j as f64 / nv as f64;
                        sample(r, u, (1.0 - t) * r.rv.0 + t * r.rv.1)
                    })
                    .collect()
            })
            .collect();
        Self {
            nu,
            nv,
            rows,
            region_sing: r.singular,
            ..Self::default()
        }
    }

    fn s(&self, i: usize, j: usize) -> &Sample {
        &self.rows[i][j]
    }

    /// The corner triangles at `(i, j)`: (u neighbour, v neighbour) index pairs.
    fn corners(&self, i: usize, j: usize) -> Vec<((usize, usize), (usize, usize))> {
        let mut out = Vec::with_capacity(4);
        if i < self.nu && j < self.nv {
            out.push(((i + 1, j), (i, j + 1)));
        }
        if i > 0 && j < self.nv {
            out.push(((i - 1, j), (i, j + 1)));
        }
        if i < self.nu && j > 0 {
            out.push(((i + 1, j), (i, j - 1)));
        }
        if i > 0 && j > 0 {
            out.push(((i - 1, j), (i, j - 1)));
        }
        out
    }

    /// Chord deviation of the grid triangles and boundary edges.
    fn measure_distance(&mut self) {
        self.dist = 0.0;
        for i in 0..=self.nu {
            for j in 0..=self.nv {
                let a = *self.s(i, j);
                for (ui, vi) in self.corners(i, j) {
                    let (b, c) = (*self.s(ui.0, ui.1), *self.s(vi.0, vi.1));
                    let n = unit(cross(sub(b.p, a.p), sub(c.p, a.p)));
                    if is_null(n) {
                        continue;
                    }
                    let dev = |x: &Sample, y: &Sample| {
                        let (du, dv) = (y.u - x.u, y.v - x.v);
                        let tx = add(scale(x.su, du), scale(x.sv, dv));
                        let ty = add(scale(y.su, du), scale(y.sv, dv));
                        hermite_dev(
                            dot(n, sub(x.p, a.p)),
                            dot(n, sub(y.p, a.p)),
                            dot(n, tx),
                            dot(n, ty),
                        )
                    };
                    let (e_au, e_av, e_uv) = (dev(&a, &b), dev(&a, &c), dev(&b, &c));
                    self.dist = self.dist.max(e_uv.max(e_av).max(e_au));
                    self.dist_u = self.dist_u.max(e_au);
                    self.dist_v = self.dist_v.max(e_av);
                }
                if (j == 0 || j == self.nv) && i < self.nu && !a.sing_v {
                    let d = self.boundary_dev((i, j), (i + 1, j));
                    self.dist = self.dist.max(d);
                    self.dist_u = self.dist_u.max(d);
                }
                if (i == 0 || i == self.nu) && j < self.nv && !a.sing_u {
                    let d = self.boundary_dev((i, j), (i, j + 1));
                    self.dist = self.dist.max(d);
                    self.dist_v = self.dist_v.max(d);
                }
            }
        }
    }

    /// Deviation of the surface curve between two grid samples from their chord.
    fn boundary_dev(&self, x: (usize, usize), y: (usize, usize)) -> f64 {
        let (x, y) = (self.s(x.0, x.1), self.s(y.0, y.1));
        let c = unit(sub(y.p, x.p));
        if is_null(c) {
            return 0.0;
        }
        let (du, dv) = (y.u - x.u, y.v - x.v);
        let tx = add(scale(x.su, du), scale(x.sv, dv));
        let ty = add(scale(y.su, du), scale(y.sv, dv));
        let side = |w: V3| {
            let k = dot(w, c);
            let p = unit(sub(w, scale(c, k)));
            if is_null(p) {
                0.0
            } else {
                hermite_dev(0.0, 0.0, dot(p, tx), dot(p, ty))
            }
        };
        let (a, b) = (side(tx), side(ty));
        if b <= a { a } else { b }
    }

    /// Area weight of each grid vertex.
    fn measure_area(&mut self) {
        self.weight = vec![0.0; (self.nu + 1) * (self.nv + 1)];
        for i in 0..=self.nu {
            for j in 0..=self.nv {
                let k = (self.nv + 1) * i + j;
                let a = self.s(i, j).p;
                let mut w = 0.0;
                for (ui, vi) in self.corners(i, j) {
                    let (b, c) = (self.s(ui.0, ui.1).p, self.s(vi.0, vi.1).p);
                    w += len(cross(sub(b, a), sub(c, a)));
                }
                self.weight[k] = w * 0.25;
                self.total_weight += self.weight[k];
            }
        }
    }

    /// Normal turn along the grid edges.
    fn measure_normals(&mut self) {
        let count = (self.nu + 1) * (self.nv + 1);
        let (mut c1, mut c2, mut c3) = (
            vec![1.0f64; count],
            vec![1.0f64; count],
            vec![1.0f64; count],
        );
        for i in 0..=self.nu {
            for j in 0..=self.nv {
                let a = *self.s(i, j);
                if is_null(a.n) {
                    continue;
                }
                let k = (self.nv + 1) * i + j;
                let mut flipped = false;
                let mut cos_edge = |x: &Sample, y: &Sample| -> Option<f64> {
                    if is_null(x.n) || is_null(y.n) {
                        return Some(1.0);
                    }
                    let (du, dv) = (y.u - x.u, y.v - x.v);
                    let mx = add(scale(x.dnu, du), scale(x.dnv, dv));
                    let my = add(scale(y.dnu, du), scale(y.dnv, dv));
                    let (mn, _) =
                        hermite_range(dot(a.n, x.n), dot(a.n, y.n), dot(a.n, mx), dot(a.n, my));
                    let c = if -1.0 <= mn { mn } else { -1.0 };
                    if c <= -0.9 {
                        flipped = true;
                        None
                    } else {
                        Some(c)
                    }
                };
                for (ui, vi) in self.corners(i, j) {
                    let (x, y) = (self.s(ui.0, ui.1), self.s(vi.0, vi.1));
                    if let Some(c) = cos_edge(x, y) {
                        c1[k] = c1[k].min(c);
                    }
                }
                let x = self.s(i.saturating_sub(1), j);
                let y = self.s(if i < self.nu { i + 1 } else { i }, j);
                if let Some(c) = cos_edge(x, y) {
                    c2[k] = c2[k].min(c);
                }
                let x = self.s(i, j.saturating_sub(1));
                let y = self.s(i, if j < self.nv { j + 1 } else { j });
                if let Some(c) = cos_edge(x, y) {
                    c3[k] = c3[k].min(c);
                }
                c1[k] = c1[k].min(c2[k]).min(c3[k]);
                if flipped {
                    self.flipped = true;
                }
            }
        }
        let deg = |c: &[f64]| {
            weighted_low(c, &self.weight, self.total_weight).acos() * 180.0 / std::f64::consts::PI
        };
        let (a1, a2, a3) = (deg(&c1), deg(&c2), deg(&c3));
        self.normal_u = a2;
        self.normal_v = a3;
        let mut m = a1;
        if m < a2 {
            m = a2;
        }
        if m < a3 {
            m = a3;
        }
        self.normal = m;
    }

    /// Edge lengths along the grid lines.
    fn measure_lengths(&mut self) {
        self.min_u = f64::MAX;
        self.min_v = f64::MAX;
        self.max_u = 0.0;
        self.max_v = 0.0;
        self.total_u = 0.0;
        self.total_v = 0.0;
        let hu = if self.nu < 2 { 1 } else { self.nu >> 1 };
        let hv = if self.nv < 2 { 1 } else { self.nv >> 1 };
        for i in 0..=self.nu {
            let skip = self.region_sing[0] && i < hu || self.region_sing[1] && i > self.nu - hu;
            let mut row = 0.0;
            for j in 0..self.nv {
                let l = len(sub(self.s(i, j + 1).p, self.s(i, j).p));
                if !skip {
                    self.min_v = self.min_v.min(l);
                }
                self.max_v = self.max_v.max(l);
                row += l;
            }
            self.total_v = self.total_v.max(row);
        }
        for j in 0..=self.nv {
            let skip = self.region_sing[2] && j < hv || self.region_sing[3] && j > self.nv - hv;
            let mut col = 0.0;
            for i in 0..self.nu {
                let l = len(sub(self.s(i + 1, j).p, self.s(i, j).p));
                if !skip {
                    self.min_u = self.min_u.min(l);
                }
                self.max_u = self.max_u.max(l);
                col += l;
            }
            self.total_u = self.total_u.max(col);
        }
    }
}

/// Smallest and largest value on `[0, 1]` of the cubic Hermite segment with end values
/// `p0`, `p1` and end slopes `m0`, `m1`.
fn hermite_range(p0: f64, p1: f64, m0: f64, m1: f64) -> (f64, f64) {
    let mut mn = if p0 <= p1 { p0 } else { p1 };
    let mut mx = if p1 <= p0 { p0 } else { p1 };
    let c3 = (p0 - p1) + (p0 - p1) + m0 + m1;
    let a = c3 * 3.0;
    let c2 = ((p1 - p0) * 3.0 - (m0 + m0)) - m1;
    let b = c2 + c2;
    let mut at = |t: f64| {
        let x = ((c3 * t + c2) * t + m0) * t + p0;
        mn = if mn <= x { mn } else { x };
        mx = if x <= mx { mx } else { x };
    };
    if a.abs() > PAR_TOL {
        let d = b * b - a * 4.0 * m0;
        if d >= 0.0 {
            let sq = d.sqrt();
            let t1 = (-b - sq) / (a + a);
            let t2 = (sq - b) / (a + a);
            if 0.0 < t1 && t1 < 1.0 {
                at(t1);
            }
            if 0.0 < t2 && t2 < 1.0 {
                at(t2);
            }
        }
    } else if b.abs() > PAR_TOL {
        let t = -m0 / b;
        if 0.0 < t && t < 1.0 {
            at(t);
        }
    }
    (mn, mx)
}

/// Largest absolute value of the Hermite segment on `[0, 1]`.
fn hermite_dev(p0: f64, p1: f64, m0: f64, m1: f64) -> f64 {
    let (mn, mx) = hermite_range(p0, p1, m0, m1);
    if mx.abs() <= mn.abs() {
        mn.abs()
    } else {
        mx.abs()
    }
}

/// Smallest value at or above the weighted mean less ten weighted standard deviations.
fn weighted_low(c: &[f64], w: &[f64], total: f64) -> f64 {
    let mut m = 0.0;
    for (x, y) in c.iter().zip(w) {
        m += x * y;
    }
    m /= total;
    let mut var = 0.0;
    for (x, y) in c.iter().zip(w) {
        let d = x - m;
        var += d * d * y;
    }
    let thr = m - (var / total).sqrt() * 10.0;
    let mut low = f64::MAX;
    for &x in c {
        if thr <= x {
            low = if low <= x { low } else { x };
        }
    }
    low
}

/// Exponent that interpolates, in log space, between two errors to reach a tolerance.
fn log_fraction(a: f64, b: f64, tol: f64) -> f64 {
    let a = if PAR_TOL <= a { a } else { PAR_TOL };
    let b = if PAR_TOL <= b { b } else { PAR_TOL };
    let tol = if PAR_TOL <= tol { tol } else { PAR_TOL };
    if (a - b).abs() <= PAR_TOL {
        return 0.5;
    }
    (tol / a).ln() / (b / a).ln()
}

/// A Bezier patch of the surface with its own boundary singularities.
struct Patch {
    s: NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    singular: [bool; 4],
}

impl Patch {
    fn region(&self) -> Region<'_> {
        Region {
            surface: &self.s,
            ru: self.ru,
            rv: self.rv,
            singular: self.singular,
        }
    }
}

/// Starting line counts for a patch from its control net.
fn initial_counts(patch: &Patch, o: &GridOptions, cap_u: i32, cap_v: i32) -> (i32, i32) {
    let cap_u = cap_u.min(100);
    let cap_v = cap_v.min(100);
    let s = &patch.s;
    let (p, q) = (s.degree_u() as i32, s.degree_v() as i32);
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let cps: Vec<V3> = s.control_points().iter().map(|&c| to3(c)).collect();
    let at = |i: usize, j: usize| cps[i * nv + j];
    let mut ang_u: f64 = 0.0;
    for j in 0..nv {
        for d in [-1i64, 1] {
            let j2 = j as i64 + d;
            if j2 < 0 || j2 >= nv as i64 {
                continue;
            }
            let j2 = j2 as usize;
            let mut sum = 0.0;
            let mut prev = [0.0; 3];
            for i in 0..nu.saturating_sub(1) {
                let (a, b, c, dd) = (at(i, j), at(i + 1, j), at(i, j2), at(i + 1, j2));
                let n1 = cross(sub(b, a), sub(c, a));
                let n2 = cross(sub(b, a), sub(dd, b));
                if i != 0 {
                    sum += angle_between(n1, prev);
                }
                sum += angle_between(n1, n2);
                prev = n2;
            }
            let deg = sum * 180.0 / std::f64::consts::PI;
            ang_u = if deg <= ang_u { ang_u } else { deg };
        }
    }
    let mut ang_v: f64 = 0.0;
    for i in 0..nu {
        for d in [-1i64, 1] {
            let i2 = i as i64 + d;
            if i2 < 0 || i2 >= nu as i64 {
                continue;
            }
            let i2 = i2 as usize;
            let mut sum = 0.0;
            let mut prev = [0.0; 3];
            for j in 0..nv.saturating_sub(1) {
                let (a, b, c, dd) = (at(i, j), at(i, j + 1), at(i2, j), at(i2, j + 1));
                let n1 = cross(sub(b, a), sub(c, a));
                let n2 = cross(sub(b, a), sub(dd, b));
                if j != 0 {
                    sum += angle_between(n1, prev);
                }
                sum += angle_between(n1, n2);
                prev = n2;
            }
            let deg = sum * 180.0 / std::f64::consts::PI;
            ang_v = if deg <= ang_v { ang_v } else { deg };
        }
    }
    let min_count = |ang: f64, cap: i32| {
        if o.normal_tolerance * f64::from(cap) <= ang + ang {
            cap
        } else {
            ((ang + ang) / o.normal_tolerance).ceil().max(1.0) as i32
        }
    };
    let (min_u, min_v) = (min_count(ang_u, cap_u), min_count(ang_v, cap_v));

    let second = |a: V3, b: V3, c: V3| sub(add(c, a), add(b, b));
    let (du, tw, dv, w);
    if let Some(ws) = s.weights().filter(|_| s.is_rational()) {
        let ws = ws.to_vec();
        let wmin = ws.iter().copied().fold(f64::INFINITY, f64::min);
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for c in &cps {
            for k in 0..3 {
                lo[k] = lo[k].min(c[k]);
                hi[k] = hi[k].max(c[k]);
            }
        }
        let mid = [
            (lo[0] + hi[0]) * 0.5,
            (lo[1] + hi[1]) * 0.5,
            (lo[2] + hi[2]) * 0.5,
        ];
        let mut r2: f64 = 0.0;
        let hq: Vec<V3> = cps
            .iter()
            .zip(&ws)
            .map(|(c, &wk)| {
                let d = sub(*c, mid);
                r2 = r2.max(len_sq(d));
                scale(d, wk)
            })
            .collect();
        let r = r2.sqrt() - o.surface_tolerance;
        let q_at = |i: usize, j: usize| hq[i * nv + j];
        let w_at = |i: usize, j: usize| ws[i * nv + j];
        let (mut a_max, mut t_max, mut c_max): (f64, f64, f64) = (0.0, 0.0, 0.0);
        for i in 1..nu.saturating_sub(1) {
            for j in 0..nv {
                let x = len(second(q_at(i - 1, j), q_at(i, j), q_at(i + 1, j)))
                    + ((w_at(i + 1, j) - (w_at(i, j) + w_at(i, j))) + w_at(i - 1, j)).abs() * r;
                a_max = a_max.max(x);
            }
        }
        for i in 1..nu {
            for j in 0..nv.saturating_sub(1) {
                let t = sub(
                    add(sub(q_at(i, j + 1), q_at(i, j)), q_at(i - 1, j)),
                    q_at(i - 1, j + 1),
                );
                let x = len(t)
                    + (((w_at(i, j + 1) - w_at(i, j)) - w_at(i - 1, j + 1)) + w_at(i - 1, j)).abs()
                        * r;
                t_max = t_max.max(x);
            }
        }
        for i in 0..nu {
            for j in 0..nv.saturating_sub(2) {
                let x = len(second(q_at(i, j), q_at(i, j + 1), q_at(i, j + 2)))
                    + ((w_at(i, j + 2) - (w_at(i, j + 1) + w_at(i, j + 1))) + w_at(i, j)).abs() * r;
                c_max = c_max.max(x);
            }
        }
        du = a_max;
        tw = t_max;
        dv = c_max;
        w = wmin;
    } else {
        let (mut a2, mut t2, mut c2): (f64, f64, f64) = (0.0, 0.0, 0.0);
        for i in 1..nu.saturating_sub(1) {
            for j in 0..nv {
                a2 = a2.max(len_sq(second(at(i - 1, j), at(i, j), at(i + 1, j))));
            }
        }
        for i in 1..nu {
            for j in 0..nv.saturating_sub(1) {
                let t = add(
                    sub(sub(at(i, j + 1), at(i, j)), at(i - 1, j + 1)),
                    at(i - 1, j),
                );
                t2 = t2.max(len_sq(t));
            }
        }
        for i in 0..nu {
            for j in 0..nv.saturating_sub(2) {
                c2 = c2.max(len_sq(second(at(i, j), at(i, j + 1), at(i, j + 2))));
            }
        }
        du = a2.sqrt();
        tw = t2.sqrt();
        dv = c2.sqrt();
        w = 1.0;
    }
    let a = f64::from((p - 1) * p) * du;
    let b = f64::from(q * p) * tw;
    let c = f64::from((q - 1) * q) * dv;
    let tol = o.surface_tolerance;
    let (su, sv) = if RESNOR < a.abs() {
        if RESNOR < c.abs() {
            let ac = c * a;
            let k = tol * 4.0 * w / (ac.sqrt() * b + ac);
            ((k * c).sqrt(), (k * a).sqrt())
        } else {
            (((a * 8.0 * tol * w + b * b).sqrt() - b) / a, 1.0)
        }
    } else if RESNOR < c.abs() {
        (1.0, ((c * 8.0 * tol * w + b * b).sqrt() - b) / c)
    } else if RESNOR < b.abs() {
        let x = (tol * 4.0 * w / b).sqrt();
        (x, x)
    } else {
        (1.0, 1.0)
    };
    let mut n_u = if f64::from(cap_u) * su <= 1.0 {
        cap_u
    } else {
        (1.0 / su).ceil() as i32
    };
    let mut n_v = if 1.0 < sv * f64::from(cap_v) {
        (1.0 / sv).ceil() as i32
    } else {
        cap_v
    };
    n_u = n_u.max(min_u);
    n_v = n_v.max(min_v);
    if patch.singular[0] && patch.singular[1] && n_u < 2 {
        n_u = 2;
    }
    if patch.singular[2] && patch.singular[3] && n_v < 2 {
        n_v = 2;
    }
    (n_u, n_v)
}

fn measured(r: &Region<'_>, nu: i32, nv: i32, lengths: bool) -> Grid {
    let mut g = Grid::new(r, nu as usize, nv as usize);
    g.measure_distance();
    g.measure_area();
    g.measure_normals();
    if lengths {
        g.measure_lengths();
    }
    g
}

/// Line counts a grid asks for from its measured errors.
fn wanted_counts(g: &Grid, o: &GridOptions) -> (i32, i32) {
    let (rd, re, rv) = (
        g.dist_u / o.surface_tolerance,
        g.dist / o.surface_tolerance,
        g.dist_v / o.surface_tolerance,
    );
    let (nd, au, av) = (
        g.normal / o.normal_tolerance,
        g.normal_u / o.normal_tolerance,
        g.normal_v / o.normal_tolerance,
    );
    let mid = rd < 1.0 && (1.0 <= rv || re * 0.25 * re <= rv * rv + rd * rd);
    let (fu, fv) = if mid && rd < rv * 0.5 {
        (rd.sqrt(), re.sqrt())
    } else if (1.0 <= rd || mid) && rv < 1.0 && rv < rd * 0.5 {
        (re.sqrt(), rv.sqrt())
    } else {
        (re.sqrt(), re.sqrt())
    };
    let (gu, gv) = if au < 1.0 && au < av * 0.5 {
        (au, nd)
    } else if av < 1.0 && av < au * 0.5 {
        (nd, av)
    } else {
        (nd, nd)
    };
    let cu = ((g.nu as f64) * if gu <= fu { fu } else { gu }).ceil() as i32;
    let cv = ((g.nv as f64) * if gv <= fv { fv } else { gv }).ceil() as i32;
    (cu.max(1), cv.max(1))
}

/// Checks and refines a patch's starting counts against sample grids. Also returns the
/// patch's largest total grid-line lengths along u and v, and raises the parameter scales.
fn refine_counts(
    patch: &Patch,
    init: (i32, i32),
    o: &GridOptions,
    mut cap_u: i32,
    mut cap_v: i32,
    scale_u: &mut f64,
    scale_v: &mut f64,
) -> ((i32, i32), f64, f64) {
    let r = patch.region();
    let g1 = measured(&r, init.0, init.1, true);
    let (du, dv) = (g1.total_u, g1.total_v);
    let x = f64::from(init.0) * g1.max_u / (r.ru.1 - r.ru.0);
    *scale_u = if x <= *scale_u { *scale_u } else { x };
    let x = f64::from(init.1) * g1.max_v / (r.rv.1 - r.rv.0);
    *scale_v = if x <= *scale_v { *scale_v } else { x };
    let me = o.min_edge_length;
    if f64::from(init.0) * g1.min_u < f64::from(cap_u) * me {
        cap_u = ((f64::from(init.0) * g1.min_u / me).floor() as i32).max(1);
    }
    if f64::from(init.1) * g1.min_v < f64::from(cap_v) * me {
        cap_v = ((f64::from(init.1) * g1.min_v / me).floor() as i32).max(1);
    }
    let clamp = |c: (i32, i32)| (c.0.min(cap_u), c.1.min(cap_v));
    let n1 = clamp(wanted_counts(&g1, o));
    if n1 == init {
        return (init, du, dv);
    }
    let bad = |g: &Grid| o.surface_tolerance < g.dist || o.normal_tolerance < g.normal;
    let g2 = measured(&r, n1.0, n1.1, false);
    let (mut result, new, reference);
    if bad(&g2) {
        if bad(&g1) {
            let n = wanted_counts(&g2, o);
            let n = clamp((n.0.max(n1.0), n.1.max(n1.1)));
            result = n;
            new = n;
            reference = n;
        } else {
            result = clamp(init);
            reference = result;
            let mut t = 1.0;
            if g1.dist <= o.surface_tolerance && o.surface_tolerance < g2.dist {
                let f = log_fraction(g1.dist, g2.dist, o.surface_tolerance);
                t = if 1.0 <= f { 1.0 } else { f };
            }
            if g1.normal <= o.normal_tolerance && o.normal_tolerance < g2.normal {
                let f = log_fraction(g1.normal, g2.normal, o.normal_tolerance);
                t = if t <= f { t } else { f };
            }
            let t = if t <= 1.0 {
                if 0.0 <= t { t } else { 0.0 }
            } else {
                1.0
            };
            let mix = |a: usize, b: usize| ((a as f64).powf(1.0 - t) * (b as f64).powf(t)).ceil();
            new = (
                (mix(g1.nu, g2.nu) as i32).min(cap_u),
                (mix(g1.nv, g2.nv) as i32).min(cap_v),
            );
        }
    } else {
        result = n1;
        reference = n1;
        new = clamp(wanted_counts(&g2, o));
    }
    if new != n1 && new != init && new != reference {
        let g3 = measured(&r, new.0, new.1, false);
        if g3.dist <= o.surface_tolerance && g3.normal <= o.normal_tolerance {
            result = new;
        }
    }
    (result, du, dv)
}

/// Measures one extra surface point against the 1×1 grid's triangles.
fn extra_sample(g: &mut Grid, r: &Region<'_>, u: f64, v: f64) {
    let clamp = |x: f64, n: usize| {
        let top = n as f64 - 1.0;
        if x <= top {
            if 0.0 <= x { x } else { 0.0 }
        } else {
            top
        }
    };
    let a = clamp(g.nu as f64 * ((u - r.ru.0) / (r.ru.1 - r.ru.0)), g.nu);
    let b = clamp(g.nv as f64 * ((v - r.rv.0) / (r.rv.1 - r.rv.0)), g.nv);
    let (i, j) = (a.floor() as usize, b.floor() as usize);
    let (sa, sb, sc, sd) = (
        *g.s(i, j),
        *g.s(i + 1, j),
        *g.s(i, j + 1),
        *g.s(i + 1, j + 1),
    );
    let s = if sa.sing_u {
        1.0
    } else if sd.sing_u {
        0.0
    } else {
        a - i as f64
    };
    let t = if sa.sing_v {
        1.0
    } else if sd.sing_v {
        0.0
    } else {
        b - j as f64
    };
    let p = sample(r, u, v);
    let mut tri = |n: V3, x: &Sample| {
        let d = dot(n, sub(p.p, x.p)).abs();
        g.dist = if d <= g.dist { g.dist } else { d };
        let na = normal_angle(p.n, x.n);
        g.normal = if na <= g.normal { g.normal } else { na };
    };
    if s + t <= 1.000_000_000_01 {
        tri(unit(cross(sub(sb.p, sa.p), sub(sc.p, sa.p))), &sa);
    }
    if s <= t + PAR_TOL {
        tri(unit(cross(sub(sd.p, sc.p), sub(sc.p, sa.p))), &sc);
    }
    if t - PAR_TOL <= s {
        tri(unit(cross(sub(sb.p, sa.p), sub(sd.p, sb.p))), &sb);
    }
    if 0.999_999_999_99 <= s + t {
        tri(unit(cross(sub(sd.p, sc.p), sub(sd.p, sb.p))), &sd);
    }
}

/// The whole surface's ranges and boundary singularities, for the strip checks.
struct Whole<'a> {
    surface: &'a NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    singular: [bool; 4],
}

impl Whole<'_> {
    fn region(&self, ru: (f64, f64), rv: (f64, f64)) -> Region<'_> {
        let near = |a: f64, b: f64| (a - b).abs() <= PAR_TOL;
        Region {
            surface: self.surface,
            ru,
            rv,
            singular: [
                near(ru.0, self.ru.0) && self.singular[0],
                near(ru.1, self.ru.1) && self.singular[1],
                near(rv.0, self.rv.0) && self.singular[2],
                near(rv.1, self.rv.1) && self.singular[3],
            ],
        }
    }
}

fn lower_bound(x: &[f64], t: f64) -> usize {
    x.partition_point(|&e| e < t)
}

fn strip_fails(g: &Grid, o: &GridOptions, length: f64) -> bool {
    o.surface_tolerance < g.dist
        || o.normal_tolerance < g.normal
        || (0.0 < o.max_edge_length && o.max_edge_length < length)
}

/// True when the u strip `[ulo, uhi]` meets the tolerances without the line between.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn u_strip_ok(
    w: &Whole<'_>,
    ulo: f64,
    uhi: f64,
    v: &[f64],
    x: &[f64],
    y: &[f64],
    o: &GridOptions,
) -> bool {
    let (pa, pb) = (lower_bound(x, ulo), lower_bound(x, uhi));
    let mut py = 0;
    for k in 0..v.len().saturating_sub(1) {
        let r = w.region((ulo, uhi), (v[k], v[k + 1]));
        let mut g = measured(&r, 1, 1, true);
        while py < y.len() && !(v[k + 1] < y[py]) {
            for &xp in x.iter().take(pb).skip(pa + 1) {
                extra_sample(&mut g, &r, xp, y[py]);
            }
            py += 1;
        }
        if strip_fails(&g, o, g.max_u) {
            return false;
        }
    }
    true
}

/// True when the v strip `[vlo, vhi]` meets the tolerances without the line between.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn v_strip_ok(
    w: &Whole<'_>,
    vlo: f64,
    vhi: f64,
    u: &[f64],
    x: &[f64],
    y: &[f64],
    o: &GridOptions,
) -> bool {
    let (pa, pb) = (lower_bound(y, vlo), lower_bound(y, vhi));
    let mut px = 0;
    for k in 0..u.len().saturating_sub(1) {
        let r = w.region((u[k], u[k + 1]), (vlo, vhi));
        let mut g = measured(&r, 1, 1, true);
        while px < x.len() && !(u[k + 1] < x[px]) {
            for &yp in y.iter().take(pb).skip(pa + 1) {
                extra_sample(&mut g, &r, x[px], yp);
            }
            px += 1;
        }
        if strip_fails(&g, o, g.max_v) {
            return false;
        }
    }
    true
}

/// The lines with the midpoint of each gap inserted.
fn with_midpoints(l: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(l.len() * 2);
    for (k, &t) in l.iter().enumerate() {
        if k != 0 {
            out.push((l[k - 1] + t) * 0.5);
        }
        out.push(t);
    }
    out
}

/// Drops flagged break lines whose two neighbouring strips meet the tolerances without them.
fn prune(
    w: &Whole<'_>,
    u: &mut Vec<f64>,
    v: &mut Vec<f64>,
    fu: &mut Vec<bool>,
    fv: &mut Vec<bool>,
    o: &GridOptions,
) {
    let (x, y) = (with_midpoints(u), with_midpoints(v));
    loop {
        let mut changed = false;
        let mut i = 1;
        while i < u.len().saturating_sub(1) {
            if fu[i] {
                if u_strip_ok(w, u[i - 1], u[i + 1], v, &x, &y, o) {
                    u.remove(i);
                    fu.remove(i);
                    changed = changed || fu[i];
                } else {
                    fu[i] = false;
                }
            }
            i += 1;
        }
        let mut i = 1;
        while i < v.len().saturating_sub(1) {
            if fv[i] {
                if v_strip_ok(w, v[i - 1], v[i + 1], u, &x, &y, o) {
                    v.remove(i);
                    fv.remove(i);
                    changed = changed || fv[i];
                } else {
                    fv[i] = false;
                }
            }
            i += 1;
        }
        if !changed {
            return;
        }
    }
}

/// Merges spans that are too short (in parameter or in model length) into a neighbour.
fn merge_spans(
    b: &mut Vec<f64>,
    n: &mut Vec<i32>,
    d: &mut Vec<f64>,
    range: (f64, f64),
    o: &GridOptions,
) {
    if let Some(f) = b.first_mut() {
        *f = range.0;
    }
    if let Some(l) = b.last_mut() {
        *l = range.1;
    }
    for t in b.iter_mut() {
        let x = if *t < range.0 { range.0 } else { *t };
        *t = if x <= range.1 { x } else { range.1 };
    }
    let mut k = 0usize;
    while k < n.len() {
        let mut c = n[k];
        let span = b[k + 1] - b[k];
        if span < f64::from(c) * o.min_spacing {
            c = (span / o.min_spacing).floor() as i32;
        }
        if c < 1 || d[k] < o.min_edge_length {
            if n.len() == 1 {
                n[k] = 1;
            } else {
                if k < n.len() - 1 {
                    b.remove(k + 1);
                } else {
                    b.remove(k);
                }
                n.remove(k);
                d.remove(k);
                k = k.wrapping_sub(1);
            }
        } else {
            n[k] = c;
        }
        k = k.wrapping_add(1);
    }
}

/// Scales the counts down so they total at most `cap`, smallest spans first.
fn cap_counts(n: &mut [i32], mut cap: i32) {
    let mut total: i32 = n.iter().sum();
    if total <= cap {
        return;
    }
    let mut idx: Vec<usize> = (0..n.len()).collect();
    {
        let counts: &[i32] = n;
        stdsort::sort_by(&mut idx, &|a: &usize, b: &usize| counts[*a] < counts[*b]);
    }
    for k in idx {
        let c = n[k];
        if c != 0 {
            let m = ((c * cap - 1 + total) / total).max(1);
            n[k] = m;
            total -= c;
            cap = (cap - m).max(0);
        }
    }
}

/// Lays out each span's lines evenly and flags the span breaks that may be dropped.
fn expand(b: &[f64], n: &[i32], d: &[f64]) -> (Vec<f64>, Vec<bool>) {
    let mut out = vec![b[0]];
    let mut flags = vec![false];
    for k in 0..n.len() {
        let (lo, hi) = (b[k], b[k + 1]);
        if k != 0 {
            let (p, c) = (n[k - 1], n[k]);
            let flag = if p == 1 {
                c == 1 || d[k - 1] < d[k] * 0.1 / f64::from(c)
            } else {
                c == 1 && d[k] < d[k - 1] * 0.1 / f64::from(p)
            };
            if flag && let Some(f) = flags.last_mut() {
                *f = true;
            }
        }
        for m in 0..n[k] {
            let t = (f64::from(m) + 1.0) / f64::from(n[k]);
            out.push((1.0 - t) * lo + t * hi);
            flags.push(false);
        }
    }
    (out, flags)
}

fn distinct_inner_knots(knots: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let mut out = vec![lo];
    for &k in knots {
        if lo < k && k < hi && out.last() != Some(&k) {
            out.push(k);
        }
    }
    out.push(hi);
    out
}

/// The surface's Bezier patches over the box, as rows of u spans by columns of v spans.
#[allow(clippy::type_complexity)]
fn patches(
    w: &Whole<'_>,
    ru: (f64, f64),
    rv: (f64, f64),
) -> Option<(Vec<Vec<Patch>>, Vec<f64>, Vec<f64>)> {
    let bu = distinct_inner_knots(w.surface.evaluation_knots_u(), ru.0, ru.1);
    let bv = distinct_inner_knots(w.surface.evaluation_knots_v(), rv.0, rv.1);
    let mut rows = Vec::with_capacity(bu.len() - 1);
    for i in 0..bu.len() - 1 {
        let mut row = Vec::with_capacity(bv.len() - 1);
        for j in 0..bv.len() - 1 {
            let (pu, pv) = ((bu[i], bu[i + 1]), (bv[j], bv[j + 1]));
            let s = w.surface.extract(pu.0, pu.1, pv.0, pv.1).ok()?;
            let r = w.region(ru, rv);
            let singular = [
                i == 0 && r.singular[0],
                i == bu.len() - 2 && r.singular[1],
                j == 0 && r.singular[2],
                j == bv.len() - 2 && r.singular[3],
            ];
            row.push(Patch {
                s,
                ru: pu,
                rv: pv,
                singular,
            });
        }
        rows.push(row);
    }
    Some((rows, bu, bv))
}

/// The grid lines of a spline surface over the parameter box `ru × rv`. Empty line lists
/// when the surface cannot be cut into patches over the box.
#[must_use]
pub fn make_facet_grid(
    surface: &NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    o: &GridOptions,
) -> SplineGrid {
    let (sur, svr) = (surface.u_range(), surface.v_range());
    let w = Whole {
        surface,
        ru: (sur.start, sur.end),
        rv: (svr.start, svr.end),
        singular: [
            surface.row_collapsed(Direction::U, false),
            surface.row_collapsed(Direction::U, true),
            surface.row_collapsed(Direction::V, false),
            surface.row_collapsed(Direction::V, true),
        ],
    };
    let empty = SplineGrid {
        u: Vec::new(),
        v: Vec::new(),
        scale_u: 0.0,
        scale_v: 0.0,
    };
    let Some((pts, mut bu, mut bv)) = patches(&w, ru, rv) else {
        return empty;
    };
    let (rows, cols) = (pts.len(), pts[0].len());
    let (mut row_d, mut col_d) = (vec![0.0f64; rows], vec![0.0f64; cols]);
    let (mut row_n, mut col_n) = (vec![0i32; rows], vec![0i32; cols]);
    let (mut su, mut sv) = (0.0, 0.0);
    let cap = |spans: usize, len: f64| {
        let mut c = o.max_lines - spans as i32;
        if len < f64::from(c) * o.min_spacing {
            c = (len / o.min_spacing).floor() as i32;
        }
        c.max(1)
    };
    for (i, row) in pts.iter().enumerate() {
        for (j, p) in row.iter().enumerate() {
            let cu = cap(rows, p.ru.1 - p.ru.0);
            let cv = cap(cols, p.rv.1 - p.rv.0);
            let init = initial_counts(p, o, cu, cv);
            let (r, du, dv) = refine_counts(p, init, o, cu, cv, &mut su, &mut sv);
            row_d[i] = if du <= row_d[i] { row_d[i] } else { du };
            col_d[j] = if dv <= col_d[j] { col_d[j] } else { dv };
            row_n[i] = row_n[i].max(r.0);
            col_n[j] = col_n[j].max(r.1);
        }
    }
    merge_spans(&mut bu, &mut row_n, &mut row_d, ru, o);
    merge_spans(&mut bv, &mut col_n, &mut col_d, rv, o);
    cap_counts(&mut row_n, o.max_lines - 1);
    cap_counts(&mut col_n, o.max_lines - 1);
    let (mut u, mut fu) = expand(&bu, &row_n, &row_d);
    let (mut v, mut fv) = expand(&bv, &col_n, &col_d);
    prune(&w, &mut u, &mut v, &mut fu, &mut fv, o);
    SplineGrid {
        u,
        v,
        scale_u: su,
        scale_v: sv,
    }
}

/// The face settings a spline face's grid is made from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplineFaceSettings {
    /// The surface tolerance.
    pub surface_tolerance: f64,
    /// The normal tolerance in degrees; 0 or below when unset (30 is used).
    pub normal_tolerance: f64,
    /// The most grid lines in either direction.
    pub max_grid_lines: f64,
    /// The refinement's maximum edge length.
    pub max_edge_length: f64,
    /// The refinement's minimum edge length.
    pub min_edge_length: f64,
    /// Lay the lines by refining a grid of surface points ([`cell_grid`]), as the
    /// render's faceting does, instead of from Bezier patch counts.
    pub refine_points: bool,
    /// The volume of the body's box (used when `refine_points` is set).
    pub body_volume: f64,
}

/// A spline face's grid: the lines in each direction and the parameter scalings the
/// triangulation applies, in order.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineFaceGrid {
    /// U lines, in the face's (possibly reversed) parameter direction.
    pub u: Vec<f64>,
    /// V lines, in the face's (possibly reversed) parameter direction.
    pub v: Vec<f64>,
    /// The scaling that evens out the u and v model lengths, when they differ.
    pub length_scale: Option<(f64, f64)>,
    /// The scaling that evens out the grid cells; `None` for no scaling.
    pub cell_scale: Option<(f64, f64)>,
}

const RESABS: f64 = 1e-6;

/// The grid of a spline face over its parameter box `ru × rv`. A direction whose face
/// parameters run backwards (`reversed_u`, `reversed_v`) gets its lines reversed and
/// negated. `None` when the surface yields no lines.
#[must_use]
pub fn spline_face_grid(
    surface: &NurbsSurface,
    ru: (f64, f64),
    rv: (f64, f64),
    reversed_u: bool,
    reversed_v: bool,
    s: &SplineFaceSettings,
) -> Option<SplineFaceGrid> {
    let normal = if s.normal_tolerance <= 0.0 {
        30.0
    } else {
        s.normal_tolerance
    };
    let min_edge = if RESABS * 10.0 <= s.min_edge_length {
        s.min_edge_length
    } else {
        RESABS * 10.0
    };
    let o = GridOptions {
        surface_tolerance: s.surface_tolerance,
        normal_tolerance: if normal < 1.0 { 1.0 } else { normal },
        min_edge_length: min_edge,
        max_edge_length: s.max_edge_length,
        max_lines: s.max_grid_lines as i32,
        min_spacing: 1e-10,
    };
    let g = if s.refine_points {
        let c = cell_grid(
            surface,
            ru,
            rv,
            &CellGridOptions {
                surface_tolerance: s.surface_tolerance,
                max_edge_length: s.max_edge_length,
                normal_tolerance: o.normal_tolerance,
                max_lines: s.max_grid_lines,
                body_volume: s.body_volume,
            },
        )?;
        SplineGrid {
            u: c.u,
            v: c.v,
            scale_u: c.scale_u,
            scale_v: c.scale_v,
        }
    } else {
        make_facet_grid(surface, ru, rv, &o)
    };
    if g.u.is_empty() || g.v.is_empty() {
        return None;
    }
    let flip = |l: Vec<f64>| l.into_iter().rev().map(|t| -t).collect::<Vec<_>>();
    let v = if reversed_v { flip(g.v) } else { g.v };
    let u = if reversed_u { flip(g.u) } else { g.u };
    let (su, sv) = (g.scale_u, g.scale_v);
    let length_scale = (RESABS <= (su - sv).abs() && RESABS <= su.abs() && RESABS <= sv.abs())
        .then(|| (1.0 / su, 1.0 / sv));
    let spacing = |lo: f64, hi: f64, n: usize| {
        let n = n.saturating_sub(1);
        if n == 0 || hi == lo {
            1.0
        } else {
            (hi - lo) / n as f64
        }
    };
    let span = |l: &[f64]| {
        let (a, b) = (l[0], l[l.len() - 1]);
        if b < a { (b, a) } else { (a, b) }
    };
    let r = if RESABS <= su.abs() && RESABS <= sv.abs() {
        let (vl, vh) = span(&v);
        let (ul, uh) = span(&u);
        spacing(vl, vh, v.len()) * sv / (spacing(ul, uh, u.len()) * su)
    } else {
        0.0
    };
    let cell_scale = (RESABS <= r.abs()).then(|| (1.0 / (r * su), 1.0 / sv));
    Some(SplineFaceGrid {
        u,
        v,
        length_scale,
        cell_scale,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts() -> GridOptions {
        GridOptions {
            surface_tolerance: 0.01,
            normal_tolerance: 15.0,
            min_edge_length: 1e-3,
            max_edge_length: 0.0,
            max_lines: 512,
            min_spacing: 1e-10,
        }
    }

    fn sheet(degree_u: usize, pts: &[[f64; 3]], nu: usize, nv: usize) -> NurbsSurface {
        let ku: Vec<f64> = (0..=degree_u)
            .map(|_| 0.0)
            .chain((0..=degree_u).map(|_| 1.0))
            .collect();
        let kv = vec![0.0, 0.0, 1.0, 1.0];
        let cps: Vec<cw_math::Point3> = pts
            .iter()
            .map(|p| cw_math::Point3::new(p[0], p[1], p[2]))
            .collect();
        NurbsSurface::create(
            degree_u,
            1,
            nu,
            nv,
            &cps,
            &ku,
            &kv,
            &[],
            cw_nurbs::properties::NurbsSurfaceProperties::NONE,
            cw_nurbs::properties::NurbsSurfaceProperties::NONE,
        )
        .expect("sheet")
    }

    #[test]
    fn hermite_bulge_peaks_at_the_middle() {
        assert_eq!(hermite_range(0.0, 0.0, 1.0, -1.0), (0.0, 0.25));
    }

    #[test]
    fn cap_scales_the_smallest_spans_first() {
        let mut n = [3, 1, 2];
        cap_counts(&mut n, 3);
        assert_eq!(n, [1, 1, 1]);
    }

    #[test]
    fn single_line_spans_flag_their_shared_break() {
        let (u, f) = expand(&[0.0, 1.0, 2.0], &[1, 1], &[1.0, 1.0]);
        assert_eq!(u, vec![0.0, 1.0, 2.0]);
        assert_eq!(f, vec![false, true, false]);
    }

    #[test]
    fn short_spans_merge_into_the_next() {
        let (mut b, mut n, mut d) = (vec![0.0, 0.5, 1.0], vec![2, 3], vec![1e-4, 1.0]);
        merge_spans(&mut b, &mut n, &mut d, (0.0, 1.0), &opts());
        assert_eq!((b, n, d), (vec![0.0, 1.0], vec![3], vec![1.0]));
    }

    #[test]
    fn parabolic_sheet_starts_from_the_turn_of_its_net() {
        // P(u, v) = (u, v, u^2): the net turns 63.43 degrees along u, so the normal
        // tolerance asks for ceil(2 * 63.43 / 15) = 9 lines, above the 5 the bend asks for.
        let s = sheet(
            2,
            &[
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.5, 0.0, 0.0],
                [0.5, 1.0, 0.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
            ],
            3,
            2,
        );
        let p = Patch {
            s,
            ru: (0.0, 1.0),
            rv: (0.0, 1.0),
            singular: [false; 4],
        };
        assert_eq!(initial_counts(&p, &opts(), 511, 511), (9, 1));
    }

    #[test]
    fn flat_face_scales_to_even_cells_and_reverses_on_request() {
        let s = sheet(
            1,
            &[
                [0.0, 0.0, 0.0],
                [0.0, 2.0, 0.0],
                [3.0, 0.0, 0.0],
                [3.0, 2.0, 0.0],
            ],
            2,
            2,
        );
        let set = SplineFaceSettings {
            surface_tolerance: 0.01,
            normal_tolerance: 0.0,
            max_grid_lines: 512.0,
            max_edge_length: 0.0,
            min_edge_length: 0.0,
            refine_points: false,
            body_volume: 0.0,
        };
        let g = spline_face_grid(&s, (0.0, 1.0), (0.0, 1.0), true, false, &set).expect("grid");
        assert_eq!(g.u, vec![-1.0, -0.0]);
        assert_eq!(g.v, vec![0.0, 1.0]);
        assert_eq!(g.length_scale, Some((1.0 / 3.0, 0.5)));
        assert_eq!(g.cell_scale, Some((1.0 / ((2.0 / 3.0) * 3.0), 0.5)));
    }

    #[test]
    fn flat_sheet_keeps_one_span_each_way() {
        let s = sheet(
            1,
            &[
                [0.0, 0.0, 0.0],
                [0.0, 2.0, 0.0],
                [3.0, 0.0, 0.0],
                [3.0, 2.0, 0.0],
            ],
            2,
            2,
        );
        let g = make_facet_grid(&s, (0.0, 1.0), (0.0, 1.0), &opts());
        assert_eq!(g.u, vec![0.0, 1.0]);
        assert_eq!(g.v, vec![0.0, 1.0]);
        assert_eq!((g.scale_u, g.scale_v), (3.0, 2.0));
    }
}

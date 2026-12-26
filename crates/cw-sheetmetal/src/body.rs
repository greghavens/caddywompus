//! Sheet bodies: the solids the sheet-metal features build, edit and flatten.
//!
//! A sheet body is kept in its unfolded form. Its material is a flat region in a 2D
//! *flat space* (coordinates `u`, `v`), thickened by `T` along a third coordinate `w`
//! (`0 ≤ w ≤ T`; the `w = 0` side is the body's *reference side*). The region is tiled
//! by pieces:
//!
//! - a **panel** is a planar piece; its boundary is made of straight segments and circular
//!   arcs, with optional holes;
//! - a **zone** is a rectangular strip that bends. Its *start line* is shared with the
//!   piece it grows from, its width across is the bend allowance `θ·(R + K·T)` (the
//!   length of the neutral fibre), and it carries the signed bend angle `θ` (positive folds
//!   toward `+w`) and the inner radius `R`.
//!
//! Folding is a rigid motion per piece: starting from the *root* piece, whose placement
//! in model space is the body frame, every zone crossed rotates the pieces beyond it about
//! the zone's bend axis. A zone that has been flattened (unfold) or a zero-angle zone
//! keeps the pieces on both sides coplanar. The flat pattern is the same region with every
//! zone flattened, which is why the flat length of a bend is its allowance.
//!
//! The boundary representation is generated from the pieces: one face per connected set
//! of coplanar pieces on each side (`w = 0` and `w = T`), one cylindrical face per side of
//! every bent zone, and one side face per run of outline segments that share a surface.
//! Faces, edges and vertices are numbered in generation order, which is deterministic, so
//! replaying the same features gives the same ids.

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::rc::Rc;

use cw_brep::{BRepBody, BRepBodyDefinition, BRepEdgeDefinition, BRepVertexDefinition};
use cw_geom::{Arc3D, Circle3D, Curve3D, Cylinder, Line3D, Plane, Surface};
use cw_math::{BoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, VertexId};

/// The length tolerance of the flat-space arrangement (cm).
pub(crate) const EPS: f64 = 1e-8;

// ---------------------------------------------------------------------------
// 2D flat-space geometry
// ---------------------------------------------------------------------------

/// A point or vector of flat space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct P2 {
    pub(crate) x: f64,
    pub(crate) y: f64,
}

impl P2 {
    pub(crate) const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    pub(crate) fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y)
    }
    pub(crate) fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y)
    }
    pub(crate) fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s)
    }
    pub(crate) fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y
    }
    pub(crate) fn cross(self, o: Self) -> f64 {
        self.x * o.y - self.y * o.x
    }
    pub(crate) fn len(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub(crate) fn unit(self) -> Self {
        let l = self.len();
        Self::new(self.x / l, self.y / l)
    }
    /// The vector turned a quarter turn counter-clockwise.
    pub(crate) fn left(self) -> Self {
        Self::new(-self.y, self.x)
    }
    /// The vector turned a quarter turn clockwise (the outward side of a counter-clockwise
    /// boundary).
    pub(crate) fn right(self) -> Self {
        Self::new(self.y, -self.x)
    }
    pub(crate) fn near(self, o: Self) -> bool {
        (self.x - o.x).abs() <= EPS * 10.0 && (self.y - o.y).abs() <= EPS * 10.0
    }
    fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    pub(crate) fn polar(angle: f64) -> Self {
        Self::new(angle.cos(), angle.sin())
    }
}

/// One piece of a flat boundary: a straight segment or a circular arc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Seg {
    /// A straight segment from `a` to `b`.
    Line { a: P2, b: P2 },
    /// An arc about `c` with radius `r`, from angle `start` sweeping `sweep` (positive is
    /// counter-clockwise; `±2π` is a full circle).
    Arc {
        c: P2,
        r: f64,
        start: f64,
        sweep: f64,
    },
}

impl Seg {
    pub(crate) fn round(c: P2, r: f64, a: P2, b: P2) -> Self {
        let d = a.sub(c);
        let e = b.sub(c);
        Self::Arc {
            c,
            r,
            start: d.y.atan2(d.x),
            sweep: d.cross(e).atan2(d.dot(e)),
        }
    }

    pub(crate) fn start(&self) -> P2 {
        match *self {
            Self::Line { a, .. } => a,
            Self::Arc { c, r, start, .. } => c.add(P2::polar(start).scale(r)),
        }
    }
    pub(crate) fn end(&self) -> P2 {
        match *self {
            Self::Line { b, .. } => b,
            Self::Arc { c, r, start, sweep } => c.add(P2::polar(start + sweep).scale(r)),
        }
    }
    fn reversed(&self) -> Self {
        match *self {
            Self::Line { a, b } => Self::Line { a: b, b: a },
            Self::Arc { c, r, start, sweep } => Self::Arc {
                c,
                r,
                start: start + sweep,
                sweep: -sweep,
            },
        }
    }
    fn is_full_circle(&self) -> bool {
        matches!(*self, Self::Arc { sweep, .. } if (sweep.abs() - TAU).abs() < 1e-12)
    }
    /// The point at fraction `s` along the segment.
    pub(crate) fn at(&self, s: f64) -> P2 {
        match *self {
            Self::Line { a, b } => a.add(b.sub(a).scale(s)),
            Self::Arc { c, r, start, sweep } => c.add(P2::polar(start + sweep * s).scale(r)),
        }
    }
    /// The unit tangent at fraction `s`.
    pub(crate) fn tangent(&self, s: f64) -> P2 {
        match *self {
            Self::Line { a, b } => b.sub(a).unit(),
            Self::Arc { start, sweep, .. } => {
                let t = P2::polar(start + sweep * s).left();
                if sweep >= 0.0 { t } else { t.scale(-1.0) }
            }
        }
    }
    /// The signed area contribution (shoelace with the arc's circular segment).
    fn area_term(&self) -> f64 {
        let (p, q) = (self.start(), self.end());
        let chord = 0.5 * p.cross(q);
        match *self {
            Self::Line { .. } => chord,
            Self::Arc { r, sweep, .. } => {
                if self.is_full_circle() {
                    return 0.5 * r * r * sweep;
                }
                chord + 0.5 * r * r * (sweep - sweep.sin())
            }
        }
    }
    pub(crate) fn length(&self) -> f64 {
        match *self {
            Self::Line { a, b } => b.sub(a).len(),
            Self::Arc { r, sweep, .. } => r * sweep.abs(),
        }
    }
    /// The point of the segment nearest `p`.
    pub(crate) fn nearest(&self, p: P2) -> P2 {
        match *self {
            Self::Line { a, b } => {
                let d = b.sub(a);
                let l2 = d.dot(d);
                if l2 <= 0.0 {
                    return a;
                }
                a.add(d.scale((p.sub(a).dot(d) / l2).clamp(0.0, 1.0)))
            }
            Self::Arc { c, r, start, sweep } => {
                let v = p.sub(c);
                if v.len() > 0.0 {
                    // The angle of p measured from the arc start along the sweep.
                    let mut a = v.y.atan2(v.x) - start;
                    if sweep >= 0.0 {
                        a = a.rem_euclid(TAU);
                    } else {
                        a = -(-a).rem_euclid(TAU);
                    }
                    if a.abs() <= sweep.abs() {
                        return c.add(P2::polar(start + a).scale(r));
                    }
                }
                let (s, e) = (self.start(), self.end());
                if s.sub(p).len() <= e.sub(p).len() {
                    s
                } else {
                    e
                }
            }
        }
    }
    /// Splits the segment at the given fractions (sorted, strictly inside).
    fn split_at(&self, fractions: &[f64]) -> Vec<Self> {
        let mut out = Vec::with_capacity(fractions.len() + 1);
        let mut last = 0.0;
        for &f in fractions.iter().chain(std::iter::once(&1.0)) {
            out.push(match *self {
                Self::Line { .. } => Self::Line {
                    a: self.at(last),
                    b: self.at(f),
                },
                Self::Arc { c, r, start, sweep } => Self::Arc {
                    c,
                    r,
                    start: start + sweep * last,
                    sweep: sweep * (f - last),
                },
            });
            last = f;
        }
        out
    }
    /// The fraction at which `p` lies strictly inside the segment, if it does.
    fn interior_fraction(&self, p: P2) -> Option<f64> {
        match *self {
            Self::Line { a, b } => {
                let d = b.sub(a);
                let len = d.len();
                if len <= EPS {
                    return None;
                }
                let dir = d.scale(1.0 / len);
                let rel = p.sub(a);
                if rel.cross(dir).abs() > EPS * 10.0 {
                    return None;
                }
                let along = rel.dot(dir);
                (along > EPS * 10.0 && along < len - EPS * 10.0).then_some(along / len)
            }
            Self::Arc { c, r, start, sweep } => {
                if (p.sub(c).len() - r).abs() > EPS * 10.0 {
                    return None;
                }
                let mut rel = p.sub(c).angle() - start;
                if sweep >= 0.0 {
                    rel = rel.rem_euclid(TAU);
                } else {
                    rel = -((-rel).rem_euclid(TAU));
                }
                let f = rel / sweep;
                let margin = EPS * 10.0 / (r * sweep.abs()).max(EPS);
                (f > margin && f < 1.0 - margin).then_some(f)
            }
        }
    }
    /// Whether `other` is this segment run backwards (the two pieces share it).
    fn is_reverse_of(&self, other: &Self) -> bool {
        match (*self, *other) {
            (Self::Line { a, b }, Self::Line { a: c, b: d }) => a.near(d) && b.near(c),
            (
                Self::Arc { c, r, sweep, .. },
                Self::Arc {
                    c: c2,
                    r: r2,
                    sweep: s2,
                    ..
                },
            ) => {
                c.near(c2)
                    && (r - r2).abs() <= EPS * 10.0
                    && (sweep + s2).abs() < 1e-9
                    && self.start().near(other.end())
                    && self.end().near(other.start())
            }
            _ => false,
        }
    }
}

/// The signed area of a closed loop (positive when counter-clockwise).
pub(crate) fn loop_area(segs: &[Seg]) -> f64 {
    segs.iter().map(Seg::area_term).sum()
}

/// The loop with its direction reversed.
pub(crate) fn reverse_loop(segs: &[Seg]) -> Vec<Seg> {
    segs.iter().rev().map(Seg::reversed).collect()
}

/// A closed polygon loop through `points` (in order).
pub(crate) fn polygon(points: &[P2]) -> Vec<Seg> {
    (0..points.len())
        .map(|i| Seg::Line {
            a: points[i],
            b: points[(i + 1) % points.len()],
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Pieces
// ---------------------------------------------------------------------------

/// A planar piece: an outer loop (counter-clockwise) and hole loops (clockwise).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Panel {
    pub(crate) loops: Vec<Vec<Seg>>,
}

impl Panel {
    pub(crate) fn new(outer: Vec<Seg>) -> Self {
        let outer = if loop_area(&outer) < 0.0 {
            reverse_loop(&outer)
        } else {
            outer
        };
        Self { loops: vec![outer] }
    }
    pub(crate) fn area(&self) -> f64 {
        self.loops.iter().map(|l| loop_area(l)).sum()
    }
    /// Whether `p` lies inside the outer loop and outside every hole.
    pub(crate) fn contains(&self, p: P2) -> bool {
        winding(&self.loops[0], p).abs() > 0.5
            && self.loops[1..]
                .iter()
                .all(|hole| winding(hole, p).abs() < 0.5)
    }
}

/// A bending strip. Local coordinates: `t` across the zone from the start line
/// (`0 ≤ t ≤ width`), `s` along the bend line from `start` (`0 ≤ s ≤ length`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Zone {
    /// One end of the start line.
    pub(crate) start: P2,
    /// Unit direction along the bend line.
    pub(crate) along: P2,
    /// Unit direction across the zone, away from the start line.
    pub(crate) across: P2,
    /// The length along the bend line.
    pub(crate) length: f64,
    /// Extensions at the two ends of the far bend line, in along-axis units.
    pub(crate) extensions: [f64; 2],
    /// Distance across each flattened end where a tear meets its neighbour.
    pub(crate) tear: [f64; 2],
    /// Developed center and radius of the circular cut at each end.
    pub(crate) round: [Option<(P2, f64)>; 2],
    /// Angular position where a curved weld crosses the old panel end.
    pub(crate) weld_split: [f64; 2],
    /// The width across: the bend allowance.
    pub(crate) width: f64,
    /// The signed bend angle (radians); positive folds toward `+w`.
    pub(crate) angle: f64,
    /// The inner bend radius.
    pub(crate) radius: f64,
    /// The K factor the allowance was computed with.
    pub(crate) k_factor: f64,
    /// True once unfolded: the zone then lies flat.
    pub(crate) flattened: bool,
    /// A stable identity of the bend (kept through edits and flattening).
    pub(crate) bend: u32,
}

impl Zone {
    fn corners(&self) -> [P2; 4] {
        let s = self.start;
        let l = self.along.scale(self.length);
        let w = self.across.scale(self.width);
        [
            s,
            s.add(l),
            s.add(l).add(w).add(self.along.scale(self.extensions[1])),
            s.add(w).sub(self.along.scale(self.extensions[0])),
        ]
    }
    fn mean_length(&self) -> f64 {
        self.integrated_length(self.flattened)
    }
    fn developed_length(&self) -> f64 {
        self.integrated_length(true)
    }
    fn integrated_length(&self, flat: bool) -> f64 {
        let mut length = self.length;
        for i in 0..2 {
            if let Some((_, r)) = self.round[i] {
                let theta = 2. * (self.width / (2. * r)).asin();
                length -= 0.5 * r * r * (theta - theta.sin()) / self.width;
                continue;
            }
            let d = self.tear[i];
            let theta = self.angle.abs();
            let factor = if self.weld_split[i] > 0. {
                (1. - theta.cos()) / theta
            } else if flat && d > EPS {
                1. - 0.5 * d / self.width
            } else {
                0.5
            };
            length += self.extensions[i] * factor;
        }
        length
    }
    pub(crate) fn extension_at(&self, end: usize, fraction: f64) -> f64 {
        if let Some((_, r)) = self.round[end] {
            let chord = |f: f64| (r * r - (f * self.width).powi(2)).sqrt();
            return chord(0.5) - chord(fraction - 0.5);
        }
        let d = self.tear[end];
        self.extensions[end]
            * if self.weld_split[end] > 0. {
                (self.angle.abs() * fraction).sin()
            } else if d > EPS {
                (fraction * self.width / d).min(1.)
            } else {
                fraction
            }
    }
    fn curved_end(&self, seg: Seg) -> Option<usize> {
        let (u, v) = self.local(seg.start());
        let (x, y) = self.local(seg.end());
        let end = usize::from(v + y > self.length);
        ((u - x).abs() > EPS && self.weld_split[end] > 0.).then_some(end)
    }
    /// The zone's boundary, counter-clockwise: start line, side, end line, side.
    pub(crate) fn boundary(&self) -> Vec<Seg> {
        let c = self.corners();
        // The two developed tear ends meet along their common diagonal.
        let mut outline = vec![c[0], c[1]];
        if self.weld_split[1] > 0. {
            let f = self.weld_split[1] / self.angle.abs();
            outline.push(
                c[1].add(self.along.scale(self.extension_at(1, f)))
                    .add(self.across.scale(self.width * f)),
            );
        } else if self.flattened && self.tear[1] > EPS {
            outline.push(
                c[1].add(self.along.scale(self.extensions[1]))
                    .add(self.across.scale(self.tear[1])),
            );
        }
        outline.extend([c[2], c[3]]);
        if self.weld_split[0] > 0. {
            let f = self.weld_split[0] / self.angle.abs();
            outline.push(
                c[0].sub(self.along.scale(self.extension_at(0, f)))
                    .add(self.across.scale(self.width * f)),
            );
        } else if self.flattened && self.tear[0] > EPS {
            outline.push(
                c[0].sub(self.along.scale(self.extensions[0]))
                    .add(self.across.scale(self.tear[0])),
            );
        }
        let mut lp = polygon(&outline);
        for (end, cut) in self.round.iter().enumerate() {
            if let Some(&(center, r)) = cut.as_ref() {
                let index = if end == 0 { lp.len() - 1 } else { 1 };
                lp[index] = Seg::round(center, r, lp[index].start(), lp[index].end());
            }
        }

        if loop_area(&lp) < 0.0 {
            reverse_loop(&lp)
        } else {
            lp
        }
    }
    pub(crate) fn is_bent(&self) -> bool {
        !self.flattened && self.angle.abs() > 1e-12 && self.width > EPS
    }
    fn local(&self, p: P2) -> (f64, f64) {
        let rel = p.sub(self.start);
        (rel.dot(self.across), rel.dot(self.along))
    }
    /// The `w` of the bend axis in the start-side frame.
    fn axis_w(&self, thickness: f64) -> f64 {
        if self.angle > 0.0 {
            thickness + self.radius
        } else {
            -self.radius
        }
    }
    /// The distance from the bend axis of material at depth `w`.
    fn rho(&self, w: f64, thickness: f64) -> f64 {
        if self.angle > 0.0 {
            thickness + self.radius - w
        } else {
            self.radius + w
        }
    }
    /// The folded position of the flat point `p` at depth `w`, in the start-side frame.
    fn fold_point(&self, p: P2, w: f64, thickness: f64) -> [f64; 3] {
        if !self.is_bent() {
            return [p.x, p.y, w];
        }
        let (t, s) = self.local(p);
        let sigma = self.angle.signum();
        let phi = self.angle.abs() * (t / self.width);
        let rho = self.rho(w, thickness);
        let u = rho * phi.sin();
        let wl = self.axis_w(thickness) - sigma * rho * phi.cos();
        let q = self
            .start
            .add(self.across.scale(u))
            .add(self.along.scale(s));
        [q.x, q.y, wl]
    }
    /// The rigid map from the end side's flat frame into the start side's frame.
    pub(crate) fn crossing(&self, thickness: f64) -> Frame {
        if !self.is_bent() {
            return Frame::IDENTITY;
        }
        let a = [self.across.x, self.across.y, 0.0];
        let d = [self.along.x, self.along.y, 0.0];
        let wa = self.axis_w(thickness);
        let (s, c) = self.angle.sin_cos();
        let linear = |q: [f64; 3]| -> [f64; 3] {
            let uq = q[0] * a[0] + q[1] * a[1];
            let vq = q[0] * d[0] + q[1] * d[1];
            let wq = q[2];
            let nu = uq * c - wq * s;
            let nw = uq * s + wq * c;
            [a[0] * nu + d[0] * vq, a[1] * nu + d[1] * vq, nw]
        };
        let point = |q: [f64; 3]| -> [f64; 3] {
            let rel = [q[0] - self.start.x, q[1] - self.start.y, q[2] - wa];
            let uq = rel[0] * a[0] + rel[1] * a[1] - self.width;
            let vq = rel[0] * d[0] + rel[1] * d[1];
            let wq = rel[2];
            let nu = uq * c - wq * s;
            let nw = uq * s + wq * c;
            [
                self.start.x + a[0] * nu + d[0] * vq,
                self.start.y + a[1] * nu + d[1] * vq,
                wa + nw,
            ]
        };
        Frame {
            o: point([0.0, 0.0, 0.0]),
            x: linear([1.0, 0.0, 0.0]),
            y: linear([0.0, 1.0, 0.0]),
            z: linear([0.0, 0.0, 1.0]),
        }
    }
}

/// A piece of the flat region.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Piece {
    Panel(Panel),
    Zone(Zone),
}

impl Piece {
    /// Whether the flat point `p` lies inside the piece (inside its outline and outside
    /// every hole).
    pub(crate) fn contains(&self, p: P2) -> bool {
        match self {
            Self::Panel(panel) => panel.contains(p),
            Self::Zone(z) => winding(&z.boundary(), p).abs() > 0.5,
        }
    }
    /// The piece's outline and holes in the flat plane.
    pub(crate) fn loops(&self) -> Vec<Vec<Seg>> {
        match self {
            Self::Panel(p) => p.loops.clone(),
            Self::Zone(z) => vec![z.boundary()],
        }
    }
    /// The flat point at `p` with depth `w`, in this piece's own frame.
    fn point(&self, p: P2, w: f64, thickness: f64) -> [f64; 3] {
        match self {
            Self::Panel(_) => [p.x, p.y, w],
            Self::Zone(z) => z.fold_point(p, w, thickness),
        }
    }
}

// ---------------------------------------------------------------------------
// Frames
// ---------------------------------------------------------------------------

/// A rigid placement: `point(u, v, w) = o + u·x + v·y + w·z`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub(crate) o: [f64; 3],
    pub(crate) x: [f64; 3],
    pub(crate) y: [f64; 3],
    pub(crate) z: [f64; 3],
}

impl Frame {
    pub(crate) const IDENTITY: Self = Self {
        o: [0.0; 3],
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.0],
        z: [0.0, 0.0, 1.0],
    };

    /// The frame with origin `o` and axes `x`, `z` (`y = z × x`).
    pub(crate) fn from_xz(o: Point3, x: Vector3, z: Vector3) -> Self {
        let xv = x.normalized();
        let zv = z.normalized();
        let yv = zv.cross(xv);
        Self {
            o: [o.x, o.y, o.z],
            x: [xv.x, xv.y, xv.z],
            y: [yv.x, yv.y, yv.z],
            z: [zv.x, zv.y, zv.z],
        }
    }

    pub(crate) fn apply(&self, q: [f64; 3]) -> [f64; 3] {
        let mut r = self.o;
        for i in 0..3 {
            r[i] += q[0] * self.x[i] + q[1] * self.y[i] + q[2] * self.z[i];
        }
        r
    }
    pub(crate) fn apply_vector(&self, q: [f64; 3]) -> [f64; 3] {
        let mut r = [0.0; 3];
        for i in 0..3 {
            r[i] = q[0] * self.x[i] + q[1] * self.y[i] + q[2] * self.z[i];
        }
        r
    }
    /// `self ∘ inner`.
    pub(crate) fn compose(&self, inner: &Self) -> Self {
        Self {
            o: self.apply(inner.o),
            x: self.apply_vector(inner.x),
            y: self.apply_vector(inner.y),
            z: self.apply_vector(inner.z),
        }
    }
    pub(crate) fn inverse(&self) -> Self {
        // The axes are orthonormal: the inverse linear part is the transpose.
        let t = |v: [f64; 3]| -> [f64; 3] {
            [
                v[0] * self.x[0] + v[1] * self.x[1] + v[2] * self.x[2],
                v[0] * self.y[0] + v[1] * self.y[1] + v[2] * self.y[2],
                v[0] * self.z[0] + v[1] * self.z[1] + v[2] * self.z[2],
            ]
        };
        let o = t([-self.o[0], -self.o[1], -self.o[2]]);
        Self {
            o,
            x: t([1.0, 0.0, 0.0]),
            y: t([0.0, 1.0, 0.0]),
            z: t([0.0, 0.0, 1.0]),
        }
    }
}

fn p3(q: [f64; 3]) -> Point3 {
    Point3::new(q[0], q[1], q[2])
}

fn v3(q: [f64; 3]) -> Vector3 {
    Vector3::new(q[0], q[1], q[2])
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit3(a: [f64; 3]) -> [f64; 3] {
    let l = dot3(a, a).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

// ---------------------------------------------------------------------------
// Identity of bodies and their entities
// ---------------------------------------------------------------------------

/// The identity of a body: the design it belongs to and its number there.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BodyKey {
    pub(crate) design: u64,
    pub(crate) index: u32,
}

impl BodyKey {
    /// The body's number within its design (creation order).
    #[must_use]
    pub const fn index(self) -> u32 {
        self.index
    }
}

/// A face of a sheet body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FaceRef {
    pub(crate) body: BodyKey,
    pub(crate) face: FaceId,
}

impl FaceRef {
    /// The body the face belongs to.
    #[must_use]
    pub const fn body(self) -> BodyKey {
        self.body
    }
    /// The face id within its body.
    #[must_use]
    pub const fn face(self) -> FaceId {
        self.face
    }
}

/// An edge of a sheet body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct EdgeRef {
    pub(crate) body: BodyKey,
    pub(crate) edge: EdgeId,
}

impl EdgeRef {
    /// The body the edge belongs to.
    #[must_use]
    pub const fn body(self) -> BodyKey {
        self.body
    }
    /// The edge id within its body.
    #[must_use]
    pub const fn edge(self) -> EdgeId {
        self.edge
    }
}

/// A vertex of a sheet body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct VertexRef {
    pub(crate) body: BodyKey,
    pub(crate) vertex: VertexId,
}

impl VertexRef {
    /// The body the vertex belongs to.
    #[must_use]
    pub const fn body(self) -> BodyKey {
        self.body
    }
    /// The vertex id within its body.
    #[must_use]
    pub const fn vertex(self) -> VertexId {
        self.vertex
    }
}

/// What a face of a sheet body is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceKind {
    /// A planar face on the reference side (`w = 0`).
    Reference,
    /// A planar face on the opposite side (`w = T`).
    Opposite,
    /// A face around the outline, through the thickness.
    Side,
    /// The inner (concave) cylindrical wall of a bend.
    BendInner,
    /// The outer (convex) cylindrical wall of a bend.
    BendOuter,
}

/// What an edge of a sheet body is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeKind {
    /// An outline edge on the reference side.
    ReferenceOutline,
    /// An outline edge on the opposite side.
    OppositeOutline,
    /// An edge through the thickness, between two side faces.
    Thickness,
    /// The line where a planar face meets a bend wall (or two bend walls meet).
    Tangent,
}

/// Where an outline edge lies in flat space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FlatEdge {
    pub(crate) piece: usize,
    pub(crate) seg: Seg,
    /// 0 on the reference side, `T` on the opposite side.
    pub(crate) w: f64,
}

/// A generated face.
#[derive(Clone, Debug)]
pub(crate) struct FaceInfo {
    pub(crate) kind: FaceKind,
    pub(crate) pieces: Vec<usize>,
    pub(crate) area: f64,
    /// The outward unit normal of a planar face.
    pub(crate) normal: Option<[f64; 3]>,
    pub(crate) surface: Surface,
}

/// A generated edge.
#[derive(Clone, Debug)]
pub(crate) struct EdgeInfo {
    pub(crate) kind: EdgeKind,
    pub(crate) curve: Curve3D,
    pub(crate) start: [f64; 3],
    pub(crate) end: [f64; 3],
    pub(crate) flat: Option<FlatEdge>,
    pub(crate) faces: Vec<FaceId>,
}

// ---------------------------------------------------------------------------
// The sheet body
// ---------------------------------------------------------------------------

/// A sheet-metal body: its flat region, the bends and the generated solid.
#[derive(Clone, Debug)]
pub struct SheetBody {
    key: BodyKey,
    pub(crate) thickness: f64,
    pub(crate) pieces: Vec<Piece>,
    /// The piece whose placement is the body frame.
    pub(crate) root: usize,
    /// The placement of the root piece in model space.
    pub(crate) frame: Frame,
    pub(crate) next_bend: u32,
    /// A body given by its faces rather than a flat region (a lofted flange).
    explicit: Option<Rc<ExplicitSolid>>,
    built: Option<Built>,
}

#[derive(Clone, Debug)]
struct Built {
    brep: BRepBody,
    faces: Vec<FaceInfo>,
    edges: Vec<EdgeInfo>,
    vertices: Vec<[f64; 3]>,
    frames: Vec<Frame>,
    bbox: BoundingBox3,
}

/// A failure to generate a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BuildError(pub(crate) &'static str);

impl SheetBody {
    /// A body of one panel with `outer` as its outline, placed by `frame`.
    pub(crate) fn from_panel(key: BodyKey, thickness: f64, outer: Vec<Seg>, frame: Frame) -> Self {
        Self {
            key,
            thickness,
            pieces: vec![Piece::Panel(Panel::new(outer))],
            root: 0,
            frame,
            next_bend: 0,
            explicit: None,
            built: None,
        }
    }

    /// A body given by its faces (a lofted flange). It has no flat region, so the
    /// operations that work on the flat region (edge flanges on its edges, unfolds, flat
    /// patterns) find nothing to work on.
    pub(crate) fn from_solid(key: BodyKey, thickness: f64, solid: ExplicitSolid) -> Self {
        Self {
            key,
            thickness,
            pieces: Vec::new(),
            root: 0,
            frame: Frame::IDENTITY,
            next_bend: 0,
            explicit: Some(Rc::new(solid)),
            built: None,
        }
    }

    /// The body's identity.
    #[must_use]
    pub fn key(&self) -> BodyKey {
        self.key
    }

    /// The sheet thickness (cm).
    #[must_use]
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// Whether the body is given by its faces (a lofted flange) rather than by a flat
    /// region.
    pub(crate) fn is_explicit(&self) -> bool {
        self.explicit.is_some()
    }

    pub(crate) fn invalidate(&mut self) {
        self.built = None;
    }

    pub(crate) fn add_piece(&mut self, piece: Piece) -> usize {
        self.pieces.push(piece);
        self.built = None;
        self.pieces.len() - 1
    }

    pub(crate) fn new_bend_id(&mut self) -> u32 {
        self.next_bend += 1;
        self.next_bend
    }

    /// Generates the solid if it is not current.
    pub(crate) fn build(&mut self) -> Result<(), BuildError> {
        if self.built.is_none() {
            self.built = Some(match &self.explicit {
                Some(solid) => generate_explicit(self, solid)?,
                None => generate(self)?,
            });
        }
        Ok(())
    }

    fn built(&self) -> &Built {
        self.built
            .as_ref()
            .expect("a published sheet body is always generated")
    }

    /// The solid.
    #[must_use]
    pub fn brep(&self) -> &BRepBody {
        &self.built().brep
    }

    /// The exact bounding box (cm).
    #[must_use]
    pub fn bounding_box(&self) -> BoundingBox3 {
        self.built().bbox
    }

    /// The volume (cm³): flat area × thickness for the flat pieces, the bent shell for
    /// each bend.
    #[must_use]
    pub fn volume(&self) -> f64 {
        if let Some(solid) = &self.explicit {
            return solid.volume;
        }
        let t = self.thickness;
        self.pieces
            .iter()
            .map(|piece| match piece {
                Piece::Panel(p) => p.area() * t,
                Piece::Zone(z) if z.is_bent() => {
                    z.angle.abs() * t * (z.radius + t / 2.0) * z.mean_length()
                }
                Piece::Zone(z) => z.width * z.mean_length() * t,
            })
            .sum()
    }

    /// The flat area of the reference side (cm²).
    #[must_use]
    pub fn flat_area(&self) -> f64 {
        if let Some(solid) = &self.explicit {
            return solid.sheet_area;
        }
        self.pieces
            .iter()
            .map(|piece| match piece {
                Piece::Panel(p) => p.area(),
                Piece::Zone(z) => z.width * z.developed_length(),
            })
            .sum()
    }

    /// Every face, in id order.
    #[must_use]
    pub fn faces(&self) -> Vec<FaceRef> {
        (0..self.built().faces.len())
            .map(|i| FaceRef {
                body: self.key,
                face: FaceId::new(i as u32),
            })
            .collect()
    }

    /// Every edge, in id order.
    #[must_use]
    pub fn edges(&self) -> Vec<EdgeRef> {
        (0..self.built().edges.len())
            .map(|i| EdgeRef {
                body: self.key,
                edge: EdgeId::new(i as u32),
            })
            .collect()
    }

    /// Every vertex, in id order.
    #[must_use]
    pub fn vertices(&self) -> Vec<VertexRef> {
        (0..self.built().vertices.len())
            .map(|i| VertexRef {
                body: self.key,
                vertex: VertexId::new(i as u32),
            })
            .collect()
    }

    pub(crate) fn face_info(&self, face: FaceRef) -> Option<&FaceInfo> {
        (face.body == self.key)
            .then(|| self.built().faces.get(face.face.index() as usize))
            .flatten()
    }

    pub(crate) fn edge_info(&self, edge: EdgeRef) -> Option<&EdgeInfo> {
        (edge.body == self.key)
            .then(|| self.built().edges.get(edge.edge.index() as usize))
            .flatten()
    }

    /// The kind of `face`, or `None` when it is not a face of this body.
    #[must_use]
    pub fn face_kind(&self, face: FaceRef) -> Option<FaceKind> {
        self.face_info(face).map(|f| f.kind)
    }

    /// The area of `face` (cm²).
    #[must_use]
    pub fn face_area(&self, face: FaceRef) -> Option<f64> {
        self.face_info(face).map(|f| f.area)
    }

    /// The outward normal of a planar `face`.
    #[must_use]
    pub fn face_normal(&self, face: FaceRef) -> Option<Vector3> {
        self.face_info(face).and_then(|f| f.normal).map(v3)
    }

    /// The geometry of `face`.
    #[must_use]
    pub fn face_surface(&self, face: FaceRef) -> Option<&Surface> {
        self.face_info(face).map(|f| &f.surface)
    }

    /// The kind of `edge`.
    #[must_use]
    pub fn edge_kind(&self, edge: EdgeRef) -> Option<EdgeKind> {
        self.edge_info(edge).map(|e| e.kind)
    }

    /// The start and end points of `edge` (its topological direction).
    #[must_use]
    pub fn edge_ends(&self, edge: EdgeRef) -> Option<(Point3, Point3)> {
        self.edge_info(edge).map(|e| (p3(e.start), p3(e.end)))
    }

    /// The curve of `edge`.
    #[must_use]
    pub fn edge_curve(&self, edge: EdgeRef) -> Option<&Curve3D> {
        self.edge_info(edge).map(|e| &e.curve)
    }

    /// The faces `edge` bounds.
    #[must_use]
    pub fn edge_faces(&self, edge: EdgeRef) -> Vec<FaceRef> {
        self.edge_info(edge)
            .map(|e| {
                e.faces
                    .iter()
                    .map(|&face| FaceRef {
                        body: self.key,
                        face,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The outward normal of the flat face an outline edge lies on: the side of the sheet
    /// the edge's face looks toward.
    pub(crate) fn edge_face_normal(&self, edge: EdgeRef) -> Option<[f64; 3]> {
        let info = self.edge_info(edge)?;
        let flat = info.flat?;
        let sign = if flat.w > 0.0 { 1.0 } else { -1.0 };
        let z = self.piece_frame(flat.piece).z;
        Some([z[0] * sign, z[1] * sign, z[2] * sign])
    }

    /// The position of `vertex`.
    #[must_use]
    pub fn vertex_point(&self, vertex: VertexRef) -> Option<Point3> {
        (vertex.body == self.key)
            .then(|| self.built().vertices.get(vertex.vertex.index() as usize))
            .flatten()
            .map(|&q| p3(q))
    }

    /// The vertices at the start and end of `edge`.
    #[must_use]
    pub fn edge_vertices(&self, edge: EdgeRef) -> Option<(VertexRef, VertexRef)> {
        let info = self.edge_info(edge)?;
        let find = |q: [f64; 3]| -> Option<VertexRef> {
            self.built()
                .vertices
                .iter()
                .position(|&v| point_key(v) == point_key(q))
                .map(|i| VertexRef {
                    body: self.key,
                    vertex: VertexId::new(i as u32),
                })
        };
        Some((find(info.start)?, find(info.end)?))
    }

    /// The largest planar face on either side (the first one on a tie).
    #[must_use]
    pub fn largest_face(&self) -> Option<FaceRef> {
        let faces = &self.built().faces;
        let mut best: Option<(usize, f64)> = None;
        for (i, f) in faces.iter().enumerate() {
            if !matches!(f.kind, FaceKind::Reference | FaceKind::Opposite) {
                continue;
            }
            if best.is_none_or(|(_, a)| f.area > a + 1e-9) {
                best = Some((i, f.area));
            }
        }
        best.map(|(i, _)| FaceRef {
            body: self.key,
            face: FaceId::new(i as u32),
        })
    }

    /// The exact bounding box of `face`: the end points of its edges and the extreme
    /// points of its arcs.
    pub(crate) fn face_box(&self, face: FaceRef) -> Option<BoundingBox3> {
        self.face_info(face)?;
        let mut bbox = BoundingBox3::EMPTY;
        for edge in &self.built().edges {
            if edge.faces.contains(&face.face) {
                bbox.expand(p3(edge.start));
                bbox.expand(p3(edge.end));
                expand_by_curve(&mut bbox, &edge.curve);
            }
        }
        Some(bbox)
    }

    /// The first edge whose end points match `a` and `b` (in either direction).
    #[must_use]
    pub fn find_edge(&self, a: Point3, b: Point3) -> Option<EdgeRef> {
        let ka = point_key([a.x, a.y, a.z]);
        let kb = point_key([b.x, b.y, b.z]);
        self.built()
            .edges
            .iter()
            .position(|e| {
                let (s, t) = (point_key(e.start), point_key(e.end));
                (s == ka && t == kb) || (s == kb && t == ka)
            })
            .map(|i| EdgeRef {
                body: self.key,
                edge: EdgeId::new(i as u32),
            })
    }

    /// The model-space placement of piece `i`.
    pub(crate) fn piece_frame(&self, i: usize) -> Frame {
        self.built().frames[i]
    }

    /// The model-space position of flat point `p` at depth `w` on piece `i`.
    pub(crate) fn model_point(&self, i: usize, p: P2, w: f64) -> [f64; 3] {
        self.piece_frame(i)
            .apply(self.pieces[i].point(p, w, self.thickness))
    }

    /// Placement of every piece (requires connectivity from the root).
    fn placements(&self) -> Result<Vec<Frame>, BuildError> {
        let n = self.pieces.len();
        let adjacency = piece_adjacency(&self.pieces);
        let mut frames: Vec<Option<Frame>> = vec![None; n];
        if n == 0 {
            return Err(BuildError("the body has no material"));
        }
        frames[self.root] = Some(self.frame);
        let mut queue = vec![self.root];
        while let Some(i) = queue.pop() {
            let fi = frames[i].expect("queued pieces are placed");
            for &(j, link) in &adjacency[i] {
                if frames[j].is_some() {
                    continue;
                }
                let fj = match link {
                    // i is a panel at the start of zone j: the zone uses the same frame.
                    Link::ZoneStart => fi,
                    // i is a panel at the end of zone j: undo the crossing.
                    Link::ZoneEnd => {
                        let Piece::Zone(z) = &self.pieces[j] else {
                            unreachable!()
                        };
                        fi.compose(&z.crossing(self.thickness).inverse())
                    }
                    // i is a zone, j the panel at its start.
                    Link::FromZoneStart => fi,
                    // i is a zone, j the panel at its end.
                    Link::FromZoneEnd => {
                        let Piece::Zone(z) = &self.pieces[i] else {
                            unreachable!()
                        };
                        fi.compose(&z.crossing(self.thickness))
                    }
                    // j starts where zone i ends.
                    Link::NextZone => {
                        let Piece::Zone(z) = &self.pieces[i] else {
                            unreachable!()
                        };
                        fi.compose(&z.crossing(self.thickness))
                    }
                    // i starts where zone j ends.
                    Link::PrevZone => {
                        let Piece::Zone(z) = &self.pieces[j] else {
                            unreachable!()
                        };
                        fi.compose(&z.crossing(self.thickness).inverse())
                    }
                    Link::Flat => fi,
                };
                frames[j] = Some(fj);
                queue.push(j);
            }
        }
        frames
            .into_iter()
            .map(|f| f.ok_or(BuildError("the body's pieces are not connected")))
            .collect()
    }

    /// The model frame of every piece (a zone's is its start side's).
    pub(crate) fn piece_frames(&mut self) -> Result<Vec<Frame>, BuildError> {
        self.build()?;
        Ok(self.built().frames.clone())
    }

    /// Splits the body into its connected parts after pieces were cut away. `frames`
    /// gives each remaining piece's model frame (a zone's start side). The part holding
    /// the most material keeps this body's key; the others take keys from `new_key`, in
    /// the order of their first piece. Every part is rooted at its first panel (or its
    /// first piece) with that piece's frame.
    pub(crate) fn into_components(
        self,
        frames: &[Frame],
        mut new_key: impl FnMut() -> BodyKey,
    ) -> Vec<SheetBody> {
        let n = self.pieces.len();
        let adj = piece_adjacency(&self.pieces);
        let mut part = vec![usize::MAX; n];
        let mut parts: Vec<Vec<usize>> = Vec::new();
        for start in 0..n {
            if part[start] != usize::MAX {
                continue;
            }
            let id = parts.len();
            let mut members = vec![start];
            part[start] = id;
            let mut k = 0;
            while k < members.len() {
                for &(j, _) in &adj[members[k]] {
                    if part[j] == usize::MAX {
                        part[j] = id;
                        members.push(j);
                    }
                }
                k += 1;
            }
            members.sort_unstable();
            parts.push(members);
        }
        let area = |members: &[usize]| -> f64 {
            members
                .iter()
                .map(|&i| match &self.pieces[i] {
                    Piece::Panel(p) => p.area(),
                    Piece::Zone(z) => z.mean_length() * z.width,
                })
                .sum()
        };
        let keeper = (0..parts.len())
            .fold(None::<(usize, f64)>, |best, i| {
                let a = area(&parts[i]);
                match best {
                    Some((_, b)) if b >= a - 1e-12 => best,
                    _ => Some((i, a)),
                }
            })
            .map_or(0, |(i, _)| i);
        parts
            .iter()
            .enumerate()
            .map(|(id, members)| {
                let root_old = members
                    .iter()
                    .copied()
                    .find(|&i| matches!(self.pieces[i], Piece::Panel(_)))
                    .unwrap_or(members[0]);
                let root = members
                    .iter()
                    .position(|&i| i == root_old)
                    .expect("the root is a member");
                SheetBody {
                    key: if id == keeper { self.key } else { new_key() },
                    thickness: self.thickness,
                    pieces: members.iter().map(|&i| self.pieces[i].clone()).collect(),
                    root,
                    frame: frames[root_old],
                    next_bend: self.next_bend,
                    explicit: None,
                    built: None,
                }
            })
            .collect()
    }

    /// Makes piece `i` the root while keeping every piece where it is.
    pub(crate) fn reroot(&mut self, i: usize) -> Result<(), BuildError> {
        self.build()?;
        let frame = self.piece_frame(i);
        // A zone's frame is its start side; re-rooting at a zone is not needed by callers.
        self.root = i;
        self.frame = frame;
        self.built = None;
        Ok(())
    }
}

/// The winding contribution of a closed loop around `p` (±1 inside, 0 outside).
fn winding(segs: &[Seg], p: P2) -> f64 {
    let mut total = 0.0;
    for seg in segs {
        let n = match seg {
            Seg::Line { .. } => 1,
            Seg::Arc { sweep, .. } => ((sweep.abs() / (PI / 8.0)).ceil() as usize).max(2),
        };
        for k in 0..n {
            let a = seg.at(k as f64 / n as f64).sub(p);
            let b = seg.at((k + 1) as f64 / n as f64).sub(p);
            total += a.cross(b).atan2(a.dot(b));
        }
    }
    total / TAU
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Link {
    ZoneStart,
    ZoneEnd,
    FromZoneStart,
    FromZoneEnd,
    /// `j` is a zone starting where zone `i` ends.
    NextZone,
    /// `i` is a zone starting where zone `j` ends.
    PrevZone,
    Flat,
}

/// Which pieces touch which, and how (through a zone's start line, its end line, or a
/// flat seam between panels).
fn piece_adjacency(pieces: &[Piece]) -> Vec<Vec<(usize, Link)>> {
    let n = pieces.len();
    let mut adj = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            let Some(link) = touching(pieces, i, j) else {
                continue;
            };
            let reverse = match link {
                Link::ZoneStart => Link::FromZoneStart,
                Link::ZoneEnd => Link::FromZoneEnd,
                Link::FromZoneStart => Link::ZoneStart,
                Link::FromZoneEnd => Link::ZoneEnd,
                Link::NextZone => Link::PrevZone,
                Link::PrevZone => Link::NextZone,
                Link::Flat => Link::Flat,
            };
            adj[i].push((j, link));
            adj[j].push((i, reverse));
        }
    }
    adj
}

/// How piece `i` touches piece `j` (as seen from `i`), if they share boundary.
fn touching(pieces: &[Piece], i: usize, j: usize) -> Option<Link> {
    let overlap = |segs_a: &[Seg], line_a: P2, line_b: P2| -> bool {
        segs_a.iter().any(|s| match *s {
            Seg::Line { a, b } => collinear_overlap(a, b, line_a, line_b) > EPS * 10.0,
            Seg::Arc { .. } => false,
        })
    };
    match (&pieces[i], &pieces[j]) {
        (Piece::Panel(p), Piece::Zone(z)) => {
            let c = z.corners();
            let outer: Vec<Seg> = p.loops.concat();
            if overlap(&outer, c[0], c[1]) {
                Some(Link::ZoneStart)
            } else if overlap(&outer, c[3], c[2]) {
                Some(Link::ZoneEnd)
            } else {
                None
            }
        }
        (Piece::Zone(_), Piece::Panel(_)) => match touching(pieces, j, i)? {
            Link::ZoneStart => Some(Link::FromZoneStart),
            Link::ZoneEnd => Some(Link::FromZoneEnd),
            other => Some(other),
        },
        (Piece::Panel(a), Piece::Panel(b)) => {
            let sb: Vec<Seg> = b.loops.concat();
            let shares = a.loops.concat().iter().any(|s| match *s {
                Seg::Line { a: p, b: q } => overlap(&sb, p, q),
                Seg::Arc { .. } => false,
            });
            shares.then_some(Link::Flat)
        }
        (Piece::Zone(a), Piece::Zone(b)) => {
            // One part of a bend continues another: `b` starts where `a` ends, or the
            // other way round.
            let (ca, cb) = (a.corners(), b.corners());
            if collinear_overlap(ca[3], ca[2], cb[0], cb[1]) > EPS * 10.0 {
                return Some(Link::NextZone);
            }
            if collinear_overlap(cb[3], cb[2], ca[0], ca[1]) > EPS * 10.0 {
                return Some(Link::PrevZone);
            }
            // Otherwise zones meet only when their bend lines continue each other (a flat
            // seam along the bend), which keeps them in one frame.
            let side = |c: [P2; 4]| [(c[1], c[2]), (c[3], c[0])];
            let shares = side(ca).iter().any(|&(p, q)| {
                side(cb)
                    .iter()
                    .any(|&(r, s)| collinear_overlap(p, q, r, s) > EPS * 10.0)
            });
            shares.then_some(Link::Flat)
        }
    }
}

/// The length over which segments `ab` and `cd` overlap when they are collinear.
pub(crate) fn collinear_overlap(a: P2, b: P2, c: P2, d: P2) -> f64 {
    let ab = b.sub(a);
    let len = ab.len();
    if len <= EPS {
        return 0.0;
    }
    let dir = ab.scale(1.0 / len);
    if c.sub(a).cross(dir).abs() > EPS * 10.0 || d.sub(a).cross(dir).abs() > EPS * 10.0 {
        return 0.0;
    }
    let (t0, t1) = (c.sub(a).dot(dir), d.sub(a).dot(dir));
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    (hi.min(len) - lo.max(0.0)).max(0.0)
}

// ---------------------------------------------------------------------------
// Boundary-representation generation
// ---------------------------------------------------------------------------

/// One boundary segment of the arrangement.
#[derive(Clone, Debug)]
struct ArrSeg {
    piece: usize,
    seg: Seg,
    partner: Option<usize>,
}

/// Splits every piece boundary at every other boundary end point lying on it, so that
/// shared stretches become identical segments, and pairs the shared ones.
fn arrangement(pieces: &[Piece]) -> Vec<ArrSeg> {
    let raw: Vec<(usize, Seg)> = pieces
        .iter()
        .enumerate()
        .flat_map(|(i, p)| p.loops().into_iter().flatten().map(move |s| (i, s)))
        .collect();
    let points: Vec<P2> = raw.iter().flat_map(|(_, s)| [s.start(), s.end()]).collect();
    let mut segs: Vec<ArrSeg> = Vec::new();
    for (piece, seg) in &raw {
        let mut fractions: Vec<f64> = points
            .iter()
            .filter_map(|&p| seg.interior_fraction(p))
            .collect();
        fractions.sort_by(f64::total_cmp);
        fractions.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        for part in seg.split_at(&fractions) {
            if part.length() > EPS {
                segs.push(ArrSeg {
                    piece: *piece,
                    seg: part,
                    partner: None,
                });
            }
        }
    }
    for i in 0..segs.len() {
        if segs[i].partner.is_some() {
            continue;
        }
        for j in (i + 1)..segs.len() {
            if segs[j].partner.is_none()
                && segs[j].piece != segs[i].piece
                && segs[i].seg.is_reverse_of(&segs[j].seg)
            {
                segs[i].partner = Some(j);
                segs[j].partner = Some(i);
                break;
            }
        }
    }
    segs
}

/// Chains segments (by flat end points) into closed loops.
/// Whether outline segment `j` carries on segment `i` around one bend: both free, on two
/// parts of the same bent bend, straight in the flat and running on along one line. A bend
/// of more than a quarter turn is made of parts, and the fold of one part carried past its
/// own width traces the next part exactly, so the two become one edge.
fn extend_segment(first: &mut Seg, next: Seg) {
    match (first, next) {
        (Seg::Line { b, .. }, Seg::Line { b: end, .. }) => *b = end,
        (Seg::Arc { sweep, .. }, Seg::Arc { sweep: more, .. }) => *sweep += more,
        _ => unreachable!(),
    }
}
fn continues_bend(i: &ArrSeg, j: &ArrSeg, pieces: &[Piece]) -> bool {
    if i.partner.is_some() || j.partner.is_some() || i.piece == j.piece {
        return false;
    }
    // Flat bend allowances share the panel frame. A collinear free
    // outline continues straight across their former tangent lines.
    match (&pieces[i.piece], &pieces[j.piece]) {
        (Piece::Zone(a), Piece::Zone(b))
            if (a.is_bent() && b.is_bent() && a.bend == b.bend) || (a.flattened && b.flattened) => {
        }
        (Piece::Panel(_), Piece::Zone(z)) | (Piece::Zone(z), Piece::Panel(_)) if z.flattened => {}
        _ => return false,
    }
    if let (
        Seg::Arc { c, r, sweep, .. },
        Seg::Arc {
            c: q,
            r: t,
            sweep: w,
            ..
        },
    ) = (i.seg, j.seg)
    {
        return c.near(q)
            && (r - t).abs() < EPS
            && sweep * w > 0.
            && i.seg.end().near(j.seg.start())
            && [i, j]
                .iter()
                .all(|s| !matches!(&pieces[s.piece],Piece::Zone(z) if z.is_bent()));
    }
    let (Seg::Line { a, b }, Seg::Line { a: c, b: d }) = (i.seg, j.seg) else {
        return false;
    };
    let (u, v) = (b.sub(a), d.sub(c));
    b.near(c) && u.cross(v).abs() <= EPS * 10.0 * u.len().max(v.len()) && u.dot(v) > 0.0
}

/// The segments of the loop `lp`, in order, with every run that goes round one bend across
/// its parts joined into one segment (on the run's first part). Each entry keeps the index
/// of its first segment.
fn join_bend_parts(lp: &[usize], segs: &[ArrSeg], pieces: &[Piece]) -> Vec<(usize, ArrSeg)> {
    let n = lp.len();
    let joins = |i: usize| continues_bend(&segs[lp[i]], &segs[lp[(i + 1) % n]], pieces);
    // Start where a run starts, so no run wraps round the loop's end.
    let first = (0..n).find(|&i| !joins((i + n - 1) % n)).unwrap_or(0);
    let mut out: Vec<(usize, ArrSeg)> = Vec::with_capacity(n);
    let mut k = 0;
    while k < n {
        let i = (first + k) % n;
        let mut joined = segs[lp[i]].clone();
        let mut last = i;
        while k + 1 < n && joins(last) {
            k += 1;
            last = (first + k) % n;
            // A flat edge spans several pieces. Its newest constituent
            // determines where the flat-pattern face walk starts.
            if !matches!(&pieces[joined.piece], Piece::Zone(z) if z.is_bent()) {
                joined.piece = joined.piece.max(segs[lp[last]].piece);
            }
            extend_segment(&mut joined.seg, segs[lp[last]].seg);
        }
        out.push((lp[i], joined));
        k += 1;
    }
    out
}

/// [`join_bend_parts`] for an open run of segments (a run never wraps).
fn join_open_bend_parts(run: &[usize], segs: &[ArrSeg], pieces: &[Piece]) -> Vec<ArrSeg> {
    let mut out: Vec<ArrSeg> = Vec::with_capacity(run.len());
    for (n, &k) in run.iter().enumerate() {
        match out.last_mut() {
            Some(last) if continues_bend(&segs[run[n - 1]], &segs[k], pieces) => {
                extend_segment(&mut last.seg, segs[k].seg);
            }
            _ => out.push(segs[k].clone()),
        }
    }
    out
}

fn chain(ids: &[usize], segs: &[ArrSeg]) -> Result<Vec<Vec<usize>>, BuildError> {
    let mut used = vec![false; ids.len()];
    let mut loops = Vec::new();
    for first in 0..ids.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let mut current = vec![ids[first]];
        let start = segs[ids[first]].seg.start();
        let mut end = segs[ids[first]].seg.end();
        let mut guard = 0;
        while !end.near(start) {
            guard += 1;
            if guard > ids.len() + 1 {
                return Err(BuildError("an outline does not close"));
            }
            let next = (0..ids.len())
                .find(|&k| !used[k] && segs[ids[k]].seg.start().near(end))
                .ok_or(BuildError("an outline does not close"))?;
            used[next] = true;
            current.push(ids[next]);
            end = segs[ids[next]].seg.end();
        }
        loops.push(current);
    }
    Ok(loops)
}

fn point_key(q: [f64; 3]) -> (i64, i64, i64) {
    let k = |v: f64| (v * 1e7).round() as i64;
    (k(q[0]), k(q[1]), k(q[2]))
}

/// The surface one side of a piece lies on.
#[derive(Clone, Debug)]
enum SideSurface {
    Plane {
        normal: [f64; 3],
        offset: f64,
    },
    Cylinder {
        origin: [f64; 3],
        axis: [f64; 3],
        radius: f64,
    },
}

struct Generator<'a> {
    body: &'a SheetBody,
    frames: Vec<Frame>,
    def: BRepBodyDefinition,
    vertex_defs: HashMap<(i64, i64, i64), (BRepVertexDefinition, usize)>,
    vertices: Vec<[f64; 3]>,
    edge_defs: HashMap<String, (BRepEdgeDefinition, usize)>,
    edges: Vec<EdgeInfo>,
    faces: Vec<FaceInfo>,
    bbox: BoundingBox3,
}

impl Generator<'_> {
    fn world(&self, piece: usize, p: P2, w: f64) -> [f64; 3] {
        self.frames[piece].apply(self.body.pieces[piece].point(p, w, self.body.thickness))
    }

    fn vertex(&mut self, q: [f64; 3]) -> BRepVertexDefinition {
        let key = point_key(q);
        if let Some((def, _)) = self.vertex_defs.get(&key) {
            return def.clone();
        }
        let def = self.def.create_vertex_definition(p3(q));
        self.vertex_defs
            .insert(key, (def.clone(), self.vertices.len()));
        self.vertices.push(q);
        self.bbox.expand(p3(q));
        def
    }

    /// A sloping cut in the developed sheet follows a helix after folding.
    /// Match position, tangent and acceleration at each span boundary.
    fn bend_trim(&self, a: &ArrSeg, z: &Zone, w: f64) -> (Vec<Point3>, Vec<f64>) {
        let t = self.body.thickness;
        let frame = self.frames[a.piece];
        let (u0, v0) = z.local(a.seg.start());
        let (u1, v1) = z.local(a.seg.end());
        let sweep = z.angle.abs() * (u1 - u0) / z.width;
        let spans = if matches!(a.seg, Seg::Arc { .. }) {
            24
        } else {
            (sweep.abs() / 0.2).ceil().max(1.) as usize
        };
        let step = sweep / spans as f64;
        let mut knots = vec![0.; 6];
        let mut points = Vec::new();
        let along = v3(frame.apply_vector([z.along.x, z.along.y, 0.]));
        let across = v3(frame.apply_vector([z.across.x, z.across.y, 0.]));
        let up = v3(frame.apply_vector([0., 0., z.angle.signum()]));
        let radius = z.rho(w, t);
        let curved = z.curved_end(a.seg);
        for i in 0..=spans {
            let f = i as f64 / spans as f64;
            if i > 0 && i < spans {
                knots.extend([f; 5]);
            }
            let phi = z.angle.abs() * z.local(a.seg.at(f)).0 / z.width;
            let mut ddphi = 0.;
            let mut step = step;
            let (sin, cos) = phi.sin_cos();
            let mut p = p3(self.world(a.piece, a.seg.at(f), w));
            let (ds, dds) = if let Seg::Arc { c, sweep, .. } = a.seg {
                let d = a.seg.at(f).sub(c);
                let h = sweep / spans as f64;
                let v = d.left().scale(h);
                let acc = d.scale(-h * h);
                step = v.dot(z.across) * z.angle.abs() / z.width;
                ddphi = acc.dot(z.across) * z.angle.abs() / z.width;
                (v.dot(z.along), acc.dot(z.along))
            } else if let Some(end) = curved {
                let sign = if end == 0 { -1. } else { 1. };
                let amplitude = sign * z.extensions[end];
                let at = if end == 0 { 0. } else { z.length };
                p += along * (at + amplitude * sin - (v0 + (v1 - v0) * f));
                (amplitude * cos * step, -amplitude * sin * step * step)
            } else {
                ((v1 - v0) / spans as f64, 0.)
            };
            let (velocity, acceleration) = if z.is_bent() {
                (
                    (across * cos + up * sin) * (radius * step) + along * ds,
                    (up * cos - across * sin) * (radius * step * step)
                        + (across * cos + up * sin) * (radius * ddphi)
                        + along * dds,
                )
            } else {
                (
                    across * ((u1 - u0) / spans as f64) + along * ds,
                    along * dds,
                )
            };
            if i > 0 {
                points.extend([p - velocity * 0.4 + acceleration * 0.05, p - velocity * 0.2]);
            }
            points.push(p);
            if i < spans {
                points.extend([p + velocity * 0.2, p + velocity * 0.4 + acceleration * 0.05]);
            }
        }
        knots.extend([1.; 6]);
        (points, knots)
    }

    /// The model-space curve of arrangement segment `seg` at depth `w`, from its start
    /// to its end.
    fn segment_curve(
        &self,
        a: &ArrSeg,
        w: f64,
    ) -> Result<(Curve3D, [f64; 3], [f64; 3]), BuildError> {
        let start = self.world(a.piece, a.seg.start(), w);
        let end = self.world(a.piece, a.seg.end(), w);
        let frame = self.frames[a.piece];
        let t = self.body.thickness;
        let curve = match (&self.body.pieces[a.piece], a.seg) {
            (Piece::Panel(_), Seg::Line { .. }) => line(start, end)?,
            (
                Piece::Panel(_)
                | Piece::Zone(Zone {
                    flattened: true, ..
                }),
                Seg::Arc { c, r, sweep, .. },
            ) => {
                let center = frame.apply([c.x, c.y, w]);
                let normal = frame.apply_vector([0.0, 0.0, sweep.signum()]);
                arc(center, normal, r, start, end, sweep.abs())?
            }
            (Piece::Zone(z), Seg::Line { a: p, b: q }) => {
                let (tp, sp) = z.local(p);
                let (tq, sq) = z.local(q);
                if (!z.is_bent() && z.curved_end(a.seg).is_none()) || (tp - tq).abs() < EPS * 10.0 {
                    // Along the bend line, or a flat zone: straight.
                    line(start, end)?
                } else if (sp - sq).abs() < EPS * 10.0 {
                    // Across a bent zone: an arc about the bend axis.
                    let axis_pt = frame.apply([
                        z.start.x + z.along.x * sp,
                        z.start.y + z.along.y * sp,
                        z.axis_w(t),
                    ]);
                    let rho = z.rho(w, t);
                    // The sweep direction follows the fold: the normal turns the start
                    // radius toward a point inside the arc, at most a quarter turn on (so a
                    // half turn or more stays unambiguous).
                    let rs = sub3(start, axis_pt);
                    let sweep = z.angle.abs() * ((tq - tp) / z.width).abs();
                    let inside = if sweep > FRAC_PI_2 {
                        FRAC_PI_2 / sweep
                    } else {
                        0.5
                    };
                    let rm = sub3(self.world(a.piece, a.seg.at(inside), w), axis_pt);
                    let n = unit3(cross3(rs, rm));
                    arc(axis_pt, n, rho, start, end, sweep)?
                } else {
                    let (points, knots) = self.bend_trim(a, z, w);
                    Curve3D::Nurbs(
                        cw_geom::NurbsCurve3::create_non_rational(&points, 5, &knots, false)
                            .map_err(|_| BuildError("invalid bend trim"))?,
                    )
                }
            }
            (Piece::Zone(z), Seg::Arc { .. }) => {
                let (points, knots) = self.bend_trim(a, z, w);
                Curve3D::Nurbs(
                    cw_geom::NurbsCurve3::create_non_rational(&points, 5, &knots, false)
                        .map_err(|_| BuildError("invalid bend trim"))?,
                )
            }
        };
        Ok((curve, start, end))
    }

    /// The shared edge for a curve between two points; `key` distinguishes curves that
    /// join the same two points.
    #[allow(clippy::too_many_arguments)]
    fn edge(
        &mut self,
        kind: EdgeKind,
        curve: Curve3D,
        start: [f64; 3],
        end: [f64; 3],
        flat: Option<FlatEdge>,
        mid: [f64; 3],
        face: FaceId,
    ) -> Result<(BRepEdgeDefinition, usize), BuildError> {
        let (ks, ke, km) = (point_key(start), point_key(end), point_key(mid));
        let fwd = format!("{ks:?}{ke:?}{km:?}");
        let back = format!("{ke:?}{ks:?}{km:?}");
        for key in [&fwd, &back] {
            if let Some((def, idx)) = self.edge_defs.get(key).cloned() {
                self.edges[idx].faces.push(face);
                return Ok((def, idx));
            }
        }
        let vs = self.vertex(start);
        let ve = self.vertex(end);
        let def = self
            .def
            .create_edge_definition_by_curve(vs, ve, curve.clone());
        // The generated edges are the body's own numbering: keep them as they are.
        def.set_is_mergeable(false);
        self.expand_curve(&curve);
        let idx = self.edges.len();
        self.edge_defs.insert(fwd, (def.clone(), idx));
        self.edges.push(EdgeInfo {
            kind,
            curve,
            start,
            end,
            flat,
            faces: vec![face],
        });
        Ok((def, idx))
    }

    /// Grows the box by the extreme points of an arc or circle.
    fn expand_curve(&mut self, curve: &Curve3D) {
        expand_by_curve(&mut self.bbox, curve);
    }
}

/// Grows `bbox` by the extreme points of an arc or circle (a line adds nothing beyond its
/// end points, which the caller adds).
fn expand_by_curve(bbox: &mut BoundingBox3, curve: &Curve3D) {
    use cw_math::eval::CurveEvaluator;
    // center + a·cos p + b·sin p for p from `start` over `sweep`.
    let (center, a, b, start, sweep) = match curve {
        Curve3D::Arc(arc) => {
            let x = arc.reference_vector();
            let y = arc.normal().cross(x);
            let r = arc.parameter_range();
            (
                arc.center(),
                x * arc.radius(),
                y * arc.radius(),
                r.start,
                r.end - r.start,
            )
        }
        Curve3D::Circle(c) => {
            let x = c.reference_vector();
            let y = c.normal().cross(x);
            (c.center(), x * c.radius(), y * c.radius(), 0.0, TAU)
        }
        Curve3D::EllipticalArc(e) => {
            let x = e.major_axis();
            let y = e.normal().cross(x).normalized();
            (
                e.center(),
                x * e.major_radius(),
                y * e.minor_radius(),
                e.start_angle(),
                e.end_angle() - e.start_angle(),
            )
        }
        Curve3D::Ellipse(e) => {
            let x = e.major_axis();
            let y = e.normal().cross(x).normalized();
            (
                e.center(),
                x * e.major_radius(),
                y * e.minor_radius(),
                0.0,
                TAU,
            )
        }
        _ => return,
    };
    let (a, b) = ([a.x, a.y, a.z], [b.x, b.y, b.z]);
    let c = [center.x, center.y, center.z];
    for axis in 0..3 {
        // a·cos p + b·sin p along this axis is extreme where tan p = b/a.
        let base = b[axis].atan2(a[axis]);
        for cand in [base, base + PI] {
            let rel = (cand - start).rem_euclid(TAU);
            if rel <= sweep + 1e-12 {
                let (s, co) = (start + rel).sin_cos();
                bbox.expand(p3([
                    c[0] + a[0] * co + b[0] * s,
                    c[1] + a[1] * co + b[1] * s,
                    c[2] + a[2] * co + b[2] * s,
                ]));
            }
        }
    }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Result<Curve3D, BuildError> {
    Line3D::create(p3(start), p3(end))
        .map(Curve3D::Line)
        .map_err(|_| BuildError("a straight edge has no length"))
}

/// The arc about `center` with axis `normal` from `start` sweeping `sweep` (positive,
/// counter-clockwise about `normal`) — or a full circle when it closes.
fn arc(
    center: [f64; 3],
    normal: [f64; 3],
    radius: f64,
    start: [f64; 3],
    end: [f64; 3],
    sweep: f64,
) -> Result<Curve3D, BuildError> {
    let reference = unit3(sub3(start, center));
    let n = unit3(normal);
    if (sweep - TAU).abs() < 1e-9 && point_key(start) == point_key(end) {
        let circle = Circle3D::create_by_center(p3(center), v3(n), radius)
            .map_err(|_| BuildError("a circular edge is not valid"))?;
        return Ok(Curve3D::Circle(circle));
    }
    // Keep the reference exactly perpendicular to the normal.
    let reference = unit3(sub3(reference, {
        let d = dot3(reference, n);
        [n[0] * d, n[1] * d, n[2] * d]
    }));
    Arc3D::create_by_center(p3(center), v3(n), v3(reference), radius, 0.0, sweep)
        .map(Curve3D::Arc)
        .map_err(|_| BuildError("an arc edge is not valid"))
}

// ---------------------------------------------------------------------------
// Bodies given by their faces
// ---------------------------------------------------------------------------

/// One coedge of a face loop: the curve from `start` to `end` in loop order; `mid` is a
/// point on the curve between them, which tells apart two curves joining the same points.
#[derive(Clone, Debug)]
pub(crate) struct LoopEdge {
    pub(crate) kind: EdgeKind,
    pub(crate) curve: Curve3D,
    pub(crate) start: [f64; 3],
    pub(crate) end: [f64; 3],
    pub(crate) mid: [f64; 3],
}

/// A face given by its surface and boundary loops. Each loop runs counter-clockwise seen
/// from outside the material.
#[derive(Clone, Debug)]
pub(crate) struct ExplicitFace {
    pub(crate) kind: FaceKind,
    pub(crate) surface: Surface,
    /// Whether the face's outward normal is opposite to the surface's own normal.
    pub(crate) reversed: bool,
    /// The outward unit normal of a planar face.
    pub(crate) normal: Option<[f64; 3]>,
    pub(crate) area: f64,
    pub(crate) loops: Vec<Vec<LoopEdge>>,
}

/// A solid given by its faces, with its volume and the area of its sheet surface.
#[derive(Clone, Debug)]
pub(crate) struct ExplicitSolid {
    pub(crate) faces: Vec<ExplicitFace>,
    pub(crate) volume: f64,
    pub(crate) sheet_area: f64,
}

/// Whether a closed curve (start = end) runs the same way as `stored`: both circles or
/// ellipses with normals on the same side.
fn same_turn(stored: &Curve3D, curve: &Curve3D) -> bool {
    let normal = |c: &Curve3D| match c {
        Curve3D::Circle(c) => Some(c.normal()),
        Curve3D::Ellipse(e) => Some(e.normal()),
        Curve3D::Arc(a) => Some(a.normal()),
        Curve3D::EllipticalArc(e) => Some(e.normal()),
        _ => None,
    };
    match (normal(stored), normal(curve)) {
        (Some(a), Some(b)) => a.dot(b) > 0.0,
        _ => true,
    }
}

/// Generates the solid of a body given by its faces.
fn generate_explicit(body: &SheetBody, solid: &ExplicitSolid) -> Result<Built, BuildError> {
    let mut g = Generator {
        body,
        frames: Vec::new(),
        def: BRepBodyDefinition::create(),
        vertex_defs: HashMap::new(),
        vertices: Vec::new(),
        edge_defs: HashMap::new(),
        edges: Vec::new(),
        faces: Vec::new(),
        bbox: BoundingBox3::EMPTY,
    };
    let lump = g.def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face_defs = shell.face_definitions();
    for face in &solid.faces {
        let face_id = FaceId::new(g.faces.len() as u32);
        let face_def = face_defs.add(face.surface.clone(), face.reversed);
        g.faces.push(FaceInfo {
            kind: face.kind,
            pieces: Vec::new(),
            area: face.area,
            normal: face.normal,
            surface: face.surface.clone(),
        });
        for lp in &face.loops {
            let loop_def = face_def.loop_definitions().add();
            for e in lp {
                let (edge, idx) = g.edge(
                    e.kind,
                    e.curve.clone(),
                    e.start,
                    e.end,
                    None,
                    e.mid,
                    face_id,
                )?;
                let stored = &g.edges[idx];
                let along = if point_key(e.start) == point_key(e.end) {
                    same_turn(&stored.curve, &e.curve)
                } else {
                    point_key(stored.start) == point_key(e.start)
                };
                loop_def.b_rep_co_edge_definitions().add(edge, !along);
            }
        }
    }
    let mut brep = g
        .def
        .create_body()
        .ok_or(BuildError("the solid could not be assembled"))?;
    brep.set_bounding_box(g.bbox);
    Ok(Built {
        brep,
        faces: g.faces,
        edges: g.edges,
        vertices: g.vertices,
        frames: Vec::new(),
        bbox: g.bbox,
    })
}

/// Generates the solid of `body`.
fn generate(body: &SheetBody) -> Result<Built, BuildError> {
    let frames = body.placements()?;
    let segs = arrangement(&body.pieces);
    let t = body.thickness;
    let mut g = Generator {
        body,
        frames: frames.clone(),
        def: BRepBodyDefinition::create(),
        vertex_defs: HashMap::new(),
        vertices: Vec::new(),
        edge_defs: HashMap::new(),
        edges: Vec::new(),
        faces: Vec::new(),
        bbox: BoundingBox3::EMPTY,
    };
    let lump = g.def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face_defs = shell.face_definitions();

    // The surface of each side of each piece.
    let side_surface = |piece: usize, w: f64| -> SideSurface {
        match &body.pieces[piece] {
            Piece::Zone(z) if z.is_bent() => {
                let f = frames[piece];
                SideSurface::Cylinder {
                    origin: f.apply([z.start.x, z.start.y, z.axis_w(t)]),
                    axis: f.apply_vector([z.along.x, z.along.y, 0.0]),
                    radius: z.rho(w, t),
                }
            }
            _ => {
                let f = frames[piece];
                let n = f.apply_vector([0.0, 0.0, if w > 0.0 { 1.0 } else { -1.0 }]);
                let o = f.apply([0.0, 0.0, w]);
                SideSurface::Plane {
                    normal: n,
                    offset: dot3(n, o),
                }
            }
        }
    };
    let same_plane = |a: &SideSurface, b: &SideSurface| -> bool {
        match (a, b) {
            (
                SideSurface::Plane {
                    normal: n1,
                    offset: o1,
                },
                SideSurface::Plane {
                    normal: n2,
                    offset: o2,
                },
            ) => dot3(*n1, *n2) > 1.0 - 1e-10 && (o1 - o2).abs() < 1e-7,
            (
                SideSurface::Cylinder {
                    origin: o1,
                    axis: a1,
                    radius: r1,
                },
                SideSurface::Cylinder {
                    origin: o2,
                    axis: a2,
                    radius: r2,
                },
            ) => {
                let rel = sub3(*o2, *o1);
                let off = cross3(rel, *a1);
                dot3(*a1, *a2).abs() > 1.0 - 1e-10
                    && dot3(off, off).sqrt() < 1e-7
                    && (r1 - r2).abs() < 1e-9
            }
            _ => false,
        }
    };

    // Faces on the two sides: the reference side first, then the opposite side.
    for &w in &[0.0, t] {
        // Group pieces joined across a shared segment with the same plane.
        let n = body.pieces.len();
        let mut group: Vec<usize> = (0..n).collect();
        fn find(g: &mut [usize], i: usize) -> usize {
            let mut r = i;
            while g[r] != r {
                r = g[r];
            }
            let mut k = i;
            while g[k] != r {
                let next = g[k];
                g[k] = r;
                k = next;
            }
            r
        }
        let surfaces: Vec<SideSurface> = (0..n).map(|i| side_surface(i, w)).collect();
        for s in &segs {
            if let Some(p) = s.partner {
                let (i, j) = (s.piece, segs[p].piece);
                if same_plane(&surfaces[i], &surfaces[j]) {
                    let (ri, rj) = (find(&mut group, i), find(&mut group, j));
                    group[ri] = rj;
                }
            }
        }
        let mut order: Vec<usize> = Vec::new();
        for i in 0..n {
            let r = find(&mut group, i);
            if !order.contains(&r) {
                order.push(r);
            }
        }
        for root in order {
            let members: Vec<usize> = (0..n).filter(|&i| find(&mut group, i) == root).collect();
            let boundary: Vec<usize> = (0..segs.len())
                .filter(|&k| {
                    members.contains(&segs[k].piece)
                        && segs[k]
                            .partner
                            .is_none_or(|p| !members.contains(&segs[p].piece))
                })
                .collect();
            let loops = chain(&boundary, &segs)?;
            let first = members[0];
            let face_id = FaceId::new(g.faces.len() as u32);
            let (surface, kind, normal, reversed) = match &body.pieces[first] {
                Piece::Zone(z) if z.is_bent() => {
                    let f = frames[first];
                    let axis_o = f.apply([z.start.x, z.start.y, z.axis_w(t)]);
                    let axis_d = f.apply_vector([z.along.x, z.along.y, 0.0]);
                    let rho = z.rho(w, t);
                    let cyl = Cylinder::create(p3(axis_o), v3(axis_d), rho)
                        .map_err(|_| BuildError("a bend wall is not valid"))?;
                    let inner = (rho - z.radius).abs() < 1e-12;
                    let kind = if inner {
                        FaceKind::BendInner
                    } else {
                        FaceKind::BendOuter
                    };
                    (Surface::Cylinder(cyl), kind, None, inner)
                }
                _ => {
                    let SideSurface::Plane { normal, .. } = surfaces[first].clone() else {
                        unreachable!()
                    };
                    let o = frames[first].apply([0.0, 0.0, w]);
                    let plane = Plane::create(p3(o), v3(normal))
                        .map_err(|_| BuildError("a face plane is not valid"))?;
                    let kind = if w > 0.0 {
                        FaceKind::Opposite
                    } else {
                        FaceKind::Reference
                    };
                    (Surface::Plane(plane), kind, Some(normal), false)
                }
            };
            let face_def = face_defs.add(surface.clone(), reversed);
            let area: f64 = members
                .iter()
                .map(|&m| match &body.pieces[m] {
                    Piece::Panel(p) => p.area(),
                    Piece::Zone(z) if z.is_bent() => z.angle.abs() * z.rho(w, t) * z.mean_length(),
                    Piece::Zone(z) => z.width * z.developed_length(),
                })
                .sum();
            g.faces.push(FaceInfo {
                kind,
                pieces: members.clone(),
                area,
                normal,
                surface,
            });
            for lp in loops {
                // The opposite side runs with the flat outline; the reference side, seen
                // from outside, runs against it.
                let mut ordered = join_bend_parts(&lp, &segs, &body.pieces);
                if w <= 0.0 {
                    ordered.reverse();
                }
                let loop_def = face_def.loop_definitions().add();
                for (k, joined) in ordered {
                    let a = &joined;
                    let (curve, start, end) = g.segment_curve(a, w)?;
                    let mid = g.world(a.piece, a.seg.at(0.5), w);
                    let shared_with_other_group = a.partner.is_some();
                    let kind = if shared_with_other_group {
                        EdgeKind::Tangent
                    } else if w > 0.0 {
                        EdgeKind::OppositeOutline
                    } else {
                        EdgeKind::ReferenceOutline
                    };
                    let flat = (!shared_with_other_group).then_some(FlatEdge {
                        piece: a.piece,
                        seg: a.seg,
                        w,
                    });
                    // A tangent edge is generated once from the lower-numbered segment so
                    // both faces share it.
                    let (curve, start, end, flat) = if let Some(p) = a.partner {
                        if p < k {
                            let (c2, s2, e2) = g.segment_curve(&segs[p], w)?;
                            (c2, s2, e2, None)
                        } else {
                            (curve, start, end, flat)
                        }
                    } else {
                        (curve, start, end, flat)
                    };
                    let (edge, idx) = g.edge(kind, curve, start, end, flat, mid, face_id)?;
                    // The coedge runs from the segment start to its end on the opposite
                    // side and from end to start on the reference side.
                    let seg_start = g.world(a.piece, a.seg.start(), w);
                    let along = point_key(g.edges[idx].start) == point_key(seg_start);
                    let opposed = if w > 0.0 { !along } else { along };
                    loop_def.b_rep_co_edge_definitions().add(edge, opposed);
                }
            }
        }
    }

    // Integrate the length of a bend-end cut over the stock thickness.
    // At radius r the cut advances by ds along the axis and r*dphi around it.
    let cut_area = |&k: &usize| {
        let edge = &segs[k];
        if let Piece::Zone(z) = &body.pieces[edge.piece]
            && (z.curved_end(edge.seg).is_some()
                || (z.is_bent() && matches!(edge.seg, Seg::Arc { .. })))
        {
            let (a, b) = (0., 1.);
            // Integrate over thickness analytically, then along the trim.
            let density = |f: f64| {
                let (ds, dphi) = match edge.seg {
                    Seg::Arc { c, sweep, .. } => {
                        let v = edge.seg.at(f).sub(c).left().scale(sweep);
                        (v.dot(z.along), v.dot(z.across) * z.angle.abs() / z.width)
                    }
                    Seg::Line { .. } => {
                        let end = z.curved_end(edge.seg).unwrap();
                        let angle = |p| z.angle.abs() * z.local(p).0 / z.width;
                        let dphi = angle(edge.seg.end()) - angle(edge.seg.start());
                        (z.extensions[end] * angle(edge.seg.at(f)).cos() * dphi, dphi)
                    }
                };
                let k = dphi.abs();
                if z.flattened {
                    return t * ds.hypot(k * z.width / z.angle.abs());
                }
                if k < EPS {
                    return t * ds.abs();
                }
                let d = ds.abs() / k;
                if d < EPS {
                    return k * t * (z.radius + 0.5 * t);
                }
                let primitive = |r: f64| 0.5 * (r * r.hypot(d) + d * d * (r / d).asinh());
                k * (primitive(z.radius + t) - primitive(z.radius))
            };
            let h = (b - a) / 32.;
            return (0..=32)
                .map(|i| {
                    let weight = if i == 0 || i == 32 {
                        1.
                    } else if i % 2 == 0 {
                        2.
                    } else {
                        4.
                    };
                    weight * density(a + f64::from(i) * h)
                })
                .sum::<f64>()
                * h.abs()
                / 3.;
        }
        if let Piece::Zone(z) = &body.pieces[edge.piece]
            && z.is_bent()
        {
            let (u, v) = z.local(edge.seg.start());
            let (x, y) = z.local(edge.seg.end());
            let ds = (v - y).abs();
            let angle = z.angle.abs() * (u - x).abs() / z.width;
            if angle > 1e-10 {
                if ds < EPS {
                    return angle * (z.radius + t * 0.5) * t;
                }
                let primitive = |r: f64| {
                    0.5 * (r * ds.hypot(angle * r) + ds * ds / angle * (angle * r / ds).asinh())
                };
                return primitive(z.radius + t) - primitive(z.radius);
            }
        }
        edge.seg.length() * t
    };
    // Side faces: the outline segments, in runs that share one surface.
    let free: Vec<usize> = (0..segs.len())
        .filter(|&k| segs[k].partner.is_none())
        .collect();
    let outlines = chain(&free, &segs)?;
    for outline in outlines {
        let surfaces: Vec<(Surface, bool, Option<[f64; 3]>)> = outline
            .iter()
            .map(|&k| side_face_surface(&g, &segs[k]))
            .collect::<Result<_, _>>()?;
        let same = |a: usize, b: usize| -> bool {
            // The weld leaves separate cut faces on the folded bend,
            // including at its straight end. Flattening removes the splits.
            let piece = |i: usize| &body.pieces[segs[outline[i]].piece];
            if segs[outline[a]].piece == segs[outline[b]].piece
                && matches!(
                    (&surfaces[a].0, &surfaces[b].0),
                    (Surface::Nurbs(_), Surface::Nurbs(_))
                )
            {
                return true;
            }
            let weld = |p: &Piece| matches!(p,Piece::Zone(z) if z.is_bent()&&(z.extensions!=[0.;2]||z.round!=[None;2]));
            !(weld(piece(a)) || weld(piece(b))) && same_side_surface(&surfaces[a], &surfaces[b])
        };
        let n = outline.len();
        // Run starts: positions whose surface differs from the previous one.
        let starts: Vec<usize> = (0..n).filter(|&i| !same((i + n - 1) % n, i)).collect();
        if starts.is_empty() {
            // One surface all the way round: a face with two loops.
            let (surface, reversed, normal) = surfaces[0].clone();
            let face_id = FaceId::new(g.faces.len() as u32);
            let face_def = face_defs.add(surface.clone(), reversed);
            g.faces.push(FaceInfo {
                kind: FaceKind::Side,
                pieces: outline.iter().map(|&k| segs[k].piece).collect(),
                area: outline.iter().map(cut_area).sum::<f64>(),
                normal,
                surface,
            });
            for (w, rev) in [(0.0, false), (t, true)] {
                let loop_def = face_def.loop_definitions().add();
                let mut joined = join_bend_parts(&outline, &segs, &body.pieces);
                if rev {
                    joined.reverse();
                }
                for (_, a) in joined {
                    side_coedge(&mut g, &a, w, rev, &loop_def, face_id)?;
                }
            }
            continue;
        }
        for (r, &s0) in starts.iter().enumerate() {
            let s1 = starts[(r + 1) % starts.len()];
            let len = if s1 > s0 { s1 - s0 } else { s1 + n - s0 };
            let run: Vec<usize> = (0..len).map(|i| outline[(s0 + i) % n]).collect();
            let (surface, reversed, normal) = surfaces[s0].clone();
            let face_id = FaceId::new(g.faces.len() as u32);
            let face_def = face_defs.add(surface.clone(), reversed);
            g.faces.push(FaceInfo {
                kind: FaceKind::Side,
                pieces: run.iter().map(|&k| segs[k].piece).collect(),
                area: run.iter().map(cut_area).sum::<f64>(),
                normal,
                surface,
            });
            let loop_def = face_def.loop_definitions().add();
            // Bottom (reference side) forward.
            let joined = join_open_bend_parts(&run, &segs, &body.pieces);
            for a in &joined {
                side_coedge(&mut g, a, 0.0, false, &loop_def, face_id)?;
            }
            // Up through the thickness at the run's end.
            let last = &segs[*run.last().expect("runs are not empty")];
            thickness_coedge(&mut g, last, last.seg.end(), false, &loop_def, face_id)?;
            // Top (opposite side) backward.
            for a in joined.iter().rev() {
                side_coedge(&mut g, a, t, true, &loop_def, face_id)?;
            }
            // Down at the run's start.
            let first = &segs[run[0]];
            thickness_coedge(&mut g, first, first.seg.start(), true, &loop_def, face_id)?;
        }
    }

    let brep = g
        .def
        .create_body()
        .ok_or(BuildError("the solid could not be assembled"))?;
    let mut brep = brep;
    brep.set_bounding_box(g.bbox);
    Ok(Built {
        brep,
        faces: g.faces,
        edges: g.edges,
        vertices: g.vertices,
        frames,
        bbox: g.bbox,
    })
}

fn same_side_surface(
    a: &(Surface, bool, Option<[f64; 3]>),
    b: &(Surface, bool, Option<[f64; 3]>),
) -> bool {
    match (&a.0, &b.0) {
        (Surface::Plane(p), Surface::Plane(q)) => {
            let (Some(na), Some(nb)) = (a.2, b.2) else {
                return false;
            };
            let (oa, ob) = (p.origin(), q.origin());
            dot3(na, nb) > 1.0 - 1e-10
                && dot3(na, [ob.x - oa.x, ob.y - oa.y, ob.z - oa.z]).abs() < 1e-7
        }
        (Surface::Cylinder(p), Surface::Cylinder(q)) => {
            let (oa, ob) = (p.origin(), q.origin());
            let (aa, ab) = (p.axis(), q.axis());
            let aa = [aa.x, aa.y, aa.z];
            let ab = [ab.x, ab.y, ab.z];
            let rel = [ob.x - oa.x, ob.y - oa.y, ob.z - oa.z];
            dot3(aa, ab).abs() > 1.0 - 1e-10
                && dot3(cross3(rel, aa), cross3(rel, aa)).sqrt() < 1e-7
                && (p.radius() - q.radius()).abs() < 1e-9
                && a.1 == b.1
        }
        _ => false,
    }
}

/// The surface of the side face through outline segment `a`: (surface, reversed, plane
/// normal).
fn side_face_surface(
    g: &Generator<'_>,
    a: &ArrSeg,
) -> Result<(Surface, bool, Option<[f64; 3]>), BuildError> {
    let t = g.body.thickness;
    let frame = g.frames[a.piece];
    if let (
        Piece::Panel(_)
        | Piece::Zone(Zone {
            flattened: true, ..
        }),
        Seg::Arc { c, r, sweep, .. },
    ) = (&g.body.pieces[a.piece], a.seg)
    {
        let o = frame.apply([c.x, c.y, 0.0]);
        let axis = frame.apply_vector([0.0, 0.0, 1.0]);
        let cyl = Cylinder::create(p3(o), v3(axis), r)
            .map_err(|_| BuildError("a curved side is not valid"))?;
        // A counter-clockwise arc of the outline bulges outward (convex).
        return Ok((Surface::Cylinder(cyl), sweep < 0.0, None));
    }
    if let Piece::Zone(z) = &g.body.pieces[a.piece]
        && (z.is_bent() || z.curved_end(a.seg).is_some())
    {
        let (u, v) = z.local(a.seg.start());
        let (x, y) = z.local(a.seg.end());
        if matches!(a.seg, Seg::Arc { .. })
            || (u - x).abs() > EPS * 10. && (v - y).abs() > EPS * 10.
        {
            use cw_geom::{NurbsSurface, NurbsSurfaceProperties as Props};
            let mut whole = a.clone();
            if let Some(end) = z.curved_end(a.seg) {
                let c = z.corners();
                let (p, q) = (c[end], c[3 - end]);
                whole.seg = if x > u {
                    Seg::Line { a: p, b: q }
                } else {
                    Seg::Line { a: q, b: p }
                };
            }
            let a = &whole;
            let (lo, knots) = g.bend_trim(a, z, 0.);
            let (hi, _) = g.bend_trim(a, z, t);
            let points: Vec<_> = lo.into_iter().zip(hi).flat_map(|(p, q)| [p, q]).collect();
            let surface = NurbsSurface::create(
                5,
                1,
                points.len() / 2,
                2,
                &points,
                &knots,
                &[0., 0., 1., 1.],
                &[],
                Props::OPEN,
                Props::OPEN,
            )
            .map_err(|_| BuildError("invalid sloping bend side"))?;
            return Ok((Surface::Nurbs(surface), false, None));
        }
    }
    // A planar side: through the segment start at both depths and the segment end.
    let p0 = g.world(a.piece, a.seg.start(), 0.0);
    let p1 = g.world(a.piece, a.seg.end(), 0.0);
    let pt = g.world(a.piece, a.seg.start(), t);
    let mut n = unit3(cross3(sub3(p1, p0), sub3(pt, p0)));
    // Orient outward: compare with the direction out of the material at the midpoint.
    let m = a.seg.at(0.5);
    let tan = a.seg.tangent(0.5);
    let inside = m.sub(tan.right().scale(1e-4));
    let out = sub3(
        g.world(a.piece, m, t / 2.0),
        g.world(a.piece, inside, t / 2.0),
    );
    if dot3(n, out) < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    let plane =
        Plane::create(p3(p0), v3(n)).map_err(|_| BuildError("a side plane is not valid"))?;
    Ok((Surface::Plane(plane), false, Some(n)))
}

/// Adds the coedge of outline segment `a` at depth `w` to a side-face loop, forward or
/// backward along the outline.
fn side_coedge(
    g: &mut Generator<'_>,
    a: &ArrSeg,
    w: f64,
    backward: bool,
    loop_def: &cw_brep::BRepLoopDefinition,
    face: FaceId,
) -> Result<(), BuildError> {
    let (curve, start, end) = g.segment_curve(a, w)?;
    let mid = g.world(a.piece, a.seg.at(0.5), w);
    let kind = if w > 0.0 {
        EdgeKind::OppositeOutline
    } else {
        EdgeKind::ReferenceOutline
    };
    let flat = Some(FlatEdge {
        piece: a.piece,
        seg: a.seg,
        w,
    });
    let (edge, idx) = g.edge(kind, curve, start, end, flat, mid, face)?;
    let along = point_key(g.edges[idx].start) == point_key(start);
    let opposed = if backward { along } else { !along };
    loop_def.b_rep_co_edge_definitions().add(edge, opposed);
    Ok(())
}

/// Adds the straight edge through the thickness at flat point `p` of segment `a`'s
/// piece, running up (`down` false) or down.
fn thickness_coedge(
    g: &mut Generator<'_>,
    a: &ArrSeg,
    p: P2,
    down: bool,
    loop_def: &cw_brep::BRepLoopDefinition,
    face: FaceId,
) -> Result<(), BuildError> {
    let t = g.body.thickness;
    // Circular trims meet the adjacent panel at the neutral layer.
    let split = g.body.pieces.iter().find_map(|piece| {
        let Piece::Zone(z) = piece else { return None };
        if !z.is_bent() || z.round == [None; 2] {
            return None;
        }
        let c = z.corners();
        (0..2)
            .find(|&i| z.round[i].is_some() && (p.near(c[i]) || p.near(c[3 - i])))
            .map(|_| {
                t * if z.angle < 0. {
                    z.k_factor
                } else {
                    1. - z.k_factor
                }
            })
    });
    let cut = split.unwrap_or(t);
    let mut spans = [(0., cut), (cut, t)];
    if down {
        spans.reverse();
    }
    for (lo, hi) in spans {
        if hi <= lo {
            continue;
        }
        let bottom = g.world(a.piece, p, lo);
        let top = g.world(a.piece, p, hi);
        let mid = g.world(a.piece, p, (lo + hi) / 2.0);
        let curve = line(bottom, top)?;
        let (edge, idx) = g.edge(EdgeKind::Thickness, curve, bottom, top, None, mid, face)?;
        let along = point_key(g.edges[idx].start) == point_key(bottom);
        let opposed = if down { along } else { !along };
        loop_def.b_rep_co_edge_definitions().add(edge, opposed);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key() -> BodyKey {
        BodyKey {
            design: 1,
            index: 0,
        }
    }

    fn rectangle_body() -> SheetBody {
        let outline = polygon(&[
            P2::new(0.0, 0.0),
            P2::new(10.0, 0.0),
            P2::new(10.0, 6.0),
            P2::new(0.0, 6.0),
        ]);
        let mut body = SheetBody::from_panel(key(), 0.25, outline, Frame::IDENTITY);
        body.build().unwrap();
        body
    }

    #[test]
    fn a_plate_has_six_faces_twelve_edges_and_eight_vertices() {
        let body = rectangle_body();
        assert_eq!(body.faces().len(), 6);
        assert_eq!(body.edges().len(), 12);
        assert_eq!(body.vertices().len(), 8);
        let bb = body.bounding_box();
        assert_eq!((bb.min.x, bb.min.y, bb.min.z), (0.0, 0.0, 0.0));
        assert_eq!((bb.max.x, bb.max.y, bb.max.z), (10.0, 6.0, 0.25));
        assert!((body.volume() - 15.0).abs() < 1e-12);
        // Every edge bounds exactly two faces: the shell is closed.
        for e in body.edges() {
            assert_eq!(body.edge_faces(e).len(), 2, "{e:?}");
        }
    }

    /// A planar quad face through `corners` (counter-clockwise seen from outside).
    fn quad(corners: [[f64; 3]; 4]) -> ExplicitFace {
        let normal = unit3(cross3(
            sub3(corners[1], corners[0]),
            sub3(corners[3], corners[0]),
        ));
        let plane = Plane::create(p3(corners[0]), v3(normal)).unwrap();
        let edges = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                LoopEdge {
                    kind: EdgeKind::ReferenceOutline,
                    curve: line(a, b).unwrap(),
                    start: a,
                    end: b,
                    mid: [
                        (a[0] + b[0]) / 2.0,
                        (a[1] + b[1]) / 2.0,
                        (a[2] + b[2]) / 2.0,
                    ],
                }
            })
            .collect();
        ExplicitFace {
            kind: FaceKind::Reference,
            surface: Surface::Plane(plane),
            reversed: false,
            normal: Some(normal),
            area: 1.0,
            loops: vec![edges],
        }
    }

    #[test]
    fn a_body_given_by_its_faces_is_a_closed_solid() {
        let p = |x: f64, y: f64, z: f64| [x, y, z];
        let faces = vec![
            quad([p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)]),
            quad([p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.)]),
            quad([p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 1.), p(0., 0., 1.)]),
            quad([p(0., 1., 0.), p(0., 1., 1.), p(1., 1., 1.), p(1., 1., 0.)]),
            quad([p(0., 0., 0.), p(0., 0., 1.), p(0., 1., 1.), p(0., 1., 0.)]),
            quad([p(1., 0., 0.), p(1., 1., 0.), p(1., 1., 1.), p(1., 0., 1.)]),
        ];
        let mut body = SheetBody::from_solid(
            key(),
            1.0,
            ExplicitSolid {
                faces,
                volume: 1.0,
                sheet_area: 1.0,
            },
        );
        body.build().unwrap();
        assert_eq!(body.faces().len(), 6);
        assert_eq!(body.edges().len(), 12);
        assert_eq!(body.vertices().len(), 8);
        for e in body.edges() {
            assert_eq!(body.edge_faces(e).len(), 2, "{e:?}");
        }
        let bb = body.bounding_box();
        assert_eq!((bb.max.x, bb.max.y, bb.max.z), (1.0, 1.0, 1.0));
        assert_eq!(body.volume(), 1.0);
        // The body keeps its faces when it is invalidated and built again.
        body.invalidate();
        body.build().unwrap();
        assert_eq!(body.faces().len(), 6);
    }

    #[test]
    fn reference_outline_edges_follow_the_outline() {
        let body = rectangle_body();
        let edge = body
            .find_edge(Point3::new(0.0, 6.0, 0.0), Point3::new(10.0, 6.0, 0.0))
            .unwrap();
        let (s, e) = body.edge_ends(edge).unwrap();
        assert_eq!((s.x, e.x), (10.0, 0.0));
        let edge = body
            .find_edge(Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 0.0, 0.0))
            .unwrap();
        let (s, e) = body.edge_ends(edge).unwrap();
        assert_eq!((s.x, e.x), (0.0, 10.0));
        assert_eq!(body.edge_kind(edge), Some(EdgeKind::ReferenceOutline));
    }

    #[test]
    fn a_quarter_bend_rotates_the_far_panel() {
        // A plate with a 90° bend toward −w along y = 6, inner radius 0.25, K 0.44.
        let (t, r, k) = (0.25, 0.25, 0.44);
        let width = PI / 2.0 * (r + k * t);
        let mut body = rectangle_body();
        body.add_piece(Piece::Zone(Zone {
            start: P2::new(0.0, 6.0),
            along: P2::new(1.0, 0.0),
            across: P2::new(0.0, 1.0),
            length: 10.0,
            extensions: [0.; 2],
            tear: [0.; 2],
            round: [None; 2],
            weld_split: [0.; 2],
            width,
            angle: -PI / 2.0,
            radius: r,
            k_factor: k,
            flattened: false,
            bend: 1,
        }));
        body.add_piece(Piece::Panel(Panel::new(polygon(&[
            P2::new(0.0, 6.0 + width),
            P2::new(10.0, 6.0 + width),
            P2::new(10.0, 6.0 + width + 1.5),
            P2::new(0.0, 6.0 + width + 1.5),
        ]))));
        body.build().unwrap();
        let bb = body.bounding_box();
        assert!((bb.max.y - 6.5).abs() < 1e-12, "{bb:?}");
        assert!((bb.min.z - (-1.75)).abs() < 1e-12, "{bb:?}");
        assert!((bb.max.z - 0.25).abs() < 1e-12);
        // Faces: 2 plates × 2 sides + 2 bend walls + 6 sides (the two ends merge).
        let kinds: Vec<FaceKind> = body
            .faces()
            .iter()
            .map(|&f| body.face_kind(f).unwrap())
            .collect();
        assert_eq!(
            kinds.iter().filter(|k| **k == FaceKind::BendInner).count(),
            1
        );
        assert_eq!(
            kinds.iter().filter(|k| **k == FaceKind::BendOuter).count(),
            1
        );
        for e in body.edges() {
            assert_eq!(body.edge_faces(e).len(), 2, "{e:?} {:?}", body.edge_kind(e));
        }
        let expected = 15.0 + PI / 2.0 * 0.25 * (0.25 + 0.125) * 10.0 + 1.5 * 0.25 * 10.0;
        assert!((body.volume() - expected).abs() < 1e-12);
    }
}

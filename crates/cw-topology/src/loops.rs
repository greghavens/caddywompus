//! Loop roles and loop containment on a face.
//!
//! A loop stores no role; [`loop_type`] computes it from the loop's boundary
//! in the face's (u, v) parameter space. Every co-edge contributes its
//! parameter-space curve when one is stored, otherwise samples of its edge's
//! 3D curve mapped onto the face surface. Across a periodic direction the
//! samples are unwrapped so the boundary is one continuous path, and a point
//! at a surface singularity (a sphere pole, a cone apex), where one
//! parameter is arbitrary, takes that parameter from its neighbours.
//!
//! The role:
//!
//! - A loop crossing a periodic seam an odd number of times separates the
//!   face (a rim circle of a full cylinder side): [`LoopType::SeparationU`],
//!   [`LoopType::SeparationV`] or [`LoopType::SeparationUV`] by the
//!   direction(s) crossed. A loop of degenerate edges only, at a cone apex,
//!   separates as well.
//! - A loop meeting two different surface singularities is an outer loop.
//! - Otherwise the sign of the loop's total turning decides, measured about
//!   the face normal (the surface normal, flipped for a reversed face):
//!   anticlockwise is [`LoopType::Outer`], clockwise is [`LoopType::Hole`].
//!   A loop enclosing almost no area (below 1e-11) or turning less than half
//!   a revolution in total is [`LoopType::Unknown`].
//!
//! A loop is outer (`BRepLoop.isOuter`) when it is an outer loop or a
//! separating loop.
//!
//! Containment ("loop A contains loop B") asks whether B lies on A's
//! material side, which is on the left of A's direction (inside an outer
//! loop, outside a hole). It takes the midpoint of B's first boundary
//! segment, follows the constant-v line through it (the constant-u line when
//! that misses A) to the nearest crossing with A and checks the side there.
//! When both lines miss A, B counts as contained only when A is a hole. A
//! test point on A's boundary is inconclusive: the next segment's midpoint
//! is tried, and after 21 inconclusive points B counts as contained.

use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3};

use crate::ids::LoopId;
use crate::topology::Topology;
use crate::validity::RESOLUTION;

/// The role of a loop on its face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoopType {
    /// The outer boundary of the face: anticlockwise about the face normal.
    Outer,
    /// A hole: clockwise about the face normal.
    Hole,
    /// A loop whose role cannot be determined (it encloses no area, or does
    /// not turn around).
    Unknown,
    /// A loop separating the face across the periodic u direction.
    SeparationU,
    /// A loop separating the face across the periodic v direction.
    SeparationV,
    /// A loop separating the face across both periodic directions.
    SeparationUV,
}

impl LoopType {
    /// True for an outer loop or a separating loop (`BRepLoop.isOuter`).
    #[must_use]
    pub fn is_outer(self) -> bool {
        !matches!(self, Self::Hole | Self::Unknown)
    }

    /// True for a separating loop.
    #[must_use]
    pub fn is_separation(self) -> bool {
        matches!(
            self,
            Self::SeparationU | Self::SeparationV | Self::SeparationUV
        )
    }
}

/// Below this enclosed (u, v) area a loop's role is unknown.
const AREA_EPS: f64 = 1e-11;

/// Samples per curved co-edge when mapping it into (u, v).
const SAMPLES_PER_COEDGE: usize = 32;

/// Distance in (u, v) under which a test point lies on a loop's boundary.
const UV_BOUNDARY_TOL: f64 = 1e-9;

/// How many test points containment tries before giving the benefit of the
/// doubt.
const CONTAINMENT_TRIES: usize = 21;

/// The role of a loop on its face (`Unknown` when the loop or its face
/// dangles).
#[must_use]
pub fn loop_type(topo: &Topology, id: LoopId) -> LoopType {
    UvLoop::build(topo, id).map_or(LoopType::Unknown, |uv| uv.kind)
}

/// True when the loop is an outer or a separating loop
/// (`BRepLoop.isOuter`).
#[must_use]
pub fn loop_is_outer(topo: &Topology, id: LoopId) -> bool {
    loop_type(topo, id).is_outer()
}

/// True when loop `b` lies on the material side of loop `a` (both loops of
/// the same face): inside `a` when `a` is an outer loop, outside it when `a`
/// is a hole. A loop that cannot be mapped into the face's parameter space
/// counts as contained.
#[must_use]
pub fn loop_contains(topo: &Topology, a: LoopId, b: LoopId) -> bool {
    match (UvLoop::build(topo, a), UvLoop::build(topo, b)) {
        (Some(a), Some(b)) => a.contains_loop(&b),
        _ => true,
    }
}

/// A sample on a co-edge's boundary before unwrapping.
#[derive(Clone, Copy)]
struct Sample {
    uv: Point2,
    /// At a singularity: which parameter is arbitrary there (`true`: u is
    /// arbitrary at a fixed v) and the fixed parameter's value.
    singular: Option<(bool, f64)>,
}

/// A loop's boundary in the face's (u, v) space, unwrapped across periodic
/// directions, with its orientation and role.
pub(crate) struct UvLoop {
    /// The boundary points in loop order; the closing segment runs from the
    /// last point to the first point shifted by `wraps` periods.
    points: Vec<Point2>,
    /// The periods of the face surface in u and v.
    period: (Option<f64>, Option<f64>),
    /// How many whole periods the boundary advances in u and v.
    wraps: (i64, i64),
    /// +1 when anticlockwise in (u, v) is anticlockwise about the face
    /// normal, -1 otherwise.
    sign: f64,
    /// The loop's role.
    pub(crate) kind: LoopType,
}

impl UvLoop {
    /// Maps a loop into its face's parameter space and classifies it.
    pub(crate) fn build(topo: &Topology, id: LoopId) -> Option<UvLoop> {
        let loop_ = topo.loop_(id)?;
        let face = topo.face(loop_.face)?;
        let surface = &face.surface;
        let period = (surface.period_u(), surface.period_v());
        let mut samples = Vec::new();
        let mut only_degenerate = !loop_.coedges.is_empty();
        let mut apex_vertex = None;
        for &cid in &loop_.coedges {
            let coedge = topo.coedge(cid)?;
            let edge = topo.edge(coedge.edge)?;
            if !edge.is_degenerate() {
                only_degenerate = false;
            } else {
                apex_vertex = topo.vertex(edge.start).map(|v| v.point);
            }
            coedge_samples(topo, surface, coedge, &mut samples)?;
        }
        // A loop of degenerate edges only, at a cone apex, separates the
        // cone face from its apex: in (u, v) it is the apex line, one full
        // period along u, run so the face's material lies on its left.
        if only_degenerate {
            let apex = matches!(surface, Surface::Cone(_) | Surface::EllipticalCone(_))
                .then(|| apex_vertex.and_then(|p| singular_parameter(surface, p)))
                .flatten()
                .filter(|&(u_arbitrary, _)| u_arbitrary);
            if let (Some((_, apex_v)), Some(_)) = (apex, period.0) {
                let material = material_side_of_apex(topo, id, surface, apex_v);
                let sign = orientation_sign(surface, &[Point2::new(0.0, apex_v + material)])
                    * if face.reversed { -1.0 } else { 1.0 };
                let direction = material * sign;
                return Some(UvLoop {
                    points: vec![Point2::new(0.0, apex_v)],
                    period,
                    wraps: (direction as i64, 0),
                    sign,
                    kind: LoopType::SeparationU,
                });
            }
            return Some(UvLoop {
                points: samples.iter().map(|s| s.uv).collect(),
                period,
                wraps: (0, 0),
                sign: 1.0,
                kind: LoopType::Unknown,
            });
        }
        let mut singular_values: Vec<(bool, f64)> = Vec::new();
        for s in &samples {
            if let Some(found) = s.singular
                && !singular_values
                    .iter()
                    .any(|v| v.0 == found.0 && (v.1 - found.1).abs() <= 1e-12)
            {
                singular_values.push(found);
            }
        }
        let resolved = resolve_singular(&samples);
        if resolved.is_empty() {
            return None;
        }
        let points = unwrap(&resolved, period);
        let first = points[0];
        let last = points[points.len() - 1];
        let closing = nearest_copy(first, last, period);
        let wraps = (
            period
                .0
                .map_or(0, |p| ((closing.x - first.x) / p).round() as i64),
            period
                .1
                .map_or(0, |p| ((closing.y - first.y) / p).round() as i64),
        );
        let sign = orientation_sign(surface, &resolved) * if face.reversed { -1.0 } else { 1.0 };
        let mut uv = UvLoop {
            points,
            period,
            wraps,
            sign,
            kind: LoopType::Unknown,
        };
        uv.kind = if singular_values.len() >= 2 {
            LoopType::Outer
        } else {
            match (wraps.0 % 2 != 0, wraps.1 % 2 != 0) {
                (true, true) => LoopType::SeparationUV,
                (true, false) => LoopType::SeparationU,
                (false, true) => LoopType::SeparationV,
                (false, false) => uv.winding_type(),
            }
        };
        Some(uv)
    }

    /// The loop's first boundary point.
    pub(crate) fn first_point(&self) -> Point2 {
        self.points[0]
    }

    /// The point the closing segment ends at: the first point shifted by the
    /// loop's whole-period advance.
    fn closing_point(&self) -> Point2 {
        let first = self.points[0];
        Point2::new(
            first.x + self.wraps.0 as f64 * self.period.0.unwrap_or(0.0),
            first.y + self.wraps.1 as f64 * self.period.1.unwrap_or(0.0),
        )
    }

    /// The boundary segments in loop order, the closing segment last.
    fn segments(&self) -> impl Iterator<Item = (Point2, Point2)> + '_ {
        let n = self.points.len();
        (0..n).map(move |i| {
            let a = self.points[i];
            let b = if i + 1 < n {
                self.points[i + 1]
            } else {
                self.closing_point()
            };
            (a, b)
        })
    }

    /// Outer, hole or unknown from the enclosed area and the total turning.
    fn winding_type(&self) -> LoopType {
        let segments: Vec<(f64, f64)> = self
            .segments()
            .map(|(a, b)| (b.x - a.x, b.y - a.y))
            .filter(|d| d.0 != 0.0 || d.1 != 0.0)
            .collect();
        if segments.len() < 2 {
            return LoopType::Unknown;
        }
        let mut area = 0.0;
        for (a, b) in self.segments() {
            area += a.x * b.y - b.x * a.y;
        }
        area *= 0.5;
        if area.abs() < AREA_EPS {
            return LoopType::Unknown;
        }
        let mut turning = 0.0;
        for i in 0..segments.len() {
            let a = segments[i];
            let b = segments[(i + 1) % segments.len()];
            turning += (a.0 * b.1 - a.1 * b.0).atan2(a.0 * b.0 + a.1 * b.1);
        }
        if turning.abs() < std::f64::consts::PI {
            return LoopType::Unknown;
        }
        if turning * self.sign > 0.0 {
            LoopType::Outer
        } else {
            LoopType::Hole
        }
    }

    /// Whether loop `other` lies on this loop's material side.
    pub(crate) fn contains_loop(&self, other: &UvLoop) -> bool {
        for (a, b) in other.segments().take(CONTAINMENT_TRIES) {
            let mid = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
            if let Some(inside) = self.side_of(mid) {
                return inside;
            }
        }
        true
    }

    /// Whether `p` lies on this loop's material side: `Some(true)` on the
    /// left of the loop's direction (about the face normal), `Some(false)`
    /// on the right, `None` on the boundary.
    pub(crate) fn side_of(&self, p: Point2) -> Option<bool> {
        // The boundary first: an on-boundary point is inconclusive.
        for (a, b) in self.segments() {
            let q = self.shifted_near(p, a, b);
            if distance_to_segment(q, a, b) <= UV_BOUNDARY_TOL {
                return None;
            }
        }
        if let Some(left) = self.side_along(p, true) {
            return Some(left);
        }
        if let Some(left) = self.side_along(p, false) {
            return Some(left);
        }
        // The lines miss the loop entirely: only a hole's material extends
        // everywhere away from it.
        Some(self.kind == LoopType::Hole)
    }

    /// The side at the nearest crossing of the constant-v line (`along_u`)
    /// or the constant-u line through `p`, or `None` when the line misses
    /// the loop.
    fn side_along(&self, p: Point2, along_u: bool) -> Option<bool> {
        let mut best: Option<(f64, f64)> = None; // (|d|, side)
        for (a, b) in self.segments() {
            let q = self.shifted_near(p, a, b);
            let (fixed, a_fixed, b_fixed) = if along_u {
                (q.y, a.y, b.y)
            } else {
                (q.x, a.x, b.x)
            };
            // Half-open so a line through a shared segment end counts once.
            let crosses =
                (a_fixed <= fixed && fixed < b_fixed) || (b_fixed <= fixed && fixed < a_fixed);
            if !crosses {
                continue;
            }
            let t = (fixed - a_fixed) / (b_fixed - a_fixed);
            let (dir_u, dir_v) = (b.x - a.x, b.y - a.y);
            let (d, side) = if along_u {
                let crossing = a.x + t * (b.x - a.x);
                let d = crossing - q.x;
                (d, dir_v * d)
            } else {
                let crossing = a.y + t * (b.y - a.y);
                let d = crossing - q.y;
                (d, -dir_u * d)
            };
            if best.is_none_or(|(bd, _)| d.abs() < bd) {
                best = Some((d.abs(), side));
            }
        }
        best.map(|(_, side)| side * self.sign > 0.0)
    }

    /// `p` moved by whole periods to the copy nearest the segment `a`-`b`.
    fn shifted_near(&self, p: Point2, a: Point2, b: Point2) -> Point2 {
        let mid = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        nearest_copy(p, mid, self.period)
    }
}

/// Appends a co-edge's boundary samples in co-edge direction, excluding its
/// end point (the next co-edge's start).
fn coedge_samples(
    topo: &Topology,
    surface: &Surface,
    coedge: &crate::entities::CoEdge,
    out: &mut Vec<Sample>,
) -> Option<()> {
    if let Some(pcurve) = &coedge.pcurve {
        let range = pcurve.parameter_range();
        if !range.is_bounded() {
            return None;
        }
        for k in 0..SAMPLES_PER_COEDGE {
            let t = range.start + range.length() * k as f64 / SAMPLES_PER_COEDGE as f64;
            let uv = pcurve.point_at(t).ok()?;
            out.push(Sample { uv, singular: None });
        }
        return Some(());
    }
    let edge = topo.edge(coedge.edge)?;
    let Some(curve) = edge.curve.as_ref() else {
        // A degenerate edge: its single point.
        let point = topo.vertex(edge.start)?.point;
        out.push(sample_at(surface, point)?);
        return Some(());
    };
    let (mut t0, mut t1) = edge.vertex_parameters()?;
    if !coedge.forward {
        std::mem::swap(&mut t0, &mut t1);
    }
    let count = if matches!(curve, Curve3D::Line(_)) && matches!(surface, Surface::Plane(_)) {
        1
    } else {
        SAMPLES_PER_COEDGE
    };
    for k in 0..count {
        let t = t0 + (t1 - t0) * k as f64 / count as f64;
        let point = curve.point_at(t).ok()?;
        out.push(sample_at(surface, point)?);
    }
    Some(())
}

/// A 3D point mapped into (u, v), marked when it sits at a singularity.
fn sample_at(surface: &Surface, point: Point3) -> Option<Sample> {
    let uv = surface.parameter_at_point(point).ok()?;
    Some(Sample {
        uv,
        singular: singular_parameter(surface, point),
    })
}

/// When `point` sits at a singularity of the surface: which parameter is
/// arbitrary there (`true`: u, at the returned fixed v) and the fixed
/// parameter's value.
pub(crate) fn singular_parameter(surface: &Surface, point: Point3) -> Option<(bool, f64)> {
    let sing_u = surface.singularities_u();
    let sing_v = surface.singularities_v();
    if sing_u.is_empty() && sing_v.is_empty() {
        return None;
    }
    let uv = surface.parameter_at_point(point).ok()?;
    let tol_sq = RESOLUTION * RESOLUTION;
    for &s in sing_v.as_slice() {
        if let Ok(p) = surface.point_at(Point2::new(uv.x, s))
            && p.distance_squared_to(point) <= tol_sq
        {
            return Some((true, s));
        }
    }
    for &s in sing_u.as_slice() {
        if let Ok(p) = surface.point_at(Point2::new(s, uv.y))
            && p.distance_squared_to(point) <= tol_sq
        {
            return Some((false, s));
        }
    }
    None
}

/// Replaces each singular sample by the two points where the boundary
/// enters and leaves the singularity: the arbitrary parameter taken from
/// the previous and the next regular sample.
fn resolve_singular(samples: &[Sample]) -> Vec<Point2> {
    let n = samples.len();
    if samples.iter().all(|s| s.singular.is_some()) {
        return Vec::new();
    }
    let regular = |start: usize, step: isize| -> Point2 {
        let mut i = start as isize;
        loop {
            i = (i + step).rem_euclid(n as isize);
            if samples[i as usize].singular.is_none() {
                return samples[i as usize].uv;
            }
        }
    };
    let mut out = Vec::with_capacity(n + 2);
    for (i, s) in samples.iter().enumerate() {
        match s.singular {
            None => out.push(s.uv),
            Some((u_arbitrary, value)) => {
                let before = regular(i, -1);
                let after = regular(i, 1);
                if u_arbitrary {
                    out.push(Point2::new(before.x, value));
                    out.push(Point2::new(after.x, value));
                } else {
                    out.push(Point2::new(value, before.y));
                    out.push(Point2::new(value, after.y));
                }
            }
        }
    }
    out
}

/// The points shifted by whole periods so each follows the previous one
/// without jumping across a seam.
fn unwrap(points: &[Point2], period: (Option<f64>, Option<f64>)) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(points.len());
    for &p in points {
        let q = match out.last() {
            Some(&prev) => nearest_copy(p, prev, period),
            None => p,
        };
        out.push(q);
    }
    out
}

/// The copy of `p` (shifted by whole periods) nearest `target`.
fn nearest_copy(p: Point2, target: Point2, period: (Option<f64>, Option<f64>)) -> Point2 {
    let shift = |value: f64, toward: f64, period: Option<f64>| match period {
        Some(pe) if pe > 0.0 => value + pe * ((toward - value) / pe).round(),
        _ => value,
    };
    Point2::new(
        shift(p.x, target.x, period.0),
        shift(p.y, target.y, period.1),
    )
}

/// +1 when anticlockwise in (u, v) is anticlockwise about the surface
/// normal, -1 when the surface's (u, v) frame is left-handed against it;
/// measured at the first regular boundary point.
fn orientation_sign(surface: &Surface, points: &[Point2]) -> f64 {
    for &uv in points {
        let (Ok(d), Ok(n)) = (surface.evaluate(uv, 1), surface.normal_at_parameter(uv)) else {
            continue;
        };
        let frame = d.du.cross(d.dv).dot(n);
        if frame.abs() > 0.0 {
            return frame.signum();
        }
    }
    1.0
}

/// Distance from `p` to the segment `a`-`b`.
fn distance_to_segment(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 0.0 {
        (((p.x - a.x) * dx + (p.y - a.y) * dy) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (cx, cy) = (a.x + t * dx, a.y + t * dy);
    ((p.x - cx).powi(2) + (p.y - cy).powi(2)).sqrt()
}

/// Which side of the apex line `v = apex_v` the face's material lies on:
/// +1 toward larger v, -1 toward smaller v, judged from the vertices of the
/// face's other loops (+1 when the face has no other vertex).
fn material_side_of_apex(topo: &Topology, id: LoopId, surface: &Surface, apex_v: f64) -> f64 {
    let Some(face) = topo.loop_(id).and_then(|l| topo.face(l.face)) else {
        return 1.0;
    };
    for &other in &face.loops {
        if other == id {
            continue;
        }
        for &cid in topo.loop_coedges(other) {
            let Some(edge) = topo.coedge(cid).and_then(|c| topo.edge(c.edge)) else {
                continue;
            };
            let Some(vertex) = topo.vertex(edge.start) else {
                continue;
            };
            if let Ok(uv) = surface.parameter_at_point(vertex.point)
                && (uv.y - apex_v).abs() > 0.0
            {
                return (uv.y - apex_v).signum();
            }
        }
    }
    1.0
}

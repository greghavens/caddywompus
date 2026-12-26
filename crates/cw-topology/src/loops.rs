//! Loop roles and loop containment on a face.
//!
//! A loop stores no role; [`loop_type`] computes it from the loop's boundary
//! polygon in the face's (u, v) parameter space.
//!
//! The polygon: every co-edge contributes points of its parameter-space
//! curve when one is stored, otherwise points of its edge's 3D curve mapped
//! onto the face surface. A co-edge starts with three intervals (five for a
//! closed edge on a periodic surface), more when a step would be long
//! against the surface's periods, and every co-edge but a straight line on a
//! plane is refined until each interval's mid, quarter and three-quarter
//! points lie within a tolerance of its chord: 0.005 of the longer side of
//! the loop's (u, v) box, at least the fit tolerance (1e-3). Points within
//! the resolution of each other in both u and v are merged. A polygon that
//! crosses itself is rebuilt with the tolerance divided by 100, then with
//! the tolerance at the resolution. Across a periodic direction each point
//! is placed within half a period of the previous one, and a point at a
//! surface singularity (a sphere pole, a cone apex), where one parameter is
//! arbitrary, takes that parameter from its neighbours. On a cone or a
//! spline the polygon starts at a co-edge starting at a singularity.
//!
//! The role:
//!
//! - A loop with exactly two vertices at surface singularities is an outer
//!   loop.
//! - A loop crossing a periodic seam an odd number of times separates the
//!   face (a rim circle of a full cylinder side): [`LoopType::SeparationU`],
//!   [`LoopType::SeparationV`] or [`LoopType::SeparationUV`] by the
//!   direction(s) crossed. A loop of curve-less edges at a cone apex
//!   separates as well.
//! - A point loop (curve-less edges only, or edges each run there and back)
//!   is a hole at a regular point of a torus, separating at a torus or
//!   spline singularity, and of unknown role otherwise.
//! - Otherwise the winding decides, measured about the face normal (the
//!   surface normal, flipped for a reversed face): anticlockwise is
//!   [`LoopType::Outer`], clockwise is [`LoopType::Hole`], under half a
//!   revolution is [`LoopType::Unknown`]. The winding is taken about a point
//!   well inside the polygon; failing that, the polygon's total turning;
//!   failing that, the winding about the centre of its box. A self-crossing
//!   outer loop enclosing almost no area, or a self-crossing hole enclosing
//!   area, is unknown.
//!
//! A loop is outer (`BRepLoop.isOuter`) when it is an outer loop or a
//! separating loop.
//!
//! Containment ("loop A contains loop B") asks whether B lies on A's
//! material side, which is on the left of A's direction (inside an outer
//! loop, outside a hole); every loop contains a point loop's neighbours. It
//! takes the midpoint of B's first boundary segment and follows the
//! constant-v line through it (the constant-u line when that meets A
//! nowhere) to the nearest crossing with A, then checks the side there. When
//! both lines miss A, B counts as contained only when A is a hole. Two
//! equally near crossings where A touches the line from both sides count as
//! contained. A test point within twice the resolution of the crossing
//! segment's line is inconclusive: B's polygon points two, four, six and so
//! on are tried, and after 21 retries B counts as contained.

use std::cell::Cell;
use std::f64::consts::{PI, TAU};

use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3};

use crate::entities::SingularSide;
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
    /// A loop whose role cannot be determined (it does not wind around).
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

/// The fit tolerance: the least chord tolerance of the polygon.
const FIT_TOLERANCE: f64 = 1e-3;

/// The normal resolution: the least direction component that counts.
pub(crate) const NORMAL_RESOLUTION: f64 = 1e-10;

/// Lengths and angles below this count as zero.
const ZERO: f64 = 1e-11;

/// Below this enclosed (u, v) area a self-crossing outer loop is unknown.
const AREA_EPS: f64 = 1e-11;

/// Retries containment makes before giving the benefit of the doubt.
const CONTAINMENT_RETRIES: usize = 21;

/// The most intervals a co-edge gets from the period rules.
const MAX_STEP_INTERVALS: usize = 500;
const MAX_PERIOD_INTERVALS: usize = 10_000;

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

/// A point on a co-edge's boundary before unwrapping.
#[derive(Clone, Copy)]
struct Sample {
    uv: Point2,
    /// At a singularity: which parameter is arbitrary there (`true`: u is
    /// arbitrary at a fixed v) and the fixed parameter's value.
    singular: Option<(bool, f64)>,
    /// The co-edge's position in the loop.
    coedge: usize,
    /// The co-edge's edge.
    edge: Option<crate::ids::EdgeId>,
    /// The co-edge's first point.
    first: bool,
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
    /// A point loop: no extent, every loop's neighbour lies on its material
    /// side.
    point_loop: bool,
    /// The cone-apex line: its boundary has no width.
    apex: bool,
    /// The loop's role.
    pub(crate) kind: LoopType,
    /// The loop.
    pub(crate) id: LoopId,
}

/// The parameter range a co-edge's points are taken over and how a point is
/// found at a parameter.
enum Source<'a> {
    /// The stored parameter-space curve.
    PCurve(&'a cw_geom::Curve2D),
    /// The edge's 3D curve, mapped onto the surface.
    Curve(&'a Curve3D),
    /// A curve-less edge's one point.
    Point(Point3),
}

/// One co-edge's sampling: its source, its parameter range in co-edge
/// direction, whether it is refined, and its parameters so far.
struct CoedgeSampling<'a> {
    source: Source<'a>,
    refine: bool,
    params: Vec<f64>,
    /// The co-edge's start vertex lies at a singularity.
    starts_singular: bool,
    /// The co-edge's edge.
    edge: crate::ids::EdgeId,
}

impl UvLoop {
    /// Maps a loop into its face's parameter space and classifies it.
    pub(crate) fn build(topo: &Topology, id: LoopId) -> Option<UvLoop> {
        Self::build_with(topo, id, false)
    }

    /// As [`UvLoop::build`], with an inconclusive winding decided by the
    /// enclosed area: the classification the body checker's loop rules use.
    pub(crate) fn build_checked(topo: &Topology, id: LoopId) -> Option<UvLoop> {
        Self::build_with(topo, id, true)
    }

    fn build_with(topo: &Topology, id: LoopId, area_fallback: bool) -> Option<UvLoop> {
        let loop_ = topo.loop_(id)?;
        let face = topo.face(loop_.face)?;
        let surface = &face.surface;
        let period = (surface.period_u(), surface.period_v());
        let face_sign = if face.reversed { -1.0 } else { 1.0 };
        if loop_.coedges.is_empty() {
            return None;
        }
        let mut degenerate_vertex = None;
        let mut only_degenerate = true;
        for &cid in &loop_.coedges {
            let coedge = topo.coedge(cid)?;
            let edge = topo.edge(coedge.edge)?;
            if edge.is_degenerate() {
                degenerate_vertex = topo.vertex(edge.start).map(|v| v.point);
            } else {
                only_degenerate = false;
            }
        }
        if only_degenerate {
            let p = degenerate_vertex?;
            return Some(Self::point_loop(id, surface, p, face_sign));
        }
        if let Some(p) = there_and_back(topo, id, surface) {
            let mut uv = Self::point_loop(id, surface, p, face_sign);
            uv.kind = LoopType::Unknown;
            return Some(uv);
        }

        let singular_vertices = singular_vertex_count(topo, id, surface);
        let samples = sample_loop(topo, id, surface, singular_vertices)?;
        let resolved = resolve_singular(&samples, period);
        if resolved.is_empty() {
            return None;
        }
        let points = unwrap(&resolved, period, surface);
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
        let sign = orientation_sign(surface, &resolved) * face_sign;
        let mut uv = UvLoop {
            points,
            period,
            wraps,
            sign,
            point_loop: false,
            apex: false,
            kind: LoopType::Unknown,
            id,
        };
        uv.kind = if singular_vertices == 2 {
            LoopType::Outer
        } else {
            match (wraps.0 % 2 != 0, wraps.1 % 2 != 0) {
                (true, true) => LoopType::SeparationUV,
                (true, false) => LoopType::SeparationU,
                (false, true) => LoopType::SeparationV,
                (false, false) => uv.winding_type(area_fallback),
            }
        };
        Some(uv)
    }

    /// A loop with no extent at `p`: at a cone apex, the apex line (one full
    /// period around the axis, toward decreasing angle when the cone's axial
    /// range is bounded below and increasing otherwise, never turned with the
    /// face's sense); at a torus or spline singularity, a separating loop
    /// along the arbitrary parameter; at a regular point of a torus, a hole;
    /// otherwise of unknown role.
    fn point_loop(id: LoopId, surface: &Surface, p: Point3, face_sign: f64) -> UvLoop {
        let period = (surface.period_u(), surface.period_v());
        let singular = singular_parameter(surface, p);
        let cone = matches!(surface, Surface::Cone(_) | Surface::EllipticalCone(_));
        if cone
            && let Some((false, apex_u)) = singular
            && let Some(angular) = period.1
        {
            let direction = if surface.u_range().start.is_finite() {
                -1.0
            } else {
                1.0
            };
            // The apex point, then two more a third of a period apart.
            let v0 = project_uv(surface, p).map_or(0.0, |uv| uv.y);
            let third = direction * angular / 3.0;
            return UvLoop {
                points: vec![
                    Point2::new(apex_u, v0),
                    Point2::new(apex_u, v0 + third),
                    Point2::new(apex_u, v0 + 2.0 * third),
                ],
                period,
                wraps: (0, direction as i64),
                sign: 1.0,
                point_loop: true,
                apex: true,
                kind: LoopType::SeparationV,
                id,
            };
        }
        let uv = project_uv(surface, p).unwrap_or(Point2::new(0.0, 0.0));
        let kind = match (surface, singular) {
            (Surface::Torus(_) | Surface::Nurbs(_), Some((true, _))) => LoopType::SeparationU,
            (Surface::Torus(_) | Surface::Nurbs(_), Some((false, _))) => LoopType::SeparationV,
            (Surface::Torus(_), None) => LoopType::Hole,
            _ => LoopType::Unknown,
        };
        UvLoop {
            points: vec![uv],
            period,
            wraps: (0, 0),
            sign: face_sign,
            point_loop: true,
            apex: false,
            kind,
            id,
        }
    }

    /// Which way a loop separating a torus around its axis runs: `true`
    /// toward increasing angle about the axis. A point loop at the centre of
    /// a torus whose tube reaches its axis takes the side stored on its
    /// co-edge; a point loop at another singular point runs toward
    /// increasing angle when it lies beyond the middle of the tube angle's
    /// range; a point loop at a regular point has no direction. Any other
    /// loop runs the way its points advance about the axis (the closing
    /// segment left out), counted only when that is within a tenth of one
    /// full turn.
    pub(crate) fn axis_direction(&self, topo: &Topology, surface: &Surface) -> Option<bool> {
        if self.point_loop && !self.apex {
            let coedges = topo.loop_coedges(self.id);
            let coedge = topo.coedge(*coedges.first()?)?;
            let edge = topo.edge(coedge.edge)?;
            let point = topo.vertex(edge.start)?.point;
            if coedges.len() == 1 && edge.is_degenerate() && coedge.pcurve.is_none() {
                if is_vortex_torus(surface) {
                    return coedge
                        .singular_side
                        .map(|side| side == SingularSide::Increasing);
                }
                if singular_parameter(surface, point).is_some() {
                    let range = surface.u_range();
                    let uv = project_uv(surface, point)?;
                    return Some(0.5 * (range.start + range.end) < uv.x);
                }
            }
            return None;
        }
        let period = self.period.1?;
        let advance: f64 = self.points.windows(2).map(|w| w[1].y - w[0].y).sum();
        let turns = advance.abs() / period;
        ((0.9..=1.1).contains(&turns)).then_some(advance > ZERO)
    }

    /// True for a point loop other than a cone's apex line.
    pub(crate) fn is_point_loop(&self) -> bool {
        self.point_loop && !self.apex
    }

    /// Whether the loop is not a single point and every boundary point lies
    /// on a singular line of the surface (constant u or v at a value where
    /// the other parameter is arbitrary).
    pub(crate) fn lies_on_singular_line(&self, surface: &Surface) -> bool {
        let on = |values: cw_math::eval::Singularities, of: fn(&Point2) -> f64| {
            values
                .as_slice()
                .iter()
                .any(|&s| self.points.iter().all(|p| (of(p) - s).abs() <= RESOLUTION))
        };
        !self.point_loop
            && (on(surface.singularities_u(), |p| p.x) || on(surface.singularities_v(), |p| p.y))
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

    /// Outer, hole or unknown from the polygon's winding. With
    /// `area_fallback`, a winding under half a turn is decided by the sign
    /// of the enclosed area when that is at least 1e-11 (and, for a polygon
    /// crossing itself, at least the square of the fit tolerance).
    fn winding_type(&self, area_fallback: bool) -> LoopType {
        let crosses = self.crosses_itself();
        let winding = self
            .interior_point(crosses)
            .map(|p| self.winding_about(p))
            .filter(|w| w.abs() <= 3.0 * PI && (w.abs() - TAU).abs() < PI / 100.0)
            .or_else(|| self.turning().filter(|t| t.abs() > PI))
            .unwrap_or_else(|| {
                let (lo, hi) = self.bounds();
                let centre = Point2::new(
                    0.5 * (lo.x + hi.x) + 0.33 * FIT_TOLERANCE,
                    0.5 * (lo.y + hi.y) - 0.17 * FIT_TOLERANCE,
                );
                self.winding_about(centre)
            })
            * self.sign;
        let area = self.area() * self.sign;
        let mut kind = if winding.abs() < PI {
            LoopType::Unknown
        } else if winding > 0.0 {
            LoopType::Outer
        } else {
            LoopType::Hole
        };
        if crosses
            && ((kind == LoopType::Outer && area < AREA_EPS)
                || (kind == LoopType::Hole && area > AREA_EPS))
        {
            kind = LoopType::Unknown;
        }
        if kind == LoopType::Unknown
            && area_fallback
            && area.abs() >= AREA_EPS
            && !(crosses && area.abs() < FIT_TOLERANCE * FIT_TOLERANCE)
        {
            kind = if area >= 0.0 {
                LoopType::Outer
            } else {
                LoopType::Hole
            };
        }
        kind
    }

    /// The polygon's signed area in (u, v).
    fn area(&self) -> f64 {
        0.5 * self
            .segments()
            .map(|(a, b)| a.x * b.y - b.x * a.y)
            .sum::<f64>()
    }

    /// The polygon's box.
    fn bounds(&self) -> (Point2, Point2) {
        let mut lo = self.points[0];
        let mut hi = self.points[0];
        for (a, _) in self.segments() {
            lo = Point2::new(lo.x.min(a.x), lo.y.min(a.y));
            hi = Point2::new(hi.x.max(a.x), hi.y.max(a.y));
        }
        (lo, hi)
    }

    /// The angle the polygon sweeps about `p`.
    fn winding_about(&self, p: Point2) -> f64 {
        self.segments()
            .map(|(a, b)| {
                let (ax, ay) = (a.x - p.x, a.y - p.y);
                let (bx, by) = (b.x - p.x, b.y - p.y);
                if ax.hypot(ay) <= ZERO || bx.hypot(by) <= ZERO {
                    return 0.0;
                }
                let angle = (ax * by - ay * bx).atan2(ax * bx + ay * by);
                if angle.abs() <= ZERO { 0.0 } else { angle }
            })
            .sum()
    }

    /// The polygon's total turning: the signed angles between successive
    /// segment directions, segments shorter than the resolution skipped
    /// (half the longest segment when none is longer). `None` when a turn
    /// straight back follows a skipped segment.
    fn turning(&self) -> Option<f64> {
        let dirs: Vec<(f64, f64, f64)> = self
            .segments()
            .map(|(a, b)| {
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                (dx, dy, dx.hypot(dy))
            })
            .collect();
        let longest = dirs.iter().map(|d| d.2).fold(0.0, f64::max);
        let skip = if dirs.iter().any(|d| d.2 > RESOLUTION) {
            RESOLUTION
        } else {
            0.5 * longest
        };
        let kept: Vec<(f64, f64, bool)> = {
            let mut out = Vec::new();
            let mut skipped = false;
            for d in &dirs {
                if d.2 < skip {
                    skipped = true;
                    continue;
                }
                out.push((d.0, d.1, skipped));
                skipped = false;
            }
            out
        };
        if kept.len() < 2 {
            return None;
        }
        let mut total = 0.0;
        for i in 0..kept.len() {
            let a = kept[i];
            let b = kept[(i + 1) % kept.len()];
            let turn = (a.0 * b.1 - a.1 * b.0).atan2(a.0 * b.0 + a.1 * b.1);
            if b.2 && (turn.abs() - PI).abs() < 1e-9 {
                return None;
            }
            total += turn;
        }
        Some(total)
    }

    /// A point well inside the polygon. Lines are cast across its box at
    /// the quarters (elevenths when the polygon crosses itself), first at
    /// constant u, then at constant v. On each line the stretches inside the polygon are
    /// candidates, scored by their length; the middle of the longest wins.
    /// The first direction's best is used at once when it reaches a tenth of
    /// the box across; it fails below the resolution, or below the fit
    /// tolerance and a hundredth of the box. The second direction's best
    /// replaces it when longer (or when the first failed); it fails like the
    /// first, its fit-tolerance rule applying only to a polygon crossing
    /// itself.
    fn interior_point(&self, crosses: bool) -> Option<Point2> {
        let n = if crosses { 11 } else { 4 };
        let (lo, hi) = self.bounds();
        let (first_across, second_across) = (hi.y - lo.y, hi.x - lo.x);
        let first = self.best_stretch(false, n);
        let first = match first {
            Some((len, p)) if len >= 0.1 * first_across => return Some(p),
            Some((len, _))
                if len < RESOLUTION || (len < FIT_TOLERANCE && len < 0.01 * first_across) =>
            {
                None
            }
            other => other,
        };
        let second = self.best_stretch(true, n).filter(|&(len, _)| {
            !(len < RESOLUTION || (len < FIT_TOLERANCE && len < 0.01 * second_across && crosses))
        });
        match (first, second) {
            (Some(a), Some(b)) => Some(if a.0 >= b.0 { a.1 } else { b.1 }),
            (Some(a), None) => Some(a.1),
            (None, Some(b)) => Some(b.1),
            (None, None) => None,
        }
    }

    /// The longest stretch inside the polygon on the lines at constant v
    /// (`constant_v`) or constant u through the box's `n`-ths: its length
    /// and middle. Inside and outside alternate from outside at each
    /// crossing; at a vertex on the line the boundary crosses when the
    /// segments before and after it lie on opposite sides beyond the normal
    /// resolution, and touches otherwise. A stretch shorter than 1e-11 ends
    /// the search on its line.
    fn best_stretch(&self, constant_v: bool, n: usize) -> Option<(f64, Point2)> {
        let (lo, hi) = self.bounds();
        let pts: Vec<Point2> = self.segments().map(|(a, _)| a).collect();
        let m = pts.len();
        // (across, along) coordinates for the chosen line family.
        let split = |p: Point2| if constant_v { (p.y, p.x) } else { (p.x, p.y) };
        let (lo_c, hi_c) = if constant_v {
            (lo.y, hi.y)
        } else {
            (lo.x, hi.x)
        };
        let mut best: Option<(f64, Point2)> = None;
        for i in 1..n {
            let c = lo_c + (hi_c - lo_c) * i as f64 / n as f64;
            let mut crossings: Vec<f64> = Vec::new();
            for k in 0..m {
                let (a_c, a_l) = split(pts[k]);
                let (b_c, b_l) = split(pts[(k + 1) % m]);
                if (a_c - c) * (b_c - c) < 0.0 {
                    crossings.push(a_l + (c - a_c) / (b_c - a_c) * (b_l - a_l));
                } else if a_c == c {
                    // A vertex on the line (or the start of a run along it):
                    // compare the nearest points off the line on each side.
                    let (prev_c, _) = split(pts[(k + m - 1) % m]);
                    if prev_c == c {
                        continue; // inside a run along the line
                    }
                    let mut j = (k + 1) % m;
                    while split(pts[j]).0 == c && j != k {
                        j = (j + 1) % m;
                    }
                    let next_c = split(pts[j]).0;
                    let before = c - prev_c;
                    let after = next_c - c;
                    if before.abs() > NORMAL_RESOLUTION
                        && after.abs() > NORMAL_RESOLUTION
                        && before.signum() == after.signum()
                    {
                        crossings.push(a_l);
                    }
                }
            }
            crossings.sort_by(f64::total_cmp);
            crossings.dedup_by(|a, b| (*a - *b).abs() <= ZERO);
            for pair in crossings.as_chunks::<2>().0 {
                let len = pair[1] - pair[0];
                if len.abs() <= ZERO {
                    break;
                }
                let mid = 0.5 * (pair[0] + pair[1]);
                let p = if constant_v {
                    Point2::new(mid, c)
                } else {
                    Point2::new(c, mid)
                };
                if best.is_none_or(|(b, _)| len > b + ZERO) {
                    best = Some((len, p));
                }
            }
        }
        best
    }

    /// Whether two non-adjacent segments of the polygon cross.
    fn crosses_itself(&self) -> bool {
        if self.wraps != (0, 0) {
            return false;
        }
        crosses_itself(&self.segments().collect::<Vec<_>>())
    }

    /// Whether loop `other` lies on this loop's material side.
    pub(crate) fn contains_loop(&self, other: &UvLoop) -> bool {
        if self.point_loop && !self.apex {
            return true;
        }
        let n = other.points.len();
        let first = other.segments().next().map_or(other.points[0], |(a, b)| {
            Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y))
        });
        let mut test = first;
        let mut vertex = 0;
        loop {
            if let Some(inside) = self.side_of(test) {
                RETRIES.with(|r| r.set(0));
                return inside;
            }
            let used = RETRIES.with(|r| {
                let used = r.get() + 1;
                r.set(used);
                used
            });
            if used > CONTAINMENT_RETRIES {
                RETRIES.with(|r| r.set(0));
                return true;
            }
            vertex += 2;
            test = other.points[vertex % n];
        }
    }

    /// Whether `p` lies on this loop's material side: `Some(true)` on the
    /// left of the loop's direction (about the face normal), `Some(false)`
    /// on the right, `None` when `p` lies within twice the resolution of the
    /// nearest crossing segment's line.
    pub(crate) fn side_of(&self, p: Point2) -> Option<bool> {
        match self
            .crossing(p, true)
            .or_else(|| self.crossing(p, false))
            .map(|(_, c)| c)
        {
            Some(Crossing::Side(left)) => Some(left),
            Some(Crossing::Touch) => Some(true),
            Some(Crossing::Boundary) => None,
            // The lines miss the loop entirely: only a hole's material
            // extends everywhere away from it.
            None => Some(self.kind == LoopType::Hole),
        }
    }

    /// The nearest crossing of the constant-v line (`along_u`) or the
    /// constant-u line through `p` and its distance along the line, or
    /// `None` when the line meets the loop nowhere.
    fn crossing(&self, p: Point2, along_u: bool) -> Option<(f64, Crossing)> {
        let boundary_tol = if self.apex { 0.0 } else { 2.0 * RESOLUTION };
        // (distance along the line, the segment, its direction across the
        // line)
        let mut best: Option<(f64, Point2, Point2, f64)> = None;
        let mut touch = false;
        for (a, b) in self.segments() {
            let q = self.shifted_near(p, a, b);
            let (fixed, a_fixed, b_fixed, a_free, b_free, q_free) = if along_u {
                (q.y, a.y, b.y, a.x, b.x, q.x)
            } else {
                (q.x, a.x, b.x, a.y, b.y, q.y)
            };
            let lo = a_fixed.min(b_fixed);
            let hi = a_fixed.max(b_fixed);
            if fixed < lo || fixed > hi || a_fixed == b_fixed {
                continue;
            }
            // A crossing at a segment end lies at that end, once for each
            // segment meeting there: two segments crossing the line in
            // opposite directions there touch it.
            let t = (fixed - a_fixed) / (b_fixed - a_fixed);
            let at = a_free + t * (b_free - a_free);
            let d = (at - q_free).abs();
            let across = (b_fixed - a_fixed).signum();
            match best {
                Some((bd, _, _, bacross)) if (d - bd).abs() <= RESOLUTION => {
                    if across != bacross {
                        touch = true;
                    }
                }
                Some((bd, ..)) if d >= bd => {}
                _ => {
                    best = Some((d, a, b, across));
                    touch = false;
                }
            }
        }
        let (distance, a, b, _) = best?;
        if touch {
            return Some((distance, Crossing::Touch));
        }
        let q = self.shifted_near(p, a, b);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let cross = dx * (q.y - a.y) - dy * (q.x - a.x);
        let len = dx.hypot(dy);
        if len > 0.0 && (cross / len).abs() < boundary_tol {
            return Some((distance, Crossing::Boundary));
        }
        Some((distance, Crossing::Side(cross * self.sign > 0.0)))
    }

    /// Where `p` lies against this loop by itself: `Some(true)` on its
    /// material side, `Some(false)` off it, `None` on its boundary or when
    /// undecidable.
    pub(crate) fn classify_point(&self, p: Point2) -> Option<bool> {
        self.side_of(p)
    }

    /// The two separating loops' pair test: the line across them through
    /// the midpoint of this loop's first segment, the closest pair of
    /// crossings, and whether each crossing lies on the other loop's left.
    /// Returns (`other`'s crossing left of this loop, this loop's crossing
    /// left of `other`).
    pub(crate) fn pair_test(&self, other: &UvLoop) -> (bool, bool) {
        let along_u = self.wraps.0 == 0;
        let (a, b) = self
            .segments()
            .next()
            .unwrap_or((self.points[0], self.points[0]));
        let mid = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        let mine = self.crossings_on_line(mid, along_u);
        let theirs = other.crossings_on_line(mid, along_u);
        let mut best: Option<(f64, LineCrossing, LineCrossing)> = None;
        for m in &mine {
            for t in &theirs {
                let d = m.0.distance_to(t.0);
                if best.as_ref().is_none_or(|b| d < b.0) {
                    best = Some((d, *m, *t));
                }
            }
        }
        let Some((_, (mp, ma, mb), (tp, ta, tb))) = best else {
            return (true, true);
        };
        let left_of = |p: Point2, a: Point2, b: Point2, sign: f64| {
            ((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)) * sign > 0.0
        };
        (
            left_of(tp, ma, mb, self.sign),
            left_of(mp, ta, tb, other.sign),
        )
    }

    /// Every crossing of the line through `p` (constant v when `along_u`,
    /// else constant u) with the loop: the crossing point and its segment.
    fn crossings_on_line(&self, p: Point2, along_u: bool) -> Vec<LineCrossing> {
        let mut out = Vec::new();
        for (a, b) in self.segments() {
            let q = self.shifted_near(p, a, b);
            let (fixed, a_fixed, b_fixed) = if along_u {
                (q.y, a.y, b.y)
            } else {
                (q.x, a.x, b.x)
            };
            if a_fixed == b_fixed || fixed < a_fixed.min(b_fixed) || fixed > a_fixed.max(b_fixed) {
                continue;
            }
            let t = (fixed - a_fixed) / (b_fixed - a_fixed);
            let at = Point2::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
            // Bring the crossing next to the line's point across periods.
            let shift = Point2::new(p.x - q.x, p.y - q.y);
            out.push((
                Point2::new(at.x + shift.x, at.y + shift.y),
                Point2::new(a.x + shift.x, a.y + shift.y),
                Point2::new(b.x + shift.x, b.y + shift.y),
            ));
        }
        out
    }

    /// `p` moved by whole periods to the copy nearest the segment `a`-`b`.
    fn shifted_near(&self, p: Point2, a: Point2, b: Point2) -> Point2 {
        let mid = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        nearest_copy(p, mid, self.period)
    }
}

/// A crossing of a line with a loop: the point and the crossing segment's
/// two ends.
type LineCrossing = (Point2, Point2, Point2);

/// The outcome at the nearest crossing.
/// Where `p` lies in the face the loops bound: the nearest boundary
/// crossing over every loop decides, along the constant-v line through `p`
/// and then the constant-u line. `Some(true)` inside, `Some(false)` outside,
/// `None` on the boundary. A point whose lines meet no loop is inside only
/// when every loop is a hole. Unlike testing each loop alone, this holds for
/// loops that separate a periodic surface, whose sides are only defined by
/// the face as a whole.
pub(crate) fn point_in_face(loops: &[UvLoop], p: Point2) -> Option<bool> {
    for along_u in [true, false] {
        let nearest = loops
            .iter()
            .filter_map(|l| l.crossing(p, along_u))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, crossing)) = nearest {
            return match crossing {
                Crossing::Side(left) => Some(left),
                Crossing::Touch => Some(true),
                Crossing::Boundary => None,
            };
        }
    }
    Some(loops.iter().all(|l| l.kind == LoopType::Hole))
}

enum Crossing {
    /// The test point is on the left (`true`) or the right.
    Side(bool),
    /// The loop touches the line from both sides there.
    Touch,
    /// The test point lies on the crossing segment's line.
    Boundary,
}

thread_local! {
    /// Containment's retry count. It is cleared when a test point decides
    /// by side or the retries run out, so a decision by a touch or a miss
    /// leaves it raised for the next test.
    static RETRIES: Cell<usize> = const { Cell::new(0) };
}

/// Whether two non-adjacent segments cross (the first and last segments
/// count as adjacent). Segments are swept in order of their least x, and
/// only those whose boxes overlap are compared: two segments whose boxes are
/// apart cannot cross.
fn crosses_itself(segments: &[(Point2, Point2)]) -> bool {
    let n = segments.len();
    let span = |(a, b): (Point2, Point2)| (a.x.min(b.x), a.x.max(b.x), a.y.min(b.y), a.y.max(b.y));
    let boxes: Vec<(f64, f64, f64, f64)> = segments.iter().map(|&s| span(s)).collect();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| boxes[a].0.total_cmp(&boxes[b].0));
    let adjacent = |i: usize, j: usize| {
        let (lo, hi) = (i.min(j), i.max(j));
        hi - lo < 2 || (lo == 0 && hi == n - 1)
    };
    let mut active: Vec<usize> = Vec::new();
    for &i in &order {
        let (x0, _, y0, y1) = boxes[i];
        active.retain(|&j| boxes[j].1 >= x0);
        for &j in &active {
            let (_, _, b0, b1) = boxes[j];
            if b1 >= y0 && b0 <= y1 && !adjacent(i, j) && segments_cross(segments[i], segments[j]) {
                return true;
            }
        }
        active.push(i);
    }
    false
}

/// Whether two segments cross at a point inside both.
fn segments_cross((a, b): (Point2, Point2), (c, d): (Point2, Point2)) -> bool {
    let orient =
        |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2) = (orient(c, d, a), orient(c, d, b));
    let (d3, d4) = (orient(a, b, c), orient(a, b, d));
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

/// The number of distinct vertices of the loop lying at a surface
/// singularity.
fn singular_vertex_count(topo: &Topology, id: LoopId, surface: &Surface) -> usize {
    let mut seen = Vec::new();
    for &cid in topo.loop_coedges(id) {
        let Some(edge) = topo.coedge(cid).and_then(|c| topo.edge(c.edge)) else {
            continue;
        };
        for v in [edge.start, edge.end] {
            if seen.contains(&v) {
                continue;
            }
            if let Some(vertex) = topo.vertex(v)
                && singular_parameter(surface, vertex.point).is_some()
            {
                seen.push(v);
            }
        }
    }
    seen.len()
}

/// When every edge of the loop is run there and back within the loop, and
/// the loop turns back at a vertex off any singularity: that vertex's point.
fn there_and_back(topo: &Topology, id: LoopId, surface: &Surface) -> Option<Point3> {
    let coedges = topo.loop_coedges(id);
    let mut uses: Vec<(crate::ids::EdgeId, usize)> = Vec::new();
    for &cid in coedges {
        let edge = topo.coedge(cid)?.edge;
        match uses.iter_mut().find(|(e, _)| *e == edge) {
            Some((_, n)) => *n += 1,
            None => uses.push((edge, 1)),
        }
    }
    if uses.iter().any(|&(_, n)| n != 2) {
        return None;
    }
    let n = coedges.len();
    for i in 0..n {
        let a = topo.coedge(coedges[i])?;
        let b = topo.coedge(coedges[(i + 1) % n])?;
        if a.edge == b.edge {
            let edge = topo.edge(a.edge)?;
            let turn = if a.forward { edge.end } else { edge.start };
            let p = topo.vertex(turn)?.point;
            if singular_parameter(surface, p).is_none() {
                return Some(p);
            }
        }
    }
    None
}

/// The loop's boundary points in loop order, each co-edge without its end
/// point, refined as described in the module documentation.
fn sample_loop(
    topo: &Topology,
    id: LoopId,
    surface: &Surface,
    singular_vertices: usize,
) -> Option<Vec<Sample>> {
    let period = (surface.period_u(), surface.period_v());
    let coedges = topo.loop_coedges(id);
    let mut sampling: Vec<CoedgeSampling> = Vec::with_capacity(coedges.len());
    for &cid in coedges {
        sampling.push(initial_sampling(topo, surface, cid)?);
    }
    // On a cone or a spline the polygon starts at a co-edge starting at a
    // singularity.
    if matches!(
        surface,
        Surface::Cone(_) | Surface::EllipticalCone(_) | Surface::Nurbs(_)
    ) && let Some(start) = sampling.iter().position(|s| s.starts_singular)
    {
        sampling.rotate_left(start);
    }
    let points_of = |sampling: &[CoedgeSampling], tol: Option<f64>| -> Option<Vec<Sample>> {
        let mut samples = Vec::new();
        for (index, s) in sampling.iter().enumerate() {
            let params = match tol {
                Some(tol) if s.refine => refine(surface, &s.source, &s.params, tol, period),
                _ => s.params.clone(),
            };
            // Without the end point: the next co-edge's start.
            for (k, &t) in params[..params.len() - 1].iter().enumerate() {
                let mut sample = evaluate(surface, &s.source, t)?;
                sample.coedge = index;
                sample.edge = Some(s.edge);
                sample.first = k == 0;
                samples.push(sample);
            }
        }
        Some(samples)
    };
    // The loop's (u, v) box from the starting points.
    let first = points_of(&sampling, None)?;
    let box_points = unwrap(&resolve_singular(&first, period), period, surface);
    let (mut lo, mut hi) = (box_points.first().copied()?, box_points.first().copied()?);
    for p in &box_points {
        lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    let side = (hi.x - lo.x).max(hi.y - lo.y);
    let vortex = is_vortex_torus(surface);
    let mut tolerance = (0.005 * side).max(FIT_TOLERANCE);
    if vortex {
        tolerance = tolerance.min(FIT_TOLERANCE);
    }
    let all_straight = sampling.iter().all(|s| !s.refine);
    // The last rebuild, at the resolution, is only for a small, simple
    // loop: no vertex used twice, under one unit of area, under 500 points,
    // off a vortex torus and with fewer than two singular vertices.
    let repeats_vertex = {
        let mut seen = Vec::new();
        coedges.iter().any(|&c| {
            let start = topo.coedge(c).and_then(|x| {
                topo.edge(x.edge)
                    .map(|e| if x.forward { e.start } else { e.end })
            });
            match start {
                Some(v) if seen.contains(&v) => true,
                Some(v) => {
                    seen.push(v);
                    false
                }
                None => false,
            }
        })
    };
    let mut out = None;
    for (pass, tol) in [tolerance, tolerance / 100.0, RESOLUTION]
        .into_iter()
        .enumerate()
    {
        let samples = merge_close(points_of(&sampling, Some(tol))?, period);
        if all_straight {
            // Straight lines on a plane are never rebuilt.
            out = Some(samples);
            break;
        }
        let pts = unwrap(&resolve_singular(&samples, period), period, surface);
        let n = pts.len();
        let segs: Vec<(Point2, Point2)> = (0..n).map(|i| (pts[i], pts[(i + 1) % n])).collect();
        let crosses = n > 3 && crosses_itself(&segs);
        let area = 0.5 * segs.iter().map(|(a, b)| a.x * b.y - b.x * a.y).sum::<f64>();
        out = Some(samples);
        if !crosses {
            break;
        }
        if pass == 1
            && (repeats_vertex || area.abs() >= 1.0 || n >= 500 || vortex || singular_vertices >= 2)
        {
            break;
        }
    }
    out
}

/// Whether the surface is a torus whose tube just reaches its axis: the
/// major and minor radii within the resolution of each other.
pub(crate) fn is_vortex_torus(surface: &Surface) -> bool {
    matches!(surface, Surface::Torus(t)
        if (t.major_radius() - t.minor_radius().abs()).abs() < RESOLUTION)
}

/// A co-edge's starting parameters (both ends included) and how its points
/// are found.
fn initial_sampling<'a>(
    topo: &'a Topology,
    surface: &Surface,
    cid: crate::ids::CoEdgeId,
) -> Option<CoedgeSampling<'a>> {
    let coedge = topo.coedge(cid)?;
    let edge = topo.edge(coedge.edge)?;
    let start_vertex = if coedge.forward { edge.start } else { edge.end };
    let starts_singular = topo
        .vertex(start_vertex)
        .is_some_and(|v| singular_parameter(surface, v.point).is_some());
    let periodic = surface.period_u().is_some() || surface.period_v().is_some();
    let (source, t0, t1, straight) = if let Some(pcurve) = &coedge.pcurve {
        let range = pcurve.parameter_range();
        if !range.is_bounded() {
            return None;
        }
        (Source::PCurve(pcurve), range.start, range.end, false)
    } else {
        let Some(curve) = edge.curve.as_ref() else {
            // A curve-less edge: its single point.
            let p = topo.vertex(edge.start)?.point;
            return Some(CoedgeSampling {
                source: Source::Point(p),
                refine: false,
                params: vec![0.0, 0.0],
                starts_singular,
                edge: coedge.edge,
            });
        };
        let (mut t0, mut t1) = edge.vertex_parameters()?;
        if !coedge.forward {
            std::mem::swap(&mut t0, &mut t1);
        }
        let straight = matches!(curve, Curve3D::Line(_)) && matches!(surface, Surface::Plane(_));
        (Source::Curve(curve), t0, t1, straight)
    };
    let closed = edge.start == edge.end && !edge.is_degenerate();
    let mut count = if closed && periodic { 5 } else { 3 };
    if !straight {
        // A step long against the periods is shortened.
        let periods: f64 = [surface.period_u(), surface.period_v()]
            .iter()
            .flatten()
            .map(|p| p * p)
            .sum();
        if periods > 0.0 {
            let limit = periods.sqrt() / 3.0;
            let length = (t1 - t0).abs();
            if length / count as f64 > limit {
                count = ((length / limit).ceil() as usize).min(MAX_STEP_INTERVALS);
            }
        }
        // At least three intervals per period crossed.
        let ends = [
            evaluate(surface, &source, t0)?,
            evaluate(surface, &source, t0 + 0.5 * (t1 - t0))?,
            evaluate(surface, &source, t1)?,
        ];
        let path = unwrap(
            &ends.iter().map(|s| s.uv).collect::<Vec<_>>(),
            (surface.period_u(), surface.period_v()),
            surface,
        );
        for (delta, period) in [
            (path[2].x - path[0].x, surface.period_u()),
            (path[2].y - path[0].y, surface.period_v()),
        ] {
            if let Some(p) = period {
                let needed = ((delta.abs() * 3.0 / p) as usize + 1).min(MAX_PERIOD_INTERVALS);
                count = count.max(needed);
            }
        }
    }
    let params = (0..=count)
        .map(|k| t0 + (t1 - t0) * k as f64 / count as f64)
        .collect();
    Some(CoedgeSampling {
        source,
        refine: !straight,
        params,
        starts_singular,
        edge: coedge.edge,
    })
}

/// Refines a co-edge's parameters: an interval whose mid, quarter or
/// three-quarter point lies farther than `tol` from its chord in (u, v) is
/// split at its middle, until the interval is too short.
fn refine(
    surface: &Surface,
    source: &Source,
    params: &[f64],
    tol: f64,
    period: (Option<f64>, Option<f64>),
) -> Vec<f64> {
    let mut out = vec![params[0]];
    for pair in params.windows(2) {
        split(surface, source, pair[0], pair[1], tol, period, 0, &mut out);
    }
    out
}

/// Splits `[ta, tb]` while its points stray from the chord; appends the
/// parameters after `ta`, ending with `tb`.
#[allow(clippy::too_many_arguments)]
fn split(
    surface: &Surface,
    source: &Source,
    ta: f64,
    tb: f64,
    tol: f64,
    period: (Option<f64>, Option<f64>),
    depth: usize,
    out: &mut Vec<f64>,
) {
    let off = |t: f64| -> bool {
        let (Some(a), Some(b), Some(m)) = (
            evaluate(surface, source, ta),
            evaluate(surface, source, tb),
            evaluate(surface, source, t),
        ) else {
            return false;
        };
        if a.singular.is_some() || b.singular.is_some() || m.singular.is_some() {
            return false;
        }
        let b_uv = nearest_copy(b.uv, a.uv, period);
        let m_uv = nearest_copy(m.uv, a.uv, period);
        distance_to_segment(m_uv, a.uv, b_uv) > tol
    };
    let tm = 0.5 * (ta + tb);
    let short = (tb - ta).abs() < NORMAL_RESOLUTION;
    if depth < 40 && !short && (off(tm) || off(ta + 0.25 * (tb - ta)) || off(ta + 0.75 * (tb - ta)))
    {
        split(surface, source, ta, tm, tol, period, depth + 1, out);
        split(surface, source, tm, tb, tol, period, depth + 1, out);
    } else {
        out.push(tb);
    }
}

/// The point of `source` at `t`.
fn evaluate(surface: &Surface, source: &Source, t: f64) -> Option<Sample> {
    match source {
        Source::PCurve(curve) => Some(Sample {
            uv: curve.point_at(t).ok()?,
            singular: None,
            coedge: 0,
            edge: None,
            first: false,
        }),
        Source::Curve(curve) => sample_at(surface, curve.point_at(t).ok()?),
        Source::Point(p) => sample_at(surface, *p),
    }
}

/// Drops each point closer than the resolution in both u and v to the point
/// before it.
fn merge_close(samples: Vec<Sample>, period: (Option<f64>, Option<f64>)) -> Vec<Sample> {
    let mut out: Vec<Sample> = Vec::with_capacity(samples.len());
    for s in samples {
        if let Some(prev) = out.last()
            && s.singular.is_none()
            && prev.singular.is_none()
        {
            let q = nearest_copy(s.uv, prev.uv, period);
            if (q.x - prev.uv.x).abs() < RESOLUTION && (q.y - prev.uv.y).abs() < RESOLUTION {
                continue;
            }
        }
        out.push(s);
    }
    out
}

/// The parameters of the surface point closest to `point`: the kernel maps
/// a point it has no parameter-space curve for by projecting it onto the
/// untrimmed surface, so a point a little off a spline still has parameters.
pub(crate) fn project_uv(surface: &Surface, point: Point3) -> Option<Point2> {
    match surface {
        Surface::Nurbs(s) => {
            let uv = s.closest_parameters(point);
            (uv.x.is_finite() && uv.y.is_finite()).then_some(uv)
        }
        _ => surface.parameter_at_point(point).ok(),
    }
}

/// A 3D point mapped into (u, v), marked when it sits at a singularity.
fn sample_at(surface: &Surface, point: Point3) -> Option<Sample> {
    let uv = project_uv(surface, point)?;
    Some(Sample {
        uv,
        singular: singular_parameter(surface, point),
        coedge: 0,
        edge: None,
        first: false,
    })
}

/// A cone's apex: the end of its axial range (u) where the angle around the
/// axis is arbitrary, and its point.
pub(crate) fn cone_apex(surface: &Surface) -> Option<(f64, Point3)> {
    if !matches!(surface, Surface::Cone(_) | Surface::EllipticalCone(_)) {
        return None;
    }
    let range = surface.u_range();
    [range.start, range.end].into_iter().find_map(|end| {
        let a = surface.point_at(Point2::new(end, 0.0)).ok()?;
        let b = surface.point_at(Point2::new(end, PI / 2.0)).ok()?;
        (end.is_finite() && a.distance_squared_to(b) <= RESOLUTION * RESOLUTION).then_some((end, a))
    })
}

/// When `point` sits at a singularity of the surface: which parameter is
/// arbitrary there (`true`: u, at the returned fixed v) and the fixed
/// parameter's value.
pub(crate) fn singular_parameter(surface: &Surface, point: Point3) -> Option<(bool, f64)> {
    if let Some((apex_u, apex)) = cone_apex(surface) {
        return (apex.distance_squared_to(point) <= RESOLUTION * RESOLUTION)
            .then_some((false, apex_u));
    }
    let sing_u = surface.singularities_u();
    let sing_v = surface.singularities_v();
    if sing_u.is_empty() && sing_v.is_empty() {
        return None;
    }
    let uv = project_uv(surface, point)?;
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

/// Replaces each singular sample by the points where the boundary enters
/// and leaves the singularity: the arbitrary parameter taken from the
/// previous and the next regular sample.
///
/// Where a co-edge starts at the singularity the junction with the co-edge
/// before is repaired along the singular line. When the two ends meet and
/// the co-edges are on different edges nothing is added; on the same edge
/// the leaving end moves on by one period. The gap is bridged by two points
/// at a third and two thirds of it only when both co-edges run along the
/// singular line (direction component at least one half) in opposite
/// senses; the gap then runs the long way round (or is turned back, for
/// one edge spanning nearly the whole period) when it points against the
/// turn from the arriving to the leaving direction.
fn resolve_singular(samples: &[Sample], period: (Option<f64>, Option<f64>)) -> Vec<Point2> {
    let n = samples.len();
    if samples.iter().all(|s| s.singular.is_some()) {
        return Vec::new();
    }
    let regular = |start: usize, step: isize| -> usize {
        let mut i = start as isize;
        loop {
            i = (i + step).rem_euclid(n as isize);
            if samples[i as usize].singular.is_none() {
                return i as usize;
            }
        }
    };
    let unit = |x: f64, y: f64| {
        let len = x.hypot(y);
        if len > 0.0 {
            (x / len, y / len)
        } else {
            (0.0, 0.0)
        }
    };
    let mut out = Vec::with_capacity(n + 4);
    for (i, s) in samples.iter().enumerate() {
        let Some((u_arbitrary, value)) = s.singular else {
            out.push(s.uv);
            continue;
        };
        let bi = regular(i, -1);
        let ai = regular(i, 1);
        let (before, after) = (samples[bi].uv, samples[ai].uv);
        // Along the singular line: `along` is the coordinate that varies.
        let make = |along: f64| {
            if u_arbitrary {
                Point2::new(along, value)
            } else {
                Point2::new(value, along)
            }
        };
        let (b_along, a_along) = if u_arbitrary {
            (before.x, after.x)
        } else {
            (before.y, after.y)
        };
        let p = make(b_along);
        let mut q = make(a_along);
        out.push(p);
        let line_period = if u_arbitrary { period.0 } else { period.1 };
        let prev = samples[(i + n - 1) % n];
        if !s.first || line_period.is_none() {
            out.push(q);
            continue;
        }
        let pe = line_period.unwrap_or(0.0);
        let same_edge = prev.edge.is_some() && prev.edge == s.edge;
        let mut gap = a_along - b_along;
        if gap.abs() < RESOLUTION {
            if !same_edge {
                out.push(q);
                continue;
            }
            gap += pe;
            q = make(b_along + gap);
        }
        let flip = same_edge && gap.abs() > pe - RESOLUTION;
        let (d1x, d1y) = unit(p.x - before.x, p.y - before.y);
        let (d2x, d2y) = unit(after.x - q.x, after.y - q.y);
        let (d1a, d2a) = if u_arbitrary { (d1x, d2x) } else { (d1y, d2y) };
        let insert = d1a.abs() >= 0.5 && d2a.abs() >= 0.5 && (d1a > 0.0) != (d2a > 0.0);
        if !insert {
            out.push(q);
            continue;
        }
        let (mx, my) = unit(d1x - d2x, d1y - d2y);
        let m_along = if u_arbitrary { mx } else { my };
        if m_along * gap < 0.0 {
            if flip {
                gap = -gap;
            } else if m_along <= 0.0 {
                gap -= pe;
            } else {
                gap += pe;
            }
        }
        out.push(make(b_along + gap / 3.0));
        out.push(make(b_along + 2.0 * gap / 3.0));
        out.push(make(b_along + gap));
    }
    out
}

/// The points shifted by whole periods so each lies within half a period of
/// the previous one. A jump of exactly half a period (within the
/// resolution) goes forward when the previous point's other parameter lies
/// at or below the middle of its range, backward otherwise.
fn unwrap(points: &[Point2], period: (Option<f64>, Option<f64>), surface: &Surface) -> Vec<Point2> {
    let (ur, vr) = (surface.u_range(), surface.v_range());
    let mid_u = 0.5 * (ur.start + ur.end);
    let mid_v = 0.5 * (vr.start + vr.end);
    let place = |value: f64, prev: f64, period: Option<f64>, forward: bool| match period {
        Some(pe) if pe > 0.0 => {
            let mut d = (value - prev).rem_euclid(pe);
            if d > 0.5 * pe {
                d -= pe;
            }
            if (d.abs() - 0.5 * pe).abs() <= RESOLUTION {
                d = if forward { 0.5 * pe } else { -0.5 * pe };
            }
            prev + d
        }
        _ => value,
    };
    let mut out: Vec<Point2> = Vec::with_capacity(points.len());
    for &p in points {
        let q = match out.last() {
            Some(&prev) => {
                let forward_u = !vr.is_bounded() || prev.y <= mid_v;
                let forward_v = !ur.is_bounded() || prev.x <= mid_u;
                Point2::new(
                    place(p.x, prev.x, period.0, forward_u),
                    place(p.y, prev.y, period.1, forward_v),
                )
            }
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

#[cfg(test)]
mod tests {
    use super::{Point2, crosses_itself, segments_cross};

    /// Every non-adjacent pair compared directly.
    fn crosses_by_pairs(segments: &[(Point2, Point2)]) -> bool {
        let n = segments.len();
        (0..n).any(|i| {
            (i + 2..n).any(|j| !(i == 0 && j == n - 1) && segments_cross(segments[i], segments[j]))
        })
    }

    #[test]
    fn the_sweep_finds_exactly_the_crossings_every_pair_finds() {
        let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut crossing, mut simple) = (0, 0);
        for case in 0..2_000 {
            let n = 3 + case % 40;
            // Star-shaped polygons (simple) mixed with random walks (often
            // crossing), some on a coarse grid so that segments touch and
            // run along each other.
            let grid = case % 3 == 0;
            let points: Vec<Point2> = (0..n)
                .map(|i| {
                    let (x, y) = if case % 2 == 0 {
                        let t = std::f64::consts::TAU * i as f64 / n as f64;
                        let r = 0.5 + next();
                        (r * t.cos(), r * t.sin())
                    } else {
                        (next() * 4.0, next() * 4.0)
                    };
                    if grid {
                        Point2::new(x.round(), y.round())
                    } else {
                        Point2::new(x, y)
                    }
                })
                .collect();
            let segments: Vec<(Point2, Point2)> =
                (0..n).map(|i| (points[i], points[(i + 1) % n])).collect();
            let expected = crosses_by_pairs(&segments);
            assert_eq!(crosses_itself(&segments), expected, "case {case}");
            if expected {
                crossing += 1;
            } else {
                simple += 1;
            }
        }
        assert!(
            crossing > 100 && simple > 100,
            "{crossing} crossing, {simple} simple"
        );
    }
}

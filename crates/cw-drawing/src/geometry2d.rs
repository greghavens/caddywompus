//! Planar curve geometry of drawing views: the six view-curve shapes (drawing spec §12.3), the
//! affine placement that maps view coordinates onto the sheet, and the fitting that turns a
//! sampled 2D chain into the simplest exact shape (line, arc, circle) when it is one.

use std::f64::consts::TAU;

use cw_math::{Point2, Vector2};

use crate::enums::ViewCurveTypes;

/// One planar curve. Arcs and elliptical pieces run counter-clockwise from `start` to `end`
/// (`end > start`, sweep at most a full turn).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ViewGeometry {
    /// A straight segment.
    Line {
        /// First point.
        #[serde(with = "crate::serde_util::p2")]
        start: Point2,
        /// Second point.
        #[serde(with = "crate::serde_util::p2")]
        end: Point2,
    },
    /// A circular arc.
    Arc {
        /// Centre.
        #[serde(with = "crate::serde_util::p2")]
        center: Point2,
        /// Radius.
        radius: f64,
        /// Start angle (radians).
        start_angle: f64,
        /// End angle (radians), greater than the start angle.
        end_angle: f64,
    },
    /// A full circle.
    Circle {
        /// Centre.
        #[serde(with = "crate::serde_util::p2")]
        center: Point2,
        /// Radius.
        radius: f64,
    },
    /// An ellipse or elliptical arc: `center + major·cos t + minor·sin t` where `minor` is
    /// `major` turned a quarter counter-clockwise and scaled by `ratio`.
    Ellipse {
        /// Centre.
        #[serde(with = "crate::serde_util::p2")]
        center: Point2,
        /// The major semi-axis vector.
        #[serde(with = "crate::serde_util::v2")]
        major: Vector2,
        /// Minor over major radius, in (0, 1].
        ratio: f64,
        /// Start parameter (radians).
        start: f64,
        /// End parameter (radians), greater than the start.
        end: f64,
    },
    /// A free-form curve given by its points; `center` is set for an arc-like spline (one
    /// whose points lie on a circle).
    Spline {
        /// The points in curve order.
        #[serde(with = "crate::serde_util::vec_p2")]
        points: Vec<Point2>,
        /// The centre of an arc-like spline.
        #[serde(with = "crate::serde_util::opt_p2")]
        center: Option<Point2>,
        /// The circle, arc or line a flattening export writes in place of the spline, for a
        /// spline edge of an orthographic view that passes the circle-or-arc or the
        /// straight-line test.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        fit: Option<Box<ViewGeometry>>,
        /// The spline itself in view coordinates, for a spline edge of an orthographic
        /// view: its projection keeps the edge's degree, knots and weights, so an export
        /// writes the curve rather than its drawn points.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        nurbs: Option<Box<PlaneNurbs>>,
    },
    /// Connected straight segments.
    Polyline {
        /// The vertices in order.
        #[serde(with = "crate::serde_util::vec_p2")]
        points: Vec<Point2>,
    },
}

/// The placement of view coordinates on the sheet: `sheet = origin + k·(p - anchor)`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Placement {
    /// The view-coordinate point mapped onto `origin`.
    #[serde(with = "crate::serde_util::p2")]
    pub anchor: Point2,
    /// The sheet point (paper millimetres) of the anchor.
    #[serde(with = "crate::serde_util::p2")]
    pub origin: Point2,
    /// Paper millimetres per view unit (view scale times millimetres per centimetre).
    pub k: f64,
}

impl Placement {
    /// Maps one point.
    #[must_use]
    pub fn map(&self, p: Point2) -> Point2 {
        Point2::new(
            self.origin.x + self.k * (p.x - self.anchor.x),
            self.origin.y + self.k * (p.y - self.anchor.y),
        )
    }

    /// Maps a point back from the sheet.
    #[must_use]
    pub fn unmap(&self, q: Point2) -> Point2 {
        Point2::new(
            self.anchor.x + (q.x - self.origin.x) / self.k,
            self.anchor.y + (q.y - self.origin.y) / self.k,
        )
    }
}

fn polar(center: Point2, radius: f64, angle: f64) -> Point2 {
    Point2::new(
        center.x + radius * angle.cos(),
        center.y + radius * angle.sin(),
    )
}

fn ellipse_point(center: Point2, major: Vector2, ratio: f64, t: f64) -> Point2 {
    let minor = major.perp() * ratio;
    center + major * t.cos() + minor * t.sin()
}

fn chain_length(points: &[Point2]) -> f64 {
    points.windows(2).map(|w| w[0].distance_to(w[1])).sum()
}

fn chain_point_at(points: &[Point2], fraction: f64) -> Option<Point2> {
    let total = chain_length(points);
    let first = *points.first()?;
    if total <= 0.0 {
        return Some(first);
    }
    let mut remaining = total * fraction.clamp(0.0, 1.0);
    for w in points.windows(2) {
        let d = w[0].distance_to(w[1]);
        if remaining <= d && d > 0.0 {
            let f = remaining / d;
            return Some(w[0] + (w[1] - w[0]) * f);
        }
        remaining -= d;
    }
    points.last().copied()
}

impl ViewGeometry {
    /// The view-curve type of the shape.
    #[must_use]
    pub fn curve_type(&self) -> ViewCurveTypes {
        match self {
            ViewGeometry::Line { .. } => ViewCurveTypes::Line,
            ViewGeometry::Arc { .. } => ViewCurveTypes::Arc,
            ViewGeometry::Circle { .. } => ViewCurveTypes::Circle,
            ViewGeometry::Ellipse { .. } => ViewCurveTypes::Ellipse,
            ViewGeometry::Spline { .. } => ViewCurveTypes::Spline,
            ViewGeometry::Polyline { .. } => ViewCurveTypes::Polyline,
        }
    }

    /// The first point (a circle starts at angle 0).
    #[must_use]
    pub fn start_point(&self) -> Option<Point2> {
        match self {
            ViewGeometry::Line { start, .. } => Some(*start),
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                ..
            } => Some(polar(*center, *radius, *start_angle)),
            ViewGeometry::Circle { center, radius } => Some(polar(*center, *radius, 0.0)),
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                ..
            } => Some(ellipse_point(*center, *major, *ratio, *start)),
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                points.first().copied()
            }
        }
    }

    /// The last point.
    #[must_use]
    pub fn end_point(&self) -> Option<Point2> {
        match self {
            ViewGeometry::Line { end, .. } => Some(*end),
            ViewGeometry::Arc {
                center,
                radius,
                end_angle,
                ..
            } => Some(polar(*center, *radius, *end_angle)),
            ViewGeometry::Circle { center, radius } => Some(polar(*center, *radius, 0.0)),
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                end,
                ..
            } => Some(ellipse_point(*center, *major, *ratio, *end)),
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                points.last().copied()
            }
        }
    }

    /// The point halfway along the curve.
    #[must_use]
    pub fn mid_point(&self) -> Option<Point2> {
        match self {
            ViewGeometry::Line { start, end } => Some(start.midpoint(*end)),
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => Some(polar(*center, *radius, 0.5 * (start_angle + end_angle))),
            ViewGeometry::Circle { center, radius } => {
                Some(polar(*center, *radius, std::f64::consts::PI))
            }
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => Some(ellipse_point(*center, *major, *ratio, 0.5 * (start + end))),
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                chain_point_at(points, 0.5)
            }
        }
    }

    /// The point at the normalised parameter `t` (0 = start, 1 = end): along the segment,
    /// the sweep angle, the full turn of a circle (from angle 0) or the arc length of a
    /// chain.
    #[must_use]
    pub fn point_at(&self, t: f64) -> Option<Point2> {
        let t = t.clamp(0.0, 1.0);
        match self {
            ViewGeometry::Line { start, end } => Some(*start + (*end - *start) * t),
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => Some(polar(
                *center,
                *radius,
                start_angle + (end_angle - start_angle) * t,
            )),
            ViewGeometry::Circle { center, radius } => Some(polar(*center, *radius, TAU * t)),
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => Some(ellipse_point(
                *center,
                *major,
                *ratio,
                start + (end - start) * t,
            )),
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                chain_point_at(points, t)
            }
        }
    }

    /// The normalised parameter of the curve point nearest to `q`.
    #[must_use]
    pub fn nearest_parameter(&self, q: Point2) -> f64 {
        const N: usize = 512;
        let at = |t: f64| self.point_at(t).map_or(f64::INFINITY, |p| p.distance_to(q));
        let mut best = 0.0;
        let mut best_d = f64::INFINITY;
        for i in 0..=N {
            let t = i as f64 / N as f64;
            let d = at(t);
            if d < best_d {
                best_d = d;
                best = t;
            }
        }
        // Golden-section refinement in the neighbouring cells.
        let (mut lo, mut hi) = (
            (best - 1.0 / N as f64).max(0.0),
            (best + 1.0 / N as f64).min(1.0),
        );
        let g = 0.618_033_988_749_895;
        for _ in 0..60 {
            let a = hi - g * (hi - lo);
            let b = lo + g * (hi - lo);
            if at(a) < at(b) {
                hi = b;
            } else {
                lo = a;
            }
        }
        let t = 0.5 * (lo + hi);
        if at(t) <= best_d { t } else { best }
    }

    /// The centre of a circular or elliptical shape or an arc-like spline.
    #[must_use]
    pub fn center(&self) -> Option<Point2> {
        match self {
            ViewGeometry::Arc { center, .. }
            | ViewGeometry::Circle { center, .. }
            | ViewGeometry::Ellipse { center, .. } => Some(*center),
            ViewGeometry::Spline { center, .. } => *center,
            ViewGeometry::Line { .. } | ViewGeometry::Polyline { .. } => None,
        }
    }

    /// The radius of an arc or circle.
    #[must_use]
    pub fn radius(&self) -> Option<f64> {
        match self {
            ViewGeometry::Arc { radius, .. } | ViewGeometry::Circle { radius, .. } => Some(*radius),
            _ => None,
        }
    }

    /// The length along the curve.
    #[must_use]
    pub fn length(&self) -> f64 {
        match self {
            ViewGeometry::Line { start, end } => start.distance_to(*end),
            ViewGeometry::Arc {
                radius,
                start_angle,
                end_angle,
                ..
            } => radius * (end_angle - start_angle),
            ViewGeometry::Circle { radius, .. } => TAU * radius,
            _ => chain_length(&self.samples(256)),
        }
    }

    /// True for a closed shape (circle, full ellipse, chain returning to its start).
    #[must_use]
    pub fn is_closed(&self) -> bool {
        match self {
            ViewGeometry::Circle { .. } => true,
            ViewGeometry::Ellipse { start, end, .. } => (end - start - TAU).abs() < 1e-12,
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                points.len() > 2
                    && points
                        .first()
                        .zip(points.last())
                        .is_some_and(|(a, b)| a.distance_to(*b) <= 1e-12)
            }
            _ => false,
        }
    }

    /// Points along the curve: the vertices of a chain, otherwise `segments + 1` evenly
    /// spaced points (at least 2).
    #[must_use]
    pub fn samples(&self, segments: usize) -> Vec<Point2> {
        let n = segments.max(1);
        match self {
            ViewGeometry::Line { start, end } => vec![*start, *end],
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => (0..=n)
                .map(|i| {
                    let t = start_angle + (end_angle - start_angle) * (i as f64 / n as f64);
                    polar(*center, *radius, t)
                })
                .collect(),
            ViewGeometry::Circle { center, radius } => (0..=n)
                .map(|i| polar(*center, *radius, TAU * (i as f64 / n as f64)))
                .collect(),
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => (0..=n)
                .map(|i| {
                    let t = start + (end - start) * (i as f64 / n as f64);
                    ellipse_point(*center, *major, *ratio, t)
                })
                .collect(),
            ViewGeometry::Spline { points, .. } | ViewGeometry::Polyline { points } => {
                points.clone()
            }
        }
    }

    /// Maps the shape through a placement (uniform scale and translation keep every shape
    /// exact).
    #[must_use]
    pub fn placed(&self, p: &Placement) -> ViewGeometry {
        match self {
            ViewGeometry::Line { start, end } => ViewGeometry::Line {
                start: p.map(*start),
                end: p.map(*end),
            },
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => ViewGeometry::Arc {
                center: p.map(*center),
                radius: radius * p.k,
                start_angle: *start_angle,
                end_angle: *end_angle,
            },
            ViewGeometry::Circle { center, radius } => ViewGeometry::Circle {
                center: p.map(*center),
                radius: radius * p.k,
            },
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => ViewGeometry::Ellipse {
                center: p.map(*center),
                major: *major * p.k,
                ratio: *ratio,
                start: *start,
                end: *end,
            },
            ViewGeometry::Spline {
                points,
                center,
                fit,
                nurbs,
            } => ViewGeometry::Spline {
                points: points.iter().map(|q| p.map(*q)).collect(),
                center: center.map(|c| p.map(c)),
                fit: fit.as_ref().map(|g| Box::new(g.placed(p))),
                nurbs: nurbs.as_ref().map(|n| Box::new(n.mapped(|q| p.map(q)))),
            },
            ViewGeometry::Polyline { points } => ViewGeometry::Polyline {
                points: points.iter().map(|q| p.map(*q)).collect(),
            },
        }
    }

    /// The shape moved by `delta`.
    #[must_use]
    pub fn translated(&self, delta: Vector2) -> ViewGeometry {
        self.mapped_points(&|q| q + delta)
    }

    /// The shape with its defining points sent through `f`: line ends and chain points are
    /// mapped one by one, round shapes are moved with their centre (so `f` should be a
    /// translation near each round shape).
    #[must_use]
    pub fn mapped_points(&self, f: &dyn Fn(Point2) -> Point2) -> ViewGeometry {
        match self {
            ViewGeometry::Line { start, end } => ViewGeometry::Line {
                start: f(*start),
                end: f(*end),
            },
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => ViewGeometry::Arc {
                center: f(*center),
                radius: *radius,
                start_angle: *start_angle,
                end_angle: *end_angle,
            },
            ViewGeometry::Circle { center, radius } => ViewGeometry::Circle {
                center: f(*center),
                radius: *radius,
            },
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => ViewGeometry::Ellipse {
                center: f(*center),
                major: *major,
                ratio: *ratio,
                start: *start,
                end: *end,
            },
            ViewGeometry::Spline {
                points,
                center,
                fit,
                nurbs,
            } => ViewGeometry::Spline {
                points: points.iter().map(|q| f(*q)).collect(),
                center: center.map(f),
                fit: fit.as_ref().map(|g| Box::new(g.mapped_points(f))),
                nurbs: nurbs.as_ref().map(|n| Box::new(n.mapped(f))),
            },
            ViewGeometry::Polyline { points } => ViewGeometry::Polyline {
                points: points.iter().map(|q| f(*q)).collect(),
            },
        }
    }

    /// Whether every number describing the shape is finite (a shape that can be saved and
    /// read back).
    #[must_use]
    pub fn is_finite(&self) -> bool {
        let p = |q: &Point2| q.x.is_finite() && q.y.is_finite();
        match self {
            ViewGeometry::Line { start, end } => p(start) && p(end),
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                p(center) && radius.is_finite() && start_angle.is_finite() && end_angle.is_finite()
            }
            ViewGeometry::Circle { center, radius } => p(center) && radius.is_finite(),
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => {
                p(center)
                    && major.x.is_finite()
                    && major.y.is_finite()
                    && ratio.is_finite()
                    && start.is_finite()
                    && end.is_finite()
            }
            ViewGeometry::Spline {
                points,
                center,
                fit,
                nurbs,
            } => {
                points.iter().all(p)
                    && center.as_ref().is_none_or(p)
                    && fit.as_ref().is_none_or(|g| g.is_finite())
                    && nurbs.as_ref().is_none_or(|n| n.is_finite())
            }
            ViewGeometry::Polyline { points } => points.iter().all(p),
        }
    }

    /// The axis-aligned extent `(min, max)` of the shape.
    #[must_use]
    pub fn extent(&self) -> Option<(Point2, Point2)> {
        let pts = match self {
            ViewGeometry::Line { .. }
            | ViewGeometry::Spline { .. }
            | ViewGeometry::Polyline { .. } => self.samples(1),
            _ => self.samples(128),
        };
        extent_of(&pts)
    }

    /// The smallest distance from `q` to the curve (through its samples for chains and
    /// ellipses).
    #[must_use]
    pub fn distance_to(&self, q: Point2) -> f64 {
        match self {
            ViewGeometry::Line { start, end } => segment_distance(q, *start, *end),
            ViewGeometry::Circle { center, radius } => (q.distance_to(*center) - radius).abs(),
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let a = (q.y - center.y).atan2(q.x - center.x);
                if angle_in_sweep(a, *start_angle, *end_angle) {
                    (q.distance_to(*center) - radius).abs()
                } else {
                    let s = polar(*center, *radius, *start_angle);
                    let e = polar(*center, *radius, *end_angle);
                    q.distance_to(s).min(q.distance_to(e))
                }
            }
            _ => {
                let pts = self.samples(256);
                pts.windows(2)
                    .map(|w| segment_distance(q, w[0], w[1]))
                    .fold(f64::INFINITY, f64::min)
            }
        }
    }
}

/// True when `angle` lies in the counter-clockwise sweep from `start` to `end`.
#[must_use]
pub fn angle_in_sweep(angle: f64, start: f64, end: f64) -> bool {
    let sweep = end - start;
    if sweep >= TAU - 1e-12 {
        return true;
    }
    let rel = (angle - start).rem_euclid(TAU);
    rel <= sweep + 1e-12
}

/// Distance from `q` to the segment `a`-`b`.
#[must_use]
pub fn segment_distance(q: Point2, a: Point2, b: Point2) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    if len2 <= 0.0 {
        return q.distance_to(a);
    }
    let t = ((q - a).dot(ab) / len2).clamp(0.0, 1.0);
    q.distance_to(a + ab * t)
}

/// The axis-aligned extent of a point set.
#[must_use]
pub fn extent_of(points: &[Point2]) -> Option<(Point2, Point2)> {
    let first = *points.first()?;
    let mut lo = first;
    let mut hi = first;
    for p in points {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
    }
    Some((lo, hi))
}

/// The circle through three points, `None` when they are (nearly) collinear.
#[must_use]
pub fn circle_through(a: Point2, b: Point2, c: Point2) -> Option<(Point2, f64)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    let scale = (a.distance_to(b) + b.distance_to(c)).max(1e-300);
    if d.abs() <= 1e-12 * scale * scale {
        return None;
    }
    let a2 = a.x * a.x + a.y * a.y;
    let b2 = b.x * b.x + b.y * b.y;
    let c2 = c.x * c.x + c.y * c.y;
    let ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    let uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    let center = Point2::new(ux, uy);
    Some((center, center.distance_to(a)))
}

/// The circle that fits a point chain within `tol`, `None` otherwise.
#[must_use]
pub fn fit_circle(points: &[Point2], tol: f64) -> Option<(Point2, f64)> {
    if points.len() < 3 {
        return None;
    }
    let n = points.len();
    let (center, radius) = circle_through(points[0], points[n / 3], points[(2 * n) / 3])
        .or_else(|| circle_through(points[0], points[n / 2], points[n - 1]))?;
    let ok = points
        .iter()
        .all(|p| (p.distance_to(center) - radius).abs() <= tol);
    ok.then_some((center, radius))
}

/// The simplest exact shape for a chain of points: a line when every point lies within `tol`
/// of the chord, a circle or counter-clockwise arc when they lie on a circle, otherwise a
/// spline (an arc-like spline keeps no centre here: it has already become an arc).
#[must_use]
pub fn fit_chain(points: &[Point2], tol: f64) -> Option<ViewGeometry> {
    let first = *points.first()?;
    let last = *points.last()?;
    if points.len() == 1 {
        return None;
    }
    let closed = points.len() > 3 && first.distance_to(last) <= tol;
    if !closed {
        let chord = last - first;
        let len = chord.length();
        let straight = len > tol
            && points
                .iter()
                .all(|p| ((*p - first).cross(chord) / len).abs() <= tol);
        // A chain that doubles back on itself is not a line even if it stays on the chord:
        // the projection of an edge-on arc. Its extreme points span the line.
        if straight && first.distance_to(last) > tol {
            let dir = (last - first).normalized();
            let (mut lo, mut hi) = (0.0_f64, first.distance_to(last));
            for p in points {
                let t = (*p - first).dot(dir);
                lo = lo.min(t);
                hi = hi.max(t);
            }
            return Some(ViewGeometry::Line {
                start: first + dir * lo,
                end: first + dir * hi,
            });
        }
    }
    if let Some((center, radius)) = fit_circle(points, tol) {
        if closed {
            return Some(ViewGeometry::Circle { center, radius });
        }
        let angle = |p: Point2| (p.y - center.y).atan2(p.x - center.x);
        // Orientation from the signed area against the centre.
        let mut signed = 0.0;
        for w in points.windows(2) {
            signed += (w[0] - center).cross(w[1] - center);
        }
        let (a0, a1) = if signed >= 0.0 {
            (angle(first), angle(last))
        } else {
            (angle(last), angle(first))
        };
        let mut end = a1;
        while end <= a0 {
            end += TAU;
        }
        return Some(ViewGeometry::Arc {
            center,
            radius,
            start_angle: a0,
            end_angle: end,
        });
    }
    Some(ViewGeometry::Spline {
        points: points.to_vec(),
        center: None,
        fit: None,
        nurbs: None,
    })
}

/// A NURBS curve in a view's plane (paper or view coordinates): what an export writes for a
/// spline edge.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlaneNurbs {
    /// The degree.
    pub degree: usize,
    /// The knots.
    pub knots: Vec<f64>,
    /// The control points.
    #[serde(with = "crate::serde_util::vec_p2")]
    pub control_points: Vec<Point2>,
    /// The weights (empty for a non-rational curve).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub weights: Vec<f64>,
    /// Whether the curve is periodic (its own flag, as the curve it was made from has it; a
    /// closed curve whose ends merely meet smoothly is not). A periodic curve is held as
    /// the CAD geometry library stores one: its compact definition, `n` control points and
    /// `n + 1` knots, the control points wrapping round (the library drops the repeated
    /// last point of a layout with as many points as knots, and its definition getter, the
    /// spline entity's data getter and the writers all hand this stored form on). A curve
    /// that is not periodic has the ordinary layout, `knots = control points + degree + 1`.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub periodic: bool,
    /// What a spline entity keeps besides its curve, for a spline that is an entity of the
    /// drawing itself (a sketch spline opened from a drawing file); `None` for a view's
    /// spline edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entity: Option<Box<SplineEntityData>>,
}

/// What a drawing's spline entity keeps besides its curve, so that saving the drawing
/// writes the spline as it was read.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SplineEntityData {
    /// The fit data the curve keeps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit: Option<PlaneFit>,
    /// Whether the control hull is shown.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub control_hull: bool,
    /// The knot tolerance.
    pub knot_tolerance: f64,
    /// The heights of a spline that does not lie in the sheet's plane (`None` when every
    /// height is zero): the curve is its control points', fit points' and tangents' plane
    /// parts with these heights added.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub heights: Option<SplineHeights>,
}

/// The heights (z, sheet units) of a spline entity off the sheet's plane.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SplineHeights {
    /// Of the control points, one each.
    pub control: Vec<f64>,
    /// Of the fit points, one each.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fit: Vec<f64>,
    /// Of the start and end tangents.
    #[serde(default)]
    pub tangents: [f64; 2],
}

/// A spline's fit data in a plane.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlaneFit {
    /// The fit points.
    #[serde(with = "crate::serde_util::vec_p2")]
    pub points: Vec<Point2>,
    /// The start tangent (zero when none).
    #[serde(with = "crate::serde_util::v2")]
    pub start_tangent: Vector2,
    /// The end tangent (zero when none).
    #[serde(with = "crate::serde_util::v2")]
    pub end_tangent: Vector2,
    /// The fit tolerance.
    pub tolerance: f64,
    /// The knot parameterization, as the file stores it.
    pub parameterization: i32,
}

impl PlaneNurbs {
    /// The plane curve of a NURBS curve: a periodic one by its stored compact definition
    /// (see [`periodic`](Self::periodic)).
    #[must_use]
    pub fn of(curve: &cw_geom::NurbsCurve2) -> Self {
        if curve.is_periodic() {
            return Self::periodic_from(
                curve.degree(),
                curve.knots(),
                curve.homogeneous_points(),
                curve.is_rational(),
                |h| Point2::new(h[0], h[1]),
            );
        }
        Self {
            degree: curve.degree(),
            knots: curve.knots().to_vec(),
            control_points: curve.control_points(),
            weights: if curve.is_rational() {
                curve.weights().unwrap_or_default()
            } else {
                Vec::new()
            },
            periodic: curve.is_periodic(),
            entity: None,
        }
    }

    /// A periodic curve's compact definition as the CAD geometry library stores it: the
    /// curve's knots, and its stored control points (each `point` of the weighted point's
    /// Cartesian part) without the repeated last one.
    pub(crate) fn periodic_from(
        degree: usize,
        knots: &[f64],
        hw: &[[f64; 4]],
        rational: bool,
        point: impl Fn([f64; 3]) -> Point2,
    ) -> Self {
        let kept = &hw[..hw.len().saturating_sub(1)];
        Self {
            degree,
            knots: knots.to_vec(),
            control_points: kept
                .iter()
                .map(|h| point([h[0] / h[3], h[1] / h[3], h[2] / h[3]]))
                .collect(),
            weights: if rational {
                kept.iter().map(|h| h[3]).collect()
            } else {
                Vec::new()
            },
            periodic: true,
            entity: None,
        }
    }

    /// The same curve in the ordinary layout (`knots = control points + degree + 1`): the
    /// curve itself when it is not periodic, a periodic curve's clamped form (not flagged)
    /// otherwise. `None` when the curve cannot be evaluated.
    #[must_use]
    pub fn ordinary(&self) -> Option<std::borrow::Cow<'_, Self>> {
        if !self.periodic {
            return Some(std::borrow::Cow::Borrowed(self));
        }
        if !self.is_compact() {
            return Some(std::borrow::Cow::Owned(Self {
                periodic: false,
                ..self.clone()
            }));
        }
        let c = self.curve()?.to_clamped();
        // the heights clamp as a curve of their own: knot insertion combines every
        // coordinate alike, so the curve through (height, 0) gives the clamped heights
        let mut entity = self.entity.clone();
        if let Some(e) = entity.as_mut()
            && let Some(h) = e.heights.as_mut()
        {
            let height_curve = Self {
                control_points: h.control.iter().map(|z| Point2::new(*z, 0.0)).collect(),
                entity: None,
                ..self.clone()
            };
            h.control = height_curve
                .curve()?
                .to_clamped()
                .control_points()
                .iter()
                .map(|q| q.x)
                .collect();
        }
        Some(std::borrow::Cow::Owned(Self {
            degree: c.degree(),
            knots: c.knots().to_vec(),
            control_points: c.control_points(),
            weights: if c.is_rational() {
                c.weights().unwrap_or_default()
            } else {
                Vec::new()
            },
            periodic: false,
            entity,
        }))
    }

    /// The part of the curve between the parameters `lo` and `hi`, as a curve of its own
    /// with the original parameter values: each cut is made by inserting its parameter as a
    /// knot until the curve passes through a control point there, then splitting the knots
    /// and control points at it. Knots are compared exactly, with no tolerance, so a cut is
    /// made where asked however close it lies to a knot or an end. `None` when the curve
    /// cannot be evaluated.
    #[must_use]
    pub fn piece(&self, lo: f64, hi: f64) -> Option<Self> {
        let ordinary = self.ordinary()?;
        let n = &*ordinary;
        let p = n.degree;
        if n.knots.len() != n.control_points.len() + p + 1 || n.control_points.is_empty() {
            return None;
        }
        let rational = !n.weights.is_empty();
        if rational && n.weights.len() != n.control_points.len() {
            return None;
        }
        // homogeneous control points
        let mut cps: Vec<[f64; 3]> = n
            .control_points
            .iter()
            .enumerate()
            .map(|(i, q)| {
                let w = if rational { n.weights[i] } else { 1.0 };
                [q.x * w, q.y * w, w]
            })
            .collect();
        let mut knots = n.knots.clone();
        let (start, end) = (knots[p], knots[knots.len() - p - 1]);
        let (lo, hi) = (lo.max(start), hi.min(end));
        if lo.partial_cmp(&hi) != Some(std::cmp::Ordering::Less) {
            return None;
        }
        if lo > start {
            let (k, c) = split_at_knot(&knots, &cps, p, lo).1;
            knots = k;
            cps = c;
        }
        if hi < end {
            let (k, c) = split_at_knot(&knots, &cps, p, hi).0;
            knots = k;
            cps = c;
        }
        let out = Self {
            degree: p,
            knots,
            control_points: cps
                .iter()
                .map(|h| Point2::new(h[0] / h[2], h[1] / h[2]))
                .collect(),
            weights: if rational {
                cps.iter().map(|h| h[2]).collect()
            } else {
                Vec::new()
            },
            periodic: false,
            entity: None,
        };
        out.is_finite().then_some(out)
    }

    /// The same curve in Bézier form, its spans given the parameters `[0, 1]`, `[1, 2]`, …:
    /// every span keeps its own shape exactly (the spans meet at knots of full
    /// multiplicity, so each may be given any parameter interval), and a span only a few
    /// representable parameters long in the curve's own parameter gets a whole unit, where
    /// its crossings are told apart. `None` when the curve cannot be evaluated.
    #[must_use]
    pub fn normalized(&self) -> Option<Self> {
        let ordinary = self.ordinary()?;
        let this = &*ordinary;
        let c = this.curve()?;
        let p = this.degree;
        let segments = c.bezier_segments();
        if segments.is_empty() || segments.iter().any(|g| g.len() != p + 1) {
            return None;
        }
        let rational = !this.weights.is_empty();
        let mut control_points = Vec::new();
        let mut weights = Vec::new();
        for (i, seg) in segments.iter().enumerate() {
            // a span begins where the one before it ends: its first point is that end
            for h in &seg[usize::from(i > 0)..] {
                control_points.push(Point2::new(h[0] / h[3], h[1] / h[3]));
                weights.push(h[3]);
            }
        }
        let n = segments.len();
        let mut knots = vec![0.0; p + 1];
        for i in 1..n {
            knots.extend(std::iter::repeat_n(i as f64, p));
        }
        knots.extend(std::iter::repeat_n(n as f64, p + 1));
        Some(Self {
            degree: p,
            knots,
            control_points,
            weights: if rational { weights } else { Vec::new() },
            periodic: false,
            entity: None,
        })
    }

    /// The point halfway along the parameter range `lo..hi` of the curve, found on the
    /// piece between them with its parameter mapped to `[0, 1]`: the middle of a part only
    /// a few representable parameters long is a point inside it, not an end.
    #[must_use]
    pub fn middle(&self, lo: f64, hi: f64) -> Option<Point2> {
        let mut part = self.piece(lo, hi)?;
        let (a, b) = (part.knots.first().copied()?, part.knots.last().copied()?);
        if b.partial_cmp(&a) != Some(std::cmp::Ordering::Greater) {
            return None;
        }
        for k in &mut part.knots {
            *k = ((*k - a) / (b - a)).clamp(0.0, 1.0);
        }
        part.periodic = false;
        let q = part.curve()?.eval_at(0.5, 0)[0];
        Some(Point2::new(q[0], q[1]))
    }

    /// Whether a periodic curve holds its compact definition (one more knot than control
    /// points). A periodic curve saved by an earlier build holds the ordinary layout instead
    /// (`degree + 1` more knots than control points): it is read as that ordinary curve,
    /// keeping its periodic flag for the writers.
    #[must_use]
    pub fn is_compact(&self) -> bool {
        self.knots.len() != self.control_points.len() + self.degree + 1
    }

    /// As a NURBS curve (`None` when its data is inconsistent): a periodic curve rebuilt
    /// from its compact definition, its first control point repeated at the end as the
    /// curve library's periodic layout has it.
    #[must_use]
    pub fn curve(&self) -> Option<cw_geom::NurbsCurve2> {
        if self.periodic && !self.is_compact() {
            return self.ordinary()?.curve();
        }
        let (mut points, mut weights) = (self.control_points.clone(), self.weights.clone());
        if self.periodic {
            points.push(*points.first()?);
            if let Some(w) = weights.first().copied() {
                weights.push(w);
            }
        }
        if weights.is_empty() {
            cw_geom::NurbsCurve2::create_non_rational(
                &points,
                self.degree,
                &self.knots,
                self.periodic,
            )
            .ok()
        } else {
            cw_geom::NurbsCurve2::create_rational(
                &points,
                self.degree,
                &self.knots,
                &weights,
                self.periodic,
            )
            .ok()
        }
    }

    /// The curve with every control point mapped (exact for the uniform scales and
    /// translations that place and move views).
    #[must_use]
    pub fn mapped(&self, f: impl Fn(Point2) -> Point2) -> Self {
        // the linear part of the map, for tangents, and its scale, for lengths
        let o = f(Point2::ORIGIN);
        let ex = f(Point2::new(1.0, 0.0)) - o;
        let ey = f(Point2::new(0.0, 1.0)) - o;
        let linear = |v: Vector2| ex * v.x + ey * v.y;
        let scale = ex.length();
        Self {
            control_points: self.control_points.iter().map(|q| f(*q)).collect(),
            entity: self.entity.as_ref().map(|e| {
                Box::new(SplineEntityData {
                    fit: e.fit.as_ref().map(|fit| PlaneFit {
                        points: fit.points.iter().map(|q| f(*q)).collect(),
                        start_tangent: linear(fit.start_tangent),
                        end_tangent: linear(fit.end_tangent),
                        tolerance: fit.tolerance * scale,
                        parameterization: fit.parameterization,
                    }),
                    heights: e.heights.as_ref().map(|h| SplineHeights {
                        control: h.control.iter().map(|z| z * scale).collect(),
                        fit: h.fit.iter().map(|z| z * scale).collect(),
                        tangents: [h.tangents[0] * scale, h.tangents[1] * scale],
                    }),
                    ..(**e).clone()
                })
            }),
            ..self.clone()
        }
    }

    /// Whether the curve is closed and whether it is periodic, as a spline entity reports
    /// them: closed when its two ends are the same point, periodic when it is closed and its
    /// first derivatives at the two ends are the same vector (both within the default
    /// tolerance, 1e-10).
    #[must_use]
    pub fn closure(&self) -> (bool, bool) {
        const TOL: f64 = 1e-10;
        let Some(c) = self.curve() else {
            return (false, false);
        };
        let r = c.parameter_range();
        let (s, e) = (c.eval_at(r.start, 1), c.eval_at(r.end, 1));
        let gap = (s[0][0] - e[0][0]).hypot(s[0][1] - e[0][1]);
        let closed = gap <= TOL;
        let turn = (s[1][0] - e[1][0]).hypot(s[1][1] - e[1][1]);
        (closed, closed && turn <= TOL)
    }

    /// Whether the control points lie on one line, by the CAD library's test: along the
    /// axis on which they spread most, the first lowest and first highest point give the
    /// line, which fails when that spread is under 1e-10, and every other point must lie
    /// within 1e-10 of it. One or two control points always lie on a line.
    #[must_use]
    pub fn is_linear(&self) -> bool {
        const TOL: f64 = 1e-10;
        let p = &self.control_points;
        if p.len() <= 2 {
            return true;
        }
        let coord = |q: Point2, axis: usize| [q.x, q.y, 0.0][axis];
        let mut best = (-1.0, 0, 0);
        for axis in 0..3 {
            let (mut lo, mut hi) = (coord(p[0], axis), coord(p[0], axis));
            let (mut ilo, mut ihi) = (0, 0);
            for (i, q) in p.iter().enumerate().skip(1) {
                let v = coord(*q, axis);
                if v < lo {
                    lo = v;
                    ilo = i;
                } else if hi < v {
                    hi = v;
                    ihi = i;
                }
            }
            if best.0 < hi - lo {
                best = (hi - lo, ilo, ihi);
            }
        }
        let (spread, a, b) = best;
        if spread < TOL {
            return false;
        }
        let (dx, dy) = (p[b].x - p[a].x, p[b].y - p[a].y);
        let len = dx.hypot(dy);
        let (ux, uy) = (dx / len, dy / len);
        p.iter().enumerate().all(|(i, q)| {
            if i == a || i == b {
                return true;
            }
            let cross = ux * (q.y - p[a].y) - uy * (q.x - p[a].x);
            cross * cross <= TOL * TOL
        })
    }

    /// Whether every number is finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.knots.iter().all(|k| k.is_finite())
            && self.weights.iter().all(|w| w.is_finite())
            && self
                .control_points
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite())
    }

    /// The part of the curve running from (near) `from` to (near) `to`, two points on it:
    /// each end at the curve's closest parameter, the part reversed when `to` comes first.
    #[must_use]
    pub fn between(&self, from: Point2, to: Point2) -> Option<Self> {
        let c = self.curve()?;
        let (a, b) = (closest_parameter(&c, from)?, closest_parameter(&c, to)?);
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        if hi - lo <= 0.0 {
            return None;
        }
        let mut part = c.extract(lo, hi).ok()?;
        if a > b {
            part.reverse();
        }
        Some(Self::of(&part))
    }
}

impl PlaneNurbs {
    /// Every parameter where the curve's coordinate along an axis (0 for x, 1 for y) is
    /// `value`, in increasing order: each Bézier span's numerator `Σ wᵢ (aᵢ − value) Bᵢ(t)`
    /// has its roots isolated by subdivision (a span whose coefficients share one strict
    /// sign has none) down to the parameter resolution.
    #[must_use]
    pub fn crossings(&self, axis: usize, value: f64) -> Vec<f64> {
        self.crossings_resolved(axis, value).0
    }

    /// [`crossings`](Self::crossings), and whether the curve's parameter tells them apart:
    /// `false` when a crossing inside a span maps onto the span's end, or two crossings
    /// found apart map onto one parameter (a span only a few representable parameters
    /// long). Such a curve is cut in its [`normalized`](Self::normalized) form.
    #[must_use]
    pub fn crossings_resolved(&self, axis: usize, value: f64) -> (Vec<f64>, bool) {
        let (roots, resolved) = self.crossings_located(axis, value);
        (roots.into_iter().map(|r| r.0).collect(), resolved)
    }

    /// [`crossings_resolved`](Self::crossings_resolved) with where each crossing was found:
    /// its parameter, the span searched, and the interval of the span's own parameter in
    /// `[0, 1]` it was found in. Crossings of different lines found at different places
    /// that share a parameter are told apart only by these.
    #[must_use]
    pub fn crossings_located(
        &self,
        axis: usize,
        value: f64,
    ) -> (Vec<(f64, usize, f64, f64)>, bool) {
        let Some(ordinary) = self.ordinary() else {
            return (Vec::new(), true);
        };
        let this = &*ordinary;
        let Some(c) = this.curve() else {
            return (Vec::new(), true);
        };
        let p = this.degree;
        let k = &this.knots;
        if k.len() < 2 * (p + 1) {
            return (Vec::new(), true);
        }
        let (start, end) = (k[p], k[k.len() - p - 1]);
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for w in k[p..k.len() - p].windows(2) {
            if w[0] < w[1] && w[0] >= start && w[1] <= end {
                spans.push((w[0], w[1]));
            }
        }
        let polys = c.bezier_segments();
        let mut roots = Vec::new();
        let mut resolved = true;
        for (span, ((lo, hi), poly)) in spans.into_iter().zip(polys).enumerate() {
            let b: Vec<f64> = poly.iter().map(|h| h[axis] - value * h[3]).collect();
            // a span lying on the line (within rounding of its own coordinates) has no
            // isolated crossing: its two ends are where it meets and leaves the line
            let scale = poly
                .iter()
                .map(|h| h[axis].abs().max((value * h[3]).abs()))
                .fold(0.0, f64::max);
            let flat = 1e-12 * scale.max(f64::MIN_POSITIVE);
            if b.iter().all(|x| x.abs() <= flat) {
                roots.push(Root::on_line(lo, span, 0.0));
                roots.push(Root::on_line(hi, span, 1.0));
                continue;
            }
            // within a span, a piece flat to rounding stops the search (no polynomial that
            // is not zero vanishes on an interval: only rounding can make one look so); the
            // limit on recorded parameters holds per span, so every span is searched
            // the search runs in the span's own parameter in [0, 1], where crossings stay
            // apart however few representable values the curve's parameter has across the
            // span, and is mapped to the curve's parameter only at the end
            let mut found = Vec::new();
            let noise = 8.0 * f64::EPSILON * scale;
            isolate(&b, 0.0, 1.0, noise, 0, &mut found);
            // rounding near a crossing can show it in intervals apart: two found here are one
            // when the span's polynomial between them, in its own parameter, is within
            // rounding of zero (a real dip between two crossings is not)
            found.sort_by(|x, y| x.t.total_cmp(&y.t));
            found.dedup_by(|y, x| {
                if x.flat || y.flat {
                    return false;
                }
                x.hi >= y.lo || bernstein(&b, 0.5 * (x.t + y.t)).abs() <= noise
            });
            for r in found {
                let t = lo + r.t * (hi - lo);
                #[allow(clippy::float_cmp)]
                if r.t > 0.0 && r.t < 1.0 && (t == lo || t == hi) {
                    resolved = false;
                }
                // the curve's parameter, rounded, must still give a point on the line
                // within the geometry library's default point tolerance; a span too few
                // parameters long moves it off (a cut there would fall elsewhere)
                if !r.flat && (c.eval_at(t, 0)[0][axis] - value).abs() > POINT_TOLERANCE {
                    resolved = false;
                }
                roots.push(Root { t, span, ..r });
            }
        }
        roots.sort_by(|a, b| a.t.total_cmp(&b.t));
        // one crossing found from both sides of a subdivision or a knot: the intervals it
        // was found in touch. Crossings found in intervals apart are kept apart, however
        // close their parameters, and the ends of a stretch on the line merge only when equal.
        roots.dedup_by(|b, a| {
            #[allow(clippy::float_cmp)]
            let same = a.t == b.t;
            let one = !a.flat && !b.flat && a.touches(b);
            if same && !one && !a.flat && !b.flat {
                resolved = false;
            }
            same || one
        });
        (
            roots
                .into_iter()
                .map(|r| (r.t, r.span, r.lo, r.hi))
                .collect(),
            resolved,
        )
    }
}

/// The geometry library's default tolerance for equal points.
const POINT_TOLERANCE: f64 = 1e-10;

/// A Bernstein polynomial with coefficients `b` at `s` in `[0, 1]` (de Casteljau).
fn bernstein(b: &[f64], s: f64) -> f64 {
    let mut d = b.to_vec();
    for r in 1..d.len() {
        for j in 0..d.len() - r {
            d[j] = (1.0 - s) * d[j] + s * d[j + 1];
        }
    }
    d.first().copied().unwrap_or(0.0)
}

/// A crossing found by the subdivision search: its parameter, the interval it was found
/// in, and whether it is an end of a stretch lying on the line.
#[derive(Clone, Copy, Debug)]
struct Root {
    /// the parameter on the curve
    t: f64,
    /// the span searched, and the interval of the span's own parameter in `[0, 1]` the
    /// crossing was found in
    span: usize,
    lo: f64,
    hi: f64,
    flat: bool,
}

impl Root {
    fn on_line(t: f64, span: usize, s: f64) -> Self {
        Self {
            t,
            span,
            lo: s,
            hi: s,
            flat: true,
        }
    }

    /// Found in an interval touching `other`'s, in the same span or across the knot
    /// between neighbouring spans.
    fn touches(&self, other: &Root) -> bool {
        (self.span == other.span && self.hi >= other.lo)
            || (other.span == self.span + 1 && self.hi >= 1.0 && other.lo <= 0.0)
    }
}

/// Roots of a Bernstein polynomial with coefficients `b` on `[lo, hi]`, by subdivision.
/// A piece whose coefficients are all within `flat` of zero is rounding around a crossing:
/// its middle is recorded and it is not divided further; at most `ROOT_LIMIT` parameters are
/// recorded for one span, so the search always ends.
fn isolate(b: &[f64], lo: f64, hi: f64, flat: f64, depth: u32, out: &mut Vec<Root>) {
    const ROOT_LIMIT: usize = 4096;
    if out.len() >= ROOT_LIMIT || b.iter().all(|x| *x > 0.0) || b.iter().all(|x| *x < 0.0) {
        return;
    }
    // a piece within rounding of zero: inside a span (a span lying on the line is caught
    // before the search) this is rounding around one crossing, recorded at its middle
    if b.iter().all(|x| x.abs() <= flat) {
        out.push(Root {
            t: 0.5 * (lo + hi),
            span: 0,
            lo,
            hi,
            flat: false,
        });
        return;
    }
    if depth >= 80 || hi - lo <= f64::EPSILON * (1.0 + lo.abs().max(hi.abs())) {
        out.push(Root {
            t: 0.5 * (lo + hi),
            span: 0,
            lo,
            hi,
            flat: false,
        });
        return;
    }
    // de Casteljau at the middle
    let n = b.len();
    let mut left = Vec::with_capacity(n);
    let mut right = vec![0.0; n];
    let mut d = b.to_vec();
    for r in 0..n {
        left.push(d[0]);
        right[n - 1 - r] = d[n - 1 - r];
        for j in 0..n - 1 - r {
            d[j] = 0.5 * (d[j] + d[j + 1]);
        }
    }
    let mid = 0.5 * (lo + hi);
    isolate(&left, lo, mid, flat, depth + 1, out);
    isolate(&right, mid, hi, flat, depth + 1, out);
}

/// Knots and homogeneous control points of a clamped curve: the parts before and after the
/// interior parameter `u`, each clamped at `u`. `u` is inserted (Boehm) until it has
/// multiplicity `p`; knots are compared exactly.
#[allow(clippy::type_complexity, clippy::float_cmp)]
fn split_at_knot(
    knots: &[f64],
    cps: &[[f64; 3]],
    p: usize,
    u: f64,
) -> ((Vec<f64>, Vec<[f64; 3]>), (Vec<f64>, Vec<[f64; 3]>)) {
    let mut k = knots.to_vec();
    let mut c = cps.to_vec();
    loop {
        let s = k.iter().filter(|t| **t == u).count();
        if s >= p {
            break;
        }
        // the span: k[span] <= u < k[span + 1]
        let span = k.iter().rposition(|t| *t <= u).unwrap_or(0);
        let mut q = Vec::with_capacity(c.len() + 1);
        for i in 0..=c.len() {
            if i + p <= span {
                q.push(c[i]);
            } else if i > span {
                q.push(c[i - 1]);
            } else {
                let a = (u - k[i]) / (k[i + p] - k[i]);
                let (l, r) = (c[i - 1], c[i]);
                q.push([
                    (1.0 - a) * l[0] + a * r[0],
                    (1.0 - a) * l[1] + a * r[1],
                    (1.0 - a) * l[2] + a * r[2],
                ]);
            }
        }
        k.insert(span + 1, u);
        c = q;
    }
    let j = k.iter().position(|t| *t == u).unwrap_or(0);
    let s = k.iter().filter(|t| **t == u).count();
    let mut left_k = k[..j + p].to_vec();
    left_k.push(u);
    let left_c = c[..j].to_vec();
    let mut right_k = vec![u];
    right_k.extend_from_slice(&k[j + s - p..]);
    let right_c = c[j + s - p - 1..].to_vec();
    ((left_k, left_c), (right_k, right_c))
}

/// The parameter of a NURBS curve's closest point to `p`: the nearest of evenly spaced
/// samples, refined by golden-section search between its neighbours.
fn closest_parameter(c: &cw_geom::NurbsCurve2, p: Point2) -> Option<f64> {
    let range = c.parameter_range();
    let (t0, t1) = (range.start, range.end);
    if t1.is_nan() || t0.is_nan() || t1 <= t0 {
        return None;
    }
    let d = |t: f64| {
        let q = c.eval_at(t, 0)[0];
        (q[0] - p.x).hypot(q[1] - p.y)
    };
    const N: usize = 256;
    let step = (t1 - t0) / N as f64;
    let best = (0..=N)
        .map(|i| t0 + step * i as f64)
        .min_by(|a, b| d(*a).total_cmp(&d(*b)))?;
    let (mut a, mut b) = ((best - step).max(t0), (best + step).min(t1));
    let g = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..80 {
        let x1 = b - g * (b - a);
        let x2 = a + g * (b - a);
        if d(x1) <= d(x2) {
            b = x2;
        } else {
            a = x1;
        }
    }
    Some(0.5 * (a + b))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A periodic curve saved by an earlier build in the ordinary layout (`degree + 1`
    /// more knots than points) still rebuilds into its curve and cuts exactly at a break.
    #[test]
    fn a_periodic_curve_saved_in_the_ordinary_layout_still_cuts() {
        let mut legacy = plane_circle();
        legacy.periodic = true;
        assert!(!legacy.is_compact());
        let c = legacy.curve().expect("the saved curve rebuilds");
        let plain = plane_circle().curve().unwrap();
        for t in [0.0, 0.7, 1.9, 3.3, 4.0] {
            assert_eq!(c.eval_at(t, 0)[0], plain.eval_at(t, 0)[0]);
        }
        let part = legacy.piece(0.5, 1.5).expect("the saved curve cuts");
        assert_eq!(part.knots.first().copied(), Some(0.5));
        assert_eq!(part.knots.last().copied(), Some(1.5));
        assert!(legacy.ordinary().is_some_and(|o| !o.periodic));
    }

    /// A periodic plane curve is held by its compact definition, as the CAD geometry
    /// library stores one (the five knots, the four stored points before the repeated last
    /// one), rebuilds into the same curve, and cuts in its ordinary layout.
    #[test]
    fn a_periodic_curve_is_held_by_its_compact_definition() {
        use cw_math::eval::CurveEvaluator as _;
        let p: Vec<Point2> = (0..5)
            .map(|i| Point2::new(f64::from(i), f64::from(i * i)))
            .collect();
        let c = cw_geom::NurbsCurve2::create_non_rational(&p, 2, &[0.0, 1.0, 2.0, 3.0, 4.0], true)
            .unwrap();
        let n = PlaneNurbs::of(&c);
        assert!(n.periodic);
        assert_eq!(n.knots, [0.0, 1.0, 2.0, 3.0, 4.0]);
        assert_eq!(n.control_points.len(), 4);
        let ordinary = n.ordinary().unwrap();
        assert!(!ordinary.periodic);
        assert_eq!(
            ordinary.knots.len(),
            ordinary.control_points.len() + ordinary.degree + 1
        );
        let back = n.curve().unwrap();
        let (t0, t1) = c.parameter_extents().unwrap();
        assert_eq!(back.parameter_extents(), Some((t0, t1)));
        for i in 0..=40 {
            let t = t0 + (t1 - t0) * f64::from(i) / 40.0;
            let (a, b) = (c.point_at(t).unwrap(), back.point_at(t).unwrap());
            assert!(a.distance_to(b) < 1e-9, "{t}");
        }
        // cut in its ordinary layout: the piece is not periodic and traces the curve
        let part = n.piece(t0 + 0.5, t1 - 0.5).unwrap();
        assert!(!part.periodic);
        let pc = part.curve().unwrap();
        for i in 0..=20 {
            let t = t0 + 0.5 + (t1 - t0 - 1.0) * f64::from(i) / 20.0;
            assert!(c.point_at(t).unwrap().distance_to(pc.point_at(t).unwrap()) < 1e-9);
        }
        let x = c.point_at(0.5 * (t0 + t1)).unwrap().x;
        assert!(!n.crossings(0, x).is_empty());
    }

    /// A cubic through (0, 0), (1, 2), (3, 2), (4, 0), non-rational.
    fn arch() -> PlaneNurbs {
        PlaneNurbs {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 2.0),
                Point2::new(3.0, 2.0),
                Point2::new(4.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        }
    }

    /// The unit circle about the origin as an exact rational spline of four quarters.
    pub(crate) fn plane_circle() -> PlaneNurbs {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0],
            control_points: vec![
                Point2::new(1.0, 0.0),
                Point2::new(1.0, 1.0),
                Point2::new(0.0, 1.0),
                Point2::new(-1.0, 1.0),
                Point2::new(-1.0, 0.0),
                Point2::new(-1.0, -1.0),
                Point2::new(0.0, -1.0),
                Point2::new(1.0, -1.0),
                Point2::new(1.0, 0.0),
            ],
            weights: vec![1.0, w, 1.0, w, 1.0, w, 1.0, w, 1.0],
            periodic: false,
            entity: None,
        }
    }

    #[test]
    fn a_plane_nurbs_reports_whether_it_is_closed_and_periodic() {
        // open
        assert_eq!(arch().closure(), (false, false));
        // closed and smooth at its seam
        assert_eq!(plane_circle().closure(), (true, true));
        // closed with a corner at its seam: a square as a degree-1 spline
        let square = PlaneNurbs {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 0.0),
                Point2::new(1.0, 1.0),
                Point2::new(0.0, 1.0),
                Point2::new(0.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert_eq!(square.closure(), (true, false));
    }

    #[test]
    fn a_plane_nurbs_finds_every_crossing_of_a_line() {
        // the unit circle crosses x = 0.5 at y = ±sqrt(0.75), and y = 0 at x = ±1
        let c = plane_circle();
        let curve = c.curve().unwrap();
        let at = |t: f64| {
            let q = curve.eval_at(t, 0)[0];
            Point2::new(q[0], q[1])
        };
        let xs = c.crossings(0, 0.5);
        assert_eq!(xs.len(), 2, "{xs:?}");
        for t in &xs {
            let p = at(*t);
            assert!((p.x - 0.5).abs() < 1e-12 && (p.y.abs() - 0.75f64.sqrt()).abs() < 1e-12);
        }
        let ys = c.crossings(1, 0.0);
        let pts: Vec<Point2> = ys.iter().map(|t| at(*t)).collect();
        assert!(pts.iter().any(|p| (p.x + 1.0).abs() < 1e-12), "{pts:?}");
        assert!(pts.iter().any(|p| (p.x - 1.0).abs() < 1e-12), "{pts:?}");
        // a line it never meets
        assert!(c.crossings(0, 2.0).is_empty());
    }

    #[test]
    fn a_plane_nurbs_is_cut_between_two_of_its_points() {
        let n = arch();
        let c = n.curve().unwrap();
        let at = |t: f64| {
            let q = c.eval_at(t, 0)[0];
            Point2::new(q[0], q[1])
        };
        let (a, b) = (at(0.25), at(0.75));
        let part = n.between(a, b).unwrap();
        let pc = part.curve().unwrap();
        let (s, e) = pc.end_points();
        assert!(
            s.distance_to(a) < 1e-9 && e.distance_to(b) < 1e-9,
            "{s:?} {e:?}"
        );
        // the middle of the part is the middle of the curve
        let r = pc.parameter_range();
        let m = pc.eval_at(0.5 * (r.start + r.end), 0)[0];
        assert!(Point2::new(m[0], m[1]).distance_to(at(0.5)) < 1e-9);
        // asked the other way round, the part runs backward
        let back = n.between(b, a).unwrap().curve().unwrap();
        let (s, e) = back.end_points();
        assert!(s.distance_to(b) < 1e-9 && e.distance_to(a) < 1e-9);
    }

    #[test]
    fn control_points_on_one_line_are_linear() {
        let with = |points: Vec<Point2>| PlaneNurbs {
            degree: 1,
            knots: Vec::new(),
            control_points: points,
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        // one or two points always; three in a row; a point 1e-9 off the line is not
        assert!(with(vec![Point2::ORIGIN]).is_linear());
        assert!(with(vec![Point2::ORIGIN, Point2::new(3.0, 1.0)]).is_linear());
        assert!(
            with(vec![
                Point2::ORIGIN,
                Point2::new(2.0, 2.0),
                Point2::new(1.0, 1.0)
            ])
            .is_linear()
        );
        assert!(
            !with(vec![
                Point2::ORIGIN,
                Point2::new(1.0, 1.0 + 1e-9),
                Point2::new(2.0, 2.0)
            ])
            .is_linear()
        );
        assert!(!arch().is_linear());
        // three points closer together than the tolerance give no line
        assert!(!with(vec![Point2::ORIGIN; 3]).is_linear());
    }

    #[test]
    fn a_placed_spline_places_its_curve() {
        let g = ViewGeometry::Spline {
            points: vec![Point2::new(0.0, 0.0), Point2::new(4.0, 0.0)],
            center: None,
            fit: None,
            nurbs: Some(Box::new(arch())),
        };
        let moved = g.translated(Vector2::new(10.0, 5.0));
        let ViewGeometry::Spline { nurbs: Some(n), .. } = moved else {
            panic!()
        };
        assert_eq!(n.control_points[1], Point2::new(11.0, 7.0));
        assert_eq!(n.knots, arch().knots);
    }

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    #[test]
    fn line_and_arc_accessors() {
        let l = ViewGeometry::Line {
            start: p(0.0, 0.0),
            end: p(3.0, 4.0),
        };
        assert_eq!(l.length(), 5.0);
        assert_eq!(l.mid_point(), Some(p(1.5, 2.0)));
        assert_eq!(l.curve_type(), ViewCurveTypes::Line);
        let a = ViewGeometry::Arc {
            center: p(0.0, 0.0),
            radius: 2.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::FRAC_PI_2,
        };
        assert!((a.length() - std::f64::consts::PI).abs() < 1e-12);
        let e = a.end_point().unwrap();
        assert!(e.x.abs() < 1e-12 && (e.y - 2.0).abs() < 1e-12);
        assert!((a.distance_to(p(0.0, 3.0)) - 1.0).abs() < 1e-12);
        assert!((a.distance_to(p(-3.0, 0.0)) - 2.0f64.hypot(3.0) + 0.0).abs() < 2.0);
    }

    #[test]
    fn placement_is_affine() {
        let pl = Placement {
            anchor: p(1.0, 1.0),
            origin: p(100.0, 50.0),
            k: 5.0,
        };
        assert_eq!(pl.map(p(2.0, 3.0)), p(105.0, 60.0));
        assert_eq!(pl.unmap(p(105.0, 60.0)), p(2.0, 3.0));
        let c = ViewGeometry::Circle {
            center: p(1.0, 1.0),
            radius: 2.0,
        }
        .placed(&pl);
        assert_eq!(c.radius(), Some(10.0));
        assert_eq!(c.center(), Some(p(100.0, 50.0)));
    }

    #[test]
    fn fitting_finds_lines_arcs_and_circles() {
        let line: Vec<Point2> = (0..=10).map(|i| p(i as f64, 2.0 * i as f64)).collect();
        assert!(matches!(
            fit_chain(&line, 1e-9),
            Some(ViewGeometry::Line { .. })
        ));
        let arc: Vec<Point2> = (0..=20)
            .map(|i| {
                let t = std::f64::consts::PI * i as f64 / 20.0;
                p(3.0 * t.cos(), 3.0 * t.sin())
            })
            .collect();
        match fit_chain(&arc, 1e-9) {
            Some(ViewGeometry::Arc {
                radius,
                start_angle,
                end_angle,
                ..
            }) => {
                assert!((radius - 3.0).abs() < 1e-9);
                assert!(start_angle.abs() < 1e-9);
                assert!((end_angle - std::f64::consts::PI).abs() < 1e-9);
            }
            other => panic!("expected an arc, got {other:?}"),
        }
        // The same arc walked clockwise becomes the same counter-clockwise arc.
        let rev: Vec<Point2> = arc.iter().rev().copied().collect();
        match fit_chain(&rev, 1e-9) {
            Some(ViewGeometry::Arc { start_angle, .. }) => assert!(start_angle.abs() < 1e-9),
            other => panic!("expected an arc, got {other:?}"),
        }
        let circle: Vec<Point2> = (0..=32)
            .map(|i| {
                let t = TAU * i as f64 / 32.0;
                p(1.0 + t.cos(), t.sin())
            })
            .collect();
        assert!(matches!(
            fit_chain(&circle, 1e-9),
            Some(ViewGeometry::Circle { .. })
        ));
        let wiggle = vec![
            p(0.0, 0.0),
            p(1.0, 1.0),
            p(2.0, 0.0),
            p(3.0, 1.0),
            p(4.0, -3.0),
        ];
        assert!(matches!(
            fit_chain(&wiggle, 1e-6),
            Some(ViewGeometry::Spline { .. })
        ));
        // A chain that runs out and back along one line spans its extreme points.
        let back = vec![p(0.0, 0.0), p(2.0, 0.0), p(1.0, 0.0)];
        match fit_chain(&back, 1e-9) {
            Some(ViewGeometry::Line { start, end }) => {
                assert_eq!(start, p(0.0, 0.0));
                assert_eq!(end, p(2.0, 0.0));
            }
            other => panic!("expected a line, got {other:?}"),
        }
    }

    #[test]
    fn sweep_test_wraps() {
        assert!(angle_in_sweep(0.1, -0.5, 0.5));
        assert!(angle_in_sweep(-0.1 + TAU, -0.5, 0.5));
        assert!(!angle_in_sweep(1.0, -0.5, 0.5));
        assert!(angle_in_sweep(3.0, 0.0, TAU));
    }

    #[test]
    fn parameters_round_trip() {
        let arc = ViewGeometry::Arc {
            center: Point2::new(1.0, 1.0),
            radius: 2.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let p = arc.point_at(0.5).unwrap();
        assert!((p - Point2::new(1.0, 3.0)).length() < 1e-12);
        assert!((arc.nearest_parameter(Point2::new(1.0, 10.0)) - 0.5).abs() < 1e-6);
        let line = ViewGeometry::Line {
            start: Point2::new(0.0, 0.0),
            end: Point2::new(10.0, 0.0),
        };
        assert!((line.nearest_parameter(Point2::new(2.5, 3.0)) - 0.25).abs() < 1e-6);
        let chain = ViewGeometry::Polyline {
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 0.0),
                Point2::new(1.0, 1.0),
            ],
        };
        assert_eq!(chain.point_at(0.75).unwrap(), Point2::new(1.0, 0.5));
    }

    #[test]
    fn a_piece_starts_and_ends_on_the_curve_at_its_cuts() {
        let n = PlaneNurbs {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.3, 0.7, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::ORIGIN,
                Point2::new(1.0, 2.0),
                Point2::new(3.0, 3.0),
                Point2::new(4.0, 1.0),
                Point2::new(6.0, 0.0),
                Point2::new(7.0, 2.0),
                Point2::new(9.0, 1.0),
            ],
            weights: vec![1.0, 0.8, 1.2, 1.0, 0.9, 1.1, 1.0],
            periodic: false,
            entity: None,
        };
        let c = n.curve().unwrap();
        let at = |c: &cw_geom::NurbsCurve2, t: f64| {
            let q = c.eval_at(t, 0)[0];
            Point2::new(q[0], q[1])
        };
        for (lo, hi) in [(1e-12, 1.0), (0.3, 0.7), (0.05, 0.3 - 1e-13), (0.2, 0.95)] {
            let part = n.piece(lo, hi).unwrap();
            let pc = part.curve().unwrap();
            assert_eq!(part.knots[0], lo);
            assert_eq!(*part.knots.last().unwrap(), hi);
            for t in [lo, 0.5 * (lo + hi), hi] {
                assert!(at(&pc, t).distance_to(at(&c, t)) < 1e-9, "{lo} {hi} {t}");
            }
        }
    }
}

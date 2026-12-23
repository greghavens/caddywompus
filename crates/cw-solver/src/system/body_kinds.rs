//! What the system knows of its bodies and constraints in the terms the quick redundancy
//! checks and the side walk of the minimum-movement solve use: each constraint's type
//! code, mode and order of precedence, the geometry it places on each of its bodies, and
//! each body's geometry kind.
//!
//! **Geometry kinds.** [`ConstraintSystem::initialize`] gives every body that has none yet
//! a kind, from the geometry the constraints place on it, tried in this order:
//! - a *point* body: at least one constraint, active or not, places geometry on it, and
//!   all of that geometry is points at one position (within the linear tolerance);
//! - a *line* body: walking its active constraints in order, the first line is the
//!   reference, every later line is colinear with it, every other geometry is a vector
//!   parallel to the first vector, and when there are both the first vector is parallel
//!   to the line (no line at all is not a line body). A signed point-line distance places
//!   its line as given, not shifted by the distance;
//! - a *circle* body: walking its active constraints in order, the first circle sets the
//!   centre; a later circle with another centre, a point after the first circle that is
//!   not on the centre, or any other geometry ends the walk without a circle. A body
//!   whose radius is variable is a circle body whatever the walk found;
//! - otherwise the body keeps no kind.
//!
//! A kind once given stays: later calls only look at bodies without one.
//!
//! **Order of precedence.** A body's constraints are listed in ascending order of
//! precedence (2 for angles between vectors, 3 for point coincidences, 6 for signed
//! point-line distances, 10 for points on curves and circle distances, 14 for every
//! other constraint); constraints of equal precedence follow the order in which they
//! first joined their pair of bodies, then their creation order.

use std::collections::BTreeMap;

use super::ConstraintSystem;
use crate::constraints::DistanceMode;
use crate::constraints::{Constraint2D, Local};
use crate::geom::V2;

/// The geometry kind of a body (see the module notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    /// No kind (yet).
    None,
    /// Every geometry on it is a point at one position.
    Point,
    /// Colinear lines and vectors along them.
    Line,
    /// Circles about one centre, and points on that centre.
    Circle,
}

/// One geometry a constraint places on a body, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Geo {
    Point(V2<f64>),
    /// A point of the line and its direction.
    Line(V2<f64>, V2<f64>),
    Vector(V2<f64>),
    /// The centre.
    Circle(V2<f64>),
    Other,
}

/// Type codes of the constraint families the quick checks look at.
pub(super) mod code {
    pub const ANGLE: u16 = 0x48;
    pub const COINCIDENT: u16 = 0x4a;
    pub const POINT_ON_CIRCLE: u16 = 0x4c;
    pub const POINT_POINT: u16 = 0x4e;
    pub const SIGNED_POINT_LINE: u16 = 0x50;
    pub const POINT_LINE: u16 = 0x51;
    pub const LINE_LINE: u16 = 0x52;
    pub const SYMMETRIC_POINTS: u16 = 0x53;
    pub const TANGENT_LINE_CIRCLE: u16 = 0x56;
    pub const SYMMETRIC_CIRCLES: u16 = 0x5d;
    pub const POINT_ON_CURVE: u16 = 0x60;
    pub const SIGNED_POINT_POINT: u16 = 0x67;
    pub const SIGNED_LINE_LINE: u16 = 0x68;
    pub const CIRCLE_DISTANCE: u16 = 0x69;
    pub const EQUAL_RADII: u16 = 0x70;
    pub const POINT_ON_BSPLINE: u16 = 0x80;
}

/// The type code of a constraint; `None` for families no quick check names.
pub(super) fn type_code(c: &Constraint2D) -> Option<u16> {
    use Constraint2D as C;
    Some(match c {
        C::PointPointDistance { signed: true, .. } => code::SIGNED_POINT_POINT,
        C::PointPointDistance { .. }
        | C::PointPointLimit { .. }
        | C::PointPointVarDistance { .. } => code::POINT_POINT,
        C::PointLineDistance { .. }
        | C::PointOnLine { .. }
        | C::PointLineLimit { .. }
        | C::PointLineVarDistance { .. } => code::POINT_LINE,
        C::SignedPointLineDistance { .. }
        | C::SignedPointLineLimit { .. }
        | C::SignedPointLineVarDistance { .. } => code::SIGNED_POINT_LINE,
        C::LineLineDistance { .. } => code::LINE_LINE,
        C::SignedLineLineDistance { .. } => code::SIGNED_LINE_LINE,
        C::DirectionAngle { .. }
        | C::Parallel { .. }
        | C::Perpendicular { .. }
        | C::AngleLimit { .. } => code::ANGLE,
        C::CoincidentPoints { .. } => code::COINCIDENT,
        C::PointOnCircle { .. } => code::POINT_ON_CIRCLE,
        C::TangentLineCircle { .. } => code::TANGENT_LINE_CIRCLE,
        C::MirroredPoints { .. } => code::SYMMETRIC_POINTS,
        C::SymmetricCircles { .. } => code::SYMMETRIC_CIRCLES,
        C::PointOnCurve { .. } => code::POINT_ON_CURVE,
        C::PointOnBSpline { .. } => code::POINT_ON_BSPLINE,
        C::CircleDistance { .. } | C::CircleVarDistance { .. } => code::CIRCLE_DISTANCE,
        C::EqualRadii { .. } => code::EQUAL_RADII,
        _ => return None,
    })
}

/// The order of precedence of a constraint (see the module notes).
fn precedence(c: &Constraint2D) -> u8 {
    match type_code(c) {
        Some(code::ANGLE) => 2,
        Some(code::COINCIDENT) => 3,
        Some(code::SIGNED_POINT_LINE) => 6,
        Some(code::POINT_ON_CURVE | code::POINT_ON_BSPLINE | code::CIRCLE_DISTANCE) => 10,
        _ => 14,
    }
}

impl ConstraintSystem {
    /// Gives every body without a geometry kind its kind (see the module notes).
    pub fn initialize(&mut self) {
        for b in 0..self.bodies.len() {
            if self
                .body_kinds
                .get(&b)
                .is_some_and(|k| *k != BodyKind::None)
            {
                continue;
            }
            let kind = if self.is_point_body(b) {
                BodyKind::Point
            } else if self.is_line_body(b) {
                BodyKind::Line
            } else if self.is_circle_body(b) {
                BodyKind::Circle
            } else {
                BodyKind::None
            };
            self.body_kinds.insert(b, kind);
        }
    }

    /// The geometry kind [`Self::initialize`] gave `body`.
    #[must_use]
    pub fn body_kind(&self, body: usize) -> BodyKind {
        self.body_kinds
            .get(&body)
            .copied()
            .unwrap_or(BodyKind::None)
    }

    /// The mode of constraint `id`: 0 for an equality, non-zero for a bound.
    pub(super) fn constraint_mode(&self, id: usize, c: &Constraint2D) -> u8 {
        use Constraint2D as C;
        match c {
            C::PointPointLimit { .. }
            | C::PointLineLimit { .. }
            | C::SignedPointLineLimit { .. }
            | C::AngleLimit { .. } => 1,
            C::TangentLineCircle { mode, .. } => *mode,
            _ => match self.distance_mode(id) {
                DistanceMode::Equal => 0,
                DistanceMode::AtMost => 1,
                DistanceMode::AtLeast => 2,
            },
        }
    }

    /// Whether a dimension variable drives constraint `id`.
    pub(super) fn driven_by_variable(&self, id: usize, c: &Constraint2D) -> bool {
        use Constraint2D as C;
        self.dimension_variable(id).is_some()
            || matches!(
                c,
                C::PointPointVarDistance { .. }
                    | C::PointLineVarDistance { .. }
                    | C::SignedPointLineVarDistance { .. }
                    | C::CircleVarDistance { .. }
                    | C::OffsetCirclesVar { .. }
            )
    }

    /// The value of constraint `id` (0 when it carries none).
    pub(super) fn value_or_zero(&self, id: usize) -> f64 {
        self.value(id).unwrap_or(0.0)
    }

    /// The geometry constraint `c` places on each of its bodies, in its own order.
    pub(super) fn geometries(&self, c: &Constraint2D) -> Vec<(usize, Geo)> {
        use Constraint2D as C;
        let pt = |b: usize, l: &Local| (b, Geo::Point(self.world_point(b, *l)));
        let line = |b: usize, l1: &Local, l2: &Local| {
            let p = self.world_point(b, *l1);
            (b, Geo::Line(p, self.world_point(b, *l2).minus(p)))
        };
        let vector = |b: usize, d: &Local| {
            let o = self.world_point(b, Local::pt(0.0, 0.0));
            (
                b,
                Geo::Vector(self.world_point(b, Local::pt(d.x, d.y)).minus(o)),
            )
        };
        let circle = |b: usize| (b, Geo::Circle(self.world_point(b, Local::pt(0.0, 0.0))));
        let pair = c.geom();
        let (Some(a), Some(b)) = (pair.body_a, pair.body_b) else {
            return c.bodies().into_iter().map(|b| (b, Geo::Other)).collect();
        };
        match c {
            C::PointPointDistance { local1, local2, .. }
            | C::PointPointLimit { local1, local2, .. }
            | C::PointPointVarDistance { local1, local2, .. }
            | C::CoincidentPoints { local1, local2, .. }
            | C::RadiusDistance { local1, local2, .. } => vec![pt(a, local1), pt(b, local2)],
            C::PointLineDistance {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                ..
            }
            | C::PointLineLimit {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                ..
            }
            | C::PointLineVarDistance {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                ..
            } => vec![pt(*point_body, point), line(*line1_body, line1, line2)],
            C::PointOnLine {
                point,
                line1,
                line2,
                ..
            }
            | C::SignedPointLineDistance {
                point,
                line1,
                line2,
                ..
            }
            | C::SignedPointLineRadius {
                point,
                line1,
                line2,
                ..
            }
            | C::SignedPointLineLimit {
                point,
                line1,
                line2,
                ..
            }
            | C::SignedPointLineVarDistance {
                point,
                line1,
                line2,
                ..
            } => vec![pt(a, point), line(b, line1, line2)],
            C::LineLineDistance { a1, a2, b1, b2, .. }
            | C::SignedLineLineDistance { a1, a2, b1, b2, .. } => {
                vec![line(a, a1, a2), line(b, b1, b2)]
            }
            C::DirectionAngle { dir1, dir2, .. }
            | C::Parallel { dir1, dir2, .. }
            | C::Perpendicular { dir1, dir2, .. } => vec![vector(a, dir1), vector(b, dir2)],
            C::AngleLimit { v1, v2, .. } => vec![vector(a, v1), vector(b, v2)],
            C::CircleDistance { .. }
            | C::SignedCircleDistance { .. }
            | C::OffsetCircles { .. }
            | C::OffsetCirclesVar { .. }
            | C::CircleVarDistance { .. }
            | C::EqualRadii { .. }
            | C::TangentCircles { .. } => vec![circle(a), circle(b)],
            C::PointOnCircle { point, .. } => vec![pt(a, point), circle(b)],
            C::TangentLineCircle {
                line1,
                line2,
                tangent_point,
                ..
            } => {
                let mut out = vec![line(a, line1, line2), circle(b)];
                if let Some((tb, tl)) = tangent_point {
                    out.push(pt(*tb, tl));
                }
                out
            }
            C::MirroredPoints {
                local1,
                local2,
                line1,
                line1_body,
                line2,
                ..
            } => vec![
                pt(a, local1),
                pt(b, local2),
                line(*line1_body, line1, line2),
            ],
            C::SymmetricCircles {
                line1,
                line2,
                line_body,
                ..
            } => vec![circle(a), circle(b), line(*line_body, line1, line2)],
            _ => c.bodies().into_iter().map(|b| (b, Geo::Other)).collect(),
        }
    }

    /// The geometry constraint `c` places on `body`: the first of its geometries on it.
    pub(super) fn geometry_on(&self, c: &Constraint2D, body: usize) -> Geo {
        self.geometries(c)
            .into_iter()
            .find(|(b, _)| *b == body)
            .map_or(Geo::Other, |(_, g)| g)
    }

    /// The other body of constraint `c` seen from `body`: its other body of the pair (for
    /// a constraint on more bodies, the first one that is not `body`).
    pub(super) fn other_body(c: &Constraint2D, body: usize) -> Option<usize> {
        c.bodies().into_iter().find(|&b| b != body)
    }

    /// The constraints on `body` (only those to `other` when given; only active ones when
    /// `active_only`), in order of precedence (see the module notes).
    pub(super) fn body_constraints(
        &self,
        body: usize,
        other: Option<usize>,
        active_only: bool,
    ) -> Vec<usize> {
        // The first constraint to join `body` to each other body orders the pairs.
        let mut pair_order: BTreeMap<usize, usize> = BTreeMap::new();
        for (h, c) in &self.constraints {
            let bs = c.bodies();
            if !bs.contains(&body) {
                continue;
            }
            if let Some(o) = Self::other_body(c, body) {
                pair_order.entry(o).or_insert(h.id);
            }
        }
        let mut out: Vec<(u8, usize, usize)> = Vec::new();
        for (h, c) in &self.constraints {
            if active_only && !h.active {
                continue;
            }
            if !c.bodies().contains(&body) {
                continue;
            }
            let o = Self::other_body(c, body);
            if other.is_some() && o != other {
                continue;
            }
            let first = o.and_then(|o| pair_order.get(&o).copied()).unwrap_or(h.id);
            out.push((precedence(c), first, h.id));
        }
        out.sort_unstable();
        out.into_iter().map(|(_, _, id)| id).collect()
    }

    /// Whether every geometry the constraints place on `body` is a point at one position.
    pub(super) fn is_point_body(&self, body: usize) -> bool {
        let tol = self.linear_tolerance();
        let mut first: Option<V2<f64>> = None;
        for (_, c) in &self.constraints {
            if !c.bodies().contains(&body) {
                continue;
            }
            let Geo::Point(p) = self.geometry_on(c, body) else {
                return false;
            };
            match first {
                None => first = Some(p),
                Some(q) if !same_point(p, q, tol) => return false,
                Some(_) => {}
            }
        }
        first.is_some()
    }

    /// The line-kind test of the module notes.
    fn is_line_body(&self, body: usize) -> bool {
        let lin = self.linear_tolerance();
        let ang = self.angular_tolerance();
        let mut first_line: Option<(V2<f64>, V2<f64>)> = None;
        let mut first_vector: Option<V2<f64>> = None;
        for id in self.body_constraints(body, None, true) {
            let Some(c) = self.constraint(id) else {
                continue;
            };
            match self.geometry_on(c, body) {
                Geo::Line(p, d) => match first_line {
                    None => first_line = Some((p, d)),
                    Some((p0, d0)) => {
                        if !colinear((p, d), (p0, d0), lin, ang) {
                            return false;
                        }
                    }
                },
                Geo::Vector(v) => match first_vector {
                    None => first_vector = Some(v),
                    Some(v0) => {
                        if !parallel(v0, v, ang) {
                            return false;
                        }
                    }
                },
                _ => return false,
            }
        }
        match (first_line, first_vector) {
            (None, _) => false,
            (Some(_), None) => true,
            (Some((_, d)), Some(v)) => parallel(v, d, ang),
        }
    }

    /// The circle-kind test of the module notes.
    fn is_circle_body(&self, body: usize) -> bool {
        let tol = self.linear_tolerance();
        let mut centre: Option<V2<f64>> = None;
        let mut found = true;
        for id in self.body_constraints(body, None, true) {
            let Some(c) = self.constraint(id) else {
                continue;
            };
            match self.geometry_on(c, body) {
                Geo::Circle(m) => match centre {
                    None => centre = Some(m),
                    Some(m0) if !same_point(m, m0, tol) => {
                        found = false;
                        break;
                    }
                    Some(_) => {}
                },
                Geo::Point(p) => {
                    if let Some(m0) = centre
                        && !same_point(p, m0, tol)
                    {
                        found = false;
                        break;
                    }
                }
                _ => {
                    found = false;
                    break;
                }
            }
        }
        (found && centre.is_some()) || self.radius_variable.get(body).copied().unwrap_or(false)
    }
}

/// Two points within the linear tolerance of each other.
pub(super) fn same_point(p: V2<f64>, q: V2<f64>, tol: f64) -> bool {
    let d = p.minus(q);
    d.x * d.x + d.y * d.y <= tol * tol
}

/// Two vectors whose unit vectors (the second turned to agree with the first) are within
/// the angular tolerance of each other.
pub(super) fn parallel(a: V2<f64>, b: V2<f64>, tol: f64) -> bool {
    let unit = |v: V2<f64>| {
        let l = v.len();
        if l == 0.0 {
            V2::new(0.0, 0.0)
        } else {
            v.scale(1.0 / l)
        }
    };
    let ua = unit(a);
    let mut ub = unit(b);
    if ub.dot(ua) < 0.0 {
        ub = ub.scale(-1.0);
    }
    ua.minus(ub).len() <= tol
}

/// Whether point `p` lies within `tol` of the line through `on` along `d`.
pub(super) fn on_line(p: V2<f64>, on: V2<f64>, d: V2<f64>, tol: f64) -> bool {
    let l2 = d.dot(d);
    let foot = if l2 == 0.0 {
        on
    } else {
        on.plus(d.scale(p.minus(on).dot(d) / l2))
    };
    same_point(foot, p, tol)
}

/// Two parallel lines, the first one's point on the second.
pub(super) fn colinear(a: (V2<f64>, V2<f64>), b: (V2<f64>, V2<f64>), lin: f64, ang: f64) -> bool {
    parallel(a.1, b.1, ang) && on_line(a.0, b.0, b.1, lin)
}

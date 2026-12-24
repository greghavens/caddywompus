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
//! A kind once given stays: later calls only look at bodies without one. The freedom
//! analysis of a system whose bodies never had their kinds given gives them (without
//! building the constraints first), once: a body added after that has no kind until the
//! next [`ConstraintSystem::initialize`].
//!
//! **Order of precedence.** A body's constraints are listed in ascending order of
//! precedence (see [`super::edges`]).

use super::ConstraintSystem;
use super::edges::Links;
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
    pub const POINT_ON_LINE: u16 = 0x49;
    pub const LINES_COINCIDENT: u16 = 0x4b;
    pub const GEAR: u16 = 0x5f;
    pub const EQUAL_POINT_LINE: u16 = 0x4f;
    pub const SYMMETRIC_DIRECTIONS: u16 = 0x54;
    pub const SYMMETRIC_LINES: u16 = 0x55;
    pub const TANGENT_CIRCLES: u16 = 0x57;
    pub const POINT_ON_ELLIPSE: u16 = 0x58;
    pub const TANGENT_LINE_ELLIPSE: u16 = 0x59;
    pub const EQUAL_ELLIPSES: u16 = 0x5a;
    pub const TANGENT_ELLIPSES: u16 = 0x5b;
    pub const TANGENT_CIRCLE_ELLIPSE: u16 = 0x5c;
    pub const SYMMETRIC_ELLIPSES: u16 = 0x5e;
    pub const TANGENT_LINE_CURVE: u16 = 0x62;
    pub const TANGENT_CIRCLE_CURVE: u16 = 0x63;
    pub const TANGENT_CURVES: u16 = 0x64;
    pub const OFFSET_CIRCLES: u16 = 0x6a;
    pub const SIGNED_CIRCLE_DISTANCE: u16 = 0x6c;
    pub const POINT_ON_POLYLINE: u16 = 0x6f;
    pub const TANGENT_LINE_BSPLINE: u16 = 0x76;
    pub const TANGENT_ELLIPSE_CURVE: u16 = 0x8a;
    pub const PERPENDICULAR_LINE_CURVE: u16 = 0x94;
    pub const PERPENDICULAR_LINE_ELLIPSE: u16 = 0x95;
    pub const PERPENDICULAR_LINE_BSPLINE: u16 = 0x97;
}

/// The family of a constraint the system holds as a piece of a compound (or a child of a
/// group): its own family, except a point held on a line, which is the family of a point
/// on a line rather than of a point-line distance.
pub(super) fn piece_code(c: &Constraint2D) -> Option<u16> {
    match c {
        Constraint2D::PointOnLine { .. } => Some(code::POINT_ON_LINE),
        _ => type_code(c),
    }
}

/// The type code of a constraint; `None` for families no quick check names.
pub(super) fn type_code(c: &Constraint2D) -> Option<u16> {
    use Constraint2D as C;
    Some(match c {
        C::PointPointDistance { signed: true, .. } => code::SIGNED_POINT_POINT,
        C::PointPointDistance { .. }
        | C::PointPointLimit { .. }
        | C::PointPointVarDistance { .. } => code::POINT_POINT,
        C::PointOnLine { .. } => code::POINT_ON_LINE,
        C::PointLineDistance { .. } | C::PointLineLimit { .. } | C::PointLineVarDistance { .. } => {
            code::POINT_LINE
        }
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
        C::SignedPointLineRadius { .. } => code::SIGNED_POINT_LINE,
        C::SignedCircleDistance { .. } => code::SIGNED_CIRCLE_DISTANCE,
        C::OffsetCircles { .. } | C::OffsetCirclesVar { .. } => code::OFFSET_CIRCLES,
        C::TangentCircles { .. } => code::TANGENT_CIRCLES,
        C::SymmetricEllipses { .. } => code::SYMMETRIC_ELLIPSES,
        C::SymmetricDirections { .. } => code::SYMMETRIC_DIRECTIONS,
        C::SymmetricLines { .. } => code::SYMMETRIC_LINES,
        C::PointOnEllipse { .. } => code::POINT_ON_ELLIPSE,
        C::PointOnPolyline { .. } => code::POINT_ON_POLYLINE,
        C::PerpendicularLineEllipse { .. } => code::PERPENDICULAR_LINE_ELLIPSE,
        C::TangentLineEllipse { .. } => code::TANGENT_LINE_ELLIPSE,
        C::TangentCircleEllipse { .. } => code::TANGENT_CIRCLE_ELLIPSE,
        C::EqualEllipses { .. } => code::EQUAL_ELLIPSES,
        C::TangentEllipses { .. } => code::TANGENT_ELLIPSES,
        C::TangentCurves { .. } => code::TANGENT_CURVES,
        C::TangentCircleCurve { .. } => code::TANGENT_CIRCLE_CURVE,
        C::TangentEllipseCurve { .. } => code::TANGENT_ELLIPSE_CURVE,
        C::PerpendicularLineBSpline { .. } => code::PERPENDICULAR_LINE_BSPLINE,
        C::TangentLineBSpline { .. } => code::TANGENT_LINE_BSPLINE,
        C::PerpendicularLineCurve { .. } => code::PERPENDICULAR_LINE_CURVE,
        C::TangentLineCurve { .. } => code::TANGENT_LINE_CURVE,
        C::EqualPointLineDistances { .. } => code::EQUAL_POINT_LINE,
        C::RadiusDistance { .. } | C::PatternSlot { .. } | C::PatternGridSlot { .. } => {
            return None;
        }
    })
}

impl ConstraintSystem {
    /// Builds every constraint (see [`Self::build_all`]), then gives every body, user or
    /// helper, that has no geometry kind yet its kind (see the module notes).
    pub fn initialize(&mut self) {
        self.build_all();
        self.assign_kinds();
    }

    /// Gives every body without a geometry kind its kind, in body order: user bodies,
    /// then helpers.
    pub(super) fn assign_kinds(&mut self) {
        self.kinds_given = true;
        let links = self.links();
        let n = self.bodies.len();
        for b in 0..n + self.helpers.len() {
            if self.body_kind(b) != BodyKind::None {
                continue;
            }
            let kind = if self.point_body_in(&links, b) {
                BodyKind::Point
            } else if self.line_body_in(&links, b) {
                BodyKind::Line
            } else if self.circle_body_in(&links, b) {
                BodyKind::Circle
            } else {
                BodyKind::None
            };
            if b < n {
                self.body_kinds.insert(b, kind);
            } else {
                self.helpers[b - n].kind = kind;
            }
        }
    }

    /// Gives the bodies their kinds, without building anything first, unless kinds were
    /// given already (by [`Self::initialize`] or an earlier call): the freedom analysis
    /// does this on a system never initialized.
    pub(super) fn ensure_kinds(&mut self) {
        if !self.kinds_given {
            self.assign_kinds();
        }
    }

    /// The geometry kind [`Self::initialize`] gave `body` (a user body, or a helper at
    /// its global index).
    #[must_use]
    pub fn body_kind(&self, body: usize) -> BodyKind {
        let n = self.bodies.len();
        if body >= n {
            return self
                .helpers
                .get(body - n)
                .map_or(BodyKind::None, |h| h.kind);
        }
        self.body_kinds
            .get(&body)
            .copied()
            .unwrap_or(BodyKind::None)
    }

    /// The reference kind and value of an angle between directions: kind 0 a directed
    /// angle, 2 an angle of either sense (parallel at a multiple of π), 3 a directed
    /// angle given as such.
    pub(super) fn angle_kind_value(&self, c: &Constraint2D) -> Option<(u8, f64)> {
        use Constraint2D as C;
        match c {
            C::DirectionAngle { value, .. } => Some((3, *value)),
            C::Parallel { .. } => Some((2, 0.0)),
            C::Perpendicular { .. } => Some((2, std::f64::consts::FRAC_PI_2)),
            C::AngleLimit {
                upper,
                lower_bound,
                upper_bound,
                ..
            } => Some((2, if *upper { *upper_bound } else { *lower_bound })),
            _ => None,
        }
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
            C::EqualPointLineDistances {
                point1,
                point1_body,
                line1a,
                line1b,
                line1_body,
                point2,
                point2_body,
                ..
            } => vec![
                pt(*point1_body, point1),
                line(*line1_body, line1a, line1b),
                pt(*point2_body, point2),
            ],
            _ => c.bodies().into_iter().map(|b| (b, Geo::Other)).collect(),
        }
    }

    /// The geometry constraint `c` places on `body`: its first geometry when that is on
    /// `body`, else its second when that is; a third geometry never counts.
    pub(super) fn geometry_on(&self, c: &Constraint2D, body: usize) -> Geo {
        self.geometries(c)
            .into_iter()
            .take(2)
            .find(|(b, _)| *b == body)
            .map_or(Geo::Other, |(_, g)| g)
    }

    /// The other body of constraint `c` seen from `body`: its other body of the pair (for
    /// a constraint on more bodies, the first one that is not `body`).
    pub(super) fn other_body(c: &Constraint2D, body: usize) -> Option<usize> {
        c.bodies().into_iter().find(|&b| b != body)
    }

    /// The system constraints on `body`'s edges (only those to `other` when given; only
    /// active ones when `active_only`), pieces and group children left out, in order of
    /// precedence (see [`super::edges`]).
    pub(super) fn body_constraints(
        &self,
        body: usize,
        other: Option<usize>,
        active_only: bool,
    ) -> Vec<usize> {
        let links = self.links();
        self.body_constraints_in(&links, body, other, active_only)
    }

    /// [`Self::body_constraints`] over the edges of `links`.
    pub(super) fn body_constraints_in(
        &self,
        links: &Links,
        body: usize,
        other: Option<usize>,
        active_only: bool,
    ) -> Vec<usize> {
        Self::listed(links, body, other, active_only, false, |id| {
            self.is_active(id)
        })
        .into_iter()
        .filter_map(|k| links.all[k].owner)
        .collect()
    }

    /// Whether system constraint `id` is active.
    pub(super) fn is_active(&self, id: usize) -> bool {
        self.constraints
            .iter()
            .find(|(h, _)| h.id == id)
            .is_some_and(|(h, _)| h.active)
    }

    /// The point-kind test of the module notes.
    pub(super) fn is_point_body(&self, body: usize) -> bool {
        let links = self.links();
        self.point_body_in(&links, body)
    }

    fn point_body_in(&self, links: &Links, body: usize) -> bool {
        // A body carrying a geometry of its own (a variable circle) is never a point.
        if self.is_radius_variable(body) {
            return false;
        }
        let tol = self.linear_tolerance();
        let mut first: Option<V2<f64>> = None;
        for k in Self::listed(links, body, None, false, true, |_| true) {
            let Geo::Point(p) = self.geometry_on(&links.all[k].c, body) else {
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
    fn line_body_in(&self, links: &Links, body: usize) -> bool {
        let lin = self.linear_tolerance();
        let ang = self.angular_tolerance();
        let mut first_line: Option<(V2<f64>, V2<f64>)> = None;
        let mut first_vector: Option<V2<f64>> = None;
        for id in self.body_constraints_in(links, body, None, true) {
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
    fn circle_body_in(&self, links: &Links, body: usize) -> bool {
        let tol = self.linear_tolerance();
        let mut centre: Option<V2<f64>> = None;
        let mut found = true;
        for id in self.body_constraints_in(links, body, None, true) {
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
        // A body whose own geometry is a circle (a variable circle) is one whatever the
        // walk found.
        (found && centre.is_some()) || self.is_radius_variable(body)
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

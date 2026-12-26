//! The 2D constraint set: each constraint is one or more
//! residual equations over the system variables, with the residual evaluated from the current
//! body poses. The equations are written over the [`Real`] scalar, so the system takes their
//! exact derivatives for the Jacobian by evaluating them over dual numbers.
//!
//! Constraints modelled: point-point distance (unsigned and signed), point-line distance,
//! the angle between two directions, equal radii, coincident points, perpendicular and
//! parallel lines, tangent circles (external and internal), a point on a line, and two points
//! mirrored about a line. The remaining 2D creators (gear, patterns, curvature continuity,
//! offset, variable curves) and the whole 3D set need the BRep/external-geometry handles
//! this crate does not model yet.
//!
//! Each constraint has two evaluations over the same zero set: the residual rows
//! ([`Constraint2D::residuals`]) the met test reads, and the equation rows
//! ([`Constraint2D::equations`]) the numeric solver drives to zero, which stay smooth where
//! a residual has a kink.

use crate::angle::{AngleMode, AngleSpec, AngleType};
use crate::geom::V2;
use crate::real::Real;
use crate::rigid::RigidBody;
use crate::system::SolverError;

/// A body pose as the solver holds it: the 2×2 rotation part `[[a00, a01], [a10, a11]]`
/// (a rotation times the length of the rotation unknowns, which the solve keeps at one
/// through a normalisation row but never re-orthonormalises) and the translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose<R> {
    pub a00: R,
    pub a01: R,
    pub a10: R,
    pub a11: R,
    pub tx: R,
    pub ty: R,
}

impl Pose<f64> {
    /// A global point in the body's local frame (the inverse of [`Self::point`]).
    #[must_use]
    pub fn inverse_point(&self, w: V2<f64>) -> V2<f64> {
        let det = self.a00 * self.a11 - self.a01 * self.a10;
        let (dx, dy) = (w.x - self.tx, w.y - self.ty);
        V2::new(
            (self.a11 * dx - self.a01 * dy) / det,
            (self.a00 * dy - self.a10 * dx) / det,
        )
    }
}

impl<R: Real> Pose<R> {
    /// The plain values of the pose.
    #[must_use]
    pub fn val(&self) -> Pose<f64> {
        Pose {
            a00: self.a00.v(),
            a01: self.a01.v(),
            a10: self.a10.v(),
            a11: self.a11.v(),
            tx: self.tx.v(),
            ty: self.ty.v(),
        }
    }

    /// The pose of rotation unknowns `(p0, p1)` (`p0 = cos θ`, `p1 = −sin θ` for a unit
    /// rotation by θ) and translation `(tx, ty)`.
    #[must_use]
    pub fn from_unknowns(p0: R, p1: R, tx: R, ty: R) -> Self {
        Self {
            a00: p0,
            a01: p1,
            a10: -p1,
            a11: p0,
            tx,
            ty,
        }
    }

    /// The pose of a body at `(x, y)` turned by `angle`, with rotation length `norm`.
    #[must_use]
    pub fn from_angle(x: f64, y: f64, angle: f64, norm: f64) -> Self {
        Self::from_unknowns(
            R::c(norm * angle.cos()),
            R::c(-norm * angle.sin()),
            R::c(x),
            R::c(y),
        )
    }

    /// A body-local point in global coordinates.
    #[must_use]
    pub fn point(&self, l: Local) -> V2<R> {
        V2::new(
            self.a00 * l.x + self.a01 * l.y + self.tx,
            self.a10 * l.x + self.a11 * l.y + self.ty,
        )
    }

    /// A body-local point given over the scalar type in global coordinates.
    #[must_use]
    pub fn point_r(&self, l: V2<R>) -> V2<R> {
        V2::new(
            self.a00 * l.x + self.a01 * l.y + self.tx,
            self.a10 * l.x + self.a11 * l.y + self.ty,
        )
    }

    /// A body-local direction in global coordinates, normalised to unit length (a zero
    /// direction stays zero).
    #[must_use]
    pub fn dir(&self, l: Local) -> V2<R> {
        V2::new(
            self.a00 * l.x + self.a01 * l.y,
            self.a10 * l.x + self.a11 * l.y,
        )
        .unit()
    }

    /// The body origin in global coordinates.
    #[must_use]
    pub fn origin(&self) -> V2<R> {
        V2::new(self.tx, self.ty)
    }
}

/// What a constraint is evaluated against: the body poses and the circle radii, over a
/// [`Real`] scalar.
pub trait Ctx<R: Real> {
    /// The pose of `body`.
    fn pose(&self, body: usize) -> Pose<R>;
    /// The radius of the circle carried by `body`.
    fn radius(&self, body: usize) -> R;
    /// The linear tolerance.
    fn lin(&self) -> f64 {
        crate::tol::Tolerances::default().linear_tolerance()
    }
    /// The angular tolerance.
    fn ang(&self) -> f64 {
        crate::tol::Tolerances::default().angular_tolerance()
    }
    /// The auxiliary solve variable `id` (a circle's square-root variable, see
    /// [`Constraint2D::SignedCircleDistance`]). A context without auxiliary variables
    /// reads zero.
    fn aux(&self, _id: usize) -> R {
        R::c(0.0)
    }
    /// The value of dimension variable `id` of the equation system, whose derivative
    /// with respect to that variable reads `slope` (a context without dimension variables
    /// reads zero).
    fn dim(&self, _id: DimVar, _slope: f64) -> R {
        R::c(0.0)
    }
    /// Whether the radius of the circle carried by `body` is a solve variable.
    fn radius_variable(&self, _body: usize) -> bool {
        false
    }
    /// Whether the least-motion solve is running: it leaves the square-root terms out of
    /// the signed circle distance's error.
    fn least_motion(&self) -> bool {
        false
    }
}

/// A pose closure `body -> (x, y, angle, radius)` is a plain-value context.
impl<F: Fn(usize) -> (f64, f64, f64, f64)> Ctx<f64> for F {
    fn pose(&self, body: usize) -> Pose<f64> {
        let (x, y, a, _) = self(body);
        Pose::from_angle(x, y, a, 1.0)
    }
    fn radius(&self, body: usize) -> f64 {
        self(body).3
    }
}

/// A dimension variable: a variable of the host's equation system, or one of the
/// system's own variables (the distances of offsets, which the system creates itself).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum DimVar {
    /// Variable of the host's equation system.
    Host(usize),
    /// Variable of the system's own equation system.
    Own(usize),
}

/// Which bodies a constraint touches (the constraint handle's body pair).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyPair {
    pub body_a: Option<usize>,
    pub body_b: Option<usize>,
}

/// A local offset in a body frame, or a direction (offset ignored for derivatives).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Local {
    pub x: f64,
    pub y: f64,
}

impl Local {
    /// A point offset.
    #[must_use]
    pub fn pt(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// A direction (unit-length normalised at evaluation).
    #[must_use]
    pub fn dir(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

/// How an unsigned point-point or point-line distance compares the measured distance
/// with its value ([`ConstraintSystem::set_distance_mode`]).
///
/// [`ConstraintSystem::set_distance_mode`]: crate::system::ConstraintSystem::set_distance_mode
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum DistanceMode {
    /// The distance equals the magnitude of the value.
    #[default]
    Equal,
    /// The distance is at most the value. An at-most distance of value zero is solved as
    /// an equal distance.
    AtMost,
    /// The distance is at least the value.
    AtLeast,
}

/// The 2D constraint kinds, one per creator family modelled here.
#[derive(Clone, Debug, PartialEq)]
pub enum Constraint2D {
    /// Point-point distance over `(body1, local1, body2, local2, value)`. The unsigned form
    /// compares by absolute value: its residual is `|measured − |value||`, so a negative
    /// target is met at its magnitude. The signed form (`signed`) keeps the sign: `dir` is
    /// a global reference direction (the system refreshes it to the current direction from
    /// point 1 to point 2 before every solve), the distance counts negative when point 2
    /// lies against it, and the residual is `|signed distance − value|` — so a negative
    /// target puts point 2 on the other side of point 1.
    PointPointDistance {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        value: f64,
        signed: bool,
        dir: Local,
    },
    /// Point-line distance over
    /// `(body, local, line_body1, line_local1, line_body2, line_local2, value)`, compared by
    /// absolute value: the residual is `|distance − |value||`.
    PointLineDistance {
        geom: BodyPair,
        point: Local,
        point_body: usize,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
        value: f64,
    },
    /// Signed point-line distance: the point on body a lies on the line `line1 line2` of
    /// body b shifted by `value` along the line's left normal, so the point's signed
    /// distance (positive on the left of `line1 → line2`) equals `value`. One row: the
    /// point-on-line row against the shifted line, `(p − l1) × d̂ + value`.
    SignedPointLineDistance {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
        value: f64,
    },
    /// Signed line-line distance: line `b1 b2` on body b lies on the left of line `a1 a2`
    /// on body a at `value` (negative on the right), the lines parallel. Solved through
    /// pieces (a signed point-line distance and a parallel); its own two residual rows are
    /// the signed point-line row of `b1` against line a and the angle from parallel.
    SignedLineLineDistance {
        geom: BodyPair,
        a1: Local,
        a2: Local,
        b1: Local,
        b2: Local,
        value: f64,
    },
    /// Line-line distance between line `a1 a2` on body a and line `b1 b2` on body b,
    /// compared by absolute value. It is solved through pieces: the two lines parallel and
    /// the distance from `a1` to line b (see the compound build). Its own two residual rows
    /// are that distance minus `|value|` and the lines' angle from parallel (angular).
    LineLineDistance {
        geom: BodyPair,
        a1: Local,
        a2: Local,
        b1: Local,
        b2: Local,
        value: f64,
    },
    /// The angle between vector `dir1` on body a and vector `dir2` on body b, of type `ty`
    /// held in mode `mode` at `value` (see [`crate::angle`]): its residual row is the
    /// class's error measure, its met test the class's own, its equation row the cosine
    /// form [`crate::angle::row_vectors`] picks. `partner` is the value of the paired limit
    /// of a directed band.
    Angle {
        geom: BodyPair,
        dir1: Local,
        dir2: Local,
        ty: AngleType,
        value: f64,
        mode: AngleMode,
        partner: Option<f64>,
    },
    /// Radius difference of two circles, a piece of [`Self::OffsetCircles`]: one row
    /// `r_a − r_b − value` (`r_b − r_a − value` when `swap`), met while its magnitude is
    /// below the linear tolerance. The circles' centres are not constrained.
    CircleDistance {
        geom: BodyPair,
        value: f64,
        swap: bool,
    },
    /// Signed circle distance: `r_a − r_b = value`. Each circle carries a square-root
    /// variable `s` (the auxiliary variables `sqrt`, assigned by the system when the
    /// constraint is added and set to `√|r|` then and after every successful solve). The
    /// equation rows are `r_a − r_b − value` and, for each variable radius, `r − s²` while
    /// the radius is at most the linear tolerance (otherwise the row is zero and `s` is
    /// reset to `√r` before the step), which keeps a shrinking radius from crossing zero.
    /// The one residual row is `|r_a − r_b − value| + |r_a − s_a²| + |r_b − s_b²|`
    /// (a fixed radius uses `s² = |r|`); the least-motion solve leaves the two
    /// square-root terms out.
    SignedCircleDistance {
        geom: BodyPair,
        value: f64,
        sqrt: [usize; 2],
    },
    /// Offset of two circles: concentric, their radii differing by `value` (in the sense
    /// [`Self::CircleDistance`] gives `swap`). Solved through pieces, a circle distance and
    /// the two centres coincident; its own two rows are the circle distance row and the
    /// distance between the centres.
    OffsetCircles {
        geom: BodyPair,
        value: f64,
        swap: bool,
    },
    /// Circle-circle equality — one row, `|r1 − r2|`. Before a solve the system rewires
    /// variable radii so the pair agrees (see
    /// [`ConstraintSystem::set_radius_variable`](crate::system::ConstraintSystem::set_radius_variable));
    /// between two fixed radii the constraint is a pure check. Ellipse-ellipse equality is
    /// not covered: the crate has no ellipse geometry.
    EqualRadii { geom: BodyPair },
    /// Coincidence of a point of body1 with a point of body2 — one residual row, the
    /// distance between the two points (the solver drives both coordinate differences).
    CoincidentPoints {
        geom: BodyPair,
        local1: Local,
        local2: Local,
    },
    /// Tangency of two circles, external (centres `r1 + r2` apart) or internal (`|r1 − r2|`
    /// apart). With fixed radii it is solved through the pieces of that centre distance;
    /// with a variable radius its one row is the centre distance minus the target. A
    /// `gap` beyond the linear tolerance moves each centre half the gap toward the other
    /// (away for a negative gap) from the midpoint of the tangent points: an external
    /// tangency's centres end `r1 + r2 − gap` apart.
    TangentCircles {
        geom: BodyPair,
        internal: bool,
        gap: f64,
    },
    /// Tangency of the line `line1 line2` on body a and the circle carried by body b (centred
    /// on its origin). With a fixed radius it is solved through pieces on a helper stick
    /// (see the compound build); with a variable radius its one row is the distance from
    /// the centre to the line minus the radius. A `gap` beyond the linear tolerance brings
    /// the centre that much closer to the line than the radius (a negative gap farther).
    /// A `tangent_point` (a point on another body) is where the circle touches the line
    /// (without a gap).
    ///
    /// `con_type` picks the construction: 0 the plain tangency; 1 the circle the gap
    /// clear of the line (centre `r + gap` from it); 2 the centre `gap − r` from it;
    /// 4 the plain tangency with the stick always along the line's normal. `mode` makes
    /// the centre's (or stick's) signed distance a bound: 0 equal, 1 at most, 2 at least.
    TangentLineCircle {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        gap: f64,
        tangent_point: Option<(usize, Local)>,
        con_type: u8,
        mode: u8,
    },
    /// A point of body a lies on the circle carried by body b (centred on its origin). With
    /// a fixed radius it is solved through the pieces of the point-centre distance `r`;
    /// with a variable radius its one row is the point-centre distance minus the radius.
    PointOnCircle { geom: BodyPair, point: Local },
    /// The distance between `local1` on body a and `local2` on body b equals the radius of
    /// the circle carried by `radius_body` (one of the two): one row, distance minus
    /// radius. A piece of the variable-radius tangencies.
    RadiusDistance {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        radius_body: usize,
    },
    /// The signed distance (positive on the left of `line1 → line2`) from the point on
    /// body a to the line on body b equals the radius of the circle body a carries: one
    /// row, signed distance minus radius. A piece of the variable-radius line-circle
    /// tangency.
    SignedPointLineRadius {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
    },
    /// One-sided signed point-line distance: with `s` the signed distance (positive on the
    /// left of `line1 → line2`) of the point on body a from the line on body b, minus
    /// `value`, the constraint asks `s ≤ 0` (`at_most`) or `s ≥ 0`. The row is `s` while
    /// the bound is broken and empty otherwise; the residual is the size of the breach.
    SignedPointLineLimit {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
        value: f64,
        at_most: bool,
    },
    /// The one-sided form of an at-most or at-least point-point distance, standing in for
    /// it in the solve: with `d` the distance between the points and `s = d − value`
    /// (the value as given, not its magnitude), the bound asks `s ≤ 0` (`at_most`) or
    /// `s ≥ 0`. The row is `s` while the bound is broken and empty otherwise (also empty
    /// while the points are closer than `1e-9`); the residual is the size of the breach.
    PointPointLimit {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        value: f64,
        at_most: bool,
    },
    /// The one-sided form of an at-most or at-least point-line distance, over the
    /// operands of [`Self::PointLineDistance`]: `d` is the distance of the point from the
    /// line, and the row is empty while `d²` is below `1e-9`. Otherwise as
    /// [`Self::PointPointLimit`].
    PointLineLimit {
        geom: BodyPair,
        point: Local,
        point_body: usize,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
        value: f64,
        at_most: bool,
    },
    /// A point of body1 lies on the line through two points of body2.
    PointOnLine {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
    },
    /// Symmetry: the midpoint of the two points lies on the line and the segment is
    /// perpendicular to it — two residual rows. `value` is the symmetry's own value (zero
    /// when made; [`crate::system::ConstraintSystem::set_value`] changes it): the second
    /// point's distance from the line exceeds the first's by it (see the system's
    /// builder); the two residual rows read the value-zero form.
    MirroredPoints {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
        value: f64,
    },
    /// Symmetry of two circles (centres at their bodies' origins) about line
    /// `line1 → line2` on `line_body`: built as the symmetry of the centres; the radii are
    /// not tied. One row, the met test while both radii count as fixed: the distance from
    /// the first centre's mirror image to the second centre plus `|r1 − r2|`.
    SymmetricCircles {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        line_body: usize,
    },
    /// Ellipse `ellipse1` on body A symmetric to `ellipse2` on body B about line
    /// `line1 → line2` on body `line_body`. Built once as three pieces: equal ellipses, the
    /// symmetry of the two major-axis lines (each through its centre) about the line, and
    /// the symmetry of the two centres about the line. Met when every piece is met.
    SymmetricEllipses {
        geom: BodyPair,
        ellipse1: crate::geom::Ellipse,
        ellipse2: crate::geom::Ellipse,
        line1: Local,
        line2: Local,
        line_body: usize,
    },
    /// Symmetry of direction `dir1` on body A and `dir2` on body B about line
    /// `line1 → line2` on `line_body`: built from two helpers turning with the directions
    /// about the line's point, whose direction tips are symmetric. Its own row is zero (it
    /// is met by its pieces).
    SymmetricDirections {
        geom: BodyPair,
        dir1: Local,
        dir2: Local,
        line1: Local,
        line2: Local,
        line_body: usize,
    },
    /// Symmetry of line `line1a → line1b` on body A and line `line2a → line2b` on body B
    /// about line `axis1 → axis2` on `axis_body`, either direction. Built from two helpers,
    /// each carrying a point on its line and that line's normal, the helpers' points and
    /// normal tips symmetric about the axis. Its own row is zero (it is met by its pieces).
    SymmetricLines {
        geom: BodyPair,
        line1a: Local,
        line1b: Local,
        line2a: Local,
        line2b: Local,
        axis1: Local,
        axis2: Local,
        axis_body: usize,
    },
    /// Point `point` on body A on ellipse `ellipse` (in body B's frame), at the curve
    /// parameter held by auxiliary variable `param`. Two equation rows, the point minus the
    /// ellipse point at the parameter; the met row is their distance, met at or below the
    /// linear tolerance. The parameter starts at the ellipse point closest to the point.
    /// With `fixed` the parameter is never moved and has no column; with the radii fixed
    /// as well the constraint is solved as a coincidence with the ellipse point at the
    /// parameter, held on the ellipse's body.
    PointOnEllipse {
        geom: BodyPair,
        point: Local,
        ellipse: crate::geom::Ellipse,
        param: usize,
        fixed: bool,
    },
    /// Point `point` on body A on polyline `polyline` (in body B's frame), at the
    /// parameter held by auxiliary variable `param` (starting at the parameter of the
    /// point closest to `bias`, or at zero). Two equation rows, the point minus the
    /// polyline point at the parameter; the parameter's column is zero, so only the
    /// re-snap before each solve (to the closest point, when the point is farther than the
    /// linear tolerance from it) moves it. The met row is their distance, met at or below
    /// the linear tolerance.
    PointOnPolyline {
        geom: BodyPair,
        point: Local,
        polyline: crate::geom::Polyline,
        param: usize,
        bias: Option<Local>,
    },
    /// Point `point` on body A at a slot of a circle on body B (a pattern helper): the
    /// slot is the circle point turned by `k·v` from the circle's reference axis (body B's
    /// x axis), `v` the value of dimension variable `var`, about centre `centre` at radius
    /// `radius`. Two equation rows, the point minus the slot; the met row is their
    /// distance, met at or below the linear tolerance.
    PatternSlot {
        geom: BodyPair,
        point: Local,
        centre: Local,
        k: f64,
        radius: f64,
        var: DimVar,
    },
    /// A grid cell on two separately oriented axes. Both helpers have the
    /// same origin. Each spacing is either a dimension or a free unknown.
    PatternAxesSlot {
        geom: BodyPair,
        second: usize,
        point: Local,
        dirs: [Local; 2],
        cell: [f64; 2],
        vars: [Option<DimVar>; 2],
        aux: [usize; 2],
    },
    /// Point `point` on body A at a grid cell on body B (a pattern helper):
    /// `origin + cell[0]·s₁·dir1 + cell[1]·s₂·dir2`, each spacing `s` read from its
    /// variable when `vars` names one, else `spacing`. Two equation rows, the point minus
    /// the cell; the met row is their distance, met at or below the linear tolerance.
    PatternGridSlot {
        geom: BodyPair,
        point: Local,
        origin: Local,
        dir1: Local,
        dir2: Local,
        cell: [f64; 2],
        spacing: [f64; 2],
        vars: [Option<DimVar>; 2],
    },
    /// Point `point` on body A on B-spline `curve` (in body B's frame), at the curve
    /// parameter held by auxiliary variable `param`. Two equation rows, the point minus the
    /// curve point at the parameter; the met row is their distance, met at or below the
    /// linear tolerance. The parameter starts at the curve point closest to `bias` (in the
    /// curve's frame) and is re-snapped to the point's closest curve point before each
    /// solve when the point is farther than the linear tolerance from it. With `fixed` set
    /// to a fraction `f`, the parameter is pinned at `(1 − f)·lo + f·hi` of the curve's
    /// range: it is never moved and has no column.
    PointOnBSpline {
        geom: BodyPair,
        point: Local,
        curve: crate::geom::BSpline,
        param: usize,
        bias: Local,
        fixed: Option<f64>,
    },
    /// Point `point` on body A on host-evaluated curve `curve` (in body B's frame), at the
    /// curve parameter held by auxiliary variable `param`. Two equation rows, the point
    /// minus the curve point at the parameter; the met row is their distance, met at or
    /// below the linear tolerance. The parameter starts at the curve's closest point to
    /// `bias` (in the curve's frame) and is re-snapped the same way to the point before
    /// each solve when the point is farther than the linear tolerance from the curve
    /// point. On a closed curve every parameter the solve writes is wrapped into the
    /// range. With `fixed` the parameter is pinned at that value: it is never moved and has
    /// no column.
    PointOnCurve {
        geom: BodyPair,
        point: Local,
        curve: Box<dyn crate::geom::HostCurve>,
        param: usize,
        bias: Local,
        fixed: Option<f64>,
    },
    /// Line `line1 → line2` on body A perpendicular to ellipse `ellipse` (in body B's
    /// frame) at the ellipse point of parameter `aux[0]`: the line's unit direction equals
    /// `σ` times the ellipse normal at the parameter turned by `angle` (two rows, `σ` the
    /// auxiliary variable `aux[1]`), and a third row `σ² − lin²` only while `|σ|` is below
    /// the linear tolerance. With `mate` (a point on the line carried by another body) two
    /// more rows come first: the mate point minus the ellipse point. Before each solve the
    /// parameter is re-snapped (to the ellipse point closest to the mate point, else to
    /// the point whose tangent is parallel to the line, nearer the line) and `σ` set to
    /// `±1/|N|`, signed so that `σ·N` runs along the line. The met row is
    /// `|d̂·rot(T̂)| + dist(line, E(t))` (`T̂` the unit tangent turned by `angle`), met at or
    /// below the linear tolerance.
    PerpendicularLineEllipse {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        ellipse: crate::geom::Ellipse,
        mate: Option<(usize, Local)>,
        angle: f64,
        aux: [usize; 2],
        /// Set by the solver once a point-on-ellipse constraint from the mate point's
        /// body shares the parameter: the mate rows are dropped.
        linked: bool,
    },
    /// Line `line1 → line2` on body A tangent to ellipse `ellipse` (in body B's frame) at
    /// the ellipse point of parameter `aux[0]`. Five rows: the foot of the ellipse point on
    /// the line (held on the line's body) minus the ellipse point (two, dropped once
    /// `linked`), the line's unit direction minus `σ` (`aux[1]`) times the ellipse tangent
    /// turned by `angle` (two), and `σ² − lin²` while `|σ|` is below the linear tolerance.
    /// The parameter starts at the point whose tangent is parallel to the line, nearer
    /// the line, or with `use_bias` at the point closest to `bias` (in the ellipse's frame).
    /// Before each solve it is re-snapped: to a point that a zero point-line distance puts
    /// on the line and a point-on-ellipse constraint on the same ellipse (which then
    /// shares the parameter and links the tangency), else as at the start with the line's
    /// first point in place of the bias; and `σ` is set to `±1/|T|`, signed so that `σ·T`
    /// runs along the line. The met row is `|1 − |d̂·rot(T̂)|| + dist(line, E(t))`, met at
    /// or below the linear tolerance.
    TangentLineEllipse {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        ellipse: crate::geom::Ellipse,
        use_bias: bool,
        bias: Local,
        angle: f64,
        aux: [usize; 2],
        linked: bool,
    },
    /// Circle of body A (its origin and radius) tangent to ellipse `ellipse` (in body B's
    /// frame) at the ellipse point of parameter `aux[0]`, which starts at the ellipse point
    /// closest to `bias` (in the ellipse's frame). Two rows: the distance from the centre
    /// to the ellipse point minus the radius (no row while the two are within 1e-9), and
    /// the centre's signed distance from the line through the ellipse point whose normal
    /// is the ellipse tangent turned by `angle`. Before each solve the parameter is
    /// re-snapped: with a tangent point, to the mean of the parameters closest to the
    /// centre (from the current one) and to the tangent point; else to the ellipse point
    /// nearest the circle, then to the point of a point-on-ellipse constraint whose body a
    /// point-on-circle constraint joins to the circle's body when that lowers the error,
    /// or else to the foot of the centre within half a radian when that does. With a
    /// tangent point, at the first solve the tangent point is tied (two more rows) to the
    /// ellipse point at the parameter, held on the ellipse's body as `anchor`. The met row
    /// is `½·|û·T̂| + ½·||E − C| − r|` (`û` the unit direction from the centre to the
    /// ellipse point, `T̂` the turned unit tangent), met at or below the linear tolerance,
    /// and the tangent point's distance from its anchor.
    TangentCircleEllipse {
        geom: BodyPair,
        ellipse: crate::geom::Ellipse,
        bias: Local,
        angle: f64,
        tangent_point: Option<(usize, Local)>,
        anchor: Option<Local>,
        aux: [usize; 1],
    },
    /// Ellipse `ellipse1` (in body A's frame) tangent to ellipse `ellipse2` (in body B's
    /// frame) at the points of parameters `aux[0]` and `aux[1]`. Five rows: the first
    /// ellipse point minus the second (two), the first ellipse's tangent turned by `angle`
    /// minus `σ` (`aux[2]`) times the second's (two), and `σ² − 1e-18` while `|σ|` is
    /// below 1e-9. The parameters start at the points closest to `bias1` and `bias2` (each
    /// in its ellipse's frame), then go to the two ellipses' nearest points from there.
    /// Before each solve, when the two points are farther apart than the linear
    /// tolerance, the parameters go to the nearest points again (from the current ones);
    /// then `σ = ±|T₁|/|T₂|` (unturned tangents), negative when they point apart. The met
    /// row is `|1 − |T̂₂·rot(T̂₁)|| + |E₁ − E₂|`, met at or below the linear tolerance.
    /// Ellipse `ellipse1` on body A of the same size as `ellipse2` on body B. With fixed
    /// radii it has no equation rows: the met row is `½·|b₁ − b₂| + ½·|a₁ − a₂|`, met at or
    /// below the linear tolerance.
    EqualEllipses {
        geom: BodyPair,
        ellipse1: crate::geom::Ellipse,
        ellipse2: crate::geom::Ellipse,
    },
    TangentEllipses {
        geom: BodyPair,
        ellipse1: crate::geom::Ellipse,
        ellipse2: crate::geom::Ellipse,
        bias1: Local,
        bias2: Local,
        angle: f64,
        aux: [usize; 3],
    },
    /// Host curve `curve1` (in body A's frame) tangent to host curve `curve2` (in body B's
    /// frame) at parameters `aux[0]` and `aux[1]`, the tangents running the same way. Five
    /// rows: the first curve point minus the second (two), the first derivative minus `σ`
    /// (`aux[2]`) times the second (two), and while `σ` is below 1e-9 a row that raises it
    /// by 1e-9 each step. The parameters start at the points closest to `bias1` and
    /// `bias2` (each in its curve's frame). Before each solve, when the two points are at
    /// least the linear tolerance apart, a 10 × 10 grid over both parameter ranges (when
    /// every end is at most [`crate::geom::UNBOUNDED`]) picks the nearest pair (the last
    /// of equals), a two-parameter refinement follows, and each parameter goes to its
    /// curve's point closest to the refined point; then `σ = |C₁'|/|C₂'|` (1 for a second
    /// derivative of length up to 1e-9). The met row is `|P₁ − P₂| + |1 − T̂₁·T̂₂|`, met at
    /// or below the linear tolerance. A parameter on a closed curve is wrapped into the
    /// range as the solve writes it.
    TangentCurves {
        geom: BodyPair,
        curve1: Box<dyn crate::geom::HostCurve>,
        curve2: Box<dyn crate::geom::HostCurve>,
        bias1: Local,
        bias2: Local,
        aux: [usize; 3],
    },
    /// Circle of body A (its origin and radius) tangent to host curve `curve` (in body B's
    /// frame) at parameter `aux[0]`, which starts at the point closest to `bias` (in the
    /// curve's frame). Two rows, none while the curve's derivative is shorter than 1e-9:
    /// the distance from the centre to the curve point minus the radius (no row while the
    /// two are within 1e-9), and the centre's signed distance from the line through the
    /// curve point normal to the curve. Before each solve, when the distance is off the
    /// radius by at least the linear tolerance, twenty samples over the parameter range
    /// (when both ends are at most [`crate::geom::UNBOUNDED`]) pick the point whose
    /// distance is nearest the radius, Newton steps on the foot of the centre follow, and
    /// the parameter goes to the curve point closest to the result. The met row is
    /// `|T̂·û| + ||P − C| − r|` (`û` the unit direction from the centre to the curve point),
    /// met at or below the linear tolerance.
    TangentCircleCurve {
        geom: BodyPair,
        curve: Box<dyn crate::geom::HostCurve>,
        bias: Local,
        aux: [usize; 1],
    },
    /// Ellipse `ellipse` (in body A's frame) tangent to host curve `curve` (in body B's
    /// frame) at ellipse parameter `aux[0]` and curve parameter `aux[1]`, both starting at
    /// the points closest to `bias` (in each one's frame). Five rows: the curve point minus
    /// the ellipse point (two), the curve's derivative minus `σ` (`aux[2]`) times the
    /// ellipse tangent (two), and `σ² − lin²` while `|σ|` is below the linear tolerance.
    /// Before each solve the ellipse parameter goes to the ellipse point closest to the
    /// curve point (searching from zero) and `σ = ±|C'|/|T|` (1 for a tangent of length up
    /// to 1e-9), negative when the unit tangents point apart. The met row is
    /// `½·|1 − |T̂c·T̂e|| + ½·|P − E|`, met at or below the linear tolerance.
    TangentEllipseCurve {
        geom: BodyPair,
        ellipse: crate::geom::Ellipse,
        curve: Box<dyn crate::geom::HostCurve>,
        bias: Local,
        aux: [usize; 3],
    },
    /// Line `line1 → line2` on body A perpendicular to B-spline `curve` (in body B's frame)
    /// at the curve point of parameter `param`, which starts at the point closest to `bias`
    /// (or, with `fixed` a fraction `f`, at `(1 − f)·lo + f·hi`). Three rows: the line's
    /// first point minus the curve point (two), and the curve derivative dotted with the
    /// line's unit direction (one). The parameter has no column: before each solve, unless
    /// it is fixed, it is re-snapped to the curve point closest to the line's first point.
    /// The met row is `½·|d̂·Ĉ'| + ½·dist(line, C(t))`, met at or below the linear
    /// tolerance.
    PerpendicularLineBSpline {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        curve: crate::geom::BSpline,
        param: usize,
        bias: Local,
        fixed: Option<f64>,
    },
    /// Line `line1 → line2` on body A tangent to B-spline `curve` (in body B's frame)
    /// away from its ends. The line carries the point `foot` (in body A's frame): the foot
    /// on the line of the world point `bias`, taken when the constraint is added. The
    /// auxiliary variables are the curve parameter `aux[0]` (it starts at the curve point
    /// closest to `bias`), the tangent scale `aux[1]` and, as `1` or `0`, whether body B was
    /// grounded at the last preparation (`aux[2]`); only the parameter has a column.
    ///
    /// Four rows, at the parameter clamped into the curve's range: the line point minus the
    /// curve point (two), and the line's unit direction minus the scale times the curve
    /// derivative (two). The parameter's column is the negated derivative in the first two
    /// rows and the negated scale times the second derivative in the last two while body B
    /// is grounded; otherwise it is empty in the first two rows and the negated derivative
    /// in the last two.
    ///
    /// Before each solve, when the line point is farther than the linear tolerance from the
    /// curve point, the parameter moves to the curve point closest to the line point and
    /// the scale becomes `±1/|C'|` (`1` when `|C'|` is at most `1e-9`), negative when the
    /// derivative points against the line. The met row is `½·|1 − |d̂·Ĉ'|| + ½·dist(line,
    /// C(t))`, met at or below the linear tolerance.
    ///
    /// With `end_bias` set the tangency is held at the curve end whose control point is
    /// nearer `end_bias` (the first end on a tie goes to the last): built once as two
    /// translation-only helpers, each coincident with one of the end's two control points
    /// (the end point and its neighbour) and on the line. Its met row is then
    /// `|1 − |û·d̂||`, `û` the unit vector from the end control point to its neighbour, met
    /// at or below the linear tolerance; the parameter and scale are left alone.
    TangentLineBSpline {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        curve: crate::geom::BSpline,
        aux: [usize; 3],
        bias: Local,
        foot: Local,
        end_bias: Option<Local>,
    },
    /// Line `line1 → line2` on body A perpendicular to host curve `curve` (in body B's
    /// frame), solved as two pieces built once: the curve point at parameter `param` (a
    /// point fixed on body B) on the line, and the line's direction at `π/2` from the curve
    /// tangent there (fixed on body B). At the build the parameter goes, unless `fixed`
    /// holds it, to the curve point closest to the line's first point; then to a point
    /// that a zero point distance or point-line distance joins to the line's body and that
    /// a met point-on-curve constraint puts on the curve's body (or to a grounded point
    /// coincident with it), when one is found.
    PerpendicularLineCurve {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        curve: Box<dyn crate::geom::HostCurve>,
        param: usize,
        bias: Local,
        fixed: Option<f64>,
    },
    /// Line `line1 → line2` on body A tangent to host curve `curve` (in body B's frame):
    /// built as [`Self::PerpendicularLineCurve`] with the curve tangent at `value` (the
    /// handle's value, zero for a plain tangency, the two running the same way) from the
    /// line's direction instead of `π/2`; a change of the value rebuilds it.
    TangentLineCurve {
        geom: BodyPair,
        line1: Local,
        line2: Local,
        curve: Box<dyn crate::geom::HostCurve>,
        param: usize,
        bias: Local,
        fixed: Option<f64>,
        value: f64,
    },
    /// Point-point distance driven by dimension variable `var`: one row `d − |v|`, none
    /// while `d²` is below `1e-18`. Its derivative along the variable is taken as `−1`
    /// whatever the variable's sign.
    PointPointVarDistance {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        var: DimVar,
    },
    /// Point-line distance driven by dimension variable `var`: one row `d − v` (the
    /// variable's sign kept), none while `d²` is below `1e-9`.
    PointLineVarDistance {
        geom: BodyPair,
        point: Local,
        point_body: usize,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
        var: DimVar,
    },
    /// Signed point-line distance driven by dimension variable `var`: the row of
    /// [`Self::SignedPointLineDistance`] against the unshifted line with the variable in
    /// place of the value, `(p − l1) × d̂ + v`. Its derivative along the variable is taken
    /// as `−1`.
    SignedPointLineVarDistance {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
        var: DimVar,
    },
    /// Radius difference driven by dimension variable `var`: the row of
    /// [`Self::CircleDistance`] with the variable in place of the value.
    CircleVarDistance {
        geom: BodyPair,
        swap: bool,
        var: DimVar,
    },
    /// Offset of two circles driven by dimension variable `var`: the rows of
    /// [`Self::OffsetCircles`] with the variable in place of the value, solved through a
    /// [`Self::CircleVarDistance`] piece and the two centres coincident.
    OffsetCirclesVar {
        geom: BodyPair,
        swap: bool,
        var: DimVar,
    },
    /// Two point-line distances equal: one row `f(s1) − f(s2)`, with `s_i` the signed
    /// distance of point `i` from its line (positive on the left of `a → b`) and `f` the
    /// absolute value when `absolute` (else the identity). A piece of the symmetries,
    /// made in pairs: each of the pair carries its own point and line first and its
    /// partner's second; both read the row for their met test, but only the first
    /// (`passive` off) gives the solve its equation.
    EqualPointLineDistances {
        geom: BodyPair,
        point1: Local,
        point1_body: usize,
        line1a: Local,
        line1b: Local,
        line1_body: usize,
        point2: Local,
        point2_body: usize,
        line2a: Local,
        line2b: Local,
        line2_body: usize,
        absolute: bool,
        passive: bool,
    },
}

impl Constraint2D {
    /// The bodies this constraint touches.
    #[must_use]
    pub fn geom(&self) -> BodyPair {
        match self {
            Self::PointPointDistance { geom, .. }
            | Self::PointLineDistance { geom, .. }
            | Self::LineLineDistance { geom, .. }
            | Self::SignedLineLineDistance { geom, .. }
            | Self::SignedPointLineDistance { geom, .. }
            | Self::Angle { geom, .. }
            | Self::EqualRadii { geom }
            | Self::CircleDistance { geom, .. }
            | Self::SignedCircleDistance { geom, .. }
            | Self::OffsetCircles { geom, .. }
            | Self::CoincidentPoints { geom, .. }
            | Self::TangentCircles { geom, .. }
            | Self::TangentLineCircle { geom, .. }
            | Self::PointOnCircle { geom, .. }
            | Self::RadiusDistance { geom, .. }
            | Self::SignedPointLineRadius { geom, .. }
            | Self::SignedPointLineLimit { geom, .. }
            | Self::PointPointLimit { geom, .. }
            | Self::PointLineLimit { geom, .. }
            | Self::PointOnLine { geom, .. }
            | Self::MirroredPoints { geom, .. }
            | Self::SymmetricCircles { geom, .. }
            | Self::SymmetricEllipses { geom, .. }
            | Self::SymmetricDirections { geom, .. }
            | Self::SymmetricLines { geom, .. }
            | Self::PointOnEllipse { geom, .. }
            | Self::PointOnPolyline { geom, .. }
            | Self::PointOnBSpline { geom, .. }
            | Self::PatternSlot { geom, .. }
            | Self::PatternAxesSlot { geom, .. }
            | Self::PatternGridSlot { geom, .. }
            | Self::PointOnCurve { geom, .. }
            | Self::PerpendicularLineEllipse { geom, .. }
            | Self::TangentLineEllipse { geom, .. }
            | Self::TangentCircleEllipse { geom, .. }
            | Self::TangentEllipses { geom, .. }
            | Self::EqualEllipses { geom, .. }
            | Self::TangentCurves { geom, .. }
            | Self::TangentCircleCurve { geom, .. }
            | Self::TangentEllipseCurve { geom, .. }
            | Self::PerpendicularLineBSpline { geom, .. }
            | Self::TangentLineBSpline { geom, .. }
            | Self::PerpendicularLineCurve { geom, .. }
            | Self::TangentLineCurve { geom, .. }
            | Self::PointPointVarDistance { geom, .. }
            | Self::PointLineVarDistance { geom, .. }
            | Self::SignedPointLineVarDistance { geom, .. }
            | Self::CircleVarDistance { geom, .. }
            | Self::OffsetCirclesVar { geom, .. }
            | Self::EqualPointLineDistances { geom, .. } => *geom,
        }
    }

    /// Whether the geometry-pair operands the constraint evaluates against are present.
    /// `PointLineDistance` evaluates its explicit body fields (always present); every other variant
    /// evaluates its `geom` pair, so both entries must be set.
    #[must_use]
    pub fn pair_operands_present(&self) -> bool {
        match self {
            Self::PointLineDistance { .. }
            | Self::PointLineLimit { .. }
            | Self::PointLineVarDistance { .. } => true,
            other => {
                let g = other.geom();
                g.body_a.is_some() && g.body_b.is_some()
            }
        }
    }

    /// Number of residual rows the met test reads ([`Self::residuals`]). A point-point
    /// coincidence is one row: the distance between its two points.
    #[must_use]
    pub fn rows(&self) -> usize {
        match self {
            Self::MirroredPoints { .. }
            | Self::LineLineDistance { .. }
            | Self::SignedLineLineDistance { .. }
            | Self::OffsetCircles { .. }
            | Self::OffsetCirclesVar { .. } => 2,
            Self::TangentCircleEllipse {
                anchor: Some(_), ..
            } => 2,
            _ => 1,
        }
    }

    /// Whether the residual row at `row` of this constraint is an angular row (compared
    /// against the angular tolerance rather than the linear one): an angle's row and a
    /// line-line distance's second row.
    #[must_use]
    pub fn row_is_angular(&self, row: usize) -> bool {
        matches!(self, Self::Angle { .. }) && row == 0
            || matches!(
                self,
                Self::LineLineDistance { .. } | Self::SignedLineLineDistance { .. }
            ) && row == 1
    }

    /// Number of equation rows the numeric solver drives to zero ([`Self::equations`]).
    /// The equations have exactly the zero set of the residual rows but stay smooth where
    /// the residual has a kink: a coincidence solves its two coordinate differences
    /// instead of their distance.
    #[must_use]
    pub fn eq_rows(&self) -> usize {
        match self {
            Self::CoincidentPoints { .. }
            | Self::MirroredPoints { .. }
            | Self::LineLineDistance { .. }
            | Self::SignedLineLineDistance { .. }
            | Self::OffsetCircles { .. }
            | Self::OffsetCirclesVar { .. } => 2,
            Self::SignedCircleDistance { .. } => 3,
            Self::PointOnEllipse { .. } => 2,
            Self::PointOnPolyline { .. }
            | Self::PointOnBSpline { .. }
            | Self::PatternSlot { .. }
            | Self::PatternAxesSlot { .. }
            | Self::PatternGridSlot { .. }
            | Self::PointOnCurve { .. } => 2,
            Self::PerpendicularLineBSpline { .. } => 3,
            Self::TangentLineBSpline { .. } => 4,
            Self::TangentLineEllipse { .. }
            | Self::TangentEllipses { .. }
            | Self::TangentCurves { .. }
            | Self::TangentEllipseCurve { .. } => 5,
            Self::TangentCircleCurve { .. } => 2,
            Self::EqualEllipses { .. } | Self::EqualPointLineDistances { passive: true, .. } => 0,
            Self::TangentCircleEllipse { anchor, .. } => {
                if anchor.is_some() {
                    4
                } else {
                    2
                }
            }
            Self::PerpendicularLineEllipse { mate, linked, .. } => {
                if mate.is_some() && !linked {
                    5
                } else {
                    3
                }
            }
            _ => 1,
        }
    }

    /// Whether the equation row at `row` is angular (see [`Self::row_is_angular`]).
    #[must_use]
    pub fn eq_row_is_angular(&self, row: usize) -> bool {
        matches!(
            self,
            Self::LineLineDistance { .. } | Self::SignedLineLineDistance { .. }
        ) && row == 1
    }

    /// The target value of a value-carrying constraint.
    #[must_use]
    pub fn value(&self) -> Option<f64> {
        match self {
            Self::PointPointDistance { value, .. }
            | Self::PointLineDistance { value, .. }
            | Self::LineLineDistance { value, .. }
            | Self::SignedLineLineDistance { value, .. }
            | Self::SignedPointLineDistance { value, .. }
            | Self::CircleDistance { value, .. }
            | Self::SignedCircleDistance { value, .. }
            | Self::OffsetCircles { value, .. }
            | Self::TangentLineCircle { gap: value, .. }
            | Self::TangentCircles { gap: value, .. }
            | Self::Angle { value, .. }
            | Self::MirroredPoints { value, .. }
            | Self::TangentLineCurve { value, .. } => Some(*value),
            _ => None,
        }
    }

    /// The target value of a value-carrying constraint, for writing.
    pub fn value_mut(&mut self) -> Option<&mut f64> {
        match self {
            Self::PointPointDistance { value, .. }
            | Self::PointLineDistance { value, .. }
            | Self::LineLineDistance { value, .. }
            | Self::SignedLineLineDistance { value, .. }
            | Self::SignedPointLineDistance { value, .. }
            | Self::CircleDistance { value, .. }
            | Self::SignedCircleDistance { value, .. }
            | Self::TangentLineCircle { gap: value, .. }
            | Self::TangentCircles { gap: value, .. }
            | Self::OffsetCircles { value, .. }
            | Self::Angle { value, .. }
            | Self::MirroredPoints { value, .. }
            | Self::TangentLineCurve { value, .. } => Some(value),
            _ => None,
        }
    }

    /// Whether the equations read circle radii (and so depend on variable radii).
    #[must_use]
    pub fn uses_radius(&self) -> bool {
        matches!(
            self,
            Self::EqualRadii { .. }
                | Self::TangentCircles { .. }
                | Self::TangentLineCircle { .. }
                | Self::PointOnCircle { .. }
                | Self::RadiusDistance { .. }
                | Self::SignedPointLineRadius { .. }
                | Self::CircleDistance { .. }
                | Self::SignedCircleDistance { .. }
                | Self::OffsetCircles { .. }
                | Self::CircleVarDistance { .. }
                | Self::OffsetCirclesVar { .. }
                | Self::SymmetricCircles { .. }
                | Self::TangentCircleEllipse { .. }
                | Self::TangentCircleCurve { .. }
        )
    }

    /// Whether the equations read dimension variable `id`.
    #[must_use]
    pub fn reads_dim(&self, id: DimVar) -> bool {
        match self {
            Self::PatternAxesSlot { vars, .. } | Self::PatternGridSlot { vars, .. } => {
                vars.contains(&Some(id))
            }
            _ => self.dim_var() == Some(id),
        }
    }

    /// The dimension variable the equations read (one of them for a grid slot driven
    /// along both directions; see [`Self::reads_dim`]).
    #[must_use]
    pub fn dim_var(&self) -> Option<DimVar> {
        match self {
            Self::PointPointVarDistance { var, .. }
            | Self::PointLineVarDistance { var, .. }
            | Self::SignedPointLineVarDistance { var, .. }
            | Self::CircleVarDistance { var, .. }
            | Self::OffsetCirclesVar { var, .. }
            | Self::PatternSlot { var, .. } => Some(*var),
            Self::PatternAxesSlot { vars, .. } | Self::PatternGridSlot { vars, .. } => {
                vars[0].or(vars[1])
            }
            _ => None,
        }
    }

    /// The auxiliary solve variables the equations read.
    #[must_use]
    pub fn aux_ids(&self) -> &[usize] {
        match self {
            Self::PatternAxesSlot { aux, .. } => aux,
            Self::SignedCircleDistance { sqrt, .. } => sqrt,
            Self::PerpendicularLineEllipse { aux, .. } | Self::TangentLineEllipse { aux, .. } => {
                aux
            }
            Self::PointOnEllipse { param, .. } => std::slice::from_ref(param),
            Self::TangentCircleEllipse { aux, .. } => aux,
            Self::TangentEllipses { aux, .. }
            | Self::TangentCurves { aux, .. }
            | Self::TangentEllipseCurve { aux, .. } => aux,
            Self::TangentCircleCurve { aux, .. } => aux,
            Self::TangentLineBSpline { aux, .. } => aux,
            Self::PointOnPolyline { param, .. }
            | Self::PointOnBSpline { param, .. }
            | Self::PointOnCurve { param, .. }
            | Self::PerpendicularLineBSpline { param, .. }
            | Self::PerpendicularLineCurve { param, .. }
            | Self::TangentLineCurve { param, .. } => std::slice::from_ref(param),
            _ => &[],
        }
    }

    /// Whether the constraint carries a target value (distances and angles).
    #[must_use]
    pub fn has_value(&self) -> bool {
        matches!(
            self,
            Self::PointPointDistance { .. }
                | Self::PointLineDistance { .. }
                | Self::LineLineDistance { .. }
                | Self::SignedLineLineDistance { .. }
                | Self::SignedPointLineDistance { .. }
                | Self::CircleDistance { .. }
                | Self::SignedCircleDistance { .. }
                | Self::TangentLineCircle { .. }
                | Self::TangentCircles { .. }
                | Self::OffsetCircles { .. }
                | Self::Angle { .. }
                | Self::TangentLineCurve { .. }
        )
    }

    /// The order the one-body solve applies constraints in (lower first, ties in creation
    /// order): angle equalities at a multiple of π 0, other angles (and mirrored points
    /// through their perpendicular piece) 2, coincidences, point-point distances,
    /// point-line distances and tangencies 3, a point on a line 6, equal radii 14.
    #[must_use]
    pub fn placement_priority(&self) -> u8 {
        match self {
            Self::Angle { value, mode, .. } => {
                let pi = std::f64::consts::PI;
                let k = (value / pi).round();
                if *mode == AngleMode::Equal && (value - k * pi).abs() < 1e-12 {
                    0
                } else {
                    2
                }
            }
            Self::MirroredPoints { .. }
            | Self::SymmetricCircles { .. }
            | Self::SymmetricEllipses { .. }
            | Self::SymmetricDirections { .. }
            | Self::SymmetricLines { .. } => 2,
            Self::CoincidentPoints { .. }
            | Self::PointPointDistance { .. }
            | Self::PointLineDistance { .. }
            | Self::LineLineDistance { .. }
            | Self::SignedLineLineDistance { .. }
            | Self::SignedPointLineDistance { .. }
            | Self::TangentCircles { .. }
            | Self::TangentLineCircle { .. }
            | Self::PointOnCircle { .. }
            | Self::RadiusDistance { .. }
            | Self::SignedPointLineRadius { .. }
            | Self::SignedPointLineLimit { .. }
            | Self::PointPointLimit { .. }
            | Self::PointLineLimit { .. }
            | Self::PointPointVarDistance { .. }
            | Self::PointLineVarDistance { .. }
            | Self::SignedPointLineVarDistance { .. } => 3,
            Self::PointOnLine { .. } => 6,
            Self::EqualRadii { .. }
            | Self::CircleDistance { .. }
            | Self::SignedCircleDistance { .. }
            | Self::CircleVarDistance { .. }
            | Self::PointOnEllipse { .. }
            | Self::PerpendicularLineCurve { .. }
            | Self::TangentLineCurve { .. }
            | Self::TangentLineBSpline { .. } => 14,
            Self::OffsetCircles { .. } | Self::OffsetCirclesVar { .. } => 3,
            Self::EqualPointLineDistances { .. } => 13,
            Self::PointOnPolyline { .. }
            | Self::PointOnBSpline { .. }
            | Self::PatternSlot { .. }
            | Self::PatternAxesSlot { .. }
            | Self::PatternGridSlot { .. }
            | Self::PointOnCurve { .. }
            | Self::PerpendicularLineEllipse { .. }
            | Self::TangentLineEllipse { .. }
            | Self::TangentCircleEllipse { .. }
            | Self::TangentEllipses { .. }
            | Self::EqualEllipses { .. }
            | Self::TangentCurves { .. }
            | Self::TangentCircleCurve { .. }
            | Self::TangentEllipseCurve { .. }
            | Self::PerpendicularLineBSpline { .. } => 10,
        }
    }

    /// An angle created the way the class stores it (see [`crate::angle::normalise`]):
    /// type code `ty` (0 to 3), `value`, mode code `mode`; type 1 reverses `dir2`.
    #[must_use]
    pub fn angle(geom: BodyPair, dir1: Local, dir2: Local, ty: u8, value: f64, mode: u8) -> Self {
        let (ty, mode, reverse) = crate::angle::normalise(ty, value, mode);
        // Each direction is stored as a unit vector, as the reference's vector geometry
        // keeps it (its world direction is normalised once more when it is read).
        let unit = |d: Local| {
            let n = crate::angle::normal(V2::new(d.x, d.y));
            Local::dir(n.x, n.y)
        };
        let (dir1, dir2) = (unit(dir1), unit(dir2));
        let dir2 = if reverse {
            Local::dir(-dir2.x, -dir2.y)
        } else {
            dir2
        };
        Self::Angle {
            geom,
            dir1,
            dir2,
            ty,
            value,
            mode,
            partner: None,
        }
    }

    /// This angle paired with the limit of value `p` (any other constraint unchanged).
    #[must_use]
    pub fn with_partner(mut self, p: f64) -> Self {
        if let Self::Angle { partner, .. } = &mut self {
            *partner = Some(p);
        }
        self
    }

    /// What an angle holds, for its measures (`None` for any other constraint).
    #[must_use]
    pub fn angle_spec(&self) -> Option<AngleSpec> {
        match self {
            Self::Angle {
                ty,
                value,
                mode,
                partner,
                ..
            } => Some(AngleSpec {
                ty: *ty,
                mode: *mode,
                value: *value,
                partner: *partner,
            }),
            _ => None,
        }
    }

    /// The met test of an angle at the context's poses (`None` for any other
    /// constraint, whose test reads its residual rows).
    #[must_use]
    pub fn angle_met<C: Ctx<f64>>(&self, ctx: &C) -> Option<bool> {
        let Self::Angle {
            geom, dir1, dir2, ..
        } = self
        else {
            return None;
        };
        let (a, b) = (geom.body_a?, geom.body_b?);
        let spec = self.angle_spec()?;
        let w1 = ctx.pose(a).dir(*dir1);
        let w2 = ctx.pose(b).dir(*dir2);
        Some(crate::angle::met(&spec, w1, w2, ctx.lin(), ctx.ang()))
    }

    /// Variant name of this constraint, used in transcript records (journal records
    /// carry the call identity). Exhaustive: adding a variant forces an update here.
    #[must_use]
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::PointPointDistance { .. } => "PointPointDistance",
            Self::PointLineDistance { .. } => "PointLineDistance",
            Self::LineLineDistance { .. } => "LineLineDistance",
            Self::SignedLineLineDistance { .. } => "SignedLineLineDistance",
            Self::SignedPointLineDistance { .. } => "SignedPointLineDistance",
            Self::Angle { .. } => "Angle",
            Self::EqualRadii { .. } => "EqualRadii",
            Self::CircleDistance { .. } => "CircleDistance",
            Self::SignedCircleDistance { .. } => "SignedCircleDistance",
            Self::OffsetCircles { .. } => "OffsetCircles",
            Self::CoincidentPoints { .. } => "CoincidentPoints",
            Self::TangentCircles { .. } => "TangentCircles",
            Self::TangentLineCircle { .. } => "TangentLineCircle",
            Self::PointOnCircle { .. } => "PointOnCircle",
            Self::RadiusDistance { .. } => "RadiusDistance",
            Self::SignedPointLineRadius { .. } => "SignedPointLineRadius",
            Self::SignedPointLineLimit { .. } => "SignedPointLineLimit",
            Self::PointPointLimit { .. } => "PointPointLimit",
            Self::PointLineLimit { .. } => "PointLineLimit",
            Self::PointOnLine { .. } => "PointOnLine",
            Self::MirroredPoints { .. } => "MirroredPoints",
            Self::SymmetricCircles { .. } => "SymmetricCircles",
            Self::SymmetricEllipses { .. } => "SymmetricEllipses",
            Self::SymmetricDirections { .. } => "SymmetricDirections",
            Self::SymmetricLines { .. } => "SymmetricLines",
            Self::PointOnEllipse { .. } => "PointOnEllipse",
            Self::PointOnPolyline { .. } => "PointOnPolyline",
            Self::PointOnBSpline { .. } => "PointOnBSpline",
            Self::PatternSlot { .. } => "PatternSlot",
            Self::PatternGridSlot { .. } => "PatternGridSlot",
            Self::PatternAxesSlot { .. } => "PatternAxesSlot",
            Self::PointOnCurve { .. } => "PointOnCurve",
            Self::PerpendicularLineEllipse { .. } => "PerpendicularLineEllipse",
            Self::TangentLineEllipse { .. } => "TangentLineEllipse",
            Self::TangentCircleEllipse { .. } => "TangentCircleEllipse",
            Self::TangentEllipses { .. } => "TangentEllipses",
            Self::EqualEllipses { .. } => "EqualEllipses",
            Self::TangentCurves { .. } => "TangentCurves",
            Self::TangentCircleCurve { .. } => "TangentCircleCurve",
            Self::TangentEllipseCurve { .. } => "TangentEllipseCurve",
            Self::PerpendicularLineBSpline { .. } => "PerpendicularLineBSpline",
            Self::TangentLineBSpline { .. } => "TangentLineBSpline",
            Self::PerpendicularLineCurve { .. } => "PerpendicularLineCurve",
            Self::TangentLineCurve { .. } => "TangentLineCurve",
            Self::PointPointVarDistance { .. } => "PointPointVarDistance",
            Self::PointLineVarDistance { .. } => "PointLineVarDistance",
            Self::SignedPointLineVarDistance { .. } => "SignedPointLineVarDistance",
            Self::CircleVarDistance { .. } => "CircleVarDistance",
            Self::OffsetCirclesVar { .. } => "OffsetCirclesVar",
            Self::EqualPointLineDistances { .. } => "EqualPointLineDistances",
        }
    }

    /// Every body index the constraint evaluates against. This covers the `geom` pair plus
    /// the per-variant body fields (`point_body`, `line1_body`, `line2_body`), which the
    /// system uses for deletion, renumbering and status queries.
    #[must_use]
    pub fn bodies(&self) -> Vec<usize> {
        let mut out = Vec::new();
        match self {
            Self::PointLineDistance {
                point_body,
                line1_body,
                line2_body,
                ..
            }
            | Self::PointLineVarDistance {
                point_body,
                line1_body,
                line2_body,
                ..
            } => {
                out.push(*point_body);
                out.push(*line1_body);
                out.push(*line2_body);
            }
            Self::PatternAxesSlot { geom, second, .. } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.push(*second);
            }
            Self::MirroredPoints {
                geom,
                line1_body,
                line2_body,
                ..
            } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.push(*line1_body);
                out.push(*line2_body);
            }
            Self::EqualPointLineDistances {
                point1_body,
                line1_body,
                point2_body,
                line2_body,
                ..
            } => {
                out.extend([*point1_body, *line1_body, *point2_body, *line2_body]);
            }
            Self::SymmetricCircles {
                geom, line_body, ..
            }
            | Self::SymmetricEllipses {
                geom, line_body, ..
            }
            | Self::SymmetricDirections {
                geom, line_body, ..
            }
            | Self::SymmetricLines {
                geom,
                axis_body: line_body,
                ..
            } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.push(*line_body);
            }
            Self::TangentLineCircle {
                geom,
                tangent_point,
                ..
            } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.extend(tangent_point.map(|(b, _)| b));
            }
            Self::PerpendicularLineEllipse { geom, mate, .. } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.extend(mate.map(|(b, _)| b));
            }
            Self::TangentCircleEllipse {
                geom,
                tangent_point,
                ..
            } => {
                out.extend(geom.body_a);
                out.extend(geom.body_b);
                out.extend(tangent_point.map(|(b, _)| b));
            }
            other => {
                let g = other.geom();
                out.extend(g.body_a);
                out.extend(g.body_b);
            }
        }
        out
    }

    /// Maps every body index the constraint carries (the `geom` pair and the per-variant
    /// body fields) through `f`.
    pub fn map_bodies(&mut self, f: impl Fn(usize) -> usize) {
        let g = match self {
            Self::PointPointDistance { geom, .. }
            | Self::PointLineDistance { geom, .. }
            | Self::LineLineDistance { geom, .. }
            | Self::SignedLineLineDistance { geom, .. }
            | Self::SignedPointLineDistance { geom, .. }
            | Self::Angle { geom, .. }
            | Self::EqualRadii { geom }
            | Self::CircleDistance { geom, .. }
            | Self::SignedCircleDistance { geom, .. }
            | Self::OffsetCircles { geom, .. }
            | Self::CoincidentPoints { geom, .. }
            | Self::TangentCircles { geom, .. }
            | Self::TangentLineCircle { geom, .. }
            | Self::PointOnCircle { geom, .. }
            | Self::RadiusDistance { geom, .. }
            | Self::SignedPointLineRadius { geom, .. }
            | Self::SignedPointLineLimit { geom, .. }
            | Self::PointPointLimit { geom, .. }
            | Self::PointLineLimit { geom, .. }
            | Self::PointOnLine { geom, .. }
            | Self::PointOnEllipse { geom, .. }
            | Self::PointOnPolyline { geom, .. }
            | Self::PointOnBSpline { geom, .. }
            | Self::PatternSlot { geom, .. }
            | Self::PatternAxesSlot { geom, .. }
            | Self::PatternGridSlot { geom, .. }
            | Self::PointOnCurve { geom, .. }
            | Self::PerpendicularLineEllipse { geom, .. }
            | Self::TangentLineEllipse { geom, .. }
            | Self::TangentCircleEllipse { geom, .. }
            | Self::TangentEllipses { geom, .. }
            | Self::EqualEllipses { geom, .. }
            | Self::TangentCurves { geom, .. }
            | Self::TangentCircleCurve { geom, .. }
            | Self::TangentEllipseCurve { geom, .. }
            | Self::PerpendicularLineBSpline { geom, .. }
            | Self::TangentLineBSpline { geom, .. }
            | Self::PerpendicularLineCurve { geom, .. }
            | Self::TangentLineCurve { geom, .. }
            | Self::SymmetricLines { geom, .. }
            | Self::SymmetricDirections { geom, .. }
            | Self::SymmetricCircles { geom, .. }
            | Self::SymmetricEllipses { geom, .. }
            | Self::MirroredPoints { geom, .. }
            | Self::PointPointVarDistance { geom, .. }
            | Self::PointLineVarDistance { geom, .. }
            | Self::SignedPointLineVarDistance { geom, .. }
            | Self::CircleVarDistance { geom, .. }
            | Self::OffsetCirclesVar { geom, .. }
            | Self::EqualPointLineDistances { geom, .. } => geom,
        };
        g.body_a = g.body_a.map(&f);
        g.body_b = g.body_b.map(&f);
        match self {
            Self::PointLineDistance {
                point_body,
                line1_body,
                line2_body,
                ..
            }
            | Self::PointLineLimit {
                point_body,
                line1_body,
                line2_body,
                ..
            }
            | Self::PointLineVarDistance {
                point_body,
                line1_body,
                line2_body,
                ..
            } => {
                *point_body = f(*point_body);
                *line1_body = f(*line1_body);
                *line2_body = f(*line2_body);
            }
            Self::PatternAxesSlot { second, .. } => *second = f(*second),
            Self::EqualPointLineDistances {
                point1_body,
                line1_body,
                point2_body,
                line2_body,
                ..
            } => {
                *point1_body = f(*point1_body);
                *line1_body = f(*line1_body);
                *point2_body = f(*point2_body);
                *line2_body = f(*line2_body);
            }
            Self::MirroredPoints {
                line1_body,
                line2_body,
                ..
            } => {
                *line1_body = f(*line1_body);
                *line2_body = f(*line2_body);
            }
            Self::SymmetricCircles { line_body, .. }
            | Self::SymmetricEllipses { line_body, .. }
            | Self::SymmetricDirections { line_body, .. } => *line_body = f(*line_body),
            Self::SymmetricLines { axis_body, .. } => *axis_body = f(*axis_body),
            Self::TangentLineCircle {
                tangent_point: Some((b, _)),
                ..
            } => *b = f(*b),
            Self::PerpendicularLineEllipse {
                mate: Some((b, _)), ..
            }
            | Self::TangentCircleEllipse {
                tangent_point: Some((b, _)),
                ..
            } => *b = f(*b),
            _ => {}
        }
    }

    /// Evaluate the residual rows ([`Self::rows`]) the met test reads, given an evaluation
    /// context (a pose closure `body -> (x, y, angle, radius)` is one).
    ///
    /// Unchecked fast path: `row_offset` must not overflow `rows()` and the context must
    /// answer every body index in [`Self::bodies`] (the contract insertion validation
    /// and deletion remapping enforce). Public callers that cannot guarantee that should
    /// use [`Self::try_residuals`], which reports violations as [`SolverError::InvalidHandle`]
    /// instead of panicking.
    pub fn residuals<C: Ctx<f64>>(&self, row_offset: usize, ctx: C, out: &mut Vec<f64>) {
        out.resize(row_offset + self.rows(), 0.0);
        self.eval(&ctx, &mut out[row_offset..], false);
    }

    /// Evaluate the equation rows ([`Self::eq_rows`]) the numeric solver drives to zero.
    /// Same contract as [`Self::residuals`].
    ///
    /// - point-point distance: `measured − |target|` (signed form: signed distance −
    ///   target); point-line distance: `measured − |target|`;
    /// - direction angle: the signed angle between the directions minus the absolute
    ///   target on the side the directions currently lie, wrapped into [-π, π);
    /// - coincidence: the two coordinate differences;
    /// - every other kind: the residual row itself.
    pub fn equations<C: Ctx<f64>>(&self, row_offset: usize, ctx: C, out: &mut Vec<f64>) {
        out.resize(row_offset + self.eq_rows(), 0.0);
        self.eval(&ctx, &mut out[row_offset..], true);
    }

    /// The equation rows over any [`Real`] (the solver evaluates them over dual numbers
    /// for the exact Jacobian). `out` must hold at least [`Self::eq_rows`] entries.
    pub fn equations_in<R: Real, C: Ctx<R>>(&self, ctx: &C, out: &mut [R]) {
        self.eval(ctx, out, true);
    }

    fn eval<R: Real, C: Ctx<R>>(&self, ctx: &C, out: &mut [R], equations: bool) {
        let n = if equations {
            self.eq_rows()
        } else {
            self.rows()
        };
        // A missing geometry operand poisons every row with NaN (which the solver's
        // NaN-propagating residual scan turns into a failed solve) instead of panicking on
        // an unwrap. Insertion-time validation keeps well-formed systems off this path;
        // only a directly constructed constraint can reach it. Body indices must be valid
        // for the context — the same contract insertion validation enforces.
        if !self.pair_operands_present() {
            out[..n].fill(R::c(f64::NAN));
            return;
        }
        let pt = |body: usize, l: Local| ctx.pose(body).point(l);
        let dir = |body: usize, l: Local| ctx.pose(body).dir(l);
        let pi = std::f64::consts::PI;
        let abs_if = |e: R| if equations { e } else { e.abs() };
        match self {
            Self::PointPointDistance {
                geom,
                local1,
                local2,
                value,
                signed,
                dir: d,
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                let dv = p2.minus(p1);
                out[0] = if *signed {
                    // The distance carries the side of point 1 the reference direction
                    // puts point 2 on: a negative target asks for the opposite side.
                    let side = if dv.x.v() * d.x + dv.y.v() * d.y < 0.0 {
                        -1.0
                    } else {
                        1.0
                    };
                    abs_if(dv.len() * side - *value)
                } else {
                    // The target compares by absolute value: a negative target names
                    // the same distance as its magnitude.
                    abs_if(dv.len() - value.abs())
                };
            }
            Self::PointLineDistance {
                point_body,
                point,
                line1_body,
                line1,
                line2_body,
                line2,
                value,
                ..
            } => {
                let p = pt(*point_body, *point);
                let l1 = pt(*line1_body, *line1);
                let l2 = pt(*line2_body, *line2);
                let d = l2.minus(l1);
                let len = d.len();
                let measured = if len.v() > 0.0 {
                    p.minus(l1).cross(d).abs() / len
                } else {
                    p.minus(l1).len()
                };
                // The target compares by absolute value, like the point-point distance.
                out[0] = abs_if(measured - value.abs());
            }
            Self::EqualPointLineDistances {
                point1,
                point1_body,
                line1a,
                line1b,
                line1_body,
                point2,
                point2_body,
                line2a,
                line2b,
                line2_body,
                absolute,
                ..
            } => {
                let signed = |p: V2<R>, a: V2<R>, b: V2<R>| {
                    let d = b.minus(a);
                    let s = d.cross(p.minus(a)) / d.len();
                    if *absolute { s.abs() } else { s }
                };
                let s1 = signed(
                    pt(*point1_body, *point1),
                    pt(*line1_body, *line1a),
                    pt(*line1_body, *line1b),
                );
                let s2 = signed(
                    pt(*point2_body, *point2),
                    pt(*line2_body, *line2a),
                    pt(*line2_body, *line2b),
                );
                // The passive partner of a pair gives the solve no equation.
                if n > 0 {
                    out[0] = abs_if(s1 - s2);
                }
            }
            Self::SignedLineLineDistance {
                geom,
                a1,
                a2,
                b1,
                b2,
                value,
            } => {
                let (ba, bb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let l1 = pt(ba, *a1);
                let da = pt(ba, *a2).minus(l1);
                let q = pt(bb, *b1);
                let db = pt(bb, *b2).minus(q);
                let len = da.len();
                let e = if len.v() > 0.0 {
                    q.minus(l1).cross(da) / len + *value
                } else {
                    q.minus(l1).len()
                };
                out[0] = abs_if(e);
                let (ua, ub) = (da.unit(), db.unit());
                out[1] = if equations {
                    ua.cross(ub)
                } else {
                    let a = ua.cross(ub).atan2(ua.dot(ub)).abs();
                    let to_pi = (R::c(pi) - a).abs();
                    if a.v() <= to_pi.v() { a } else { to_pi }
                };
            }
            Self::SignedPointLineDistance {
                geom,
                point,
                line1,
                line2,
                value,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let l1 = pt(geom.body_b.unwrap(), *line1);
                let d = pt(geom.body_b.unwrap(), *line2).minus(l1);
                let len = d.len();
                let e = if len.v() > 0.0 {
                    p.minus(l1).cross(d) / len + *value
                } else {
                    p.minus(l1).len()
                };
                out[0] = abs_if(e);
            }
            Self::LineLineDistance {
                geom,
                a1,
                a2,
                b1,
                b2,
                value,
            } => {
                let (ba, bb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let p = pt(ba, *a1);
                let da = pt(ba, *a2).minus(p);
                let q = pt(bb, *b1);
                let d = pt(bb, *b2).minus(q);
                let len = d.len();
                let measured = if len.v() > 0.0 {
                    p.minus(q).cross(d).abs() / len
                } else {
                    p.minus(q).len()
                };
                out[0] = abs_if(measured - value.abs());
                let (ua, ub) = (da.unit(), d.unit());
                out[1] = if equations {
                    ua.cross(ub)
                } else {
                    let a = ua.cross(ub).atan2(ua.dot(ub)).abs();
                    let to_pi = (R::c(pi) - a).abs();
                    if a.v() <= to_pi.v() { a } else { to_pi }
                };
            }
            Self::Angle {
                geom, dir1, dir2, ..
            } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let d1 = dir(a, *dir1);
                let d2 = dir(b, *dir2);
                let spec = self.angle_spec().unwrap();
                let w = [d1.val(), d2.val()];
                out[0] = if !equations {
                    R::c(crate::angle::error(&spec, w[0], w[1], ctx.lin(), ctx.ang()))
                } else {
                    let l = [V2::new(dir1.x, dir1.y), V2::new(dir2.x, dir2.y)];
                    match crate::angle::row_vectors(&spec, l, w, ctx.lin(), ctx.ang()) {
                        None => R::c(0.0),
                        Some(rv) => {
                            let mut first = dir(a, Local::dir(rv.first.x, rv.first.y));
                            let second = dir(b, Local::dir(rv.second.x, rv.second.y));
                            // Parallel vectors give the row no slope: the first is
                            // replaced by a fixed direction on its body.
                            if crate::angle::is_parallel_to(first.val(), second.val(), ctx.ang()) {
                                let s = crate::angle::parallel_stand_in();
                                first = dir(a, Local::dir(s.x, s.y));
                            }
                            first.dot(second) - R::c(rv.target.cos())
                        }
                    }
                };
            }
            Self::EqualRadii { geom } => {
                let r1 = ctx.radius(geom.body_a.unwrap());
                let r2 = ctx.radius(geom.body_b.unwrap());
                out[0] = abs_if(r1 - r2);
            }
            Self::CircleDistance { geom, value, swap } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let (r1, r2) = (ctx.radius(a), ctx.radius(b));
                let e = if *swap { r2 - r1 } else { r1 - r2 };
                out[0] = abs_if(e - *value);
            }
            Self::SignedCircleDistance { geom, value, sqrt } => {
                let bodies = [geom.body_a.unwrap(), geom.body_b.unwrap()];
                let r = [ctx.radius(bodies[0]), ctx.radius(bodies[1])];
                let main = r[0] - r[1] - *value;
                if equations {
                    out[0] = main;
                    for k in 0..2 {
                        out[1 + k] = if ctx.radius_variable(bodies[k]) && r[k].v() <= ctx.lin() {
                            let s = ctx.aux(sqrt[k]);
                            r[k] - s * s
                        } else {
                            R::c(0.0)
                        };
                    }
                } else {
                    let mut e = main.abs();
                    if !ctx.least_motion() {
                        for k in 0..2 {
                            let s2 = if ctx.radius_variable(bodies[k]) {
                                let s = ctx.aux(sqrt[k]);
                                s * s
                            } else {
                                r[k].abs()
                            };
                            e = e + (r[k] - s2).abs();
                        }
                    }
                    out[0] = e;
                }
            }
            Self::OffsetCircles { geom, value, swap } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let (r1, r2) = (ctx.radius(a), ctx.radius(b));
                let e = if *swap { r2 - r1 } else { r1 - r2 };
                out[0] = abs_if(e - *value);
                out[1] = ctx.pose(b).origin().minus(ctx.pose(a).origin()).len();
            }
            Self::CircleVarDistance { geom, swap, var } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let (r1, r2) = (ctx.radius(a), ctx.radius(b));
                let e = if *swap { r2 - r1 } else { r1 - r2 };
                out[0] = abs_if(e - ctx.dim(*var, 1.0));
            }
            Self::OffsetCirclesVar { geom, swap, var } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let (r1, r2) = (ctx.radius(a), ctx.radius(b));
                let e = if *swap { r2 - r1 } else { r1 - r2 };
                out[0] = abs_if(e - ctx.dim(*var, 1.0));
                out[1] = ctx.pose(b).origin().minus(ctx.pose(a).origin()).len();
            }
            Self::CoincidentPoints {
                geom,
                local1,
                local2,
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                let d = p2.minus(p1);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::TangentCircles { geom, internal, .. } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let c1 = ctx.pose(a).origin();
                let c2 = ctx.pose(b).origin();
                let (r1, r2) = (ctx.radius(a), ctx.radius(b));
                let dist = c2.minus(c1).len();
                let target = if *internal { (r1 - r2).abs() } else { r1 + r2 };
                out[0] = dist - target;
            }
            Self::TangentLineCircle {
                geom, line1, line2, ..
            } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let l1 = pt(a, *line1);
                let d = pt(a, *line2).minus(l1);
                let c = ctx.pose(b).origin();
                let r = ctx.radius(b);
                let len = d.len();
                let dist = if len.v() > 0.0 {
                    c.minus(l1).cross(d) / len
                } else {
                    c.minus(l1).len()
                };
                out[0] = dist.abs() - r;
            }
            Self::PointOnCircle { geom, point } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let d = ctx.pose(b).origin().minus(pt(a, *point)).len();
                out[0] = abs_if(d - ctx.radius(b));
            }
            Self::RadiusDistance {
                geom,
                local1,
                local2,
                radius_body,
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                out[0] = abs_if(p2.minus(p1).len() - ctx.radius(*radius_body));
            }
            Self::SignedPointLineRadius {
                geom,
                point,
                line1,
                line2,
            } => {
                let a = geom.body_a.unwrap();
                let b = geom.body_b.unwrap();
                let sd = signed_point_line(pt(a, *point), pt(b, *line1), pt(b, *line2));
                out[0] = abs_if(sd - ctx.radius(a));
            }
            Self::SignedPointLineLimit {
                geom,
                point,
                line1,
                line2,
                value,
                at_most,
            } => {
                let b = geom.body_b.unwrap();
                let p = pt(geom.body_a.unwrap(), *point);
                let s = signed_point_line(p, pt(b, *line1), pt(b, *line2)) - *value;
                let broken = if *at_most { s.v() > 0.0 } else { s.v() < 0.0 };
                out[0] = if broken { abs_if(s) } else { R::c(0.0) };
            }
            Self::PointPointLimit {
                geom,
                local1,
                local2,
                value,
                at_most,
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                let d = p2.minus(p1).len();
                out[0] = one_sided(d, 1e-18, *value, *at_most, abs_if);
            }
            Self::PointLineLimit {
                point_body,
                point,
                line1_body,
                line1,
                line2_body,
                line2,
                value,
                at_most,
                ..
            } => {
                let p = pt(*point_body, *point);
                let l1 = pt(*line1_body, *line1);
                let dl = pt(*line2_body, *line2).minus(l1);
                let len = dl.len();
                let d = if len.v() > 0.0 {
                    p.minus(l1).cross(dl).abs() / len
                } else {
                    p.minus(l1).len()
                };
                out[0] = one_sided(d, 1e-9, *value, *at_most, abs_if);
            }
            Self::PointPointVarDistance {
                geom,
                local1,
                local2,
                var,
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                let dv = p2.minus(p1);
                let d2 = dv.x * dv.x + dv.y * dv.y;
                out[0] = if d2.v() < 1e-18 {
                    R::c(0.0)
                } else {
                    // The derivative along the variable is taken as −1 whatever its
                    // sign (the slope flips with the sign so that |v| keeps slope 1).
                    let v = ctx.dim(*var, 1.0);
                    let slope = if v.v() < 0.0 { -1.0 } else { 1.0 };
                    abs_if(d2.sqrt() - ctx.dim(*var, slope).abs())
                };
            }
            Self::PointLineVarDistance {
                point_body,
                point,
                line1_body,
                line1,
                line2_body,
                line2,
                var,
                ..
            } => {
                let p = pt(*point_body, *point);
                let l1 = pt(*line1_body, *line1);
                let u = pt(*line2_body, *line2).minus(l1).unit();
                let w = p.minus(l1);
                let along = w.dot(u);
                let d2 = w.dot(w) - along * along;
                out[0] = if d2.v() < 1e-9 {
                    R::c(0.0)
                } else {
                    abs_if(d2.sqrt() - ctx.dim(*var, 1.0))
                };
            }
            Self::SignedPointLineVarDistance {
                geom,
                point,
                line1,
                line2,
                var,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let l1 = pt(geom.body_b.unwrap(), *line1);
                let d = pt(geom.body_b.unwrap(), *line2).minus(l1);
                let len = d.len();
                let e = if len.v() > 0.0 {
                    p.minus(l1).cross(d) / len + ctx.dim(*var, -1.0)
                } else {
                    p.minus(l1).len()
                };
                out[0] = abs_if(e);
            }
            Self::PointOnLine {
                geom,
                point,
                line1,
                line2,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let (dx, dy) = (line2.x - line1.x, line2.y - line1.y);
                let local_len = dx.hypot(dy);
                if equations && local_len > 0.0 {
                    // The equation row is the line's normal form in its body's frame:
                    // `(R n)·(p − t) − n·l1`, n the local unit normal. It equals the
                    // distance below for a unit rotation.
                    let (nx, ny) = (dy / local_len, -dx / local_len);
                    let lp = ctx.pose(geom.body_b.unwrap());
                    let n = V2::new(lp.a00 * nx + lp.a01 * ny, lp.a10 * nx + lp.a11 * ny);
                    out[0] = n.dot(p.minus(lp.origin())) - R::c(nx * line1.x + ny * line1.y);
                    return;
                }
                let l1 = pt(geom.body_b.unwrap(), *line1);
                let l2 = pt(geom.body_b.unwrap(), *line2);
                let d = l2.minus(l1);
                let len = d.len();
                out[0] = if len.v() > 0.0 {
                    p.minus(l1).cross(d) / len
                } else {
                    p.minus(l1).len()
                };
            }
            Self::SymmetricDirections { .. }
            | Self::SymmetricLines { .. }
            | Self::SymmetricEllipses { .. }
            | Self::PerpendicularLineCurve { .. }
            | Self::TangentLineCurve { .. } => out[0] = R::c(0.0),
            Self::PerpendicularLineBSpline {
                geom,
                line1,
                line2,
                curve,
                param,
                ..
            } => {
                let (lb, cb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                // The parameter enters as a constant: it has no column.
                let t = ctx.aux(*param).v();
                let [c0, c1, _] = curve.eval(t, ctx.lin());
                let cpose = ctx.pose(cb);
                let on = cpose.point_r(c0.lift());
                let tan = cpose.point_r(c0.plus(c1).lift()).minus(on);
                let lpose = ctx.pose(lb);
                let local = V2::<f64>::new(line2.x - line1.x, line2.y - line1.y).unit();
                let l1 = lpose.point(*line1);
                let dir = lpose
                    .point(Local::pt(line1.x + local.x, line1.y + local.y))
                    .minus(l1);
                if equations {
                    out[0] = l1.x - on.x;
                    out[1] = l1.y - on.y;
                    out[2] = tan.dot(dir);
                } else {
                    let tl = tan.len();
                    let tu = if tl.v() > 1e-9 {
                        tan.scale(R::c(1.0) / tl)
                    } else {
                        tan
                    };
                    let du = dir.scale(R::c(1.0) / dir.len());
                    out[0] = du.dot(tu).abs() * 0.5 + on.minus(l1).cross(du).abs() * 0.5;
                }
            }
            Self::TangentLineBSpline {
                geom,
                line1,
                line2,
                curve,
                end_bias: Some(eb),
                ..
            } => {
                let (lb, cb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let [i0, i1] = curve.end_pair(V2::new(eb.x, eb.y));
                let cpose = ctx.pose(cb);
                let p0 = cpose.point(Local::pt(curve.points[i0].x, curve.points[i0].y));
                let p1 = cpose.point(Local::pt(curve.points[i1].x, curve.points[i1].y));
                let u = p1.minus(p0);
                let ul = u.len();
                let u = if ul.v() > 0.0 {
                    u.scale(R::c(1.0) / ul)
                } else {
                    u
                };
                let local = V2::<f64>::new(line2.x - line1.x, line2.y - line1.y).unit();
                let lpose = ctx.pose(lb);
                let l1 = lpose.point(*line1);
                let dir = lpose
                    .point(Local::pt(line1.x + local.x, line1.y + local.y))
                    .minus(l1);
                let du = dir.scale(R::c(1.0) / dir.len());
                // Built as pieces: the equations are never read.
                out[0] = (R::c(1.0) - u.dot(du).abs()).abs();
                if equations {
                    for o in out.iter_mut().skip(1).take(3) {
                        *o = R::c(0.0);
                    }
                }
            }
            Self::TangentLineBSpline {
                geom,
                line1,
                line2,
                curve,
                aux,
                foot,
                ..
            } => {
                let (lb, cb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let t = ctx.aux(aux[0]);
                let tc = t.v();
                // Zero valued, with the parameter's column: carries the hand-set columns.
                let dt = t - R::c(tc);
                let (lo, hi) = curve.range();
                let [c0, c1, c2] = curve.eval(tc.clamp(lo, hi), ctx.lin());
                let cpose = ctx.pose(cb);
                let on = cpose.point_r(c0.lift());
                let origin = cpose.point_r(V2::new(R::c(0.0), R::c(0.0)));
                let d1 = cpose.point_r(c1.lift()).minus(origin);
                let local = V2::<f64>::new(line2.x - line1.x, line2.y - line1.y).unit();
                let lpose = ctx.pose(lb);
                let l1 = lpose.point(*line1);
                let dir = lpose
                    .point(Local::pt(line1.x + local.x, line1.y + local.y))
                    .minus(l1);
                if equations {
                    let s = R::c(ctx.aux(aux[1]).v());
                    let lp = lpose.point(*foot);
                    let grounded = ctx.aux(aux[2]).v() != 0.0;
                    let (d1v, d2v) = {
                        let lo = cpose.point(Local::pt(0.0, 0.0));
                        let a = cpose.point(Local::pt(c1.x, c1.y)).minus(lo);
                        let b = cpose.point(Local::pt(c2.x, c2.y)).minus(lo);
                        (V2::new(a.x.v(), a.y.v()), V2::new(b.x.v(), b.y.v()))
                    };
                    let (k0, k1) = if grounded {
                        (d1v, d2v.scale(s.v()))
                    } else {
                        (V2::new(0.0, 0.0), d1v)
                    };
                    out[0] = lp.x - on.x - dt * R::c(k0.x);
                    out[1] = lp.y - on.y - dt * R::c(k0.y);
                    out[2] = dir.x - s * d1.x - dt * R::c(k1.x);
                    out[3] = dir.y - s * d1.y - dt * R::c(k1.y);
                } else {
                    let tl = d1.len();
                    let tu = if tl.v() > 0.0 {
                        d1.scale(R::c(1.0) / tl)
                    } else {
                        d1
                    };
                    let du = dir.scale(R::c(1.0) / dir.len());
                    out[0] = (R::c(1.0) - du.dot(tu).abs()).abs() * 0.5
                        + on.minus(l1).cross(du).abs() * 0.5;
                }
            }
            Self::PointOnPolyline {
                geom,
                point,
                polyline,
                param,
                ..
            } => {
                // The parameter enters as a constant: its column stays zero.
                let t = R::c(ctx.aux(*param).v());
                let p = pt(geom.body_a.unwrap(), *point);
                let e = ctx.pose(geom.body_b.unwrap()).point_r(polyline.point_at(t));
                let d = p.minus(e);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PointOnBSpline {
                geom,
                point,
                curve,
                param,
                fixed,
                ..
            } => {
                // A pinned parameter enters as a constant: it has no column.
                let t = if fixed.is_some() {
                    R::c(ctx.aux(*param).v())
                } else {
                    ctx.aux(*param)
                };
                let p = pt(geom.body_a.unwrap(), *point);
                let e = ctx
                    .pose(geom.body_b.unwrap())
                    .point_r(curve.eval(t, ctx.lin())[0]);
                let d = p.minus(e);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PatternSlot {
                geom,
                point,
                centre,
                k,
                radius,
                var,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let pose = ctx.pose(geom.body_b.unwrap());
                let c = pose.point(*centre);
                // The reference axis turned by the body (its rotation as is).
                let x = pose.point(Local::pt(centre.x + 1.0, centre.y)).minus(c);
                let a = ctx.dim(*var, 1.0) * R::c(*k);
                let (s, co) = (a.sin(), a.cos());
                let r = R::c(*radius);
                let q = c.plus(x.scale(co * r)).plus(x.perp().scale(s * r));
                let d = p.minus(q);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PatternAxesSlot {
                geom,
                second,
                point,
                dirs,
                cell,
                vars,
                aux,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let first = ctx.pose(geom.body_b.unwrap());
                let step = |i: usize| {
                    R::c(cell[i]) * vars[i].map_or_else(|| ctx.aux(aux[i]), |v| ctx.dim(v, 1.))
                };
                let q = first
                    .origin()
                    .plus(first.dir(dirs[0]).scale(step(0)))
                    .plus(ctx.pose(*second).dir(dirs[1]).scale(step(1)));
                let d = p.minus(q);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PatternGridSlot {
                geom,
                point,
                origin,
                dir1,
                dir2,
                cell,
                spacing,
                vars,
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let pose = ctx.pose(geom.body_b.unwrap());
                let s = |k: usize| match vars[k] {
                    Some(v) => ctx.dim(v, 1.0),
                    None => R::c(spacing[k]),
                };
                let a = s(0) * R::c(cell[0]);
                let b = s(1) * R::c(cell[1]);
                let local = |x: R, y: R| V2::new(x, y);
                let q_local = local(
                    a * R::c(dir1.x) + R::c(origin.x) + b * R::c(dir2.x),
                    a * R::c(dir1.y) + R::c(origin.y) + b * R::c(dir2.y),
                );
                let q = pose.point_r(q_local);
                let d = p.minus(q);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PointOnCurve {
                geom,
                point,
                curve,
                param,
                fixed,
                ..
            } => {
                // The host gives the point and its tangent: the curve point enters to
                // first order in the parameter (a pinned parameter has no column).
                let t = ctx.aux(*param);
                let [c0, c1, _] = curve.eval(t.v());
                let dt = if fixed.is_some() {
                    R::c(0.0)
                } else {
                    t - R::c(t.v())
                };
                let on = V2::new(R::c(c0.x) + dt * c1.x, R::c(c0.y) + dt * c1.y);
                let p = pt(geom.body_a.unwrap(), *point);
                let e = ctx.pose(geom.body_b.unwrap()).point_r(on);
                let d = p.minus(e);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::PerpendicularLineEllipse {
                geom,
                line1,
                line2,
                ellipse,
                angle,
                aux,
                ..
            }
            | Self::TangentLineEllipse {
                geom,
                line1,
                line2,
                ellipse,
                angle,
                aux,
                ..
            } => {
                let tangent = matches!(self, Self::TangentLineEllipse { .. });
                let (lb, eb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let t = ctx.aux(aux[0]);
                let sigma = ctx.aux(aux[1]);
                let lpose = ctx.pose(lb);
                let epose = ctx.pose(eb);
                // The line's unit direction, turned with its body.
                let local = V2::<f64>::new(line2.x - line1.x, line2.y - line1.y).unit();
                let l1 = lpose.point(*line1);
                let dir = lpose
                    .point(Local::pt(line1.x + local.x, line1.y + local.y))
                    .minus(l1);
                let e = epose.point_r(ellipse.point(t));
                let (c, s) = (angle.cos(), angle.sin());
                let turn = |v: V2<R>| V2::new(v.x * c - v.y * s, v.x * s + v.y * c);
                let world = |v: V2<R>| epose.point_r(v).minus(epose.origin());
                if equations {
                    // The point the ellipse point must reach: the mate point, or for a
                    // tangency the foot of the ellipse point on the line, held on the
                    // line's body.
                    let target = match self {
                        Self::PerpendicularLineEllipse {
                            mate: Some((mb, mp)),
                            linked: false,
                            ..
                        } => Some(ctx.pose(*mb).point(*mp)),
                        Self::TangentLineEllipse { linked: false, .. } => {
                            let (o, d) = (l1.val(), dir.val().unit());
                            let ev = e.val();
                            let foot = o.plus(d.scale(ev.minus(o).dot(d)));
                            let at = lpose.val().inverse_point(foot);
                            Some(lpose.point(Local::pt(at.x, at.y)))
                        }
                        _ => None,
                    };
                    let mut k = 0;
                    if let Some(m) = target {
                        out[0] = m.x - e.x;
                        out[1] = m.y - e.y;
                        k = 2;
                    }
                    let n = if tangent {
                        world(turn(ellipse.tangent(t)))
                    } else {
                        world(turn(ellipse.normal(t)))
                    };
                    out[k] = dir.x - sigma * n.x;
                    out[k + 1] = dir.y - sigma * n.y;
                    out[k + 2] = if sigma.v().abs() < ctx.lin() {
                        sigma * sigma - ctx.lin() * ctx.lin()
                    } else {
                        R::c(0.0)
                    };
                } else {
                    let tan = world(turn(ellipse.tangent(t)));
                    let tl = tan.len();
                    let tan = if tl.v() > 1e-9 {
                        tan.scale(R::c(1.0) / tl)
                    } else {
                        tan
                    };
                    let dl = dir.len();
                    let du = dir.scale(R::c(1.0) / dl);
                    let off = e.minus(l1).cross(du).abs();
                    out[0] = if tangent {
                        (R::c(1.0) - du.dot(tan).abs()).abs() + off
                    } else {
                        du.dot(tan).abs() + off
                    };
                }
            }
            Self::TangentCurves {
                geom,
                curve1,
                curve2,
                aux,
                ..
            } => {
                let (pa, pb) = (
                    ctx.pose(geom.body_a.unwrap()),
                    ctx.pose(geom.body_b.unwrap()),
                );
                let (p1, d1) = host_point(&pa, curve1.as_ref(), ctx.aux(aux[0]));
                let (p2, d2) = host_point(&pb, curve2.as_ref(), ctx.aux(aux[1]));
                let sigma = ctx.aux(aux[2]);
                if equations {
                    let d = p1.minus(p2);
                    out[0] = d.x;
                    out[1] = d.y;
                    out[2] = d1.x - sigma * d2.x;
                    out[3] = d1.y - sigma * d2.y;
                    // A step of 1e-9 on the factor while it is below 1e-9.
                    out[4] = if sigma.v() < 1e-9 {
                        sigma - R::c(sigma.v()) - 1e-9
                    } else {
                        R::c(0.0)
                    };
                } else {
                    let (u1, u2) = (d1.unit(), d2.unit());
                    out[0] = p1.minus(p2).len() + (R::c(1.0) - u1.dot(u2)).abs();
                }
            }
            Self::TangentCircleCurve {
                geom, curve, aux, ..
            } => {
                let (cb, kb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let c = ctx.pose(cb).origin();
                let r = ctx.radius(cb);
                let (p, d1) = host_point(&ctx.pose(kb), curve.as_ref(), ctx.aux(aux[0]));
                let dp = p.minus(c);
                let dl = dp.len();
                if equations {
                    if d1.val().len() >= 1e-9 {
                        let q = dp.val();
                        out[0] = if q.dot(q) >= 1e-18 { dl - r } else { R::c(0.0) };
                        // The centre against the line through the curve point normal to
                        // the curve.
                        out[1] = c.minus(p).dot(d1.unit());
                    } else {
                        out[0] = R::c(0.0);
                        out[1] = R::c(0.0);
                    }
                } else {
                    let u = if dl.v() > 1e-9 {
                        dp.scale(R::c(1.0) / dl)
                    } else {
                        dp
                    };
                    out[0] = d1.unit().dot(u).abs() + (dl - r).abs();
                }
            }
            Self::TangentEllipseCurve {
                geom,
                ellipse,
                curve,
                aux,
                ..
            } => {
                let (eb, kb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let ep = ctx.pose(eb);
                let te = ctx.aux(aux[0]);
                let e = ep.point_r(ellipse.point(te));
                let tan = ep.point_r(ellipse.tangent(te)).minus(ep.origin());
                let (p, d1) = host_point(&ctx.pose(kb), curve.as_ref(), ctx.aux(aux[1]));
                let sigma = ctx.aux(aux[2]);
                if equations {
                    let d = p.minus(e);
                    out[0] = d.x;
                    out[1] = d.y;
                    out[2] = d1.x - sigma * tan.x;
                    out[3] = d1.y - sigma * tan.y;
                    out[4] = if sigma.v().abs() < ctx.lin() {
                        sigma * sigma - ctx.lin() * ctx.lin()
                    } else {
                        R::c(0.0)
                    };
                } else {
                    let unit = |v: V2<R>| {
                        let l = v.len();
                        if l.v() > 1e-9 {
                            v.scale(R::c(1.0) / l)
                        } else {
                            v
                        }
                    };
                    out[0] = (R::c(1.0) - unit(tan).dot(d1.unit()).abs()).abs() * 0.5
                        + p.minus(e).len() * 0.5;
                }
            }
            Self::EqualEllipses {
                ellipse1, ellipse2, ..
            } => {
                // No equation rows: only the met row is written.
                if !equations {
                    out[0] = R::c(
                        (ellipse1.b - ellipse2.b).abs() * 0.5
                            + (ellipse1.a - ellipse2.a).abs() * 0.5,
                    );
                }
            }
            Self::TangentEllipses {
                geom,
                ellipse1,
                ellipse2,
                angle,
                aux,
                ..
            } => {
                let (p1, p2) = (
                    ctx.pose(geom.body_a.unwrap()),
                    ctx.pose(geom.body_b.unwrap()),
                );
                let (t1, t2, sigma) = (ctx.aux(aux[0]), ctx.aux(aux[1]), ctx.aux(aux[2]));
                let e1 = p1.point_r(ellipse1.point(t1));
                let e2 = p2.point_r(ellipse2.point(t2));
                let (ca, sa) = (angle.cos(), angle.sin());
                let turn = |v: V2<R>| V2::new(v.x * ca - v.y * sa, v.x * sa + v.y * ca);
                let w1 = |v: V2<R>| p1.point_r(v).minus(p1.origin());
                let w2 = |v: V2<R>| p2.point_r(v).minus(p2.origin());
                if equations {
                    let d = e1.minus(e2);
                    out[0] = d.x;
                    out[1] = d.y;
                    let r1 = w1(turn(ellipse1.tangent(t1)));
                    let tt2 = w2(ellipse2.tangent(t2));
                    out[2] = r1.x - sigma * tt2.x;
                    out[3] = r1.y - sigma * tt2.y;
                    out[4] = if sigma.v().abs() < 1e-9 {
                        sigma * sigma - 1e-18
                    } else {
                        R::c(0.0)
                    };
                } else {
                    let unit = |v: V2<R>| {
                        let l = v.len();
                        if l.v() > 1e-9 {
                            v.scale(R::c(1.0) / l)
                        } else {
                            v
                        }
                    };
                    let r1 = w1(turn(unit(ellipse1.tangent(t1))));
                    let u2 = unit(w2(ellipse2.tangent(t2)));
                    out[0] = (R::c(1.0) - u2.dot(r1).abs()).abs() + e1.minus(e2).len();
                }
            }
            Self::TangentCircleEllipse {
                geom,
                ellipse,
                angle,
                tangent_point,
                anchor,
                aux,
                ..
            } => {
                let (cb, eb) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let t = ctx.aux(aux[0]);
                let epose = ctx.pose(eb);
                let c = ctx.pose(cb).origin();
                let r = ctx.radius(cb);
                let e = epose.point_r(ellipse.point(t));
                let (ca, sa) = (angle.cos(), angle.sin());
                let tan = ellipse.tangent(t);
                let tan = V2::new(tan.x * ca - tan.y * sa, tan.x * sa + tan.y * ca);
                let tan = epose.point_r(tan).minus(epose.origin());
                let tl = tan.len();
                let that = if tl.v() > 1e-9 {
                    tan.scale(R::c(1.0) / tl)
                } else {
                    tan
                };
                let d = e.minus(c);
                let dl = d.len();
                if equations {
                    let q = d.val();
                    out[0] = if q.dot(q) >= 1e-18 { dl - r } else { R::c(0.0) };
                    // The centre against the line through the ellipse point normal to
                    // the tangent.
                    out[1] = c.minus(e).dot(tan.unit());
                    if let (Some((tb, tp)), Some(an)) = (tangent_point, anchor) {
                        let w = ctx.pose(*tb).point(*tp).minus(epose.point(*an));
                        out[2] = w.x;
                        out[3] = w.y;
                    }
                } else {
                    let u = if dl.v() > 1e-9 {
                        d.scale(R::c(1.0) / dl)
                    } else {
                        d
                    };
                    out[0] = u.dot(that).abs() * 0.5 + (dl - r).abs() * 0.5;
                    if let (Some((tb, tp)), Some(an)) = (tangent_point, anchor) {
                        out[1] = ctx.pose(*tb).point(*tp).minus(epose.point(*an)).len();
                    }
                }
            }
            Self::PointOnEllipse {
                geom,
                point,
                ellipse,
                param,
                ..
            } => {
                let p = pt(geom.body_a.unwrap(), *point);
                let e = ctx
                    .pose(geom.body_b.unwrap())
                    .point_r(ellipse.point(ctx.aux(*param)));
                let d = p.minus(e);
                if equations {
                    out[0] = d.x;
                    out[1] = d.y;
                } else {
                    out[0] = d.len();
                }
            }
            Self::SymmetricCircles {
                geom,
                line1,
                line2,
                line_body,
            } => {
                let (a, b) = (geom.body_a.unwrap(), geom.body_b.unwrap());
                let c1 = ctx.pose(a).origin();
                let c2 = ctx.pose(b).origin();
                let l1 = pt(*line_body, *line1);
                let d = pt(*line_body, *line2).minus(l1);
                let u = d.scale(R::c(1.0) / d.len());
                let n = V2::new(-u.y, u.x);
                let sd = u.cross(c1.minus(l1));
                let image = c1.minus(n.scale(sd + sd));
                out[0] = image.minus(c2).len() + (ctx.radius(a) - ctx.radius(b)).abs();
            }
            Self::MirroredPoints {
                geom,
                local1,
                local2,
                line1,
                line1_body,
                line2,
                line2_body,
                ..
            } => {
                let p1 = pt(geom.body_a.unwrap(), *local1);
                let p2 = pt(geom.body_b.unwrap(), *local2);
                let l1 = pt(*line1_body, *line1);
                let l2 = pt(*line2_body, *line2);
                let m = p1.plus(p2).scale(R::c(0.5));
                let d = l2.minus(l1);
                let len = d.len();
                if len.v() > 0.0 {
                    // Midpoint on the line.
                    out[0] = m.minus(l1).cross(d) / len;
                    // Segment perpendicular to the line.
                    out[1] = p2.minus(p1).dot(d);
                } else {
                    out[0] = m.x - l1.x;
                    out[1] = m.y - l1.y;
                }
            }
        }
    }

    /// The safe public evaluator — the same rows as [`Self::residuals`], but an
    /// invalid operand index (the pose closure answers `None`) or a `row_offset` whose
    /// end overflows is reported as [`SolverError::InvalidHandle`] instead of panicking
    /// on slice indexing / resize. Valid input produces exactly the unchecked rows.
    pub fn try_residuals<F>(
        &self,
        row_offset: usize,
        pose: F,
        out: &mut Vec<f64>,
    ) -> Result<(), SolverError>
    where
        F: Fn(usize) -> Option<(f64, f64, f64, f64)>,
    {
        // Reject an offset that cannot address this constraint's rows before resizing.
        row_offset
            .checked_add(self.rows())
            .ok_or(SolverError::InvalidHandle)?;
        // Pre-validate every body index the evaluation will pass to the pose closure:
        // `bodies()` covers the geom pair plus the per-variant body fields, which is
        // exactly the set `residuals` dereferences.
        for &b in &self.bodies() {
            if pose(b).is_none() {
                return Err(SolverError::InvalidHandle);
            }
        }
        // The wrap is total: the indices it will be called with are the pre-validated
        // ones; the NaN sentinel only keeps a future variant that grows a new body
        // reference off the silent-wrong-number path (NaN poisons the residual scan).
        let pose_total = |i: usize| pose(i).unwrap_or((f64::NAN, f64::NAN, f64::NAN, f64::NAN));
        self.residuals(row_offset, pose_total, out);
        Ok(())
    }
}

/// The signed distance of `p` from the line `l1 → l2`, positive on its left (the distance
/// from `l1` when the line has no length).
fn signed_point_line<R: Real>(p: V2<R>, l1: V2<R>, l2: V2<R>) -> R {
    let d = l2.minus(l1);
    let len = d.len();
    if len.v() > 0.0 {
        d.cross(p.minus(l1)) / len
    } else {
        p.minus(l1).len()
    }
}

/// The row of a one-sided distance bound: `d − value` while it breaks the bound (above it
/// for `at_most`, below it otherwise), zero while the bound holds or `d²` is below
/// `floor`.
fn one_sided<R: Real>(d: R, floor: f64, value: f64, at_most: bool, abs_if: impl Fn(R) -> R) -> R {
    if d.v() * d.v() < floor {
        return R::c(0.0);
    }
    let s = d - value;
    let broken = if at_most { s.v() > 0.0 } else { s.v() < 0.0 };
    if broken { abs_if(s) } else { R::c(0.0) }
}

/// Convenience: build the pose closure over a body slice with radii.
pub fn pose_fn(bodies: &[RigidBody], radii: &[f64]) -> impl Fn(usize) -> (f64, f64, f64, f64) {
    move |i: usize| {
        let b = &bodies[i];
        (b.x, b.y, b.angle, radii.get(i).copied().unwrap_or(0.0))
    }
}

/// The safe companion to [`pose_fn`] — the closure answers `None` for an index
/// outside `bodies` instead of panicking on slice indexing. Feed it to
/// [`Constraint2D::try_residuals`].
pub fn pose_fn_checked(
    bodies: &[RigidBody],
    radii: &[f64],
) -> impl Fn(usize) -> Option<(f64, f64, f64, f64)> {
    move |i: usize| {
        let b = bodies.get(i)?;
        Some((b.x, b.y, b.angle, radii.get(i).copied().unwrap_or(0.0)))
    }
}

/// A host curve's point and first derivative at parameter `t`, in world coordinates of
/// `pose`, to first order in `t` (the host gives the point and its first two
/// derivatives at the plain value).
fn host_point<R: Real>(pose: &Pose<R>, curve: &dyn crate::geom::HostCurve, t: R) -> (V2<R>, V2<R>) {
    let [c0, c1, c2] = curve.eval(t.v());
    let dt = t - R::c(t.v());
    let p = pose.point_r(V2::new(R::c(c0.x) + dt * c1.x, R::c(c0.y) + dt * c1.y));
    let d = pose
        .point_r(V2::new(R::c(c1.x) + dt * c2.x, R::c(c1.y) + dt * c2.y))
        .minus(pose.origin());
    (p, d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid::RigidBody;

    fn bodies() -> Vec<RigidBody> {
        vec![
            RigidBody::new(0, 0.0, 0.0, 0.0),
            RigidBody::new(1, 3.0, 4.0, 0.0),
        ]
    }

    fn radii() -> Vec<f64> {
        vec![1.0, 2.0]
    }

    #[test]
    fn point_distance_residual() {
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bodies(), &radii()), &mut out);
        assert!((out[0] - 0.0).abs() < 1e-12);
    }

    #[test]
    fn an_unsigned_angle_residual() {
        let mut bs = bodies();
        bs[1].angle = std::f64::consts::FRAC_PI_2;
        let c = Constraint2D::Angle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
            value: std::f64::consts::FRAC_PI_2,
            ty: AngleType::Unsigned,
            mode: AngleMode::Equal,
            partner: None,
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &radii()), &mut out);
        assert!(out[0].abs() < 1e-12);
    }

    #[test]
    fn an_unsigned_angle_ignores_the_sense_of_the_turn() {
        // The residual compares the unsigned angle between the directions with the
        // magnitude of the normalised target, so a turn of +3π/4 meets a target of
        // -3π/4, and a target a full turn away (5π/4 ≡ -3π/4) too.
        let quarter = std::f64::consts::FRAC_PI_4;
        let mut bs = bodies();
        bs[1].angle = 3.0 * quarter; // d2 at +3π/4
        for value in [-3.0 * quarter, 3.0 * quarter, 5.0 * quarter] {
            let c = Constraint2D::Angle {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                value,
                ty: AngleType::Unsigned,
                mode: AngleMode::Equal,
                partner: None,
            };
            let mut out = Vec::new();
            c.residuals(0, pose_fn(&bs, &radii()), &mut out);
            assert!(out[0].abs() < 1e-12, "target {value}: residual {}", out[0]);
            c.equations(0, pose_fn(&bs, &radii()), &mut out);
            assert!(out[0].abs() < 1e-12, "target {value}: equation {}", out[0]);
        }
        // A 3π/4 turn against a π/4 target: the residual is the unsigned difference π/2.
        let c = Constraint2D::Angle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
            value: -quarter,
            ty: AngleType::Unsigned,
            mode: AngleMode::Equal,
            partner: None,
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &radii()), &mut out);
        assert!(
            (out[0] - 2.0 * quarter).abs() < 1e-12,
            "residual {}",
            out[0]
        );
    }

    #[test]
    fn point_distance_compares_the_target_by_magnitude() {
        // Points 5 apart: a target of -5 is met, a target of 10 leaves |5 - 10| = 5.
        let c = |value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = Vec::new();
        c(-5.0).residuals(0, pose_fn(&bodies(), &radii()), &mut out);
        assert!(out[0].abs() < 1e-12);
        c(10.0).residuals(0, pose_fn(&bodies(), &radii()), &mut out);
        assert!((out[0] - 5.0).abs() < 1e-12);
        // The equation keeps the sign so the solver sees the direction to move.
        c(10.0).equations(0, pose_fn(&bodies(), &radii()), &mut out);
        assert!((out[0] + 5.0).abs() < 1e-12);
    }

    #[test]
    fn coincident_points_have_one_distance_row() {
        let c = Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        };
        assert_eq!(c.rows(), 1);
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bodies(), &radii()), &mut out);
        // The residual is the distance between (0, 0) and (3, 4).
        assert_eq!(out.len(), 1);
        assert!((out[0] - 5.0).abs() < 1e-12);
        // The solver drives the two coordinate differences p2 - p1 = (3, 4).
        assert_eq!(c.eq_rows(), 2);
        c.equations(0, pose_fn(&bodies(), &radii()), &mut out);
        assert!((out[0] - 3.0).abs() < 1e-12);
        assert!((out[1] - 4.0).abs() < 1e-12);
    }

    #[test]
    fn tangent_circles_internal_and_external() {
        let mut bs = bodies();
        bs[1] = RigidBody::new(1, 3.0, 0.0, 0.0);
        let rs = vec![1.0, 2.0];
        let ext = Constraint2D::TangentCircles {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            internal: false,
            gap: 0.0,
        };
        let mut out = Vec::new();
        ext.residuals(0, pose_fn(&bs, &rs), &mut out);
        assert!((out[0] - 0.0).abs() < 1e-12); // 3 = 1 + 2
        let int = Constraint2D::TangentCircles {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            internal: true,
            gap: 0.0,
        };
        int.residuals(0, pose_fn(&bs, &rs), &mut out);
        assert!((out[0] - 2.0).abs() < 1e-12); // 3 - |1-2| = 2
    }

    #[test]
    fn mirrored_points_rows() {
        // True mirror images about the x axis: p1 = (-1, 1), p2 = (-1, -1). A mirror about
        // the x axis maps (x, y) -> (x, -y), so both the midpoint on the line and the
        // segment perpendicular to it must hold.
        let bs = vec![
            RigidBody::new(0, -1.0, 1.0, 0.0),
            RigidBody::new(1, -1.0, -1.0, 0.0),
            RigidBody::new(2, 0.0, 0.0, 0.0),
        ];
        // Line: the X axis (two points at y=0 on body 2).
        let c = Constraint2D::MirroredPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            line1: Local::pt(0.0, 0.0),
            line1_body: 2,
            line2: Local::pt(1.0, 0.0),
            line2_body: 2,
            value: 0.0,
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &[0.0; 3]), &mut out);
        assert!(out[0].abs() < 1e-12); // midpoint (-1, 0) on the x-axis line
        assert!(out[1].abs() < 1e-12); // segment (0, -2) perpendicular to line dir (1, 0)
    }

    #[test]
    fn mirrored_points_off_the_line_leave_a_nonzero_residual() {
        // (-1, 0) and (1, 0) are NOT mirror images about the x axis (the mirror of
        // (-1, 0) is (-1, 0) itself). The midpoint still lies on the x axis, but the
        // segment is parallel to the line, so row 1 is the segment's projection on the
        // line direction: 2, not 0.
        let bs = vec![
            RigidBody::new(0, -1.0, 0.0, 0.0),
            RigidBody::new(1, 1.0, 0.0, 0.0),
            RigidBody::new(2, 0.0, 0.0, 0.0),
        ];
        let c = Constraint2D::MirroredPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            line1: Local::pt(0.0, 0.0),
            line1_body: 2,
            line2: Local::pt(1.0, 0.0),
            line2_body: 2,
            value: 0.0,
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &[0.0; 3]), &mut out);
        assert!(out[0].abs() < 1e-12); // midpoint (0, 0) on the line
        assert!((out[1] - 2.0).abs() < 1e-12); // segment (2, 0) projected on (1, 0)
    }

    #[test]
    fn residuals_poison_rows_on_missing_operands() {
        // A directly constructed constraint with a missing geometry operand degrades
        // to NaN rows (a failed solve) instead of panicking on an unwrap.
        let bs = bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: None,
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &radii()), &mut out);
        assert_eq!(out.len(), 1);
        assert!(out[0].is_nan());
        // A two-row equation set poisons both rows.
        let m = Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: None,
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        };
        let mut out = Vec::new();
        m.equations(0, pose_fn(&bs, &radii()), &mut out);
        assert_eq!(out.len(), 2);
        assert!(out.iter().all(|r| r.is_nan()));
    }

    // The safe public evaluator reports invalid indices/offsets instead of panicking.

    #[test]
    fn try_residuals_rejects_out_of_range_operand() {
        let bs = bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(5),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = vec![7.0];
        let err = c
            .try_residuals(0, pose_fn_checked(&bs, &radii()), &mut out)
            .unwrap_err();
        assert_eq!(err, SolverError::InvalidHandle);
        // The failed evaluation leaves `out` untouched.
        assert_eq!(out, vec![7.0]);
    }

    #[test]
    fn try_residuals_rejects_out_of_range_explicit_body() {
        // PointLineDistance carries its body indices in explicit fields, not the geom pair.
        let bs = bodies();
        let c = Constraint2D::PointLineDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            point: Local::pt(0.0, 0.0),
            point_body: 7,
            line1: Local::pt(0.0, 0.0),
            line1_body: 0,
            line2: Local::pt(1.0, 0.0),
            line2_body: 1,
            value: 1.0,
        };
        let mut out = Vec::new();
        assert_eq!(
            c.try_residuals(0, pose_fn_checked(&bs, &radii()), &mut out)
                .unwrap_err(),
            SolverError::InvalidHandle
        );
    }

    #[test]
    fn try_residuals_rejects_overflowing_row_offset() {
        let bs = bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = Vec::new();
        // usize::MAX with one row, and one below it with two rows, both overflow.
        assert_eq!(
            c.try_residuals(usize::MAX, pose_fn_checked(&bs, &radii()), &mut out)
                .unwrap_err(),
            SolverError::InvalidHandle
        );
        let m = Constraint2D::MirroredPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            line1: Local::pt(0.0, 0.0),
            line1_body: 0,
            line2: Local::pt(1.0, 0.0),
            line2_body: 1,
            value: 0.0,
        };
        assert_eq!(
            m.try_residuals(usize::MAX - 1, pose_fn_checked(&bs, &radii()), &mut out)
                .unwrap_err(),
            SolverError::InvalidHandle
        );
    }

    #[test]
    fn try_residuals_matches_unchecked_on_valid_input() {
        let bs = bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut unchecked = vec![9.0, 9.0, 9.0];
        c.residuals(1, pose_fn(&bs, &radii()), &mut unchecked);
        let mut checked = vec![9.0, 9.0, 9.0];
        c.try_residuals(1, pose_fn_checked(&bs, &radii()), &mut checked)
            .unwrap();
        assert_eq!(checked, unchecked);
        // (0,0) to (3,4) is exactly the constraint value: the residual row is 0.
        assert_eq!(checked[1], 0.0);
    }

    #[test]
    fn try_residuals_missing_operand_still_poisons_rows() {
        // The NaN path for a missing operand survives the safe evaluator: a missing operand is a valid
        // (poisoned) evaluation, not an invalid index.
        let bs = bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: None,
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut out = Vec::new();
        c.try_residuals(0, pose_fn_checked(&bs, &radii()), &mut out)
            .unwrap();
        assert_eq!(out.len(), 1);
        assert!(out[0].is_nan());
    }

    #[test]
    fn pose_fn_checked_bounds_the_index() {
        let bs = bodies();
        let rs = radii();
        let pose = pose_fn_checked(&bs, &rs);
        assert!(pose(0).is_some());
        assert!(pose(1).is_some());
        assert!(pose(2).is_none());
        assert_eq!(pose(1).unwrap(), (3.0, 4.0, 0.0, 2.0));
    }
}

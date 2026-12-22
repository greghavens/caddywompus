//! The 2D constraint set: each constraint is one or more
//! residual equations over the system variables, with the residual evaluated from the current
//! body poses. The Jacobian rows are differentiated numerically by the system (central
//! differences), which keeps the equation set exact and the code small; Newton convergence is
//! unaffected because the fixed point is the exact residual zero.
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

use crate::rigid::RigidBody;
use crate::system::SolverError;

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
    /// Angle between two directions over `(body1, dir1, body2, dir2, value)`. The residual
    /// is the unsigned angle between the unit directions minus the magnitude of the target
    /// normalised into (-π, π]: the sense of the turn is not checked.
    DirectionAngle {
        geom: BodyPair,
        dir1: Local,
        dir2: Local,
        value: f64,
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
    /// Line-line perpendicularity — directions perpendicular.
    Perpendicular {
        geom: BodyPair,
        dir1: Local,
        dir2: Local,
    },
    /// Line-line parallelism — directions parallel.
    Parallel {
        geom: BodyPair,
        dir1: Local,
        dir2: Local,
    },
    /// Tangency of two circles: external (`value` = r1 + r2 sense) or internal.
    TangentCircles { geom: BodyPair, internal: bool },
    /// A point of body1 lies on the line through two points of body2.
    PointOnLine {
        geom: BodyPair,
        point: Local,
        line1: Local,
        line2: Local,
    },
    /// Symmetry: the midpoint of the two points lies on the line and the segment is
    /// perpendicular to it — two residual rows.
    MirroredPoints {
        geom: BodyPair,
        local1: Local,
        local2: Local,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
    },
}

impl Constraint2D {
    /// The bodies this constraint touches.
    #[must_use]
    pub fn geom(&self) -> BodyPair {
        match self {
            Self::PointPointDistance { geom, .. }
            | Self::PointLineDistance { geom, .. }
            | Self::DirectionAngle { geom, .. }
            | Self::EqualRadii { geom }
            | Self::CoincidentPoints { geom, .. }
            | Self::Perpendicular { geom, .. }
            | Self::Parallel { geom, .. }
            | Self::TangentCircles { geom, .. }
            | Self::PointOnLine { geom, .. }
            | Self::MirroredPoints { geom, .. } => *geom,
        }
    }

    /// Whether the geometry-pair operands the constraint evaluates against are present.
    /// `PointLineDistance` evaluates its explicit body fields (always present); every other variant
    /// evaluates its `geom` pair, so both entries must be set.
    #[must_use]
    pub fn pair_operands_present(&self) -> bool {
        match self {
            Self::PointLineDistance { .. } => true,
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
            Self::MirroredPoints { .. } => 2,
            _ => 1,
        }
    }

    /// Whether the residual row at `row` of this constraint is an angular row (compared
    /// against the angular tolerance rather than the linear one). Only `DirectionAngle`
    /// carries angular rows.
    #[must_use]
    pub fn row_is_angular(&self, row: usize) -> bool {
        matches!(self, Self::DirectionAngle { .. }) && row == 0
    }

    /// Number of equation rows the numeric solver drives to zero ([`Self::equations`]).
    /// The equations have exactly the zero set of the residual rows but stay smooth where
    /// the residual has a kink: a coincidence solves its two coordinate differences
    /// instead of their distance.
    #[must_use]
    pub fn eq_rows(&self) -> usize {
        match self {
            Self::CoincidentPoints { .. } | Self::MirroredPoints { .. } => 2,
            _ => 1,
        }
    }

    /// Whether the equation row at `row` is angular (see [`Self::row_is_angular`]).
    #[must_use]
    pub fn eq_row_is_angular(&self, row: usize) -> bool {
        matches!(self, Self::DirectionAngle { .. }) && row == 0
    }

    /// Whether the constraint carries a target value (distances and angles).
    #[must_use]
    pub fn has_value(&self) -> bool {
        matches!(
            self,
            Self::PointPointDistance { .. }
                | Self::PointLineDistance { .. }
                | Self::DirectionAngle { .. }
        )
    }

    /// The order the one-body solve applies constraints in (lower first, ties in creation
    /// order): angles at a multiple of π (and parallels) 0, other angles (and
    /// perpendiculars, and mirrored points through their perpendicular piece) 2,
    /// coincidences, point-point distances, point-line distances and tangencies 3, a point
    /// on a line 6, equal radii 14.
    #[must_use]
    pub fn placement_priority(&self) -> u8 {
        match self {
            Self::Parallel { .. } => 0,
            Self::DirectionAngle { value, .. } => {
                let pi = std::f64::consts::PI;
                let k = (value / pi).round();
                if (value - k * pi).abs() < 1e-12 { 0 } else { 2 }
            }
            Self::Perpendicular { .. } | Self::MirroredPoints { .. } => 2,
            Self::CoincidentPoints { .. }
            | Self::PointPointDistance { .. }
            | Self::PointLineDistance { .. }
            | Self::TangentCircles { .. } => 3,
            Self::PointOnLine { .. } => 6,
            Self::EqualRadii { .. } => 14,
        }
    }

    /// Variant name of this constraint, used in transcript records (journal records
    /// carry the call identity). Exhaustive: adding a variant forces an update here.
    #[must_use]
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::PointPointDistance { .. } => "PointPointDistance",
            Self::PointLineDistance { .. } => "PointLineDistance",
            Self::DirectionAngle { .. } => "DirectionAngle",
            Self::EqualRadii { .. } => "EqualRadii",
            Self::CoincidentPoints { .. } => "CoincidentPoints",
            Self::Perpendicular { .. } => "Perpendicular",
            Self::Parallel { .. } => "Parallel",
            Self::TangentCircles { .. } => "TangentCircles",
            Self::PointOnLine { .. } => "PointOnLine",
            Self::MirroredPoints { .. } => "MirroredPoints",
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
            } => {
                out.push(*point_body);
                out.push(*line1_body);
                out.push(*line2_body);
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
            other => {
                let g = other.geom();
                out.extend(g.body_a);
                out.extend(g.body_b);
            }
        }
        out
    }

    /// Evaluate the residual rows ([`Self::rows`]) the met test reads, given a pose
    /// function. `pose(body)` returns `(x, y, angle, radius)`.
    ///
    /// Unchecked fast path: `row_offset` must not overflow `rows()` and the pose closure
    /// must answer every body index in [`Self::bodies`] (the contract insertion validation
    /// and deletion remapping enforce). Public callers that cannot guarantee that should
    /// use [`Self::try_residuals`], which reports violations as [`SolverError::InvalidHandle`]
    /// instead of panicking.
    pub fn residuals<F>(&self, row_offset: usize, pose: F, out: &mut Vec<f64>)
    where
        F: Fn(usize) -> (f64, f64, f64, f64),
    {
        self.eval(row_offset, pose, out, false);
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
    pub fn equations<F>(&self, row_offset: usize, pose: F, out: &mut Vec<f64>)
    where
        F: Fn(usize) -> (f64, f64, f64, f64),
    {
        self.eval(row_offset, pose, out, true);
    }

    fn eval<F>(&self, row_offset: usize, pose: F, out: &mut Vec<f64>, equations: bool)
    where
        F: Fn(usize) -> (f64, f64, f64, f64),
    {
        let n = if equations {
            self.eq_rows()
        } else {
            self.rows()
        };
        out.resize(row_offset + n, 0.0);
        // A missing geometry operand poisons every row with NaN (which the solver's
        // NaN-propagating residual scan turns into a failed solve) instead of panicking on
        // an unwrap. Insertion-time validation keeps well-formed systems off this path;
        // only a directly constructed constraint can reach it. Body indices must be valid
        // for the pose closure — the same contract insertion validation enforces.
        if !self.pair_operands_present() {
            out[row_offset..row_offset + n].fill(f64::NAN);
            return;
        }
        let pt = |body: usize, l: Local| {
            let (x, y, a, _) = pose(body);
            let (cos, sin) = (a.cos(), a.sin());
            (x + cos * l.x - sin * l.y, y + sin * l.x + cos * l.y)
        };
        let dir = |body: usize, l: Local| {
            let (_, _, a, _) = pose(body);
            let (cos, sin) = (a.cos(), a.sin());
            let mut dx = cos * l.x - sin * l.y;
            let mut dy = sin * l.x + cos * l.y;
            let len = (dx * dx + dy * dy).sqrt();
            if len > 0.0 {
                dx /= len;
                dy /= len;
            }
            (dx, dy)
        };
        let pi = std::f64::consts::PI;
        let two_pi = 2.0 * pi;
        match self {
            Self::PointPointDistance {
                geom,
                local1,
                local2,
                value,
                signed,
                dir: d,
            } => {
                let (p1x, p1y) = pt(geom.body_a.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.body_b.unwrap(), *local2);
                out[row_offset] = if *signed {
                    // The distance carries the side of point 1 the reference direction
                    // puts point 2 on: a negative target asks for the opposite side.
                    let (dx, dy) = (p2x - p1x, p2y - p1y);
                    let side = if dx * d.x + dy * d.y < 0.0 { -1.0 } else { 1.0 };
                    let e = side * dx.hypot(dy) - *value;
                    if equations { e } else { e.abs() }
                } else {
                    // The target compares by absolute value: a negative target names
                    // the same distance as its magnitude.
                    let e = (p2x - p1x).hypot(p2y - p1y) - value.abs();
                    if equations { e } else { e.abs() }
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
                let (px, py) = pt(*point_body, *point);
                let (l1x, l1y) = pt(*line1_body, *line1);
                let (l2x, l2y) = pt(*line2_body, *line2);
                let (dx, dy) = (l2x - l1x, l2y - l1y);
                let len = dx.hypot(dy);
                let measured = if len > 0.0 {
                    ((px - l1x) * dy - (py - l1y) * dx).abs() / len
                } else {
                    (px - l1x).hypot(py - l1y)
                };
                // The target compares by absolute value, like the point-point distance.
                let e = measured - value.abs();
                out[row_offset] = if equations { e } else { e.abs() };
            }
            Self::DirectionAngle {
                geom,
                dir1,
                dir2,
                value,
            } => {
                let (d1x, d1y) = dir(geom.body_a.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.body_b.unwrap(), *dir2);
                let cross = d1x * d2y - d1y * d2x;
                let dot = d1x * d2x + d1y * d2y;
                // The target is normalised into (-π, π] and compared by magnitude with
                // the unsigned angle between the directions: the sense of the turn
                // does not matter.
                let mut target = (value + pi).rem_euclid(two_pi) - pi;
                if target == -pi {
                    target = pi;
                }
                let target = target.abs();
                let signed_angle = cross.atan2(dot);
                out[row_offset] = if equations {
                    // Smooth form: the signed angle against the target on the side the
                    // directions lie on, wrapped so a full turn is no error.
                    let side = if signed_angle < 0.0 { -1.0 } else { 1.0 };
                    let e = signed_angle - side * target;
                    (e + pi).rem_euclid(two_pi) - pi
                } else {
                    signed_angle.abs() - target
                };
            }
            Self::EqualRadii { geom } => {
                let (_, _, _, r1) = pose(geom.body_a.unwrap());
                let (_, _, _, r2) = pose(geom.body_b.unwrap());
                out[row_offset] = if equations { r1 - r2 } else { (r1 - r2).abs() };
            }
            Self::CoincidentPoints {
                geom,
                local1,
                local2,
            } => {
                let (p1x, p1y) = pt(geom.body_a.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.body_b.unwrap(), *local2);
                if equations {
                    out[row_offset] = p2x - p1x;
                    out[row_offset + 1] = p2y - p1y;
                } else {
                    out[row_offset] = (p2x - p1x).hypot(p2y - p1y);
                }
            }
            Self::Perpendicular {
                geom, dir1, dir2, ..
            } => {
                let (d1x, d1y) = dir(geom.body_a.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.body_b.unwrap(), *dir2);
                out[row_offset] = d1x * d2x + d1y * d2y;
            }
            Self::Parallel {
                geom, dir1, dir2, ..
            } => {
                let (d1x, d1y) = dir(geom.body_a.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.body_b.unwrap(), *dir2);
                out[row_offset] = d1x * d2y - d1y * d2x;
            }
            Self::TangentCircles { geom, internal } => {
                let (c1x, c1y, _, r1) = pose(geom.body_a.unwrap());
                let (c2x, c2y, _, r2) = pose(geom.body_b.unwrap());
                let dist = (c2x - c1x).hypot(c2y - c1y);
                let target = if *internal { (r1 - r2).abs() } else { r1 + r2 };
                out[row_offset] = dist - target;
            }
            Self::PointOnLine {
                geom,
                point,
                line1,
                line2,
            } => {
                let (px, py) = pt(geom.body_a.unwrap(), *point);
                let (l1x, l1y) = pt(geom.body_b.unwrap(), *line1);
                let (l2x, l2y) = pt(geom.body_b.unwrap(), *line2);
                let (dx, dy) = (l2x - l1x, l2y - l1y);
                let len = dx.hypot(dy);
                out[row_offset] = if len > 0.0 {
                    ((px - l1x) * dy - (py - l1y) * dx) / len
                } else {
                    (px - l1x).hypot(py - l1y)
                };
            }
            Self::MirroredPoints {
                geom,
                local1,
                local2,
                line1,
                line1_body,
                line2,
                line2_body,
            } => {
                let (p1x, p1y) = pt(geom.body_a.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.body_b.unwrap(), *local2);
                let (l1x, l1y) = pt(*line1_body, *line1);
                let (l2x, l2y) = pt(*line2_body, *line2);
                let mx = (p1x + p2x) / 2.0;
                let my = (p1y + p2y) / 2.0;
                let (dx, dy) = (l2x - l1x, l2y - l1y);
                let len = dx.hypot(dy);
                if len > 0.0 {
                    // Midpoint on the line.
                    out[row_offset] = ((mx - l1x) * dy - (my - l1y) * dx) / len;
                    // Segment perpendicular to the line.
                    out[row_offset + 1] = (p2x - p1x) * dx + (p2y - p1y) * dy;
                } else {
                    out[row_offset] = mx - l1x;
                    out[row_offset + 1] = my - l1y;
                }
            }
        }
    }

    /// P1: the safe public evaluator — the same rows as [`Self::residuals`], but an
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

/// Convenience: build the pose closure over a body slice with radii.
pub fn pose_fn(bodies: &[RigidBody], radii: &[f64]) -> impl Fn(usize) -> (f64, f64, f64, f64) {
    move |i: usize| {
        let b = &bodies[i];
        (b.x, b.y, b.angle, radii.get(i).copied().unwrap_or(0.0))
    }
}

/// P1: the safe companion to [`pose_fn`] — the closure answers `None` for an index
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
    fn direction_angle_residual_signed() {
        let mut bs = bodies();
        bs[1].angle = std::f64::consts::FRAC_PI_2;
        let c = Constraint2D::DirectionAngle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
            value: std::f64::consts::FRAC_PI_2,
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &radii()), &mut out);
        assert!(out[0].abs() < 1e-12);
    }

    #[test]
    fn direction_angle_residual_ignores_the_sense_of_the_turn() {
        // The residual compares the unsigned angle between the directions with the
        // magnitude of the normalised target, so a turn of +3π/4 meets a target of
        // -3π/4, and a target a full turn away (5π/4 ≡ -3π/4) too.
        let quarter = std::f64::consts::FRAC_PI_4;
        let mut bs = bodies();
        bs[1].angle = 3.0 * quarter; // d2 at +3π/4
        for value in [-3.0 * quarter, 3.0 * quarter, 5.0 * quarter] {
            let c = Constraint2D::DirectionAngle {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                value,
            };
            let mut out = Vec::new();
            c.residuals(0, pose_fn(&bs, &radii()), &mut out);
            assert!(out[0].abs() < 1e-12, "target {value}: residual {}", out[0]);
            c.equations(0, pose_fn(&bs, &radii()), &mut out);
            assert!(out[0].abs() < 1e-12, "target {value}: equation {}", out[0]);
        }
        // A 3π/4 turn against a π/4 target: the residual is the unsigned difference π/2.
        let c = Constraint2D::DirectionAngle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
            value: -quarter,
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

    // P1: the safe public evaluator reports invalid indices/offsets instead of panicking.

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

//! The per-body freedom analysis: freedom bookkeeping over the constraint graph, then
//! probe solves for the bodies left with a single freedom.
//!
//! Every body starts with its own freedoms (a free 2D body has one rotational and two
//! translational, a rotation-locked one no rotational, a grounded or externally driven one
//! none). A constraint removes freedoms only from a body whose partners in the constraint
//! are already known (fixed), and only once per body:
//!
//! - an angle (direction angle, perpendicular, parallel) removes the rotation, once the
//!   partner's rotation is known; it never removes translation;
//! - a coincidence pins the body (translation to 0); on a body already pinned at another
//!   point of the body it removes the rotation (at the same point it is redundant);
//! - a point on a line (or a point-line distance of 0) lets the body slide along the line
//!   (translation 2 → 1), then fixes the translation (1 → 0), then the rotation;
//! - a point-point distance, a tangency and a point-line distance remove one freedom
//!   (translation first); a point-point distance of 0 acts as a coincidence, and a
//!   distance from the point a body is pinned at removes nothing;
//! - a constraint repeating one already applied to the body removes nothing;
//! - mirrored points fix the translation of a point body once the other point and the
//!   line are known;
//! - equal radii remove nothing.
//!
//! A body left with exactly one freedom is then probed (full analysis only): the bodies
//! already constrained are held, a small driving constraint tries to turn the body
//! (0.005 and 0.001 rad) or to slide it (by `max(0.01, diagonal / 10000)` along each
//! axis) in both directions, and the body is constrained when every probe is
//! inconsistent. Constrained bodies count as known and the bookkeeping runs again, up to
//! ten probes (fewer above 200 bodies: one less per 50 bodies). The analysis never changes
//! a pose or a status. On a system whose bodies never had their kinds given it gives them
//! first (see [`super::body_kinds`]).

use super::{BodyPair, ConstraintStatus, ConstraintSystem, JournalArg, Local, SolverError};
use crate::constraints::Constraint2D;
use crate::rigid::{DofMode, RigidBody};

/// One body's entry in the freedom analysis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyStatus {
    pub body: usize,
    /// Rotational freedoms left (0 or 1).
    pub rotation_dof: usize,
    /// Translational freedoms left (0–2).
    pub translation_dof: usize,
    /// The body is fully constrained.
    pub constrained: bool,
}

/// The result of a freedom analysis: [`ConstraintStatus::Solved`] when every body was
/// settled, [`ConstraintStatus::Failed`] when the probe budget ran out first, and one
/// entry per body.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FreedomReport {
    pub status: ConstraintStatus,
    pub bodies: Vec<BodyStatus>,
}

/// Probe solves the analysis may run.
const PROBE_BUDGET: usize = 10;

impl ConstraintSystem {
    /// The per-body freedom analysis (see the module docs). `quick` runs the light
    /// variant: freedom bookkeeping alone, without probe solves.
    pub fn body_freedom_report(&mut self, quick: bool) -> Result<FreedomReport, SolverError> {
        self.begin(
            "body_freedom_report",
            vec![JournalArg::Flag(quick)],
            format!("body_freedom_report(quick={quick})"),
        );
        self.ensure_kinds();
        let result = self.freedom_analysis(!quick);
        self.end(
            "body_freedom_report",
            match &result {
                Ok(r) => r.status.as_i32(),
                Err(e) => e.status().as_i32(),
            },
        );
        result
    }

    /// The light freedom analysis with the constraints `excluded` left out: each excluded
    /// constraint is deactivated for the analysis and set active again afterwards — even
    /// one that was inactive before.
    pub fn body_freedom_report_excluding(
        &mut self,
        excluded: &[usize],
    ) -> Result<FreedomReport, SolverError> {
        self.begin(
            "body_freedom_report_excluding",
            excluded.iter().map(|&h| JournalArg::Handle(h)).collect(),
            format!("body_freedom_report_excluding({excluded:?})"),
        );
        self.ensure_kinds();
        for (h, _) in self.constraints.iter_mut() {
            if excluded.contains(&h.id) {
                h.active = false;
            }
        }
        let result = self.freedom_analysis(false);
        for (h, _) in self.constraints.iter_mut() {
            if excluded.contains(&h.id) {
                h.active = true;
            }
        }
        self.end(
            "body_freedom_report_excluding",
            match &result {
                Ok(r) => r.status.as_i32(),
                Err(e) => e.status().as_i32(),
            },
        );
        result
    }

    /// Whether every body is fully constrained by the full freedom analysis.
    pub fn is_fully_constrained(&mut self) -> Result<bool, SolverError> {
        let report = self.body_freedom_report(false)?;
        Ok(report.bodies.iter().all(|b| b.constrained))
    }

    fn freedom_analysis(&self, probe: bool) -> Result<FreedomReport, SolverError> {
        self.validate_poses(None)?;
        let n = self.bodies.len();
        let mut rot = vec![0usize; n];
        let mut trans = vec![0usize; n];
        for (i, b) in self.bodies.iter().enumerate() {
            let s = b.state();
            rot[i] = s.rotation_dof;
            trans[i] = s.translation_dof;
        }
        let mut held = vec![false; n];
        let mut applied: Vec<(usize, usize)> = Vec::new();
        let mut pins: Vec<Option<(f64, f64)>> = vec![None; n];
        let budget = if n > 200 {
            PROBE_BUDGET.saturating_sub((n - 200) / 50)
        } else {
            PROBE_BUDGET
        };
        let mut probes = 0;
        let mut probed = vec![false; n];
        let mut complete = true;
        loop {
            self.bookkeeping(&mut rot, &mut trans, &mut pins, &held, &mut applied);
            if !probe {
                break;
            }
            let constrained: Vec<bool> = (0..n)
                .map(|i| held[i] || determined(&self.bodies[i], rot[i], trans[i]))
                .collect();
            let candidates: Vec<usize> = (0..n)
                .filter(|&i| !constrained[i] && !probed[i] && rot[i] + trans[i] == 1)
                .collect();
            if candidates.is_empty() {
                break;
            }
            let mut newly = false;
            for c in candidates {
                if probes >= budget {
                    complete = false;
                    break;
                }
                probes += 1;
                probed[c] = true;
                if self.probe_is_rigid(c, rot[c] == 1, &constrained)? {
                    held[c] = true;
                    rot[c] = 0;
                    trans[c] = 0;
                    newly = true;
                }
            }
            if !complete || !newly {
                break;
            }
        }
        let bodies = (0..n)
            .map(|i| BodyStatus {
                body: i,
                rotation_dof: rot[i],
                translation_dof: trans[i],
                constrained: held[i] || determined(&self.bodies[i], rot[i], trans[i]),
            })
            .collect();
        Ok(FreedomReport {
            status: if complete {
                ConstraintStatus::Solved
            } else {
                ConstraintStatus::Failed
            },
            bodies,
        })
    }

    /// Removes freedoms constraint by constraint until nothing changes.
    fn bookkeeping(
        &self,
        rot: &mut [usize],
        trans: &mut [usize],
        pins: &mut [Option<(f64, f64)>],
        held: &[bool],
        applied: &mut Vec<(usize, usize)>,
    ) {
        let lin = self.tol.linear_tolerance();
        let known =
            |rot: &[usize], trans: &[usize], i: usize| held[i] || (rot[i] == 0 && trans[i] == 0);
        let mut changed = true;
        while changed {
            changed = false;
            for (ci, (h, c)) in self.constraints.iter().enumerate() {
                if !h.active {
                    continue;
                }
                let mut bodies = c.bodies();
                bodies.sort_unstable();
                bodies.dedup();
                for &u in &bodies {
                    if known(rot, trans, u) || applied.contains(&(ci, u)) {
                        continue;
                    }
                    let others: Vec<usize> = bodies.iter().copied().filter(|&o| o != u).collect();
                    if others.is_empty() {
                        continue;
                    }
                    let angular = matches!(
                        c,
                        Constraint2D::Angle {
                            mode: crate::angle::AngleMode::Equal,
                            ..
                        }
                    );
                    let ready = if angular {
                        others.iter().all(|&o| held[o] || rot[o] == 0)
                    } else {
                        others.iter().all(|&o| known(rot, trans, o))
                    };
                    if !ready {
                        continue;
                    }
                    // A constraint that repeats one already applied to this body (same
                    // kind, same bodies, same points and target) is redundant.
                    let repeat = applied
                        .iter()
                        .any(|&(cj, v)| v == u && self.constraints[cj].1 == *c);
                    applied.push((ci, u));
                    if repeat {
                        continue;
                    }
                    let (r0, t0) = (rot[u], trans[u]);
                    remove_freedoms(c, u, lin, &mut rot[u], &mut trans[u], &mut pins[u]);
                    changed |= (r0, t0) != (rot[u], trans[u]);
                }
            }
        }
    }

    /// Whether body `body` (one freedom left, rotational when `rotational`) cannot move:
    /// every probe solve that tries to drive it off its pose is inconsistent.
    fn probe_is_rigid(
        &self,
        body: usize,
        rotational: bool,
        constrained: &[bool],
    ) -> Result<bool, SolverError> {
        let mut base = self.clone();
        base.journaling = false;
        for (i, b) in base.bodies.iter_mut().enumerate() {
            if constrained[i] {
                b.set_grounded(true);
            }
        }
        let (bx, by, ba) = {
            let b = &self.bodies[body];
            (b.x, b.y, b.angle)
        };
        let mut drives: Vec<(RigidBody, Constraint2D)> = Vec::new();
        let anchor = |x: f64, y: f64, a: f64| {
            let mut helper = RigidBody::new(usize::MAX, x, y, a);
            helper.set_grounded(true);
            helper
        };
        if rotational {
            for delta in [0.005, 0.001] {
                for sign in [1.0, -1.0] {
                    drives.push((
                        anchor(0.0, 0.0, ba + sign * delta),
                        Constraint2D::angle(
                            BodyPair {
                                body_a: None,
                                body_b: Some(body),
                            },
                            Local::dir(1.0, 0.0),
                            Local::dir(1.0, 0.0),
                            0,
                            0.0,
                            0,
                        ),
                    ));
                }
            }
        } else {
            let step = (self.diagonal() / 10_000.0).max(0.01);
            for sign in [1.0, -1.0] {
                // Slide across a vertical line, then across a horizontal one.
                drives.push((
                    anchor(bx + sign * step, by, 0.0),
                    Constraint2D::PointOnLine {
                        geom: BodyPair {
                            body_a: Some(body),
                            body_b: None,
                        },
                        point: Local::pt(0.0, 0.0),
                        line1: Local::pt(0.0, 0.0),
                        line2: Local::pt(0.0, 1.0),
                    },
                ));
                drives.push((
                    anchor(bx, by + sign * step, 0.0),
                    Constraint2D::PointOnLine {
                        geom: BodyPair {
                            body_a: Some(body),
                            body_b: None,
                        },
                        point: Local::pt(0.0, 0.0),
                        line1: Local::pt(0.0, 0.0),
                        line2: Local::pt(1.0, 0.0),
                    },
                ));
            }
        }
        for (helper, drive) in drives {
            let mut sys = base.clone();
            let hi = sys.add_body(helper);
            let drive = with_helper(drive, hi);
            sys.add_constraint(drive)?;
            match sys.solve() {
                Ok(_) => return Ok(false),
                Err(SolverError::Inconsistent { .. }) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(true)
    }

    /// The diagonal of the box around every body position.
    fn diagonal(&self) -> f64 {
        let mut lo = (f64::INFINITY, f64::INFINITY);
        let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for b in &self.bodies {
            lo = (lo.0.min(b.x), lo.1.min(b.y));
            hi = (hi.0.max(b.x), hi.1.max(b.y));
        }
        if self.bodies.is_empty() {
            0.0
        } else {
            (hi.0 - lo.0).hypot(hi.1 - lo.1)
        }
    }
}

/// Fills the missing operand of a probe constraint with the helper body.
fn with_helper(c: Constraint2D, helper: usize) -> Constraint2D {
    let fill = |g: BodyPair| BodyPair {
        body_a: g.body_a.or(Some(helper)),
        body_b: g.body_b.or(Some(helper)),
    };
    match c {
        Constraint2D::Angle {
            geom,
            dir1,
            dir2,
            ty,
            value,
            mode,
            partner,
        } => Constraint2D::Angle {
            geom: fill(geom),
            dir1,
            dir2,
            ty,
            value,
            mode,
            partner,
        },
        Constraint2D::PointOnLine {
            geom,
            point,
            line1,
            line2,
        } => Constraint2D::PointOnLine {
            geom: fill(geom),
            point,
            line1,
            line2,
        },
        other => other,
    }
}

/// Whether a body with the given freedoms left counts as determined under its DOF mode.
fn determined(b: &RigidBody, rot: usize, trans: usize) -> bool {
    if b.dof_mode.contains(DofMode::NOT_PAIR_PLACED) {
        return false;
    }
    if b.dof_mode
        .contains(DofMode::DETERMINED_WHEN_TRANSLATION_FIXED)
        && trans == 0
    {
        return true;
    }
    rot == 0 && trans == 0
}

/// The freedom removal of constraint `c` on body `u` (its partners known).
fn remove_freedoms(
    c: &Constraint2D,
    u: usize,
    lin: f64,
    rot: &mut usize,
    trans: &mut usize,
    pinned_at: &mut Option<(f64, f64)>,
) {
    let pinned_before = *pinned_at;
    // The point of body `u` a coincidence holds: a second coincidence at another point
    // of the body fixes its rotation, one at the same point is redundant.
    let mut pin = |rot: &mut usize, trans: &mut usize, at: (f64, f64)| {
        if *trans > 0 {
            *trans = 0;
            *pinned_at = Some(at);
        } else if *rot > 0 {
            match *pinned_at {
                Some((px, py)) if (px - at.0).hypot(py - at.1) < lin => {}
                _ => *rot = 0,
            }
        }
    };
    let slide = |rot: &mut usize, trans: &mut usize| {
        if *trans > 0 {
            *trans -= 1;
        } else if *rot > 0 {
            *rot = 0;
        }
    };
    match c {
        // A limit removes nothing; equal point-line distances are only ever a piece of
        // a symmetry, which the analysis reads in their place.
        Constraint2D::Angle { mode, .. } if *mode != crate::angle::AngleMode::Equal => {}
        Constraint2D::EqualPointLineDistances { .. } => {}
        Constraint2D::Angle { .. } | Constraint2D::SymmetricDirections { .. } => {
            if *rot > 0 {
                *rot = 0;
            }
        }
        Constraint2D::CoincidentPoints {
            geom,
            local1,
            local2,
        } => {
            let at = if geom.body_a == Some(u) {
                local1
            } else {
                local2
            };
            pin(rot, trans, (at.x, at.y));
        }
        Constraint2D::PointOnLine { .. } => slide(rot, trans),
        Constraint2D::PointPointDistance {
            geom,
            local1,
            local2,
            value,
            signed,
            ..
        } => {
            let at = if geom.body_a == Some(u) {
                local1
            } else {
                local2
            };
            let at_pin = *trans == 0
                && pinned_before.is_some_and(|(px, py)| (px - at.x).hypot(py - at.y) < lin);
            if !*signed && value.abs() < lin {
                pin(rot, trans, (at.x, at.y));
            } else if !at_pin {
                // A distance measured from the pinned point cannot turn the body.
                slide(rot, trans);
            }
        }
        // The lines parallel take the rotation, the distance one translation (a
        // collinearity below the linear tolerance slides like a point on a line).
        Constraint2D::LineLineDistance { value, .. }
        | Constraint2D::SignedLineLineDistance { value, .. } => {
            if *rot > 0 {
                *rot = 0;
            }
            if value.abs() < lin {
                slide(rot, trans);
            } else if *trans > 0 {
                *trans -= 1;
            }
        }
        // The signed form is a point on a line: one translation.
        Constraint2D::SignedPointLineDistance { .. } => slide(rot, trans),
        Constraint2D::PointLineDistance { value, .. } => {
            if value.abs() < lin {
                slide(rot, trans);
            } else if *trans > 0 {
                *trans -= 1;
            }
        }
        Constraint2D::TangentCircles { .. }
        | Constraint2D::PointOnEllipse { .. }
        | Constraint2D::PointOnPolyline { .. }
        | Constraint2D::PointOnBSpline { .. }
        | Constraint2D::PatternSlot { .. }
        | Constraint2D::PatternAxesSlot { .. }
        | Constraint2D::PatternGridSlot { .. }
        | Constraint2D::PointOnCurve { .. }
        | Constraint2D::PerpendicularLineEllipse { .. }
        | Constraint2D::TangentLineEllipse { .. }
        | Constraint2D::TangentCircleEllipse { .. }
        | Constraint2D::TangentEllipses { .. }
        | Constraint2D::TangentCurves { .. }
        | Constraint2D::TangentCircleCurve { .. }
        | Constraint2D::TangentEllipseCurve { .. }
        | Constraint2D::PerpendicularLineBSpline { .. }
        | Constraint2D::TangentLineBSpline { .. }
        | Constraint2D::PerpendicularLineCurve { .. }
        | Constraint2D::TangentLineCurve { .. }
        | Constraint2D::PointOnCircle { .. }
        | Constraint2D::RadiusDistance { .. } => slide(rot, trans),
        // A one-sided bound takes no freedom; nor does a distance a free dimension
        // variable drives.
        Constraint2D::SignedPointLineLimit { .. }
        | Constraint2D::PointPointLimit { .. }
        | Constraint2D::PointLineLimit { .. }
        | Constraint2D::PointPointVarDistance { .. }
        | Constraint2D::PointLineVarDistance { .. }
        | Constraint2D::SignedPointLineVarDistance { .. } => {}
        // The centre keeps its distance from the line: one translation.
        Constraint2D::TangentLineCircle { .. } | Constraint2D::SignedPointLineRadius { .. } => {
            if *trans > 0 {
                *trans -= 1;
            }
        }
        Constraint2D::MirroredPoints { geom, .. }
        | Constraint2D::SymmetricCircles { geom, .. }
        | Constraint2D::SymmetricEllipses { geom, .. }
        | Constraint2D::SymmetricLines { geom, .. } => {
            if geom.body_a == Some(u) || geom.body_b == Some(u) {
                *trans = 0;
            }
        }
        // The concentric pair pins the centres, which are the body origins.
        Constraint2D::OffsetCircles { .. } | Constraint2D::OffsetCirclesVar { .. } => {
            pin(rot, trans, (0.0, 0.0))
        }
        // Radius relations take no body freedom.
        Constraint2D::EqualRadii { .. }
        | Constraint2D::EqualEllipses { .. }
        | Constraint2D::CircleDistance { .. }
        | Constraint2D::SignedCircleDistance { .. }
        | Constraint2D::CircleVarDistance { .. } => {}
    }
}

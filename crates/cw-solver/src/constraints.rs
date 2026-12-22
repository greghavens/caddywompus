//! The 2D constraint set (`create2d*`): each constraint is one or more
//! residual equations over the system variables, with the residual evaluated from the current
//! body poses. The Jacobian rows are differentiated numerically by the system (central
//! differences), which keeps the equation set exact and the code small; Newton convergence is
//! unaffected because the fixed point is the exact residual zero.
//!
//! Creators modelled: distance pt-pt (and signed), distance pt-ln, angle vec-vec, equal
//! radii, mate (point coincidence), perpendicular, parallel, tangency cir-cir (external and
//! internal), point-on-line, symmetry pt-pt about ln. The remaining 2D creators (gear,
//! patterns, curvature continuity, offset, variable curves) and the whole 3D set are
//! registered UNCERTAIN U-CRT-1 — they need the BRep/external-geometry handles this crate
//! does not model yet.

use crate::rigid::RigidBody;
use crate::system::VcssError;

/// Which bodies a constraint touches (the constraint handle's body pair; native
/// member spellings: private registry §11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GeomPair {
    pub geom1: Option<usize>,
    pub geom2: Option<usize>,
}

/// A local offset in a body frame, or a direction (offset ignored for derivatives).
#[derive(Clone, Copy, Debug)]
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

/// The 2D constraint kinds, one per `create2d*` creator family modelled here.
#[derive(Clone, Debug)]
pub enum Constraint2D {
    /// `distancePtPt(body1, local1, body2, local2, value)` — unsigned; the signed form adds
    /// the direction the measurement follows.
    DistPtPt {
        geom: GeomPair,
        local1: Local,
        local2: Local,
        value: f64,
        signed: bool,
        dir: Local,
    },
    /// `distancePtLn(body, local, line_body1, line_local1, line_body2, line_local2, value)`.
    DistPtLn {
        geom: GeomPair,
        point: Local,
        point_body: usize,
        line1: Local,
        line1_body: usize,
        line2: Local,
        line2_body: usize,
        value: f64,
    },
    /// `angleVecVec(body1, dir1, body2, dir2, value)` — signed angle in (-π, π].
    AngleVecVec {
        geom: GeomPair,
        dir1: Local,
        dir2: Local,
        value: f64,
    },
    /// `equalCirCir` — radii of the two bodies are equal. The `equalEllEll`
    /// (ellipse-ellipse equality) export is NOT covered: an ellipse carries two
    /// radii and the crate has no ellipse geometry (UNCERTAIN U-CRT-1). Radii are
    /// static here; the variable-radius handles are UNCERTAIN U-CRT-1 (the
    /// native handle spelling: registry §11).
    EqualRadii { geom: GeomPair },
    /// Mate (coincidence) of a point of body1 with a point of body2 — two residual rows.
    MatePtPt {
        geom: GeomPair,
        local1: Local,
        local2: Local,
    },
    /// `perpendicularLnLn` — directions perpendicular.
    Perpendicular {
        geom: GeomPair,
        dir1: Local,
        dir2: Local,
    },
    /// `parallelLnLn` — directions parallel.
    Parallel {
        geom: GeomPair,
        dir1: Local,
        dir2: Local,
    },
    /// Tangency of two circles: external (`value` = r1 + r2 sense) or internal.
    TangencyCirCir { geom: GeomPair, internal: bool },
    /// A point of body1 lies on the line through two points of body2.
    PointOnLine {
        geom: GeomPair,
        point: Local,
        line1: Local,
        line2: Local,
    },
    /// Symmetry: the midpoint of the two points lies on the line and the segment is
    /// perpendicular to it — two residual rows.
    SymmetryPtPtLn {
        geom: GeomPair,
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
    pub fn geom(&self) -> GeomPair {
        match self {
            Self::DistPtPt { geom, .. }
            | Self::DistPtLn { geom, .. }
            | Self::AngleVecVec { geom, .. }
            | Self::EqualRadii { geom }
            | Self::MatePtPt { geom, .. }
            | Self::Perpendicular { geom, .. }
            | Self::Parallel { geom, .. }
            | Self::TangencyCirCir { geom, .. }
            | Self::PointOnLine { geom, .. }
            | Self::SymmetryPtPtLn { geom, .. } => *geom,
        }
    }

    /// Whether the geometry-pair operands the constraint evaluates against are present.
    /// `DistPtLn` evaluates its explicit body fields (always present); every other variant
    /// evaluates its `geom` pair, so both entries must be set.
    #[must_use]
    pub fn pair_operands_present(&self) -> bool {
        match self {
            Self::DistPtLn { .. } => true,
            other => {
                let g = other.geom();
                g.geom1.is_some() && g.geom2.is_some()
            }
        }
    }

    /// Number of residual rows.
    #[must_use]
    pub fn rows(&self) -> usize {
        match self {
            Self::MatePtPt { .. } | Self::SymmetryPtPtLn { .. } => 2,
            _ => 1,
        }
    }

    /// Whether the residual row at `row` of this constraint is an angular row (compared
    /// against `angTol` rather than `linTol`). Only `AngleVecVec` carries angular rows.
    #[must_use]
    pub fn row_is_angular(&self, row: usize) -> bool {
        matches!(self, Self::AngleVecVec { .. }) && row == 0
    }

    /// Export-family name of this variant, used in transcript records (F8: journal records
    /// carry the call identity). Exhaustive: adding a variant forces an update here.
    #[must_use]
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::DistPtPt { .. } => "DistPtPt",
            Self::DistPtLn { .. } => "DistPtLn",
            Self::AngleVecVec { .. } => "AngleVecVec",
            Self::EqualRadii { .. } => "EqualRadii",
            Self::MatePtPt { .. } => "MatePtPt",
            Self::Perpendicular { .. } => "Perpendicular",
            Self::Parallel { .. } => "Parallel",
            Self::TangencyCirCir { .. } => "TangencyCirCir",
            Self::PointOnLine { .. } => "PointOnLine",
            Self::SymmetryPtPtLn { .. } => "SymmetryPtPtLn",
        }
    }

    /// Every body index the constraint evaluates against. This covers the `geom` pair plus
    /// the per-variant body fields (`point_body`, `line1_body`, `line2_body`), which the
    /// system uses for deletion, renumbering and status queries.
    #[must_use]
    pub fn bodies(&self) -> Vec<usize> {
        let mut out = Vec::new();
        match self {
            Self::DistPtLn {
                point_body,
                line1_body,
                line2_body,
                ..
            } => {
                out.push(*point_body);
                out.push(*line1_body);
                out.push(*line2_body);
            }
            Self::SymmetryPtPtLn {
                geom,
                line1_body,
                line2_body,
                ..
            } => {
                out.extend(geom.geom1);
                out.extend(geom.geom2);
                out.push(*line1_body);
                out.push(*line2_body);
            }
            other => {
                let g = other.geom();
                out.extend(g.geom1);
                out.extend(g.geom2);
            }
        }
        out
    }

    /// Evaluate the residual rows given a pose function. `pose(body)` returns `(x, y, angle,
    /// radius)`.
    ///
    /// Unchecked fast path: `row_offset` must not overflow `rows()` and the pose closure
    /// must answer every body index in [`Self::bodies`] (the contract insertion validation
    /// and deletion remapping enforce). Public callers that cannot guarantee that should
    /// use [`Self::try_residuals`], which reports violations as [`VcssError::InvalidHandle`]
    /// instead of panicking.
    pub fn residuals<F>(&self, row_offset: usize, pose: F, out: &mut Vec<f64>)
    where
        F: Fn(usize) -> (f64, f64, f64, f64),
    {
        out.resize(row_offset + self.rows(), 0.0);
        // F6: a missing geometry operand poisons every row with NaN (which the solver's
        // NaN-propagating residual scan turns into a failed solve) instead of panicking on
        // an unwrap. Insertion-time validation keeps well-formed systems off this path;
        // only a directly constructed constraint can reach it. Body indices must be valid
        // for the pose closure — the same contract insertion validation enforces.
        if !self.pair_operands_present() {
            out[row_offset..row_offset + self.rows()].fill(f64::NAN);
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
        match self {
            Self::DistPtPt {
                geom,
                local1,
                local2,
                value,
                signed,
                dir: d,
            } => {
                let (p1x, p1y) = pt(geom.geom1.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.geom2.unwrap(), *local2);
                let r = if *signed {
                    let (dx, dy) = dir(geom.geom1.unwrap(), *d);
                    (p2x - p1x) * dx + (p2y - p1y) * dy - *value
                } else {
                    ((p2x - p1x).powi(2) + (p2y - p1y).powi(2)).sqrt() - *value
                };
                out[row_offset] = r;
            }
            Self::DistPtLn {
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
                let r = if len > 0.0 {
                    ((px - l1x) * dy - (py - l1y) * dx).abs() / len - *value
                } else {
                    (px - l1x).hypot(py - l1y) - *value
                };
                out[row_offset] = r;
            }
            Self::AngleVecVec {
                geom,
                dir1,
                dir2,
                value,
            } => {
                let (d1x, d1y) = dir(geom.geom1.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.geom2.unwrap(), *dir2);
                let cross = d1x * d2y - d1y * d2x;
                let dot = d1x * d2x + d1y * d2y;
                // F10: wrap the difference into [-π, π) — orientations a full turn apart
                // are the same angle, and an unwrapped residual would report a ~2π error
                // across the branch cut.
                let a = cross.atan2(dot) - *value;
                let two_pi = 2.0 * std::f64::consts::PI;
                out[row_offset] =
                    (a + std::f64::consts::PI).rem_euclid(two_pi) - std::f64::consts::PI;
            }
            Self::EqualRadii { geom } => {
                let (_, _, _, r1) = pose(geom.geom1.unwrap());
                let (_, _, _, r2) = pose(geom.geom2.unwrap());
                out[row_offset] = r1 - r2;
            }
            Self::MatePtPt {
                geom,
                local1,
                local2,
            } => {
                let (p1x, p1y) = pt(geom.geom1.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.geom2.unwrap(), *local2);
                out[row_offset] = p2x - p1x;
                out[row_offset + 1] = p2y - p1y;
            }
            Self::Perpendicular {
                geom, dir1, dir2, ..
            } => {
                let (d1x, d1y) = dir(geom.geom1.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.geom2.unwrap(), *dir2);
                out[row_offset] = d1x * d2x + d1y * d2y;
            }
            Self::Parallel {
                geom, dir1, dir2, ..
            } => {
                let (d1x, d1y) = dir(geom.geom1.unwrap(), *dir1);
                let (d2x, d2y) = dir(geom.geom2.unwrap(), *dir2);
                out[row_offset] = d1x * d2y - d1y * d2x;
            }
            Self::TangencyCirCir { geom, internal } => {
                let (c1x, c1y, _, r1) = pose(geom.geom1.unwrap());
                let (c2x, c2y, _, r2) = pose(geom.geom2.unwrap());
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
                let (px, py) = pt(geom.geom1.unwrap(), *point);
                let (l1x, l1y) = pt(geom.geom2.unwrap(), *line1);
                let (l2x, l2y) = pt(geom.geom2.unwrap(), *line2);
                let (dx, dy) = (l2x - l1x, l2y - l1y);
                let len = dx.hypot(dy);
                out[row_offset] = if len > 0.0 {
                    ((px - l1x) * dy - (py - l1y) * dx) / len
                } else {
                    (px - l1x).hypot(py - l1y)
                };
            }
            Self::SymmetryPtPtLn {
                geom,
                local1,
                local2,
                line1,
                line1_body,
                line2,
                line2_body,
            } => {
                let (p1x, p1y) = pt(geom.geom1.unwrap(), *local1);
                let (p2x, p2y) = pt(geom.geom2.unwrap(), *local2);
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
    /// end overflows is reported as [`VcssError::InvalidHandle`] instead of panicking
    /// on slice indexing / resize. Valid input produces exactly the unchecked rows.
    pub fn try_residuals<F>(
        &self,
        row_offset: usize,
        pose: F,
        out: &mut Vec<f64>,
    ) -> Result<(), VcssError>
    where
        F: Fn(usize) -> Option<(f64, f64, f64, f64)>,
    {
        // Reject an offset that cannot address this constraint's rows before resizing.
        row_offset
            .checked_add(self.rows())
            .ok_or(VcssError::InvalidHandle)?;
        // Pre-validate every body index the evaluation will pass to the pose closure:
        // `bodies()` covers the geom pair plus the per-variant body fields, which is
        // exactly the set `residuals` dereferences.
        for &b in &self.bodies() {
            if pose(b).is_none() {
                return Err(VcssError::InvalidHandle);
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
    fn dist_ptpt_residual() {
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
    fn angle_vecvec_residual_signed() {
        let mut bs = bodies();
        bs[1].angle = std::f64::consts::FRAC_PI_2;
        let c = Constraint2D::AngleVecVec {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
    fn angle_vecvec_residual_wraps_across_the_branch_cut() {
        // F10: orientations a full turn apart are the same angle; the residual must
        // take the short way across the branch cut ([-π, π) representative), not
        // report the ~2π detour.
        let mut bs = bodies();
        bs[1].angle = 3.0 * std::f64::consts::FRAC_PI_4; // d2 at +3π/4
        let c = Constraint2D::AngleVecVec {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
            value: -3.0 * std::f64::consts::FRAC_PI_4, // target -3π/4 ≡ +5π/4
        };
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bs, &radii()), &mut out);
        // 3π/4 - (-3π/4) = 3π/2 unwrapped; wrapped representative is -π/2.
        assert!(
            (out[0] + std::f64::consts::FRAC_PI_2).abs() < 1e-12,
            "residual {}",
            out[0]
        );
    }

    #[test]
    fn mate_has_two_rows() {
        let c = Constraint2D::MatePtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        };
        assert_eq!(c.rows(), 2);
        let mut out = Vec::new();
        c.residuals(0, pose_fn(&bodies(), &radii()), &mut out);
        // Residual is p2 - p1: (3 - 0, 4 - 0).
        assert!((out[0] - 3.0).abs() < 1e-12);
        assert!((out[1] - 4.0).abs() < 1e-12);
    }

    #[test]
    fn tangency_internal_and_external() {
        let mut bs = bodies();
        bs[1] = RigidBody::new(1, 3.0, 0.0, 0.0);
        let rs = vec![1.0, 2.0];
        let ext = Constraint2D::TangencyCirCir {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            internal: false,
        };
        let mut out = Vec::new();
        ext.residuals(0, pose_fn(&bs, &rs), &mut out);
        assert!((out[0] - 0.0).abs() < 1e-12); // 3 = 1 + 2
        let int = Constraint2D::TangencyCirCir {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            internal: true,
        };
        int.residuals(0, pose_fn(&bs, &rs), &mut out);
        assert!((out[0] - 2.0).abs() < 1e-12); // 3 - |1-2| = 2
    }

    #[test]
    fn symmetry_rows() {
        // True mirror images about the x axis: p1 = (-1, 1), p2 = (-1, -1). A mirror about
        // the x axis maps (x, y) -> (x, -y), so both the midpoint on the line and the
        // segment perpendicular to it must hold.
        let bs = vec![
            RigidBody::new(0, -1.0, 1.0, 0.0),
            RigidBody::new(1, -1.0, -1.0, 0.0),
            RigidBody::new(2, 0.0, 0.0, 0.0),
        ];
        // Line: the X axis (two points at y=0 on body 2).
        let c = Constraint2D::SymmetryPtPtLn {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
    fn symmetry_non_mirror_points_leave_a_nonzero_residual() {
        // (-1, 0) and (1, 0) are NOT mirror images about the x axis (the mirror of
        // (-1, 0) is (-1, 0) itself). The midpoint still lies on the x axis, but the
        // segment is parallel to the line, so row 1 is the segment's projection on the
        // line direction: 2, not 0.
        let bs = vec![
            RigidBody::new(0, -1.0, 0.0, 0.0),
            RigidBody::new(1, 1.0, 0.0, 0.0),
            RigidBody::new(2, 0.0, 0.0, 0.0),
        ];
        let c = Constraint2D::SymmetryPtPtLn {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
        // F6: a directly constructed constraint with a missing geometry operand degrades
        // to NaN rows (a failed solve) instead of panicking on an unwrap.
        let bs = bodies();
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: None,
                geom2: Some(1),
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
        // A two-row variant poisons both rows.
        let m = Constraint2D::MatePtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: None,
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        };
        let mut out = Vec::new();
        m.residuals(0, pose_fn(&bs, &radii()), &mut out);
        assert!(out.iter().all(|r| r.is_nan()));
    }

    // P1: the safe public evaluator reports invalid indices/offsets instead of panicking.

    #[test]
    fn try_residuals_rejects_out_of_range_operand() {
        let bs = bodies();
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(5),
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
        assert_eq!(err, VcssError::InvalidHandle);
        // The failed evaluation leaves `out` untouched.
        assert_eq!(out, vec![7.0]);
    }

    #[test]
    fn try_residuals_rejects_out_of_range_explicit_body() {
        // DistPtLn carries its body indices in explicit fields, not the geom pair.
        let bs = bodies();
        let c = Constraint2D::DistPtLn {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
            VcssError::InvalidHandle
        );
    }

    #[test]
    fn try_residuals_rejects_overflowing_row_offset() {
        let bs = bodies();
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
            VcssError::InvalidHandle
        );
        let m = Constraint2D::MatePtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        };
        assert_eq!(
            m.try_residuals(usize::MAX - 1, pose_fn_checked(&bs, &radii()), &mut out)
                .unwrap_err(),
            VcssError::InvalidHandle
        );
    }

    #[test]
    fn try_residuals_matches_unchecked_on_valid_input() {
        let bs = bodies();
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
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
        // The F6 NaN path survives the safe evaluator: a missing operand is a valid
        // (poisoned) evaluation, not an invalid index.
        let bs = bodies();
        let c = Constraint2D::DistPtPt {
            geom: GeomPair {
                geom1: None,
                geom2: Some(1),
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

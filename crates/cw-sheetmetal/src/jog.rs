//! Offset a portion of a sheet with two opposite bends.

use std::f64::consts::FRAC_PI_2;
use std::rc::Rc;

use crate::body::{FaceRef, P2};
use crate::error::SheetMetalError::{self, Compute};
use crate::fold::{DEFAULT_RESABS as TOL, FoldSketchLine};
use crate::geometry::{BendValues, FoldLinePosition, flat_face_piece, fold_panel};
use crate::parameters::ParameterStore;
use crate::rules::SheetMetalRule;
use crate::timeline::{BodySet, ComputeStep, Timeline, TimelineObject};

/// A jog across a flat face, starting on the supplied sketch line.
#[derive(Clone, Debug)]
pub struct Jog {
    /// The stationary side of the sheet.
    pub face: FaceRef,
    /// Directed tangent line of the first bend.
    pub line: FoldSketchLine,
    /// Angle in radians. Positive selects the left of the line as seen from the face.
    pub angle: f64,
    /// Signed separation of the parallel panels along the outward normal, in cm.
    pub offset: f64,
    /// Inside radius in cm, or the rule's bend radius.
    pub radius: Option<f64>,
    /// Supplies the default radius and the neutral axis.
    pub rule: SheetMetalRule,
}

impl Jog {
    /// A right-angle step of one centimetre using the rule radius.
    #[must_use]
    pub fn new(face: FaceRef, line: FoldSketchLine, rule: SheetMetalRule) -> Self {
        Self {
            face,
            line,
            rule,
            angle: FRAC_PI_2,
            offset: 1.0,
            radius: None,
        }
    }

    /// Insert both bends as one timeline operation.
    pub fn add_to(self, timeline: &Timeline) -> Result<TimelineObject, SheetMetalError> {
        timeline.add_step(Rc::new(self))
    }
}

impl ComputeStep for Jog {
    fn compute(&self, bodies: &mut BodySet, _: &ParameterStore) -> Result<(), SheetMetalError> {
        let mut body = bodies
            .take_copy(self.face.body())
            .ok_or(Compute("jog_body_missing"))?;
        body.build().map_err(|e| Compute(e.0))?;
        let (root, w) = flat_face_piece(&body, self.face)?;
        body.reroot(root).map_err(|e| Compute(e.0))?;
        let frame = body.frame.inverse();
        let project = |p: cw_math::Point3| {
            let [x, y, z] = frame.apply([p.x, p.y, p.z]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || (z - w).abs() > TOL {
                return Err(Compute("jog_line_off_face"));
            }
            Ok(P2::new(x, y))
        };
        let p = project(self.line.start())?;
        let delta = project(self.line.end())?.sub(p);
        if delta.len() <= TOL {
            return Err(Compute("jog_line_degenerate"));
        }
        let angle = self.angle.abs();
        if !angle.is_finite() || angle > FRAC_PI_2 + TOL {
            return Err(Compute("jog_angle_out_of_range"));
        }
        if angle <= TOL {
            return Err(Compute("jog_angle_zero"));
        }
        if !self.offset.is_finite() || self.offset.abs() <= TOL {
            return Err(Compute("jog_invalid_offset"));
        }
        let radius = match self.radius {
            Some(value) => value,
            None => self.rule.bend_radius().value()?,
        };
        if !radius.is_finite() || radius <= TOL {
            return Err(Compute("jog_invalid_radius"));
        }
        let t = body.thickness();
        if !t.is_finite() || t <= TOL {
            return Err(Compute("jog_invalid_thickness"));
        }
        // On either skin one bend follows the inner arc and the other the outer arc.
        // The straight web supplies the rise left after both arcs.
        let rise = (2.0 * radius + t) * (1.0 - angle.cos());
        let web = (self.offset.abs() - rise) / angle.sin();
        if !web.is_finite() || web <= TOL {
            return Err(Compute("jog_bends_overlap"));
        }
        let bend = BendValues {
            radius,
            k_factor: self.rule.k_factor(),
        };
        let normal = if w > 0.0 { 1.0 } else { -1.0 };
        let turn = normal * self.offset.signum() * angle;
        let d = delta.unit();
        let stationary_left = normal * self.angle < 0.0;
        let moving = if stationary_left { d.right() } else { d.left() };
        let second = p.add(moving.scale(bend.allowance(angle, t) + web));
        fold_panel(
            &mut body,
            root,
            p,
            d,
            stationary_left,
            FoldLinePosition::Start,
            turn,
            bend,
        )?;
        let far = body.pieces.len() - 1;
        fold_panel(
            &mut body,
            far,
            second,
            d,
            stationary_left,
            FoldLinePosition::Start,
            -turn,
            bend,
        )?;
        body.reroot(root).map_err(|e| Compute(e.0))?;
        bodies.replace(body)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FaceKind;
    use crate::testing::{bounds, faces_of, plate, top_face};
    use cw_math::Point3;

    fn setup() -> (Timeline, Jog) {
        let timeline = plate();
        let line = FoldSketchLine::new(Point3::new(0., 3., 0.25), Point3::new(10., 3., 0.25));
        let jog = Jog::new(top_face(&timeline), line, SheetMetalRule::fail_safe());
        (timeline, jog)
    }

    #[test]
    fn signed_steps_rebuild_as_one_feature() {
        for (angle, offset) in [(FRAC_PI_2, 1.), (-0.8, -1.), (0.8, -1.), (-FRAC_PI_2, 1.)] {
            let (timeline, mut jog) = setup();
            let before = bounds(&timeline);
            jog.angle = angle;
            jog.offset = offset;
            let node = jog.add_to(&timeline).expect("jog");
            let after = bounds(&timeline);
            assert!((after[2] - offset.min(0.)).abs() < 1e-9, "{after:?}");
            assert!((after[5] - 0.25 - offset.max(0.)).abs() < 1e-9, "{after:?}");
            assert_eq!(faces_of(&timeline, FaceKind::BendInner).len(), 2);
            assert_eq!(faces_of(&timeline, FaceKind::BendOuter).len(), 2);
            assert!(node.set_suppressed(true));
            assert_eq!(bounds(&timeline), before);
            assert!(node.set_suppressed(false));
            assert_eq!(bounds(&timeline), after);
        }
    }

    #[test]
    fn failed_second_bend_and_invalid_inputs_leave_the_plate_intact() {
        let (timeline, jog) = setup();
        let before = bounds(&timeline);
        for (angle, offset, radius) in [
            (0., 1., 0.2),
            (1.6, 1., 0.2),
            (1., f64::INFINITY, 0.2),
            (1., 1., 0.),
            (1., 0.01, 0.2),
            (1., 10., 0.2),
        ] {
            assert!(
                Jog {
                    angle,
                    offset,
                    radius: Some(radius),
                    ..jog.clone()
                }
                .add_to(&timeline)
                .is_err()
            );
            assert_eq!(bounds(&timeline), before);
            assert!(faces_of(&timeline, FaceKind::BendInner).is_empty());
        }
    }
}

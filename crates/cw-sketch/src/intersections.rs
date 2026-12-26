//! §7.2 `SketchCurve.intersections`: where a curve meets other curves of its sketch.
//!
//! With no curve list the candidates are every other curve of the sketch, in creation
//! order; with a list they are the listed curves in the caller's order. Each candidate's
//! intersection points with the curve are reported in order along the curve, and the two
//! outputs are parallel: entry `i` of the points belongs to entry `i` of the curves, so a
//! curve met twice appears twice. A candidate that does not meet the curve contributes
//! nothing; finding no intersection at all is still a success.

use cw_math::Point3;

use crate::entity::{EntityId, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;
use crate::trim::{Shape, crossings};

impl Sketch {
    /// §7.2 `intersections(sketchCurves, out intersectingCurves, out intersectionPoints)`.
    /// `candidates` `None` tests every other curve of the sketch.
    ///
    /// # Errors
    /// Code 2 when `curve` is not a curve of this sketch, when a listed candidate is not a
    /// curve of this sketch, or when there is no candidate at all (the curve is the only
    /// curve, or the list is empty).
    pub fn intersections(
        &self,
        curve: EntityId,
        candidates: Option<&[EntityId]>,
    ) -> Result<(Vec<EntityId>, Vec<Point3>), SketchError> {
        let shape_of = |id: EntityId, cond: &'static str| match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => Ok(Shape::of(&c.curve)),
            _ => Err(SketchError::InternalValidation(cond)),
        };
        let target = shape_of(curve, "intersections_curve")?;
        let others: Vec<EntityId> = match candidates {
            None => self
                .iter()
                .filter(|e| matches!(e, SketchEntity::Curve(_)) && e.id() != curve)
                .map(SketchEntity::id)
                .collect(),
            Some(list) => list.to_vec(),
        };
        if others.is_empty() {
            return Err(SketchError::InternalValidation("intersections_no_curves"));
        }
        let mut hit_curves = Vec::new();
        let mut hit_points = Vec::new();
        for other in others {
            let cutter = shape_of(other, "intersections_candidate")?;
            let (Some(target), Some(cutter)) = (&target, cutter) else {
                continue;
            };
            let mut params = crossings(target, &cutter);
            params.sort_by(f64::total_cmp);
            params.dedup_by(|a, b| {
                target.point(*a).distance_to(target.point(*b))
                    <= cw_math::Tolerance::GLOBAL.equal_point
            });
            for t in params {
                hit_curves.push(other);
                hit_points.push(target.point(t));
            }
        }
        Ok((hit_curves, hit_points))
    }
}

#[cfg(test)]
mod tests {
    use crate::entity::EntityId;
    use crate::error::SketchErrorCode;
    use crate::sketch::{PointArg, Sketch};
    use cw_math::{Matrix4, Point3};

    fn sketch() -> Sketch {
        Sketch::new("Intersections", Matrix4::IDENTITY)
    }

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
            .expect("line")
    }

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-9
    }

    /// Every other curve is tested when no list is given; the outputs are parallel and a
    /// circle crossed twice appears twice, in order along the curve.
    #[test]
    fn all_other_curves_are_tested_and_outputs_are_parallel() {
        let mut s = sketch();
        let ab = line(&mut s, p(0.0, 0.0), p(10.0, 0.0));
        let up = line(&mut s, p(2.0, -1.0), p(2.0, 1.0));
        let miss = line(&mut s, p(0.0, 5.0), p(10.0, 5.0));
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(p(7.0, 0.0))), 1.0)
            .expect("circle");
        let (curves, points) = s.intersections(ab, None).expect("ok");
        assert_eq!(curves, vec![up, circle, circle]);
        assert!(close(points[0], p(2.0, 0.0)));
        assert!(close(points[1], p(6.0, 0.0)));
        assert!(close(points[2], p(8.0, 0.0)));
        assert!(!curves.contains(&miss));
    }

    /// A list restricts and orders the candidates; a curve that meets nothing is still a
    /// success with empty outputs.
    #[test]
    fn a_list_restricts_the_candidates() {
        let mut s = sketch();
        let ab = line(&mut s, p(0.0, 0.0), p(10.0, 0.0));
        let up = line(&mut s, p(2.0, -1.0), p(2.0, 1.0));
        let up2 = line(&mut s, p(4.0, -1.0), p(4.0, 1.0));
        let (curves, points) = s.intersections(ab, Some(&[up2, up])).expect("ok");
        assert_eq!(curves, vec![up2, up]);
        assert!(close(points[0], p(4.0, 0.0)));
        assert!(close(points[1], p(2.0, 0.0)));
        let far = line(&mut s, p(0.0, 9.0), p(1.0, 9.0));
        let (curves, points) = s.intersections(far, Some(&[ab])).expect("ok");
        assert!(curves.is_empty() && points.is_empty());
    }

    /// No candidate at all, an empty list, a non-curve receiver and a non-curve candidate
    /// are internal failures (code 2).
    #[test]
    fn missing_candidates_are_internal_failures() {
        let mut s = sketch();
        let ab = line(&mut s, p(0.0, 0.0), p(10.0, 0.0));
        let code = |r: Result<_, crate::error::SketchError>| r.expect_err("fails").code();
        assert_eq!(
            code(s.intersections(ab, None)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.intersections(ab, Some(&[]))),
            SketchErrorCode::InternalValidationError
        );
        let origin = s.points().entity_id(0).expect("origin");
        assert_eq!(
            code(s.intersections(origin, Some(&[ab]))),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.intersections(ab, Some(&[origin]))),
            SketchErrorCode::InternalValidationError
        );
    }
}

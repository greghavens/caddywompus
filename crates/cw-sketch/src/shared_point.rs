//! §19 SharedPointCoincident — the selection-only pseudo-constraint.
//!
//! SharedPointCoincident is a pseudo-constraint that appears only in UI selections:
//! its glyph is shown where two curves *share* one SketchPoint, which is topological
//! sharing rather than a real CoincidentConstraint. It is never returned by
//! [`GeometricConstraints`](crate::collections::GeometricConstraints) — the crate's
//! type separation settles that ([`GeometricConstraint`](crate::constraints::GeometricConstraint)
//! is a closed enum of real constraints; this object is a separate selection-only type).
//! The API class derives from `adsk::core::Base` (constructor 0x1800_1d1e0) and has no
//! proxy members (the §3 table: SharedPointCoincident has none of the three).
//!
//! # Absent: the UI glyph and the delete request
//!
//! The glyph object is `SKs::Geometry::SharedPointCoincident` (`point1`, `point2`,
//! `geometries`, `onProvideDeleteRequest` at 0x1801_56c80) in `NaSketch10`; deleting
//! it submits `SKs::DeleteSharedPointCoincidentRequest` (`onExecute` 0x1801_d00f0): the
//! request takes the glyph's geometries, checks for control-point splines (and their
//! control edges) and handles them on their own path
//! (`DeleteCoincidentRequest::handleCVSplineCoincident` / `deleteCVSplineCoincident`);
//! for ordinary curves it removes the point from the sketch's coincident bookkeeping
//! (`MSketch::removeCoincident`), removes the constraints on the affected geometry
//! (`SketchRequest::removeConstraintOnGeometry`), and gives one curve a fresh end point
//! at the same position (`DeleteCoincidentRequest::replaceEndForCurve`, which treats
//! circular arcs and elliptical arcs specially). Which of the two curves is chosen, and
//! how a point shared by three or more curves behaves, is not settled from the
//! decompiled control flow (U-89, item 84); the selection computation itself is UI-level
//! (the adorner `SharedPointCoincidentAdorner`), so the crate models the object, not the
//! request.

use crate::entity::{SketchCurve, SketchPoint};

/// §19's selection-only pseudo-constraint: the shared SketchPoint and the two
/// highlighted curves. The selection system constructs the glyph where two curves share
/// one SketchPoint; the object carries the three entities the accessors expose.
#[derive(Clone, Debug)]
pub struct SharedPointCoincident {
    /// The shared SketchPoint (topological sharing, not a CoincidentConstraint).
    point: SketchPoint,
    /// The first highlighted curve (§19's `curveOne`).
    curve_one: SketchCurve,
    /// The second highlighted curve (§19's `curveTwo`).
    curve_two: SketchCurve,
}

impl SharedPointCoincident {
    /// The glyph the selection produces for the two curves sharing `point` (§19).
    #[must_use]
    pub fn new(point: SketchPoint, curve_one: SketchCurve, curve_two: SketchCurve) -> Self {
        Self {
            point,
            curve_one,
            curve_two,
        }
    }

    /// §19's `point`: the shared SketchPoint.
    #[must_use]
    pub fn point(&self) -> &SketchPoint {
        &self.point
    }

    /// §19's `curveOne`: one of the two highlighted curves.
    #[must_use]
    pub fn curve_one(&self) -> &SketchCurve {
        &self.curve_one
    }

    /// §19's `curveTwo`: the other highlighted curve.
    #[must_use]
    pub fn curve_two(&self) -> &SketchCurve {
        &self.curve_two
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchEntity, SketchLine};
    use cw_math::{Matrix4, Point3};

    fn sketch() -> crate::sketch::Sketch {
        crate::sketch::Sketch::new("SharedPoint", Matrix4::IDENTITY)
    }

    /// The glyph carries the three entities the accessors expose, and the two curves
    /// really do share the point through §2.3's point refs.
    #[test]
    fn glyph_accessors() {
        let mut s = sketch();
        let shared = Point3::new(1.0, 1.0, 0.0);
        let point_id = s.add_raw_point(shared);
        let line_one_id = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(Point3::new(0.0, 0.0, 0.0), shared)),
            vec![point_id],
        );
        let line_two_id = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(shared, Point3::new(3.0, 2.0, 0.0))),
            vec![point_id],
        );
        let point = match s.entity_by_id(point_id).unwrap() {
            SketchEntity::Point(p) => p.clone(),
            _ => unreachable!(),
        };
        let curve_one = match s.entity_by_id(line_one_id).unwrap() {
            SketchEntity::Curve(c) => c.clone(),
            _ => unreachable!(),
        };
        let curve_two = match s.entity_by_id(line_two_id).unwrap() {
            SketchEntity::Curve(c) => c.clone(),
            _ => unreachable!(),
        };
        let glyph = SharedPointCoincident::new(point, curve_one, curve_two);
        assert_eq!(glyph.point().id(), point_id);
        assert_eq!(glyph.curve_one().id(), line_one_id);
        assert_eq!(glyph.curve_two().id(), line_two_id);
        assert!(glyph.curve_one().point_refs().contains(&point_id));
        assert!(glyph.curve_two().point_refs().contains(&point_id));
    }

    /// Item 84 pin (U-89): the glyph exposes exactly the two highlighted curves; which
    /// curve the UI delete request gives the fresh end point — and how a point shared by
    /// three or more curves behaves — is not settled (U-89, Partial), so the crate does
    /// not model the delete request.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn delete_choice_unconfirmed() {
        let mut s = sketch();
        let shared = Point3::new(1.0, 1.0, 0.0);
        let point_id = s.add_raw_point(shared);
        let mut curve_ids = Vec::new();
        for end in [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(3.0, 2.0, 0.0),
            Point3::new(2.0, 4.0, 0.0),
        ] {
            curve_ids.push(s.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(shared, end)),
                vec![point_id],
            ));
        }
        // The glyph shape: exactly two curves per glyph (§19's curveOne/curveTwo).
        let point = match s.entity_by_id(point_id).unwrap() {
            SketchEntity::Point(p) => p.clone(),
            _ => unreachable!(),
        };
        let first = match s.entity_by_id(curve_ids[0]).unwrap() {
            SketchEntity::Curve(c) => c.clone(),
            _ => unreachable!(),
        };
        let second = match s.entity_by_id(curve_ids[1]).unwrap() {
            SketchEntity::Curve(c) => c.clone(),
            _ => unreachable!(),
        };
        let glyph = SharedPointCoincident::new(point, first, second);
        assert_eq!(glyph.curve_one().id(), curve_ids[0]);
        assert_eq!(glyph.curve_two().id(), curve_ids[1]);
        // A third curve shares the point but is not part of the glyph; the delete
        // request's choice among three-way sharing is the unsettled U-89 behaviour.
        let third = match s.entity_by_id(curve_ids[2]).unwrap() {
            SketchEntity::Curve(c) => c.clone(),
            _ => unreachable!(),
        };
        assert!(third.point_refs().contains(&point_id));
    }
}

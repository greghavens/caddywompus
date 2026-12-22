//! The §11.2 `GeometricConstraints::add*` creators: each method constructs the constraint
//! record its public API counterpart creates, with the validation order that matches the
//! reference behaviour — every add* first rejects each null argument with code 3, in
//! parameter order — and the explicit kind gates §11.2 records (`addConcentric` rejects an
//! entity that is not a circle, arc, ellipse or elliptical arc; `addEqual` rejects mismatched
//! kinds; `addPerpendicular2` rejects an unsupported curve kind).
//!
//! Creating a constraint runs the solver in the reference, so geometry moves to satisfy it;
//! which entity moves is U-63. The crate's creators only record the constraint — the sketch
//! layer has no solver (registered divergence, `UNCERTAIN.md` item 20).

use crate::constraints::GeometricConstraint;
use crate::entity::{CurveKind, EntityId, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;

/// The curve kinds `addPerpendicular2` accepts as its `curve` argument and
/// `addConcentric` accepts as either entity (§11.2).
fn is_circle_family(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Circle | CurveKind::Arc | CurveKind::Ellipse | CurveKind::EllipticalArc
    )
}

/// The curve kinds `addPerpendicular2` accepts as its `curve` argument (§11.2):
/// SketchLine, SketchCircle, SketchArc, SketchEllipse, SketchEllipticalArc.
fn is_perpendicular2_curve(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Line
            | CurveKind::Circle
            | CurveKind::Arc
            | CurveKind::Ellipse
            | CurveKind::EllipticalArc
    )
}

impl Sketch {
    /// `GeometricConstraints::addCollinear(lineOne, lineTwo)` — both inputs are lines.
    /// Nulls are rejected first, in parameter order (code 3); a non-line entity fails the
    /// kind gate.
    pub fn add_collinear(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_line_args("lineOne", "lineTwo", line_one, line_two)?;
        let constraint = GeometricConstraint::Collinear {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// `GeometricConstraints::addParallel(lineOne, lineTwo)` — both inputs are lines.
    pub fn add_parallel(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_line_args("lineOne", "lineTwo", line_one, line_two)?;
        let constraint = GeometricConstraint::Parallel {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// `GeometricConstraints::addPerpendicular(lineOne, lineTwo)` — the retired two-line
    /// form; both inputs are lines.
    pub fn add_perpendicular(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_line_args("lineOne", "lineTwo", line_one, line_two)?;
        let constraint = GeometricConstraint::Perpendicular {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// `GeometricConstraints::addPerpendicular2(line, curve)` — the current form: `line`
    /// must be a line; `curve` accepts SketchLine, SketchCircle, SketchArc, SketchEllipse or
    /// SketchEllipticalArc (§11.2); any other kind is rejected.
    pub fn add_perpendicular2(
        &mut self,
        line: Option<EntityId>,
        curve: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_curve_args("line", "curve", line, curve)?;
        if !matches!(self.curve_kind(a)?, CurveKind::Line) {
            return Err(SketchError::InvalidGeometry("not_a_line"));
        }
        if !is_perpendicular2_curve(self.curve_kind(b)?) {
            return Err(SketchError::InvalidGeometry("unsupported_curve_kind"));
        }
        let constraint = GeometricConstraint::Perpendicular {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// `GeometricConstraints::addEqual(curveOne, curveTwo)` — line–line (length) or
    /// arc/circle–arc/circle (radius); mismatched kinds are rejected (§11.2).
    pub fn add_equal(
        &mut self,
        curve_one: Option<EntityId>,
        curve_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_curve_args("curveOne", "curveTwo", curve_one, curve_two)?;
        let (ka, kb) = (self.curve_kind(a)?, self.curve_kind(b)?);
        let matching = matches!(ka, CurveKind::Line) && matches!(kb, CurveKind::Line)
            || (is_circle_family(ka) && is_circle_family(kb));
        if !matching {
            return Err(SketchError::InvalidGeometry("kind_mismatch"));
        }
        let constraint = GeometricConstraint::Equal {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// `GeometricConstraints::addConcentric(entityOne, entityTwo)` — both entities must be
    /// circles, arcs, ellipses or elliptical arcs (§11.2); any other kind is rejected.
    pub fn add_concentric(
        &mut self,
        entity_one: Option<EntityId>,
        entity_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_curve_args("entityOne", "entityTwo", entity_one, entity_two)?;
        if !is_circle_family(self.curve_kind(a)?) || !is_circle_family(self.curve_kind(b)?) {
            return Err(SketchError::InvalidGeometry("unsupported_curve_kind"));
        }
        let constraint = GeometricConstraint::Concentric {
            first: a,
            second: b,
        };
        self.constraints.push(constraint.clone());
        Ok(constraint)
    }

    /// The two-entity argument pair: nulls first, in parameter order (code 3, §11.2), then
    /// the entity-existence gate.
    fn two_curve_args(
        &self,
        first_name: &'static str,
        second_name: &'static str,
        first: Option<EntityId>,
        second: Option<EntityId>,
    ) -> Result<(EntityId, EntityId), SketchError> {
        let a = first.ok_or(SketchError::InvalidParameter(first_name))?;
        let b = second.ok_or(SketchError::InvalidParameter(second_name))?;
        Ok((a, b))
    }

    /// The two-line argument pair for the line-only creators (`addCollinear`,
    /// `addParallel`, retired `addPerpendicular`): nulls first, in parameter order, then
    /// both entities must be lines.
    fn two_line_args(
        &self,
        first_name: &'static str,
        second_name: &'static str,
        first: Option<EntityId>,
        second: Option<EntityId>,
    ) -> Result<(EntityId, EntityId), SketchError> {
        let (a, b) = self.two_curve_args(first_name, second_name, first, second)?;
        for id in [a, b] {
            if !matches!(self.curve_kind(id)?, CurveKind::Line) {
                return Err(SketchError::InvalidGeometry("not_a_line"));
            }
        }
        Ok((a, b))
    }

    /// The kind of the curve entity `id` must resolve to. An id that names no curve (a
    /// deleted entity, a point or a text entity) fails the existence gate — Fusion rejects
    /// entities of the wrong type with code 3 (`UNCERTAIN.md` item 19).
    fn curve_kind(&self, id: EntityId) -> Result<CurveKind, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => Ok(c.kind()),
            _ => Err(SketchError::InvalidGeometry("entity_not_a_curve")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::CurveGeometry;
    use crate::sketch::Sketch;
    use cw_geom::Circle3D;
    use cw_math::{Matrix4, Point3, Vector3};

    fn sketch() -> Sketch {
        Sketch::new("Constraints", Matrix4::IDENTITY)
    }

    /// A line from (0, 0, 0) to (1, 0, 0)-style endpoints through the crate's line storage.
    fn push_line(s: &mut Sketch, start: Point3, end: Point3) -> EntityId {
        let line = crate::entity::SketchLine::new(start, end);
        s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![])
    }

    fn push_circle(s: &mut Sketch, radius: f64) -> EntityId {
        let circle = Circle3D::create_by_center(Point3::new(0.0, 0.0, 0.0), Vector3::Z, radius)
            .expect("valid circle");
        s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![])
    }

    #[test]
    fn collinear_parallel_and_perpendicular_record_their_pair() {
        let mut s = sketch();
        let a = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let b = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        );
        let c = s
            .add_collinear(Some(a), Some(b))
            .expect("collinear constraint");
        assert_eq!(c.entities(), vec![a, b]);
        let p = s
            .add_parallel(Some(a), Some(b))
            .expect("parallel constraint");
        assert_eq!(p.entities(), vec![a, b]);
        let q = s
            .add_perpendicular(Some(a), Some(b))
            .expect("perpendicular constraint");
        assert_eq!(q.entities(), vec![a, b]);
        assert_eq!(s.constraints().len(), 3);
        assert!(matches!(
            s.constraints()[0],
            GeometricConstraint::Collinear { .. }
        ));
        assert!(matches!(
            s.constraints()[1],
            GeometricConstraint::Parallel { .. }
        ));
        assert!(matches!(
            s.constraints()[2],
            GeometricConstraint::Perpendicular { .. }
        ));
    }

    #[test]
    fn perpendicular2_accepts_the_verified_curve_kinds_only() {
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let circle = push_circle(&mut s, 1.0);
        s.add_perpendicular2(Some(line), Some(line))
            .expect("line-curve");
        s.add_perpendicular2(Some(line), Some(circle))
            .expect("line-circle accepted");
        // A line pair through the first-argument gate: the second entity must be a supported
        // kind; a spline (not built here) and a conic would fail the same gate.
        assert!(matches!(
            s.add_perpendicular2(Some(circle), Some(line)),
            Err(SketchError::InvalidGeometry("not_a_line"))
        ));
        assert_eq!(s.constraints().len(), 2);
    }

    #[test]
    fn equal_requires_matching_kinds() {
        let mut s = sketch();
        let l1 = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let l2 = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
        );
        let c1 = push_circle(&mut s, 1.0);
        let c2 = push_circle(&mut s, 2.0);
        s.add_equal(Some(l1), Some(l2)).expect("line-line equal");
        s.add_equal(Some(c1), Some(c2))
            .expect("circle-circle equal");
        // Cross-family pairs are the mismatched-kind rejection.
        assert!(matches!(
            s.add_equal(Some(l1), Some(c1)),
            Err(SketchError::InvalidGeometry("kind_mismatch"))
        ));
        assert!(matches!(
            s.add_equal(Some(c1), Some(l1)),
            Err(SketchError::InvalidGeometry("kind_mismatch"))
        ));
        assert_eq!(s.constraints().len(), 2);
    }

    #[test]
    fn concentric_requires_the_circle_family() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, 1.0);
        let c2 = push_circle(&mut s, 2.0);
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        s.add_concentric(Some(c1), Some(c2))
            .expect("circle-circle concentric");
        assert!(matches!(
            s.add_concentric(Some(c1), Some(line)),
            Err(SketchError::InvalidGeometry("unsupported_curve_kind"))
        ));
        assert!(matches!(
            s.add_concentric(Some(line), Some(c1)),
            Err(SketchError::InvalidGeometry("unsupported_curve_kind"))
        ));
        assert_eq!(s.constraints().len(), 1);
    }

    #[test]
    fn nulls_are_rejected_in_parameter_order() {
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        for (result, name) in [
            (
                s.add_collinear(None, Some(line)),
                "required argument lineOne was not supplied",
            ),
            (
                s.add_collinear(Some(line), None),
                "required argument lineTwo was not supplied",
            ),
            (
                s.add_parallel(None, None),
                "required argument lineOne was not supplied",
            ),
            (
                s.add_perpendicular2(None, Some(line)),
                "required argument line was not supplied",
            ),
            (
                s.add_perpendicular2(Some(line), None),
                "required argument curve was not supplied",
            ),
            (
                s.add_equal(None, Some(line)),
                "required argument curveOne was not supplied",
            ),
            (
                s.add_equal(Some(line), None),
                "required argument curveTwo was not supplied",
            ),
            (
                s.add_concentric(None, Some(line)),
                "required argument entityOne was not supplied",
            ),
            (
                s.add_concentric(Some(line), None),
                "required argument entityTwo was not supplied",
            ),
        ] {
            let err = result.unwrap_err();
            assert_eq!(err.message(), name);
            assert_eq!(
                err.code(),
                crate::error::SketchErrorCode::BadApiCallError,
                "null argument must be code 3"
            );
        }
        // Both null: the first parameter is reported first.
        assert_eq!(
            s.add_collinear(None, None).unwrap_err().message(),
            "required argument lineOne was not supplied"
        );
    }

    #[test]
    fn unknown_and_non_curve_entities_are_rejected() {
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        // A deleted/unknown id and a point id both fail the existence gate.
        assert!(matches!(
            s.add_collinear(Some(usize::MAX), Some(line)),
            Err(SketchError::InvalidGeometry("entity_not_a_curve"))
        ));
        let point = s.add_raw_point(Point3::new(0.5, 0.0, 0.0));
        assert!(matches!(
            s.add_parallel(Some(point), Some(line)),
            Err(SketchError::InvalidGeometry("entity_not_a_curve"))
        ));
        assert!(s.constraints().is_empty());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn constraint_rejection_strings_unconfirmed() {
        // §11.2 records the kind gates as code-3 failures. The crate reports them with its own
        // keys ("not_a_line", "unsupported_curve_kind", "kind_mismatch",
        // "entity_not_a_curve"); differential confirmation should check the failing call
        // and its code.
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let circle = push_circle(&mut s, 1.0);
        let err = s.add_collinear(Some(line), Some(circle)).unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("not_a_line"));
        assert_eq!(
            err.code(),
            crate::error::SketchErrorCode::BadApiCallError,
            "the gate is code 3 (checked); the failing case is open"
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn constraint_creators_record_without_moving_geometry() {
        // Divergence (UNCERTAIN.md item 20): the reference runs the solver when a constraint
        // is created, so geometry moves to satisfy it (which entity moves is U-63; the
        // temporary-grounding detail is UI-only, §11.2 [S]). The crate records only. Compare
        // against Fusion: after addParallel on two non-parallel lines, the reference moves
        // one line; the crate's lines stay put.
        let mut s = sketch();
        let a = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let b = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 2.0, 0.0),
        );
        let before_a = curve_line_endpoints(&s, a);
        let before_b = curve_line_endpoints(&s, b);
        s.add_parallel(Some(a), Some(b))
            .expect("parallel constraint");
        assert_eq!(curve_line_endpoints(&s, a), before_a);
        assert_eq!(curve_line_endpoints(&s, b), before_b);
        assert_eq!(s.constraints().len(), 1);
    }

    fn curve_line_endpoints(s: &Sketch, id: EntityId) -> (Point3, Point3) {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(l) => (l.start(), l.end()),
                other => panic!("expected a line, got {other:?}"),
            },
            other => panic!("expected a curve, got {other:?}"),
        }
    }
}

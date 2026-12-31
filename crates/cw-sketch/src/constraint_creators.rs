//! The §11.2 `GeometricConstraints::add*` creators: each method constructs the constraint
//! record its public API counterpart creates, with the reference validation order.
//!
//! Null arguments are checked first, in parameter order, each failing with code 3. The name
//! a null failure reports is the parameter's own name for `addCoincident` (`point`,
//! `sketchEntity`), `addCollinear` (`lineOne`, `lineTwo`), `addConcentric` (`entityOne`,
//! `entityTwo`) and `addPerpendicular2` (`line`, `curve`); every other creator reports the
//! name `value` for each of its parameters. An argument of the wrong entity family for a
//! typed parameter (a curve given where a sketch line or point is expected) or an entity
//! that no longer exists fails the argument conversion with code 2. The kind gates are
//! code 3 and name the offending parameter: `addConcentric` takes arcs, circles, ellipses
//! and elliptical arcs; `addEqual` takes line–line, arc–arc and circle–circle pairs only
//! (reported as `value`); `addPerpendicular2`'s curve is a line, circle, arc, ellipse or
//! elliptical arc.
//!
//! Creating a constraint solves the sketch at once (§22.5): the first entity stays and the
//! second one moves (`solve` module rules). A constraint that cannot be satisfied together
//! with the existing constraints and driving dimensions is rejected with code 3 and the
//! sketch, earlier accepted edits included, is left as it was.

use crate::constraints::GeometricConstraint;
use crate::contact::spline_kind;
use crate::entity::{CurveKind, EntityId, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;

/// The curve kinds `addConcentric` accepts as either entity (§11.2).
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

/// What a typed parameter expects of its entity.
#[derive(Clone, Copy)]
enum Expect {
    Line,
    Curve,
    Point,
    Entity,
}

impl Sketch {
    /// `GeometricConstraints::addCoincident(point, sketchEntity)` — `point` is a sketch
    /// point; `sketchEntity` is another point (the two coincide) or a curve (the point lies
    /// on it). The solve keeps the point and moves the entity: a second point travels with
    /// the curves that use it, translated rigidly; a curve is translated rigidly until it
    /// passes through the point.
    pub fn add_coincident(
        &mut self,
        point: Option<EntityId>,
        sketch_entity: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("point", point), ("sketchEntity", sketch_entity))?;
        self.convert(a, Expect::Point, "point")?;
        self.convert(b, Expect::Entity, "sketchEntity")?;
        self.add_solved_constraint(GeometricConstraint::Coincident {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addCollinear(lineOne, lineTwo)` — both inputs are lines.
    pub fn add_collinear(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("lineOne", line_one), ("lineTwo", line_two))?;
        self.convert(a, Expect::Line, "lineOne")?;
        self.convert(b, Expect::Line, "lineTwo")?;
        self.add_solved_constraint(GeometricConstraint::Collinear {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addParallel(lineOne, lineTwo)` — both inputs are lines.
    pub fn add_parallel(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", line_one), ("value", line_two))?;
        self.convert(a, Expect::Line, "lineOne")?;
        self.convert(b, Expect::Line, "lineTwo")?;
        self.add_solved_constraint(GeometricConstraint::Parallel {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addPerpendicular(lineOne, lineTwo)` — the retired two-line
    /// form; both inputs are lines.
    pub fn add_perpendicular(
        &mut self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", line_one), ("value", line_two))?;
        self.convert(a, Expect::Line, "lineOne")?;
        self.convert(b, Expect::Line, "lineTwo")?;
        self.add_solved_constraint(GeometricConstraint::Perpendicular {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addPerpendicular2(line, curve)` — the current form: `line`
    /// must be a line; `curve` accepts SketchLine, SketchCircle, SketchArc, SketchEllipse or
    /// SketchEllipticalArc (§11.2); any other curve kind fails code 3 naming `curve`.
    pub fn add_perpendicular2(
        &mut self,
        line: Option<EntityId>,
        curve: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("line", line), ("curve", curve))?;
        self.convert(a, Expect::Line, "line")?;
        let kind = self.convert(b, Expect::Curve, "curve")?;
        if !kind.is_some_and(is_perpendicular2_curve) {
            return Err(SketchError::InvalidArgument("curve"));
        }
        self.add_solved_constraint(GeometricConstraint::Perpendicular {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addEqual(curveOne, curveTwo)` — line–line (length), arc–arc
    /// or circle–circle (radius) only; any other pair, an arc with a circle included,
    /// fails code 3 (§11.2).
    pub fn add_equal(
        &mut self,
        curve_one: Option<EntityId>,
        curve_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", curve_one), ("value", curve_two))?;
        let ka = self.convert(a, Expect::Curve, "curveOne")?;
        let kb = self.convert(b, Expect::Curve, "curveTwo")?;
        let matching = match ka {
            Some(k @ (CurveKind::Line | CurveKind::Arc | CurveKind::Circle)) => kb == Some(k),
            _ => false,
        };
        if !matching {
            return Err(SketchError::InvalidArgument("value"));
        }
        self.add_solved_constraint(GeometricConstraint::Equal {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addConcentric(entityOne, entityTwo)` — both entities must be
    /// circles, arcs, ellipses or elliptical arcs (§11.2); the first entity of another kind
    /// fails code 3 naming its parameter.
    pub fn add_concentric(
        &mut self,
        entity_one: Option<EntityId>,
        entity_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("entityOne", entity_one), ("entityTwo", entity_two))?;
        for (id, name) in [(a, "entityOne"), (b, "entityTwo")] {
            if !self
                .convert(id, Expect::Entity, name)?
                .is_some_and(is_circle_family)
            {
                return Err(SketchError::InvalidArgument(name));
            }
        }
        self.add_solved_constraint(GeometricConstraint::Concentric {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addHorizontal(line)` — the line turns about its midpoint to
    /// run along the sketch X axis, keeping its length.
    pub fn add_horizontal(
        &mut self,
        line: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let line = line.ok_or(SketchError::InvalidArgument("value"))?;
        self.convert(line, Expect::Line, "line")?;
        self.add_solved_constraint(GeometricConstraint::Horizontal { line })
    }

    /// `GeometricConstraints::addVertical(line)` — the line turns about its midpoint to run
    /// along the sketch Y axis, keeping its length.
    pub fn add_vertical(
        &mut self,
        line: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let line = line.ok_or(SketchError::InvalidArgument("value"))?;
        self.convert(line, Expect::Line, "line")?;
        self.add_solved_constraint(GeometricConstraint::Vertical { line })
    }

    /// `GeometricConstraints::addHorizontalPoints(pointOne, pointTwo)` — the second point
    /// moves to the first one's Y.
    pub fn add_horizontal_points(
        &mut self,
        point_one: Option<EntityId>,
        point_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (first, second) = self.two_points(point_one, point_two)?;
        self.add_solved_constraint(GeometricConstraint::HorizontalPoints { first, second })
    }

    /// `GeometricConstraints::addVerticalPoints(pointOne, pointTwo)` — the second point
    /// moves to the first one's X.
    pub fn add_vertical_points(
        &mut self,
        point_one: Option<EntityId>,
        point_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (first, second) = self.two_points(point_one, point_two)?;
        self.add_solved_constraint(GeometricConstraint::VerticalPoints { first, second })
    }

    fn two_points(
        &self,
        one: Option<EntityId>,
        two: Option<EntityId>,
    ) -> Result<(EntityId, EntityId), SketchError> {
        let (a, b) = self.nulls_first(("value", one), ("value", two))?;
        self.convert(a, Expect::Point, "pointOne")?;
        self.convert(b, Expect::Point, "pointTwo")?;
        if a == b {
            return Err(SketchError::InvalidArgument("value"));
        }
        Ok((a, b))
    }

    /// `GeometricConstraints::addMidPoint(point, midPointCurve)` — the point moves to the
    /// middle of a line or arc; another curve has no middle here (code 3).
    pub fn add_mid_point(
        &mut self,
        point: Option<EntityId>,
        curve: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", point), ("value", curve))?;
        self.convert(a, Expect::Point, "point")?;
        let kind = self.convert(b, Expect::Curve, "midPointCurve")?;
        if !matches!(kind, Some(CurveKind::Line | CurveKind::Arc)) {
            return Err(SketchError::InvalidArgument("value"));
        }
        self.add_solved_constraint(GeometricConstraint::MidPoint { line: b, point: a })
    }

    /// `GeometricConstraints::addTangent(curveOne, curveTwo)` — two different curves, not
    /// both lines.
    pub fn add_tangent(
        &mut self,
        curve_one: Option<EntityId>,
        curve_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", curve_one), ("value", curve_two))?;
        let ka = self.convert(a, Expect::Curve, "curveOne")?;
        let kb = self.convert(b, Expect::Curve, "curveTwo")?;
        if a == b || (ka == Some(CurveKind::Line) && kb == Some(CurveKind::Line)) {
            return Err(SketchError::InvalidArgument("value"));
        }
        self.add_solved_constraint(GeometricConstraint::Tangent {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addSmooth(curveOne, curveTwo)` — curvature continuity where
    /// two curves share an end; at least one of them is a spline.
    pub fn add_smooth(
        &mut self,
        curve_one: Option<EntityId>,
        curve_two: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", curve_one), ("value", curve_two))?;
        let ka = self.convert(a, Expect::Curve, "curveOne")?;
        let kb = self.convert(b, Expect::Curve, "curveTwo")?;
        if a == b || ![ka, kb].into_iter().flatten().any(spline_kind) {
            return Err(SketchError::InvalidArgument("value"));
        }
        self.add_solved_constraint(GeometricConstraint::Smooth {
            first: a,
            second: b,
        })
    }

    /// `GeometricConstraints::addSymmetry(entityOne, entityTwo, symmetryLine)` — two
    /// different entities of the same kind; the second becomes the first's mirror image.
    pub fn add_symmetry(
        &mut self,
        entity_one: Option<EntityId>,
        entity_two: Option<EntityId>,
        symmetry_line: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.nulls_first(("value", entity_one), ("value", entity_two))?;
        let line = symmetry_line.ok_or(SketchError::InvalidArgument("value"))?;
        let ka = self.convert(a, Expect::Entity, "entityOne")?;
        let kb = self.convert(b, Expect::Entity, "entityTwo")?;
        self.convert(line, Expect::Line, "symmetryLine")?;
        if a == b || ka != kb || a == line || b == line {
            return Err(SketchError::InvalidArgument("value"));
        }
        self.add_solved_constraint(GeometricConstraint::Symmetry {
            first: a,
            second: b,
            line,
        })
    }

    /// Deletes the constraint at a position of [`Sketch::constraints`]; the geometry stays
    /// where it is. False when there is none.
    pub fn delete_constraint(&mut self, index: usize) -> bool {
        let there = index < self.constraints.len();
        if there {
            self.constraints.remove(index);
        }
        there
    }

    /// The null checks of a two-argument creator, in parameter order (code 3, §11.2).
    fn nulls_first(
        &self,
        first: (&'static str, Option<EntityId>),
        second: (&'static str, Option<EntityId>),
    ) -> Result<(EntityId, EntityId), SketchError> {
        let a = first.1.ok_or(SketchError::InvalidArgument(first.0))?;
        let b = second.1.ok_or(SketchError::InvalidArgument(second.0))?;
        Ok((a, b))
    }

    /// The conversion of a typed argument: an entity that no longer exists, or one of the
    /// wrong family for the parameter, fails with code 2 naming the parameter. Returns the
    /// curve kind when the entity is a curve.
    fn convert(
        &self,
        id: EntityId,
        expect: Expect,
        name: &'static str,
    ) -> Result<Option<CurveKind>, SketchError> {
        let fail = SketchError::InternalValidation(name);
        match (self.entity_by_id(id), expect) {
            (None, _) => Err(fail),
            (Some(SketchEntity::Curve(c)), Expect::Line) if c.kind() == CurveKind::Line => {
                Ok(Some(c.kind()))
            }
            (Some(SketchEntity::Curve(c)), Expect::Curve | Expect::Entity) => Ok(Some(c.kind())),
            (Some(SketchEntity::Point(_)), Expect::Point | Expect::Entity) => Ok(None),
            (Some(SketchEntity::Text(_)), Expect::Entity) => Ok(None),
            _ => Err(fail),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::CurveGeometry;
    use crate::sketch::{PointArg, Sketch};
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
        let circle = Circle3D::create_proper(Point3::new(0.0, 0.0, 0.0), Vector3::Z, radius)
            .expect("valid circle");
        s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![])
    }

    /// Points of the measured constraint fixtures (§22.4 coordinates).
    const A: Point3 = Point3 {
        x: 1.0,
        y: 1.0,
        z: 0.0,
    };
    const B: Point3 = Point3 {
        x: 5.0,
        y: 1.0,
        z: 0.0,
    };
    const D: Point3 = Point3 {
        x: 5.0,
        y: 4.0,
        z: 0.0,
    };
    const T: Point3 = Point3 {
        x: 3.0,
        y: 3.0,
        z: 0.0,
    };

    fn close(p: Point3, q: Point3) -> bool {
        p.distance_to(q) < 1e-9
    }

    fn length(s: &Sketch, id: EntityId) -> f64 {
        let (p, q) = curve_line_endpoints(s, id);
        p.distance_to(q)
    }

    fn midpoint(s: &Sketch, id: EntityId) -> Point3 {
        let (p, q) = curve_line_endpoints(s, id);
        Point3::new((p.x + q.x) / 2.0, (p.y + q.y) / 2.0, 0.0)
    }

    fn ad_and_bt() -> (Sketch, EntityId, EntityId) {
        let mut s = sketch();
        let ad = push_line(&mut s, A, D);
        let bt = push_line(&mut s, B, T);
        (s, ad, bt)
    }

    #[test]
    fn coincident_points_keep_both_points_and_store_the_constraint() {
        let mut s = sketch();
        let one = s
            .add_line_by_two_points(Some(PointArg::Raw(A)), Some(PointArg::Raw(D)))
            .expect("line one");
        let two = s
            .add_line_by_two_points(Some(PointArg::Raw(D)), Some(PointArg::Raw(B)))
            .expect("line two");
        let end = point_ref(&s, one, 1);
        let start = point_ref(&s, two, 0);
        assert_ne!(end, start);
        let c = s
            .add_coincident(Some(end), Some(start))
            .expect("coincident");
        assert_eq!(
            c,
            GeometricConstraint::Coincident {
                first: end,
                second: start
            }
        );
        assert_eq!(s.constraints().len(), 1);
        assert!(s.entity_by_id(end).is_some() && s.entity_by_id(start).is_some());
        assert!(s.add_coincident(None, Some(start)).is_err());
        assert!(s.add_coincident(Some(one), Some(start)).is_err());
    }

    #[test]
    fn a_rectangle_joined_by_coincident_corners_resizes_when_its_width_is_driven() {
        let mut s = sketch();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(4.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let sides: Vec<EntityId> = (0..4)
            .map(|k| {
                s.add_line_by_two_points(
                    Some(PointArg::Raw(corners[k])),
                    Some(PointArg::Raw(corners[(k + 1) % 4])),
                )
                .expect("side")
            })
            .collect();
        for k in 0..4 {
            let end = point_ref(&s, sides[k], 1);
            let start = point_ref(&s, sides[(k + 1) % 4], 0);
            s.add_coincident(Some(end), Some(start))
                .expect("coincident");
        }
        s.add_parallel(Some(sides[0]), Some(sides[2]))
            .expect("parallel");
        s.add_parallel(Some(sides[1]), Some(sides[3]))
            .expect("parallel");
        s.add_perpendicular(Some(sides[0]), Some(sides[1]))
            .expect("perpendicular");
        let width = s
            .add_offset_dimension(sides[0], sides[2], Point3::new(5.0, 1.0, 0.0), true)
            .expect("width");
        s.set_dimension_value(width.id(), 3.0).expect("drive width");
        // The far side moved out and the two sides joining it stretched with it.
        let (p, q) = curve_line_endpoints(&s, sides[2]);
        assert!(close(p, Point3::new(4.0, 3.0, 0.0)) && close(q, Point3::new(0.0, 3.0, 0.0)));
        assert!((length(&s, sides[1]) - 3.0).abs() < 1e-9);
        assert!((length(&s, sides[3]) - 3.0).abs() < 1e-9);
        for k in 0..4 {
            let (_, end) = curve_line_endpoints(&s, sides[k]);
            let (start, _) = curve_line_endpoints(&s, sides[(k + 1) % 4]);
            assert!(close(end, start), "corner {k} opened");
        }
    }

    fn point_ref(s: &Sketch, curve: EntityId, slot: usize) -> EntityId {
        match s.entity_by_id(curve) {
            Some(SketchEntity::Curve(c)) => c.point_refs()[slot],
            _ => panic!("not a curve"),
        }
    }

    #[test]
    fn parallel_turns_the_second_line_about_its_midpoint() {
        let (mut s, ad, bt) = ad_and_bt();
        let (mid, len) = (midpoint(&s, bt), length(&s, bt));
        s.add_parallel(Some(ad), Some(bt)).expect("parallel");
        assert_eq!(curve_line_endpoints(&s, ad), (A, D));
        let (p, q) = curve_line_endpoints(&s, bt);
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        assert!((dx * 3.0 - dy * 4.0).abs() < 1e-9, "BT runs along AD");
        assert!(close(midpoint(&s, bt), mid));
        assert!((length(&s, bt) - len).abs() < 1e-9);
        assert_eq!(s.constraints().len(), 1);
    }

    #[test]
    fn perpendicular_turns_the_second_line_about_its_midpoint() {
        let (mut s, ad, bt) = ad_and_bt();
        let (mid, len) = (midpoint(&s, bt), length(&s, bt));
        s.add_perpendicular(Some(ad), Some(bt))
            .expect("perpendicular");
        assert_eq!(curve_line_endpoints(&s, ad), (A, D));
        let (p, q) = curve_line_endpoints(&s, bt);
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        assert!((dx * 4.0 + dy * 3.0).abs() < 1e-9, "BT is normal to AD");
        assert!(close(midpoint(&s, bt), mid));
        assert!((length(&s, bt) - len).abs() < 1e-9);
    }

    #[test]
    fn equal_keeps_the_second_start_and_sets_its_length() {
        let (mut s, ad, bt) = ad_and_bt();
        s.add_equal(Some(ad), Some(bt)).expect("equal");
        assert_eq!(curve_line_endpoints(&s, ad), (A, D));
        let (p, q) = curve_line_endpoints(&s, bt);
        assert_eq!(p, B);
        assert!((p.distance_to(q) - 5.0).abs() < 1e-9);
        // The direction from B toward T is kept.
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        assert!((dx + dy).abs() < 1e-9 && dx < 0.0);
    }

    #[test]
    fn horizontal_and_vertical_keep_the_midpoint_and_length() {
        for vertical in [false, true] {
            let (mut s, ad, _) = ad_and_bt();
            if vertical {
                s.add_vertical(Some(ad)).expect("vertical");
            } else {
                s.add_horizontal(Some(ad)).expect("horizontal");
            }
            let (p, q) = curve_line_endpoints(&s, ad);
            assert!(close(midpoint(&s, ad), Point3::new(3.0, 2.5, 0.0)));
            assert!((length(&s, ad) - 5.0).abs() < 1e-9);
            if vertical {
                assert!((p.x - q.x).abs() < 1e-12);
            } else {
                assert!((p.y - q.y).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn a_conflicting_constraint_fails_and_keeps_the_accepted_edit() {
        let (mut s, ad, _) = ad_and_bt();
        s.add_horizontal(Some(ad)).expect("horizontal");
        let before = curve_line_endpoints(&s, ad);
        let err = s.add_vertical(Some(ad)).unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("constraint_conflict"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(curve_line_endpoints(&s, ad), before);
        assert_eq!(s.constraints().len(), 1);
        assert!(matches!(
            s.constraints()[0],
            GeometricConstraint::Horizontal { .. }
        ));
    }

    #[test]
    fn a_line_sharing_the_moved_point_follows_it() {
        let mut s = sketch();
        let ad = push_line(&mut s, A, D);
        let pb = s.add_raw_point(B);
        let pt = s.add_raw_point(T);
        let pa = s.add_raw_point(A);
        let bt = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(crate::entity::SketchLine::new(B, T)),
            vec![pb, pt],
        );
        let ab = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(crate::entity::SketchLine::new(A, B)),
            vec![pa, pb],
        );
        s.add_parallel(Some(ad), Some(bt)).expect("parallel");
        let (new_b, _) = curve_line_endpoints(&s, bt);
        assert!(!close(new_b, B), "B moved with BT");
        let Some(SketchEntity::Point(p)) = s.entity_by_id(pb) else {
            panic!("point B")
        };
        assert!(close(p.point, new_b));
        let (a, b) = curve_line_endpoints(&s, ab);
        assert_eq!(a, A);
        assert!(close(b, new_b), "AB is stretched to the moved B");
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
        s.add_perpendicular2(Some(line), Some(circle))
            .expect("line-circle accepted");
        // A line cannot be normal to itself: the solve conflicts and nothing is stored.
        assert_eq!(
            s.add_perpendicular2(Some(line), Some(line)),
            Err(SketchError::InvalidGeometry("constraint_conflict"))
        );
        // A circle in the line slot fails the argument conversion (code 2).
        let err = s.add_perpendicular2(Some(circle), Some(line)).unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("line"));
        assert_eq!(
            err.code(),
            crate::error::SketchErrorCode::InternalValidationError
        );
        // A curve of an unsupported kind fails the kind gate naming `curve` (code 3).
        let spline = s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 1,
                control_points: vec![Point3::new(0.0, 2.0, 0.0), Point3::new(1.0, 3.0, 0.0)],
                knots: vec![0.0, 0.0, 1.0, 1.0],
            },
            vec![],
        );
        assert_eq!(
            s.add_perpendicular2(Some(line), Some(spline)),
            Err(SketchError::InvalidArgument("curve"))
        );
        assert_eq!(s.constraints().len(), 1);
    }

    #[test]
    fn equal_requires_lines_or_circles_and_arcs() {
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
        let arc = cw_geom::Arc3D::create_proper(
            Point3::new(4.0, 0.0, 0.0),
            Vector3::Z,
            Vector3::X,
            3.0,
            0.0,
            1.0,
        )
        .expect("arc");
        let arc = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let ellipse = cw_geom::Ellipse3D::create_proper(
            Point3::new(0.0, 5.0, 0.0),
            Vector3::Z,
            Vector3::X,
            3.0,
            2.0,
        )
        .expect("ellipse");
        let ellipse = s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(ellipse), vec![]);
        let earc = cw_geom::EllipticalArc3D::create_proper(
            Point3::new(0.0, -5.0, 0.0),
            Vector3::Z,
            Vector3::X,
            3.0,
            2.0,
            0.0,
            1.0,
        )
        .expect("elliptical arc");
        let earc = s.push_curve(
            CurveKind::EllipticalArc,
            CurveGeometry::EllipticalArc(earc),
            vec![],
        );
        s.add_equal(Some(l1), Some(l2)).expect("line-line equal");
        assert!((length(&s, l2) - 1.0).abs() < 1e-9);
        s.add_equal(Some(c1), Some(c2))
            .expect("circle-circle equal");
        let arc2 = cw_geom::Arc3D::create_proper(
            Point3::new(-4.0, 0.0, 0.0),
            Vector3::Z,
            Vector3::X,
            1.0,
            0.0,
            1.0,
        )
        .expect("arc");
        let arc2 = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc2), vec![]);
        s.add_equal(Some(arc2), Some(arc)).expect("arc-arc equal");
        let radius = |s: &Sketch, id| match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Circle(c) => c.radius(),
                CurveGeometry::Arc(a) => a.radius(),
                other => panic!("{other:?}"),
            },
            other => panic!("{other:?}"),
        };
        assert!((radius(&s, c2) - 1.0).abs() < 1e-9);
        assert!((radius(&s, arc) - 1.0).abs() < 1e-9);
        let stored = s.constraints().len();
        for (x, y) in [
            (l1, c1),
            (c1, l1),
            (c1, arc),
            (arc, c1),
            (ellipse, c1),
            (c1, ellipse),
            (earc, arc),
            (arc, earc),
            (ellipse, ellipse),
        ] {
            let err = s.add_equal(Some(x), Some(y)).unwrap_err();
            assert_eq!(err, SketchError::InvalidArgument("value"));
            assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        }
        assert_eq!(s.constraints().len(), stored);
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
        assert_eq!(
            s.add_concentric(Some(c1), Some(line)),
            Err(SketchError::InvalidArgument("entityTwo"))
        );
        assert_eq!(
            s.add_concentric(Some(line), Some(c1)),
            Err(SketchError::InvalidArgument("entityOne"))
        );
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
            (s.add_coincident(None, Some(line)), "point"),
            (s.add_coincident(Some(line), None), "sketchEntity"),
            (s.add_collinear(None, Some(line)), "lineOne"),
            (s.add_collinear(Some(line), None), "lineTwo"),
            (s.add_parallel(None, None), "value"),
            (s.add_parallel(Some(line), None), "value"),
            (s.add_perpendicular(None, Some(line)), "value"),
            (s.add_perpendicular2(None, Some(line)), "line"),
            (s.add_perpendicular2(Some(line), None), "curve"),
            (s.add_equal(None, Some(line)), "value"),
            (s.add_equal(Some(line), None), "value"),
            (s.add_concentric(None, Some(line)), "entityOne"),
            (s.add_concentric(Some(line), None), "entityTwo"),
            (s.add_horizontal(None), "value"),
            (s.add_vertical(None), "value"),
        ] {
            let err = result.unwrap_err();
            assert_eq!(err, SketchError::InvalidArgument(name));
            assert_eq!(
                err.code(),
                crate::error::SketchErrorCode::BadApiCallError,
                "null argument must be code 3"
            );
        }
        // Both null: the first parameter is reported first.
        assert_eq!(
            s.add_collinear(None, None),
            Err(SketchError::InvalidArgument("lineOne"))
        );
    }

    #[test]
    fn unknown_and_wrong_family_entities_fail_the_conversion_with_code_2() {
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let circle = push_circle(&mut s, 1.0);
        let point = s.add_raw_point(Point3::new(0.5, 0.0, 0.0));
        for (result, name) in [
            (s.add_collinear(Some(usize::MAX), Some(line)), "lineOne"),
            (s.add_collinear(Some(line), Some(circle)), "lineTwo"),
            (s.add_parallel(Some(point), Some(line)), "lineOne"),
            (s.add_horizontal(Some(circle)), "line"),
            (s.add_equal(Some(point), Some(line)), "curveOne"),
            (s.add_coincident(Some(line), Some(point)), "point"),
            (
                s.add_coincident(Some(point), Some(usize::MAX)),
                "sketchEntity",
            ),
            (
                s.add_concentric(Some(usize::MAX), Some(circle)),
                "entityOne",
            ),
        ] {
            let err = result.unwrap_err();
            assert_eq!(err, SketchError::InternalValidation(name));
            assert_eq!(
                err.code(),
                crate::error::SketchErrorCode::InternalValidationError
            );
        }
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn parallel_turns_a_skew_second_line_horizontal_about_its_midpoint() {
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
        s.add_parallel(Some(a), Some(b)).expect("parallel");
        assert_eq!(
            curve_line_endpoints(&s, a),
            (Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))
        );
        let h = std::f64::consts::SQRT_2 / 2.0;
        let (p, q) = curve_line_endpoints(&s, b);
        assert!(close(p, Point3::new(0.5 - h, 1.5, 0.0)));
        assert!(close(q, Point3::new(0.5 + h, 1.5, 0.0)));
    }

    #[test]
    fn coincident_translates_the_second_point_with_its_curve() {
        // Point A of AB and point D of an independent BD: AB stays, BD is translated
        // rigidly so that D lands on A; both points remain.
        let mut s = sketch();
        let a = s.add_raw_point(A);
        let b = s.add_raw_point(B);
        let ab = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(crate::entity::SketchLine::new(A, B)),
            vec![a, b],
        );
        let b2 = s.add_raw_point(Point3::new(6.0, 2.0, 0.0));
        let d = s.add_raw_point(D);
        let bd = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(crate::entity::SketchLine::new(
                Point3::new(6.0, 2.0, 0.0),
                D,
            )),
            vec![b2, d],
        );
        let c = s.add_coincident(Some(a), Some(d)).expect("coincident");
        assert_eq!(
            c,
            GeometricConstraint::Coincident {
                first: a,
                second: d
            }
        );
        assert_eq!(curve_line_endpoints(&s, ab), (A, B));
        let shift = A - D;
        let (p, q) = curve_line_endpoints(&s, bd);
        assert!(close(p, Point3::new(6.0, 2.0, 0.0) + shift));
        assert!(close(q, A));
        let Some(SketchEntity::Point(dp)) = s.entity_by_id(d) else {
            panic!("point D")
        };
        assert!(close(dp.point, A));
        assert!(s.entity_by_id(a).is_some() && s.entity_by_id(d).is_some());
    }

    #[test]
    fn coincident_accepts_a_curve_as_the_entity() {
        // A point on a curve is a coincident constraint on that curve: the curve moves
        // rigidly until it passes through the point.
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        );
        let p = s.add_raw_point(Point3::new(2.0, 1.0, 0.0));
        let c = s.add_coincident(Some(p), Some(line)).expect("coincident");
        assert_eq!(c.entities(), vec![p, line]);
        assert_eq!(
            curve_line_endpoints(&s, line),
            (Point3::new(0.0, 1.0, 0.0), Point3::new(4.0, 1.0, 0.0))
        );
        // On a circle: the circle is translated through the point.
        let circle = push_circle(&mut s, 1.0);
        let q = s.add_raw_point(Point3::new(0.0, -3.0, 0.0));
        s.add_coincident(Some(q), Some(circle)).expect("on circle");
        let Some(SketchEntity::Curve(cc)) = s.entity_by_id(circle) else {
            panic!("circle")
        };
        let CurveGeometry::Circle(g) = cc.geometry() else {
            panic!("circle geometry")
        };
        assert!((g.center().distance_to(Point3::new(0.0, -3.0, 0.0)) - 1.0).abs() < 1e-9);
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

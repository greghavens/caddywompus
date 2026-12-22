//! The §11.2 `GeometricConstraints::add*` creators: each method constructs the constraint
//! record its public API counterpart creates, with the validation order that matches the
//! reference behaviour — every add* first rejects each null argument with code 3, in
//! parameter order — and the explicit kind gates §11.2 records (`addConcentric` rejects an
//! entity that is not a circle, arc, ellipse or elliptical arc; `addEqual` rejects mismatched
//! kinds; `addPerpendicular2` rejects an unsupported curve kind).
//!
//! Creating a constraint moves geometry to satisfy it before the constraint is stored
//! (§22.5): the first entity stays and the second one moves (`solve` module rules). A
//! constraint that conflicts with an existing constraint or driving dimension is rejected
//! with code 3 and the sketch, earlier accepted edits included, is left as it was.

use crate::constraints::GeometricConstraint;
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

/// The curve kinds `addEqual` equates by radius: circles and circular arcs only.
fn is_circular(kind: CurveKind) -> bool {
    matches!(kind, CurveKind::Circle | CurveKind::Arc)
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
    /// `GeometricConstraints::addCoincident(point, entity)` — the point is a sketch point
    /// and the entity a sketch point or curve of this sketch. Nulls are rejected first, in
    /// parameter order (code 3); a point argument that is not a point, or an entity that
    /// names nothing, fails the kind gate. Point-on-point coincidence keeps both points.
    pub fn add_coincident(
        &mut self,
        point: Option<EntityId>,
        entity: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let (a, b) = self.two_curve_args("point", "entity", point, entity)?;
        if !matches!(self.entity_by_id(a), Some(SketchEntity::Point(_))) {
            return Err(SketchError::InvalidGeometry("entity_not_a_point"));
        }
        if !matches!(
            self.entity_by_id(b),
            Some(SketchEntity::Point(_) | SketchEntity::Curve(_))
        ) {
            return Err(SketchError::InvalidGeometry("entity_not_a_curve"));
        }
        self.add_solved_constraint(GeometricConstraint::Coincident {
            first: a,
            second: b,
        })
    }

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
        self.add_solved_constraint(constraint)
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
        self.add_solved_constraint(constraint)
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
        self.add_solved_constraint(constraint)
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
        self.add_solved_constraint(constraint)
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
            || (is_circular(ka) && is_circular(kb));
        if !matching {
            return Err(SketchError::InvalidGeometry("kind_mismatch"));
        }
        let constraint = GeometricConstraint::Equal {
            first: a,
            second: b,
        };
        self.add_solved_constraint(constraint)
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
        self.add_solved_constraint(constraint)
    }

    /// `GeometricConstraints::addHorizontal(line)` — the line turns about its midpoint to
    /// run along the sketch X axis, keeping its length.
    pub fn add_horizontal(
        &mut self,
        line: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let line = self.one_line_arg(line)?;
        self.add_solved_constraint(GeometricConstraint::Horizontal { line })
    }

    /// `GeometricConstraints::addVertical(line)` — the line turns about its midpoint to run
    /// along the sketch Y axis, keeping its length.
    pub fn add_vertical(
        &mut self,
        line: Option<EntityId>,
    ) -> Result<GeometricConstraint, SketchError> {
        let line = self.one_line_arg(line)?;
        self.add_solved_constraint(GeometricConstraint::Vertical { line })
    }

    /// The single-line argument: null first (code 3), then the line gate.
    fn one_line_arg(&self, line: Option<EntityId>) -> Result<EntityId, SketchError> {
        let id = line.ok_or(SketchError::InvalidParameter("line"))?;
        if !matches!(self.curve_kind(id)?, CurveKind::Line) {
            return Err(SketchError::InvalidGeometry("not_a_line"));
        }
        Ok(id)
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
        assert!(matches!(
            s.add_perpendicular2(Some(circle), Some(line)),
            Err(SketchError::InvalidGeometry("not_a_line"))
        ));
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
        s.add_equal(Some(c1), Some(arc)).expect("circle-arc equal");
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
            (ellipse, c1),
            (c1, ellipse),
            (earc, arc),
            (arc, earc),
        ] {
            let err = s.add_equal(Some(x), Some(y)).unwrap_err();
            assert_eq!(err, SketchError::InvalidGeometry("kind_mismatch"));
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
    fn constraint_kind_gates_report_code_3_and_record_nothing() {
        // §11.2 records the kind gates as code-3 failures. Which member Fusion reports for
        // each is open; the code, the crate's key and the unchanged store are asserted.
        let mut s = sketch();
        let line = push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let circle = push_circle(&mut s, 1.0);
        let err = s.add_collinear(Some(line), Some(circle)).unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("not_a_line"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        let err = s.add_parallel(Some(line), Some(circle)).unwrap_err();
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert!(s.constraints().is_empty());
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

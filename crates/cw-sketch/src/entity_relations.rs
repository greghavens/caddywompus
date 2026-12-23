//! The relation members of `SketchEntity` and `SketchPoint` (§7.1, §7.3): the constraints and
//! dimensions attached to an entity, and the entities that use a point.
//!
//! `geometricConstraints` and `sketchDimensions` walk the sketch's constraints and dimensions
//! in the sketch's own order and keep those that contain the entity among their own
//! geometry; constraints and dimensions on a curve's points are not included. Both return a
//! list (possibly empty) captured at call time.
//!
//! `connectedEntities` lists the curves that use the point directly (as a start, end, centre
//! or other defining point), in creation order. Constraint relationships do not count. A
//! point no curve uses gives null rather than an empty list.
//!
//! `startSketchPoint`, `endSketchPoint` and `centerSketchPoint` read the sketch point at a
//! curve's start, end or centre; a curve with no point in that role is an internal failure.
//!
//! `detach` gives one curve its own copy of a shared point (§7.3): the same coincidence
//! removal as deleting a shared-point glyph, with the curve named by the caller.

use crate::entity::{CurveKind, EntityId, SketchEntity};
use crate::error::SketchError;
use crate::lists::{GeometricConstraintList, SketchDimensionList, SketchEntityList};
use crate::sketch::Sketch;

impl Sketch {
    /// §7.1 `SketchEntity.geometricConstraints`: the constraints that reference `entity`
    /// itself, in the sketch's constraint order. `None` when the entity is not in this
    /// sketch.
    #[must_use]
    pub fn entity_geometric_constraints(
        &self,
        entity: EntityId,
    ) -> Option<GeometricConstraintList> {
        self.entity_by_id(entity)?;
        Some(GeometricConstraintList::new(
            self.constraints()
                .iter()
                .filter(|c| c.entities().contains(&entity))
                .cloned()
                .collect(),
        ))
    }

    /// §7.1 `SketchEntity.sketchDimensions`: the dimensions that reference `entity` itself,
    /// in the sketch's dimension order. `None` when the entity is not in this sketch.
    #[must_use]
    pub fn entity_sketch_dimensions(&self, entity: EntityId) -> Option<SketchDimensionList> {
        self.entity_by_id(entity)?;
        Some(SketchDimensionList::new(
            self.dimensions()
                .iter()
                .filter(|d| d.kind.references(entity))
                .cloned()
                .collect(),
        ))
    }

    /// §7.3 `SketchPoint.connectedEntities`: the curves that use `point` directly, in
    /// creation order. `None` when `point` is not a point of this sketch or no curve uses
    /// it.
    #[must_use]
    pub fn connected_entities(&self, point: EntityId) -> Option<SketchEntityList> {
        if !matches!(self.entity_by_id(point), Some(SketchEntity::Point(_))) {
            return None;
        }
        let users: Vec<SketchEntity> = self
            .iter()
            .filter(|e| matches!(e, SketchEntity::Curve(c) if c.point_refs.contains(&point)))
            .cloned()
            .collect();
        if users.is_empty() {
            None
        } else {
            Some(SketchEntityList::new(users))
        }
    }
}

impl Sketch {
    /// The sketch point of `curve` at `position`, among the points the curve uses.
    fn curve_point_at(&self, curve: EntityId, position: cw_math::Point3) -> Option<EntityId> {
        let Some(SketchEntity::Curve(c)) = self.entity_by_id(curve) else {
            return None;
        };
        c.point_refs.iter().copied().find(|r| {
            matches!(self.entity_by_id(*r),
                Some(SketchEntity::Point(q)) if q.point.distance_to(position) <= cw_math::Tolerance::GLOBAL.equal_point)
        })
    }

    /// The sketch point at the start (`at_end` false) or end of `curve`'s parameter range.
    fn curve_end_point(&self, curve: EntityId, at_end: bool) -> Result<EntityId, SketchError> {
        let missing = || SketchError::InternalValidation("curve_role_point");
        let Some(SketchEntity::Curve(c)) = self.entity_by_id(curve) else {
            return Err(missing());
        };
        let shape = crate::trim::Shape::of(&c.curve).ok_or_else(missing)?;
        if shape.closed() && matches!(c.kind, CurveKind::Circle | CurveKind::Ellipse) {
            return Err(missing());
        }
        let (lo, hi) = shape.domain();
        let at = shape.point(if at_end { hi } else { lo });
        self.curve_point_at(curve, at).ok_or_else(missing)
    }

    /// `startSketchPoint` of a line, arc, elliptical arc, conic or spline: the sketch point
    /// at the start of the curve.
    ///
    /// # Errors
    /// Code 2 when `curve` is not a curve of this sketch or has no start point (a circle or
    /// an ellipse).
    pub fn start_sketch_point(&self, curve: EntityId) -> Result<EntityId, SketchError> {
        self.curve_end_point(curve, false)
    }

    /// `endSketchPoint`: the sketch point at the end of the curve; a closed spline ends
    /// where it starts.
    ///
    /// # Errors
    /// As [`Self::start_sketch_point`].
    pub fn end_sketch_point(&self, curve: EntityId) -> Result<EntityId, SketchError> {
        self.curve_end_point(curve, true)
    }

    /// `centerSketchPoint` of a circle, arc, ellipse or elliptical arc.
    ///
    /// # Errors
    /// Code 2 when `curve` is not a curve of this sketch or has no centre point.
    pub fn center_sketch_point(&self, curve: EntityId) -> Result<EntityId, SketchError> {
        let missing = || SketchError::InternalValidation("curve_role_point");
        let Some(SketchEntity::Curve(c)) = self.entity_by_id(curve) else {
            return Err(missing());
        };
        let centre = crate::solve::centre_of(&c.curve).ok_or_else(missing)?;
        self.curve_point_at(curve, centre).ok_or_else(missing)
    }

    /// §7.3 `SketchPoint.detach(curve)`: `curve` gets a new point at the shared point's
    /// position in the role (start, end or centre) that held `point`; the other curves keep
    /// `point`, and coincident constraints on `curve` go. Returns the new point.
    ///
    /// # Errors
    /// In order: `point` is not a point of this sketch (code 2); fewer than two curves use
    /// it (code 3); it is a projected point (code 3); `curve` is null (code 3); `curve` is
    /// not a sketch curve (code 2); `curve` does not use `point` as its start, end or (for a
    /// circle, arc, ellipse or elliptical arc) centre (code 3). Nothing changes on failure.
    pub fn detach(
        &mut self,
        point: EntityId,
        curve: Option<EntityId>,
    ) -> Result<EntityId, SketchError> {
        let Some(SketchEntity::Point(p)) = self.entity_by_id(point) else {
            return Err(SketchError::InternalValidation("detach_point"));
        };
        let (position, projected) = (p.point, p.is_projected);
        let users = self
            .iter()
            .filter(|e| matches!(e, SketchEntity::Curve(c) if c.point_refs.contains(&point)))
            .count();
        if users < 2 {
            return Err(SketchError::InvalidGeometry("point_not_shared"));
        }
        if projected {
            return Err(SketchError::InvalidGeometry("detach_projected_point"));
        }
        let curve = curve.ok_or(SketchError::InvalidGeometry("detach_curve"))?;
        let Some(SketchEntity::Curve(c)) = self.entity_by_id(curve) else {
            return Err(SketchError::InternalValidation("detach_not_a_curve"));
        };
        let (start, end) = self.curve_end_points(curve).unwrap_or((None, None));
        let centre = match c.kind {
            CurveKind::Circle | CurveKind::Arc | CurveKind::Ellipse | CurveKind::EllipticalArc => {
                crate::solve::centre_of(&c.curve).and_then(|centre| {
                    c.point_refs.iter().copied().find(|r| {
                        matches!(self.entity_by_id(*r),
                            Some(SketchEntity::Point(q)) if q.point.distance_to(centre) <= cw_math::Tolerance::GLOBAL.equal_point)
                    })
                })
            }
            _ => None,
        };
        if start != Some(point) && end != Some(point) && centre != Some(point) {
            return Err(SketchError::InvalidGeometry("curve_does_not_use_point"));
        }
        Ok(self.give_curve_own_point(point, position, curve))
    }
}

#[cfg(test)]
mod tests {
    use crate::entity::{EntityId, SketchEntity};
    use crate::sketch::{PointArg, Sketch, SketchPointHandle};
    use cw_math::{Matrix4, Point3};

    fn sketch() -> Sketch {
        Sketch::new("Relations", Matrix4::IDENTITY)
    }

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn line(s: &mut Sketch, a: PointArg, b: PointArg) -> EntityId {
        s.add_line_by_two_points(Some(a), Some(b)).expect("line")
    }

    fn end_point(s: &Sketch, curve: EntityId, index: usize) -> EntityId {
        match s.entity_by_id(curve) {
            Some(SketchEntity::Curve(c)) => c.point_refs()[index],
            _ => panic!("not a curve"),
        }
    }

    /// §22.3: a list read at count 0 stays at 0 after a horizontal constraint is added; a
    /// newly fetched list counts it; an index past the end is null.
    #[test]
    fn a_lines_constraint_list_is_captured_at_call_time() {
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(1.0, 1.0)),
            PointArg::Raw(p(5.0, 2.0)),
        );
        let before = s.entity_geometric_constraints(ab).expect("list");
        assert_eq!(before.count(), 0);
        s.add_horizontal(Some(ab)).expect("horizontal");
        assert_eq!(before.count(), 0);
        let after = s.entity_geometric_constraints(ab).expect("list");
        assert_eq!(after.count(), 1);
        assert!(after.item(7).is_none());
    }

    /// Only constraints on the entity itself are listed: a coincidence on the line's end
    /// point belongs to the point, not to the line.
    #[test]
    fn constraints_on_a_curves_points_are_not_the_curves() {
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(0.0, 0.0)),
            PointArg::Raw(p(4.0, 0.0)),
        );
        let cd = line(
            &mut s,
            PointArg::Raw(p(0.0, 1.0)),
            PointArg::Raw(p(4.0, 1.0)),
        );
        let b = end_point(&s, ab, 1);
        let c = end_point(&s, cd, 0);
        s.add_coincident(Some(c), Some(ab)).expect("point on line");
        s.add_parallel(Some(ab), Some(cd)).expect("parallel");
        assert_eq!(s.entity_geometric_constraints(ab).expect("list").count(), 2);
        assert_eq!(s.entity_geometric_constraints(cd).expect("list").count(), 1);
        assert_eq!(s.entity_geometric_constraints(c).expect("list").count(), 1);
        assert_eq!(s.entity_geometric_constraints(b).expect("list").count(), 0);
        assert!(s.entity_geometric_constraints(9_999).is_none());
    }

    /// Dimensions are listed for every entity they reference, in creation order.
    #[test]
    fn dimensions_are_listed_for_the_entities_they_reference() {
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(0.0, 0.0)),
            PointArg::Raw(p(4.0, 0.0)),
        );
        let a = end_point(&s, ab, 0);
        let b = end_point(&s, ab, 1);
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(p(8.0, 0.0))), 1.0)
            .expect("circle");
        let first = s
            .add_distance_dimension(
                a,
                b,
                crate::dimensions::DimensionOrientations::Aligned,
                p(2.0, 1.0),
                true,
            )
            .expect("distance");
        let second = s
            .add_diameter_dimension(circle, p(9.0, 2.0), true)
            .expect("diameter");
        let at_a = s.entity_sketch_dimensions(a).expect("list");
        assert_eq!(at_a.count(), 1);
        assert_eq!(at_a.item(0).expect("item").id(), first.id());
        let at_circle = s.entity_sketch_dimensions(circle).expect("list");
        assert_eq!(at_circle.count(), 1);
        assert_eq!(at_circle.item(0).expect("item").id(), second.id());
        assert_eq!(s.entity_sketch_dimensions(ab).expect("list").count(), 0);
    }

    /// The curves using a point, in creation order; a point no curve uses gives null.
    #[test]
    fn connected_entities_are_the_curves_using_the_point() {
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(1.0, 1.0)),
            PointArg::Raw(p(5.0, 1.0)),
        );
        let b = end_point(&s, ab, 1);
        let handle = SketchPointHandle::new(s.id(), b, p(5.0, 1.0));
        let bd = line(&mut s, PointArg::Handle(handle), PointArg::Raw(p(5.0, 4.0)));
        let connected = s.connected_entities(b).expect("two users");
        assert_eq!(connected.count(), 2);
        assert_eq!(connected.item(0).expect("item").id(), ab);
        assert_eq!(connected.item(1).expect("item").id(), bd);
        let a = end_point(&s, ab, 0);
        assert_eq!(s.connected_entities(a).expect("one user").count(), 1);
        let lone = s.add_raw_point(p(3.0, 3.0));
        assert!(s.connected_entities(lone).is_none());
        assert!(s.connected_entities(ab).is_none());
    }

    /// §22.4: detaching AB from the common point of AB and BD returns a new point at B; the
    /// two lines' ends now differ and the sketch has one more point. §22.3: detaching an
    /// unshared point fails with code 3.
    #[test]
    fn detach_gives_the_curve_its_own_point() {
        use crate::error::SketchErrorCode;
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(1.0, 1.0)),
            PointArg::Raw(p(5.0, 1.0)),
        );
        let b = end_point(&s, ab, 1);
        let handle = SketchPointHandle::new(s.id(), b, p(5.0, 1.0));
        let bd = line(&mut s, PointArg::Handle(handle), PointArg::Raw(p(5.0, 4.0)));
        let points = s.points().count();
        let fresh = s.detach(b, Some(ab)).expect("detached");
        assert_ne!(fresh, b);
        assert_eq!(s.points().count(), points + 1);
        assert_eq!(end_point(&s, ab, 1), fresh);
        assert_eq!(end_point(&s, bd, 0), b);
        match s.entity_by_id(fresh) {
            Some(SketchEntity::Point(q)) => assert_eq!(q.geometry(), p(5.0, 1.0)),
            _ => panic!("not a point"),
        }
        // Now B is used by BD alone.
        let err = s.detach(b, Some(bd)).expect_err("unshared");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let a = end_point(&s, ab, 0);
        assert_eq!(
            s.detach(a, Some(ab)).expect_err("unshared").code(),
            SketchErrorCode::BadApiCallError
        );
    }

    /// The failure order: a missing curve, an entity that is not a curve, and a curve that
    /// does not use the point; a circle detaches through its centre.
    #[test]
    fn detach_checks_the_curve() {
        use crate::error::SketchErrorCode;
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(0.0, 0.0)),
            PointArg::Raw(p(4.0, 0.0)),
        );
        let a = end_point(&s, ab, 0);
        let handle = SketchPointHandle::new(s.id(), a, p(0.0, 0.0));
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Handle(handle)), 1.0)
            .expect("circle");
        let other = line(
            &mut s,
            PointArg::Raw(p(0.0, 5.0)),
            PointArg::Raw(p(4.0, 5.0)),
        );
        let count = s.entity_count();
        assert_eq!(
            s.detach(a, None).expect_err("null").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            s.detach(a, Some(a)).expect_err("a point").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            s.detach(a, Some(other)).expect_err("unused").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(s.entity_count(), count);
        let fresh = s.detach(a, Some(circle)).expect("centre");
        assert_eq!(end_point(&s, circle, 0), fresh);
        assert_eq!(end_point(&s, ab, 0), a);
    }

    /// The role points of a line, an arc and a circle; a circle has no start point.
    #[test]
    fn role_points_of_curves() {
        use crate::error::SketchErrorCode;
        let mut s = sketch();
        let ab = line(
            &mut s,
            PointArg::Raw(p(1.0, 1.0)),
            PointArg::Raw(p(5.0, 2.0)),
        );
        assert_eq!(
            s.start_sketch_point(ab).expect("start"),
            end_point(&s, ab, 0)
        );
        assert_eq!(s.end_sketch_point(ab).expect("end"), end_point(&s, ab, 1));
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(p(0.0, 0.0))),
                Some(PointArg::Raw(p(2.0, 0.0))),
                std::f64::consts::FRAC_PI_2,
            )
            .expect("arc");
        let at = |s: &Sketch, id| match s.entity_by_id(id) {
            Some(SketchEntity::Point(q)) => q.geometry(),
            _ => panic!("not a point"),
        };
        let start = s.start_sketch_point(arc).expect("start");
        let end = s.end_sketch_point(arc).expect("end");
        let centre = s.center_sketch_point(arc).expect("centre");
        assert!(at(&s, start).distance_to(p(2.0, 0.0)) < 1e-9);
        assert!(at(&s, end).distance_to(p(0.0, 2.0)) < 1e-9);
        assert!(at(&s, centre).distance_to(p(0.0, 0.0)) < 1e-9);
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(p(9.0, 0.0))), 1.0)
            .expect("circle");
        assert!(
            at(&s, s.center_sketch_point(circle).expect("centre")).distance_to(p(9.0, 0.0)) < 1e-9
        );
        assert_eq!(
            s.start_sketch_point(circle).expect_err("none").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            s.center_sketch_point(ab).expect_err("none").code(),
            SketchErrorCode::InternalValidationError
        );
    }
}

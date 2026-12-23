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

use crate::entity::{EntityId, SketchEntity};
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
}

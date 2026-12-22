//! §6.3–6.5 helpers: the coordinate transforms and the projection/inclusion/intersection
//! helpers. The editing helpers (`move`/`copy`/`scale`, the bulk state setters and the
//! retired offset) follow in later commits of this lane.
//!
//! §6.4's `projectCutEdges`, `projectToSurface` and the BRep/construction-entity arms of
//! `intersectWithSketchPlane` need the B-Rep and construction-plane models, which are
//! outside this crate's scope; their absence is registered in `UNCERTAIN.md` (item 39).

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::Sketch;
use cw_math::{Point3, Tolerance};

/// One entity a projection batch will create: the shape and the link choice the working
/// assumption applies (item 35).
struct PlannedEntity {
    is_linked: bool,
    shape: PlannedShape,
}

enum PlannedShape {
    Point(Point3),
    Curve(CurveKind, CurveGeometry),
}

/// How a batch's geometry reaches the plan: `project2` flattens onto the sketch plane,
/// `include` copies in place.
#[derive(Clone, Copy, PartialEq)]
enum ProjectionMode {
    Flatten,
    InPlace,
}

impl Sketch {
    // ------------------------------------------------------------------
    // §6.3 Coordinate helpers
    // ------------------------------------------------------------------

    /// §6.3 `sketchToModelSpace(Point3D sketchCoordinate)`: a sketch-space point in model
    /// space. The crate's placement maps sketch space to model space (the same mapping as
    /// [`Sketch::world_point`]): a sketch placed 10 cm along model +X maps sketch (1, 0, 0)
    /// to model (11, 0, 0).
    #[must_use]
    pub fn sketch_to_model_space(&self, p: Point3) -> Point3 {
        self.placement().transform_point(p)
    }

    /// §6.3 `modelToSketchSpace(Point3D modelCoordinate)`: a model-space point in sketch
    /// space, through the placement's inverse. cw-math's `Matrix4::inverse` rejects a
    /// singular placement; the crate fails with [`SketchError::InvalidGeometry`] in that
    /// case. A placement built by [`Sketch::new`] is a frame, so this is a robustness path
    /// rather than a modelled Fusion failure.
    pub fn model_to_sketch_space(&self, p: Point3) -> Result<Point3, SketchError> {
        let inverse = self
            .placement()
            .inverse()
            .map_err(|_| SketchError::InvalidGeometry("sketch_placement_not_invertible"))?;
        Ok(inverse.transform_point(p))
    }

    // ------------------------------------------------------------------
    // §6.4 Projection, inclusion, intersection
    // ------------------------------------------------------------------

    /// §6.4 `project` (retired → `project2`): projects onto the sketch X-Y plane, the
    /// result always linked. The crate accepts the sketch-side inputs (§6.4 lists sketch
    /// curves and points; the BRep/construction-entity inputs are registered absent,
    /// item 39).
    pub fn project(&mut self, entities: &[EntityId]) -> Result<Vec<EntityId>, SketchError> {
        self.project2(entities, true)
    }

    /// §6.4 `project2(vector<Base> entities, bool isLinked)`: projects the sketch-side
    /// inputs onto the sketch X-Y plane. Points flatten to z = 0; lines project their two
    /// endpoints; every other curve variant must already be in the sketch plane (its
    /// `is2d` test) and is copied unchanged — §6.4 records no flattening behaviour for
    /// tilted splines/circles, and the crate's rejection is registered, item 37. The
    /// result flags follow the `is_linked` boolean — U-21 resolved (§22.1): both
    /// `isReference` and `isLinked` are false on project2 with linking disabled, and
    /// both carry the working assumption's linked flags when enabled (item 35).
    /// Validation is whole-batch and atomic: every entry is resolved and planned before
    /// any entity is created, so a bad entry leaves the sketch untouched. An empty input
    /// raises code 3 (§22.3: an empty project2 fails code 3; U-3 partial). The
    /// mixed-batch behaviour is U-22.
    pub fn project2(
        &mut self,
        entities: &[EntityId],
        is_linked: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidParameter("entities"));
        }
        let plan = self.plan_projection(entities, ProjectionMode::Flatten, is_linked)?;
        Ok(self.commit_projection(&plan))
    }

    /// §6.4 `include(Base entity)`: copies the sketch-side geometry into the sketch **in
    /// place, in 3D, without projecting** — every variant is copied unchanged, planar or
    /// not. The working assumption applies (`is_reference` and `is_projected` true —
    /// `isReference` is true for projected and included geometry, §7); an empty batch
    /// is unrecorded and the crate accepts it as empty. Item 35 registers the values.
    pub fn include(&mut self, entities: &[EntityId]) -> Result<Vec<EntityId>, SketchError> {
        let plan = self.plan_projection(entities, ProjectionMode::InPlace, true)?;
        Ok(self.commit_projection(&plan))
    }

    /// §6.4 `intersectWithSketchPlane(vector<Base> entities)`: creates the intersection
    /// geometry of the inputs with the sketch plane. The crate models the `SketchCurve`
    /// arm (the BRep and construction-entity arms are registered absent, item 39): a line
    /// not parallel to the plane contributes its plane crossing as a new linked point; a
    /// line parallel to the plane contributes nothing (an in-plane line lies in the
    /// plane — the crate records no new geometry for it; the choice is registered,
    /// item 38); every other curve kind is rejected (item 38). An empty result is
    /// legitimate (§6.4: an empty array is a valid result).
    pub fn intersect_with_sketch_plane(
        &mut self,
        entities: &[EntityId],
    ) -> Result<Vec<EntityId>, SketchError> {
        let mut crossings: Vec<Point3> = Vec::new();
        for &id in entities {
            let curve = match self.entity_by_id(id) {
                Some(SketchEntity::Curve(c)) => c,
                // §6.4 lists SketchCurve among the accepted inputs; the crate rejects
                // the other entity kinds (item 38's family).
                Some(_) => return Err(SketchError::InvalidGeometry("intersect_unsupported_curve")),
                None => return Err(SketchError::NotOnSketch("entities")),
            };
            let CurveGeometry::Line(l) = &curve.curve else {
                return Err(SketchError::InvalidGeometry("intersect_unsupported_curve"));
            };
            let direction = l.end() - l.start();
            if direction.z.abs() <= Tolerance::GLOBAL.equal_vector {
                // Parallel to the plane: an in-plane line lies in it (nothing recorded,
                // item 38); an off-plane parallel line never meets it.
                continue;
            }
            let t = -l.start().z / direction.z;
            let crossing = l.start() + direction * t;
            crossings.push(Point3::new(crossing.x, crossing.y, 0.0));
        }
        let mut ids = Vec::with_capacity(crossings.len());
        for point in crossings {
            let id = self.alloc();
            self.entities
                .push(SketchEntity::Point(crate::entity::SketchPoint {
                    id,
                    name: None,
                    point,
                    is_fixed: false,
                    // The working assumption's linked flags extend to the intersection
                    // geometry (item 35's family; unverified).
                    is_reference: true,
                    is_visible: true,
                    is_projected: true,
                }));
            ids.push(id);
        }
        Ok(ids)
    }

    /// Resolves and validates a projection batch into its plan. Whole-batch: the first
    /// bad entry fails before any entity is created.
    fn plan_projection(
        &self,
        entities: &[EntityId],
        mode: ProjectionMode,
        is_linked: bool,
    ) -> Result<Vec<PlannedEntity>, SketchError> {
        let mut plan = Vec::with_capacity(entities.len());
        for &id in entities {
            match self.entity_by_id(id) {
                None => return Err(SketchError::NotOnSketch("entities")),
                Some(SketchEntity::Point(p)) => {
                    let point = match mode {
                        ProjectionMode::Flatten => Point3::new(p.geometry().x, p.geometry().y, 0.0),
                        ProjectionMode::InPlace => p.geometry(),
                    };
                    plan.push(PlannedEntity {
                        is_linked,
                        shape: PlannedShape::Point(point),
                    });
                }
                Some(SketchEntity::Curve(c)) => {
                    let geometry = match mode {
                        ProjectionMode::InPlace => c.curve.clone(),
                        ProjectionMode::Flatten => match &c.curve {
                            CurveGeometry::Line(l) => CurveGeometry::Line(SketchLine::new(
                                Point3::new(l.start().x, l.start().y, 0.0),
                                Point3::new(l.end().x, l.end().y, 0.0),
                            )),
                            // Every other variant must already lie in the sketch plane;
                            // tilted geometry is rejected rather than approximated
                            // (item 37).
                            _ if c.is2d() => c.curve.clone(),
                            _ => {
                                return Err(SketchError::InvalidGeometry(
                                    "project_curve_not_in_plane",
                                ));
                            }
                        },
                    };
                    plan.push(PlannedEntity {
                        is_linked,
                        shape: PlannedShape::Curve(c.kind, geometry),
                    });
                }
                // §6.4 lists sketch curves and points among the sketch-side inputs; the
                // crate rejects the other kinds (whether Fusion accepts SketchText is
                // U-21, item 36).
                Some(SketchEntity::Text(_)) => {
                    return Err(SketchError::InvalidGeometry("project_unsupported_entity"));
                }
            }
        }
        Ok(plan)
    }

    /// Creates the planned entities: fresh visibility/name/point-reference state, the
    /// link choice's flags (item 35).
    fn commit_projection(&mut self, plan: &[PlannedEntity]) -> Vec<EntityId> {
        let mut ids = Vec::with_capacity(plan.len());
        for planned in plan {
            let id = self.alloc();
            match &planned.shape {
                PlannedShape::Point(point) => {
                    self.entities
                        .push(SketchEntity::Point(crate::entity::SketchPoint {
                            id,
                            name: None,
                            point: *point,
                            is_fixed: false,
                            is_reference: planned.is_linked,
                            is_visible: true,
                            is_projected: planned.is_linked,
                        }));
                }
                PlannedShape::Curve(kind, geometry) => {
                    let mut curve = SketchCurve::fresh(id, *kind, geometry.clone(), Vec::new());
                    curve.is_reference = planned.is_linked;
                    curve.is_projected = planned.is_linked;
                    self.entities.push(SketchEntity::Curve(curve));
                }
            }
            ids.push(id);
        }
        ids
    }
}

/// Test-only hook: stores a prepared curve directly (the projection tests need a
/// non-planar curve the validated creators would reject).
impl Sketch {
    #[cfg(test)]
    pub(crate) fn push_curve_for_test(&mut self, curve: SketchCurve) -> EntityId {
        let id = self.alloc();
        let mut stored = curve;
        stored.id = id;
        self.entities.push(SketchEntity::Curve(stored));
        id
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchPoint;
    use crate::error::SketchErrorCode;
    use crate::sketch::PointArg;
    use cw_geom::Circle3D;
    use cw_math::{Matrix4, Vector3};

    fn sketch_at(placement: Matrix4) -> Sketch {
        Sketch::new("s", placement)
    }

    fn add_line(s: &mut Sketch, start: Point3, end: Point3) -> EntityId {
        s.add_line_by_two_points(Some(PointArg::Raw(start)), Some(PointArg::Raw(end)))
            .expect("valid line")
    }

    fn add_point(s: &mut Sketch, p: Point3) -> EntityId {
        s.add_raw_point(p)
    }

    fn curve_of(s: &Sketch, id: EntityId) -> &SketchCurve {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c,
            _ => panic!("not a curve"),
        }
    }

    fn point_of(s: &Sketch, id: EntityId) -> &SketchPoint {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p,
            _ => panic!("not a point"),
        }
    }

    // §6.3 ------------------------------------------------------------------

    #[test]
    fn sketch_to_model_space_applies_a_translated_placement() {
        // A sketch placed 10 cm along model +X: sketch (1,0,0) is model (11,0,0).
        let s = sketch_at(Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)));
        let model = s.sketch_to_model_space(Point3::new(1.0, 0.0, 0.0));
        assert!(
            model.distance_to(Point3::new(11.0, 0.0, 0.0)) < 1e-12,
            "{model:?}"
        );
        let back = s.model_to_sketch_space(model).expect("invertible");
        assert!(back.distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
    }

    #[test]
    fn sketch_to_model_space_applies_a_rotated_placement() {
        // A sketch rotated a quarter turn about model Z and moved to (0,0,5): sketch X runs
        // along model Y, so sketch (2,0,0) is model (0,2,5) and sketch (0,1,0) is (−1,0,5).
        let rotation = Matrix4::from_rows([
            [0.0, -1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 5.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let s = sketch_at(rotation);
        let a = s.sketch_to_model_space(Point3::new(2.0, 0.0, 0.0));
        assert!(a.distance_to(Point3::new(0.0, 2.0, 5.0)) < 1e-12, "{a:?}");
        let b = s.sketch_to_model_space(Point3::new(0.0, 1.0, 0.0));
        assert!(b.distance_to(Point3::new(-1.0, 0.0, 5.0)) < 1e-12, "{b:?}");
        let back = s.model_to_sketch_space(a).expect("invertible");
        assert!(back.distance_to(Point3::new(2.0, 0.0, 0.0)) < 1e-12);
        // The world mapping agrees.
        assert_eq!(s.world_point(Point3::new(2.0, 0.0, 0.0)), a);
    }

    #[test]
    fn sketch_to_model_space_identity_is_identity() {
        let s = sketch_at(Matrix4::IDENTITY);
        let p = Point3::new(1.0, 2.0, 3.0);
        assert_eq!(s.sketch_to_model_space(p), p);
        assert_eq!(s.model_to_sketch_space(p).expect("identity invertible"), p);
    }

    // §6.4 project/project2/include ------------------------------------------

    #[test]
    fn project2_linked_line_keeps_planar_geometry_and_flags() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        );
        let ids = s.project2(&[line], true).expect("project");
        assert_eq!(ids.len(), 1);
        let copy = curve_of(&s, ids[0]);
        let CurveGeometry::Line(l) = &copy.curve else {
            panic!("expected a line");
        };
        assert_eq!(l.start(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(l.end(), Point3::new(2.0, 0.0, 0.0));
        assert!(copy.is_reference && copy.is_projected);
        assert!(copy.is_visible && !copy.is_fixed);
        assert!(copy.point_refs.is_empty());
        // The input is untouched.
        assert!(!curve_of(&s, line).is_reference);
    }

    #[test]
    fn project2_flattens_points_and_off_plane_line_endpoints() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(1.0, 2.0, 5.0));
        // A line the is2d test accepts (z within the curve tolerance) still flattens to
        // exact zero.
        let line = s
            .add_line_by_two_points(
                Some(PointArg::Raw(Point3::new(0.0, 0.0, 1e-7))),
                Some(PointArg::Raw(Point3::new(1.0, 0.0, 0.0))),
            )
            .expect("valid line");
        let ids = s.project2(&[p, line], true).expect("project");
        let copy_p = point_of(&s, ids[0]);
        assert_eq!(copy_p.geometry(), Point3::new(1.0, 2.0, 0.0));
        assert!(copy_p.is_reference && copy_p.is_projected);
        let CurveGeometry::Line(l) = &curve_of(&s, ids[1]).curve else {
            panic!("expected a line");
        };
        assert_eq!(l.start().z, 0.0);
        assert_eq!(l.end().z, 0.0);
    }

    #[test]
    fn project2_unlinked_results_are_independent() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let ids = s.project2(&[line], false).expect("project");
        let copy = curve_of(&s, ids[0]);
        // Item 35 (U-21): the crate's choice for isLinked = false.
        assert!(!copy.is_reference && !copy.is_projected);
    }

    #[test]
    fn project2_rejects_unknown_ids_atomically() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let count = s.entity_count();
        let err = s.project2(&[line, 999], true).unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("entities"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // Atomic: nothing was created.
        assert_eq!(s.entity_count(), count);
    }

    #[test]
    fn project2_empty_batch_raises_code_3() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let count = s.entity_count();
        let err = s.project2(&[], true).unwrap_err();
        // §22.3: an empty project2 fails code 3 (U-3 partial).
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), count);
    }

    #[test]
    fn project2_rejects_non_planar_curves() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        // A circle whose normal is tilted out of ±Z is not 2D.
        let normal = Vector3::new(1.0, 1.0, 0.0).normalized();
        let tilted = SketchCurve::fresh(
            0,
            CurveKind::Circle,
            CurveGeometry::Circle(
                Circle3D::create_by_center(Point3::ORIGIN, normal, 1.0).expect("valid circle"),
            ),
            Vec::new(),
        );
        assert!(!tilted.is2d());
        let id = s.push_curve_for_test(tilted);
        let count = s.entity_count();
        let err = s.project2(&[id], true).unwrap_err();
        assert_eq!(
            err,
            SketchError::InvalidGeometry("project_curve_not_in_plane")
        );
        // Atomic: nothing was added.
        assert_eq!(s.entity_count(), count);
    }

    #[test]
    fn include_copies_in_place_with_linked_flags() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(1.0, 2.0, 5.0));
        let ids = s.include(&[p]).expect("include");
        let copy = point_of(&s, ids[0]);
        // In place: the z survives (no flattening).
        assert_eq!(copy.geometry(), Point3::new(1.0, 2.0, 5.0));
        // Item 35 (U-21): the working assumption's flags.
        assert!(copy.is_reference && copy.is_projected);
    }

    #[test]
    fn project_is_project2_linked() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let ids = s.project(&[line]).expect("project");
        let copy = curve_of(&s, ids[0]);
        assert!(copy.is_reference && copy.is_projected);
    }

    // §6.4 intersectWithSketchPlane ------------------------------------------

    #[test]
    fn intersect_line_crossing_plane_creates_linked_point() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, -1.0),
            Point3::new(2.0, 0.0, 1.0),
        );
        let ids = s.intersect_with_sketch_plane(&[line]).expect("intersect");
        assert_eq!(ids.len(), 1);
        let p = point_of(&s, ids[0]);
        // The crossing of (0,0,-1)→(2,0,1) with z = 0 is (1,0,0).
        assert_eq!(p.geometry(), Point3::new(1.0, 0.0, 0.0));
        assert!(p.is_reference && p.is_projected);
    }

    #[test]
    fn intersect_parallel_lines_yield_nothing() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let in_plane = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let off_plane = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 2.0),
            Point3::new(1.0, 0.0, 2.0),
        );
        let ids = s
            .intersect_with_sketch_plane(&[in_plane, off_plane])
            .expect("intersect");
        // An empty result is legitimate (§6.4).
        assert!(ids.is_empty());
    }

    #[test]
    fn intersect_rejects_non_line_curves_and_empty_is_ok() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(Point3::ORIGIN)), 1.0)
            .expect("valid circle");
        let err = s.intersect_with_sketch_plane(&[circle]).unwrap_err();
        assert_eq!(
            err,
            SketchError::InvalidGeometry("intersect_unsupported_curve")
        );
        assert!(
            s.intersect_with_sketch_plane(&[])
                .expect("empty batch")
                .is_empty()
        );
    }

    #[test]
    fn intersect_unknown_id_is_not_on_sketch() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let err = s.intersect_with_sketch_plane(&[999]).unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("entities"));
    }

    // Ignored pins ------------------------------------------------------------

    #[ignore = "needs differential confirmation"]
    #[test]
    fn project2_multi_result_order_unconfirmed() {
        // U-22 (item 35): single-result-per-input order is recorded (§§22.1/22.4); the
        // order of multi-result inputs and the include/intersect flag values are not.
        // The crate returns one result per input, in input order.
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(3.0, 1.0, 0.0));
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let ids = s.project2(&[line, p], true).expect("project");
        assert_eq!(ids.len(), 2);
        assert!(matches!(curve_of(&s, ids[0]).curve, CurveGeometry::Line(_)));
        assert_eq!(point_of(&s, ids[1]).geometry(), Point3::new(3.0, 1.0, 0.0));
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn project_text_acceptance_unconfirmed() {
        // U-21 (item 36): §6.4 lists sketch curves and points; whether Fusion accepts a
        // SketchText input to project2/include is unrecorded. The crate rejects it, code 3,
        // creating nothing.
        let mut s = sketch_at(Matrix4::IDENTITY);
        let input =
            crate::text::SketchTextInput::create_input("t", 1.0, Point3::ORIGIN).expect("input");
        let text = s.add_text(input).expect("text");
        let count = s.entity_count();
        for err in [
            s.project2(&[text], true).unwrap_err(),
            s.include(&[text]).unwrap_err(),
        ] {
            assert_eq!(
                err,
                SketchError::InvalidGeometry("project_unsupported_entity")
            );
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert_eq!(s.entity_count(), count);
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn project_nonplanar_geometry_unconfirmed() {
        // Item 37: the crate rejects non-2D non-line curves in project2; Fusion may
        // project tilted circles/splines onto the plane (e.g. a tilted circle to an
        // ellipse) rather than failing. include copies the tilted circle unchanged.
        let mut s = sketch_at(Matrix4::IDENTITY);
        let normal = Vector3::new(0.0, 1.0, 1.0).normalized();
        let tilted = SketchCurve::fresh(
            0,
            CurveKind::Circle,
            CurveGeometry::Circle(
                Circle3D::create_by_center(Point3::ORIGIN, normal, 1.0).expect("valid circle"),
            ),
            Vec::new(),
        );
        let id = s.push_curve_for_test(tilted);
        assert_eq!(
            s.project2(&[id], true).unwrap_err(),
            SketchError::InvalidGeometry("project_curve_not_in_plane")
        );
        let ids = s.include(&[id]).expect("include");
        assert!(matches!(
            curve_of(&s, ids[0]).curve,
            CurveGeometry::Circle(c) if (c.normal() - normal).length() < 1e-12
        ));
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn intersect_in_plane_curve_unconfirmed() {
        // Item 38: an in-plane line contributes nothing; Fusion may contribute the curve
        // itself or its endpoints, and the non-line arms may behave differently.
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let count = s.entity_count();
        assert!(
            s.intersect_with_sketch_plane(&[line])
                .expect("intersect")
                .is_empty()
        );
        assert_eq!(s.entity_count(), count);
    }
}

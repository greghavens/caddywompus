//! The `Sketch` object: entity storage, creation methods with the exact validation order read
//! off the `*_raw` bodies, and the editing helpers (mirror, split, trim).

use cw_geom::{Arc3D, Circle3D, Line3D};
use cw_math::{Matrix4, Point3, Vector3};

use crate::collections::EntityCollection;
use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchPoint};
use crate::error::SketchError;

/// A sketch owned by a component. Entities are stored in creation order; the origin point is
/// always present as automatically added, invisible reference geometry (spec §5: `Sketches::add`
/// always projects the origin).
#[derive(Clone, Debug)]
pub struct Sketch {
    pub name: String,
    pub is_active: bool,
    /// The sketch placement in world space (sketch-local → world).
    pub placement: Matrix4,
    pub entities: EntityCollection,
    next_id: EntityId,
}

impl Sketch {
    /// A new empty sketch on the given placement, with the projected origin point.
    pub fn new(name: impl Into<String>, placement: Matrix4) -> Self {
        let mut s = Self {
            name: name.into(),
            is_active: false,
            placement,
            entities: EntityCollection::new(),
            next_id: 0,
        };
        // The origin point is always projected: invisible, reference, fixed.
        let origin = SketchPoint {
            id: s.next_id,
            name: Some("OriginPoint".into()),
            point: Point3::ORIGIN,
            is_fixed: true,
            is_reference: true,
            is_construction: false,
            is_visible: false,
            is_projected: true,
        };
        s.next_id += 1;
        s.entities.push(SketchEntity::Point(origin));
        s
    }

    fn alloc(&mut self) -> EntityId {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// Adds a sketch point with a properly allocated id (the crate's equivalent of
    /// `SketchPoints::add`).
    pub fn add_point(&mut self, point: Point3) -> EntityId {
        let id = self.alloc();
        self.entities.push(SketchEntity::Point(SketchPoint {
            id,
            name: None,
            point,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: true,
            is_projected: false,
        }));
        id
    }

    /// World → sketch space through the placement's inverse. A singular placement fails the
    /// ownership check for every point (the body's `getAcGePoint3D` validation path).
    fn to_sketch_space(&self, p: &Point3) -> Option<Point3> {
        self.placement
            .inverse()
            .ok()
            .map(|inv| inv.transform_point(*p))
    }

    /// Validate-and-convert one point argument, in the order the decompiled bodies do it:
    /// null check first (message `"Invalid parameter <name>"`, code 3), then the sketch
    /// ownership check (`"<name> is not on this sketch"`, code 3 — the body compares the
    /// point's owning sketch target against `this` sketch). The crate models ownership as
    /// "lies in the sketch plane": a world point whose sketch-space z is not within
    /// [`IS_2D_TOLERANCE`](crate::entity::IS_2D_TOLERANCE) does not belong to this sketch.
    fn checked_point(&self, name: &'static str, p: Option<Point3>) -> Result<Point3, SketchError> {
        let p = p.ok_or(SketchError::InvalidParameter(name))?;
        let local = self
            .to_sketch_space(&p)
            .ok_or(SketchError::NotOnSketch(name))?;
        if local.z.abs() > crate::entity::IS_2D_TOLERANCE {
            return Err(SketchError::NotOnSketch(name));
        }
        Ok(p)
    }

    fn push_curve(&mut self, kind: CurveKind, curve: CurveGeometry) -> EntityId {
        let id = self.alloc();
        self.entities.push(SketchEntity::Curve(SketchCurve {
            id,
            name: None,
            kind,
            curve,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: true,
            is_projected: false,
        }));
        id
    }

    /// `SketchLines::addByMidpoint(midPoint, secondPoint)` — verified body
    /// (`XLayerSketchLines.cpp:293-303`, function file 14 @ 105109): null checks on both points
    /// (`"Invalid parameter midPoint"` / `"Invalid parameter secondPoint"`, code 3), ownership
    /// checks on both (`"midPoint is not on this sketch"` / `"secondPoint is not on this
    /// sketch"`, code 3), then the request is built from `midPoint` with direction
    /// `secondPoint − midPoint` (the body computes `acSecondPoint − acMidPoint` as the
    /// direction components). Fusion centres the created line on the midpoint.
    pub fn add_line_by_midpoint(
        &mut self,
        mid_point: Option<Point3>,
        second_point: Option<Point3>,
    ) -> Result<EntityId, SketchError> {
        let mid = self.checked_point("midPoint", mid_point)?;
        let second = self.checked_point("secondPoint", second_point)?;
        let direction = second - mid;
        let half = direction * 0.5;
        let line = Line3D::create(mid - half, mid + half)
            .map_err(|_| SketchError::InvalidGeometry("addByMidpoint line"))?;
        Ok(self.push_curve(CurveKind::Line, CurveGeometry::Line(line)))
    }

    /// `SketchLines::addByTwoPoints(startPoint, endPoint)`: same validation order, line from
    /// start to end.
    pub fn add_line_by_two_points(
        &mut self,
        start_point: Option<Point3>,
        end_point: Option<Point3>,
    ) -> Result<EntityId, SketchError> {
        let start = self.checked_point("startPoint", start_point)?;
        let end = self.checked_point("endPoint", end_point)?;
        let line =
            Line3D::create(start, end).map_err(|_| SketchError::InvalidGeometry("add line"))?;
        Ok(self.push_curve(CurveKind::Line, CurveGeometry::Line(line)))
    }

    /// `SketchCircles::create(centerPoint, normal, radius)`: centre null → code 3; normal null →
    /// code 3; radius ≤ 0 or non-finite → code 3 (`"invalid argument radius"`); zero-length
    /// normal → code 3 (`"invalid argument normal"`).
    pub fn add_circle(
        &mut self,
        center: Option<Point3>,
        normal: Option<Vector3>,
        radius: f64,
    ) -> Result<EntityId, SketchError> {
        let center = self.checked_point("centerPoint", center)?;
        let normal = normal.ok_or(SketchError::InvalidParameter("normal"))?;
        if radius <= 0.0 || !radius.is_finite() {
            return Err(SketchError::InvalidArgument("radius"));
        }
        if normal.length_squared() <= f64::EPSILON {
            return Err(SketchError::InvalidArgument("normal"));
        }
        let circle = Circle3D::create_by_center(center, normal, radius)
            .map_err(|_| SketchError::InvalidGeometry("circle"))?;
        Ok(self.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle)))
    }

    /// `SketchArcs::create(center, normal, referenceVector, radius, startAngle, endAngle)`:
    /// the crate exposes the direction-only overload (reference vector derived from the normal
    /// via the sketch plane), angles in radians. Validations mirror the circle creator plus
    /// finite angles.
    pub fn add_arc(
        &mut self,
        center: Option<Point3>,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        counterclockwise: bool,
    ) -> Result<EntityId, SketchError> {
        let center = self.checked_point("centerPoint", center)?;
        if radius <= 0.0 || !radius.is_finite() {
            return Err(SketchError::InvalidArgument("radius"));
        }
        if !start_angle.is_finite() || !end_angle.is_finite() {
            return Err(SketchError::InvalidArgument("angle"));
        }
        let normal = if counterclockwise {
            Vector3::Z
        } else {
            Vector3::Z * -1.0
        };
        // Reference vector: the sketch plane's X axis (any vector perpendicular to the normal
        // would do; the plane's own X axis keeps arcs consistent with the sketch frame).
        let reference = Vector3::X;
        let arc =
            Arc3D::create_by_center(center, normal, reference, radius, start_angle, end_angle)
                .map_err(|_| SketchError::InvalidGeometry("arc"))?;
        Ok(self.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc)))
    }

    /// `Sketch::mirror(entities, mirrorLine, mirrorPlane)` — spec §6.6. The body
    /// (function file 14 @ 28440) builds a `MirrorSketchRequest` over an `ObjectCollection` of
    /// the input entities and returns the mirrored copies; on failure the vector return is
    /// **empty** (spec §2.4). Output order equals input order.
    pub fn mirror(
        &mut self,
        indices: &[usize],
        _mirror_line: Option<EntityId>,
    ) -> Result<Vec<EntityId>, SketchError> {
        // Resolve every input first: any bad index fails the whole operation (no partial
        // mirror — the request is built from the full collection).
        let mut sources = Vec::with_capacity(indices.len());
        for &i in indices {
            sources.push(self.entities.item(i)?.clone());
        }
        let mut out = Vec::with_capacity(sources.len());
        for src in sources {
            if let Some(mut m) = mirror_entity(&src) {
                let id = self.alloc();
                m.set_id(id);
                out.push(id);
                self.entities.push(m);
            }
        }
        Ok(out)
    }

    /// `Sketch::split(entity, splitPoints)`: splits curves at the given points. Points that do
    /// not lie on the entity are skipped; an empty result array means nothing was split
    /// (spec §2.4: array returns are empty on failure).
    pub fn split(
        &mut self,
        entity_index: usize,
        split_point_ids: &[EntityId],
    ) -> Result<Vec<EntityId>, SketchError> {
        let target = self.entities.item(entity_index)?.clone();
        let points: Vec<Point3> = split_point_ids
            .iter()
            .filter_map(|id| self.entity_point(*id))
            .collect();
        match &target {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(line) => {
                    let (start, end) = line.get_data();
                    let dir = end - start;
                    let dd = dir.length_squared();
                    if dd <= f64::EPSILON {
                        return Ok(vec![]);
                    }
                    let mut ts: Vec<f64> = points
                        .iter()
                        .map(|p| (*p - start).dot(dir) / dd)
                        .filter(|t| (0.0..=1.0).contains(t))
                        .collect();
                    ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    ts.dedup_by(|a, b| (*a - *b).abs() <= f64::EPSILON);
                    if ts.is_empty() {
                        return Ok(vec![]);
                    }
                    let mut ids = Vec::new();
                    let mut prev = 0.0;
                    for &t in &ts {
                        if t <= prev {
                            continue;
                        }
                        let seg = Line3D::create(start + dir * prev, start + dir * t)
                            .map_err(|_| SketchError::InvalidGeometry("split"))?;
                        let id = self.alloc();
                        ids.push(id);
                        self.entities.push(line_curve(id, seg));
                        prev = t;
                    }
                    if prev < 1.0 {
                        let seg = Line3D::create(start + dir * prev, end)
                            .map_err(|_| SketchError::InvalidGeometry("split"))?;
                        let id = self.alloc();
                        ids.push(id);
                        self.entities.push(line_curve(id, seg));
                    }
                    Ok(ids)
                }
                _ => Ok(vec![]), // UNCERTAIN: arc/circle/spline split semantics.
            },
            _ => Ok(vec![]),
        }
    }

    /// `Sketch::trim(entity, trimPoints)`: keeps the sub-curve between the first and last
    /// trim point that lie on the entity; fewer than two usable points → empty result.
    pub fn trim(
        &mut self,
        entity_index: usize,
        trim_point_ids: &[EntityId],
    ) -> Result<Vec<EntityId>, SketchError> {
        let target = self.entities.item(entity_index)?.clone();
        let points: Vec<Point3> = trim_point_ids
            .iter()
            .filter_map(|id| self.entity_point(*id))
            .collect();
        if points.len() < 2 {
            return Ok(vec![]);
        }
        match &target {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(line) => {
                    let (start, end) = line.get_data();
                    let dir = end - start;
                    let dd = dir.length_squared();
                    if dd <= f64::EPSILON {
                        return Ok(vec![]);
                    }
                    let mut ts: Vec<f64> = points
                        .iter()
                        .map(|p| (*p - start).dot(dir) / dd)
                        .filter(|t| (0.0..=1.0).contains(t))
                        .collect();
                    if ts.len() < 2 {
                        return Ok(vec![]);
                    }
                    ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    let seg = Line3D::create(start + dir * ts[0], start + dir * ts[ts.len() - 1])
                        .map_err(|_| SketchError::InvalidGeometry("trim"))?;
                    let id = self.alloc();
                    self.entities.push(line_curve(id, seg));
                    Ok(vec![id])
                }
                _ => Ok(vec![]),
            },
            _ => Ok(vec![]),
        }
    }

    fn entity_point(&self, id: EntityId) -> Option<Point3> {
        self.entities.iter().find_map(|e| match e {
            SketchEntity::Point(p) if p.id == id => Some(p.point),
            _ => None,
        })
    }
}

fn line_curve(id: EntityId, line: Line3D) -> SketchEntity {
    SketchEntity::Curve(SketchCurve {
        id,
        name: None,
        kind: CurveKind::Line,
        curve: CurveGeometry::Line(line),
        is_fixed: false,
        is_reference: false,
        is_construction: false,
        is_visible: true,
        is_projected: false,
    })
}

/// Mirror one entity about the sketch X axis (the default mirror when no line is given).
/// UNCERTAIN: mirror-line handling from the request body is registered in the UNCERTAIN
/// register; text mirroring is not modelled (returns `None`).
fn mirror_entity(e: &SketchEntity) -> Option<SketchEntity> {
    let mirror_v = |p: Point3| Point3::new(p.x, -p.y, p.z);
    match e.clone() {
        SketchEntity::Point(mut p) => {
            p.point = mirror_v(p.point);
            p.id = 0;
            Some(SketchEntity::Point(p))
        }
        SketchEntity::Curve(mut c) => {
            c.curve = match c.curve {
                CurveGeometry::Line(l) => {
                    let (s, e2) = l.get_data();
                    CurveGeometry::Line(Line3D::create(mirror_v(s), mirror_v(e2)).ok()?)
                }
                other => other,
            };
            c.id = 0;
            Some(SketchEntity::Curve(c))
        }
        SketchEntity::Text(_) => None, // Text mirroring UNCERTAIN.
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sketch() -> Sketch {
        Sketch::new("Sketch1", Matrix4::IDENTITY)
    }

    fn pt(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    #[test]
    fn new_sketch_has_projected_origin() {
        let s = sketch();
        assert_eq!(s.entities.count(), 1);
        let e = s.entities.item(0).unwrap();
        match e {
            SketchEntity::Point(p) => {
                assert!(!p.is_visible);
                assert!(p.is_reference);
                assert!(p.is_fixed);
                assert!(p.is_projected);
            }
            _ => panic!("origin must be a point"),
        }
    }

    #[test]
    fn add_line_by_midpoint_validation_order() {
        let mut s = sketch();
        // Null midPoint first.
        assert_eq!(
            s.add_line_by_midpoint(None, Some(pt(1.0, 0.0)))
                .unwrap_err(),
            SketchError::InvalidParameter("midPoint")
        );
        // Null secondPoint second.
        assert_eq!(
            s.add_line_by_midpoint(Some(Point3::ORIGIN), None)
                .unwrap_err(),
            SketchError::InvalidParameter("secondPoint")
        );
        // Off-plane point fails the ownership check (z = 1 is outside the sketch plane).
        assert_eq!(
            s.add_line_by_midpoint(
                Some(Point3::new(0.0, 0.0, 1.0)),
                Some(Point3::new(1.0, 0.0, 1.0))
            )
            .unwrap_err(),
            SketchError::NotOnSketch("midPoint")
        );
        // An in-plane midPoint with an off-plane second point fails the second check.
        assert_eq!(
            s.add_line_by_midpoint(Some(pt(0.0, 0.0)), Some(Point3::new(10.0, 10.0, 1.0)))
                .unwrap_err(),
            SketchError::NotOnSketch("secondPoint")
        );
    }

    #[test]
    fn add_line_by_midpoint_centres_on_midpoint() {
        let mut s = sketch();
        let id = s
            .add_line_by_midpoint(Some(pt(1.0, 0.0)), Some(pt(3.0, 0.0)))
            .unwrap();
        let e = s.entities.item(id).unwrap();
        match e {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(l) => {
                    let (st, en) = l.get_data();
                    assert!((st.x - 0.0).abs() < 1e-12);
                    assert!((en.x - 2.0).abs() < 1e-12);
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
    }

    #[test]
    fn circle_radius_and_normal_validation() {
        let mut s = sketch();
        let c = Point3::ORIGIN;
        assert_eq!(
            s.add_circle(Some(c), Some(Vector3::Z), 0.0).unwrap_err(),
            SketchError::InvalidArgument("radius")
        );
        assert_eq!(
            s.add_circle(Some(c), Some(Vector3::Z), -1.0).unwrap_err(),
            SketchError::InvalidArgument("radius")
        );
        assert_eq!(
            s.add_circle(Some(c), Some(Vector3::ZERO), 1.0).unwrap_err(),
            SketchError::InvalidArgument("normal")
        );
        assert!(s.add_circle(Some(c), Some(Vector3::Z), 2.0).is_ok());
    }

    #[test]
    fn mirror_returns_input_order_and_copies() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(pt(0.0, 1.0)), Some(pt(1.0, 1.0)))
            .unwrap();
        let b = s
            .add_line_by_two_points(Some(pt(0.0, 2.0)), Some(pt(1.0, 2.0)))
            .unwrap();
        let out = s.mirror(&[a, b], None).unwrap();
        assert_eq!(out.len(), 2);
        // Mirrored copies exist and have negated y.
        let first = s.entities.item(out[0]).unwrap();
        match first {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(l) => {
                    let (st, _) = l.get_data();
                    assert!((st.y + 1.0).abs() < 1e-12);
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
    }

    #[test]
    fn split_line_at_points() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(pt(0.0, 0.0)), Some(pt(4.0, 0.0)))
            .unwrap();
        let mid_point_id = s.add_point(pt(2.0, 0.0));
        let parts = s.split(line, &[mid_point_id]).unwrap();
        assert_eq!(parts.len(), 2);
    }

    #[test]
    fn trim_keeps_middle_segment() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(pt(0.0, 0.0)), Some(pt(10.0, 0.0)))
            .unwrap();
        let p1 = s.add_point(pt(2.0, 0.0));
        let p2 = s.add_point(pt(8.0, 0.0));
        let out = s.trim(line, &[p1, p2]).unwrap();
        assert_eq!(out.len(), 1);
        match s.entities.item(out[0]).unwrap() {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(l) => {
                    let (st, en) = l.get_data();
                    assert!((st.x - 2.0).abs() < 1e-12);
                    assert!((en.x - 8.0).abs() < 1e-12);
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
    }
}

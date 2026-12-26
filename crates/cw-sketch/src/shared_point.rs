//! §19 SharedPointCoincident — the selection-only pseudo-constraint.
//!
//! SharedPointCoincident is a pseudo-constraint that appears only in UI selections:
//! its glyph is shown where two curves *share* one SketchPoint, which is topological
//! sharing rather than a real CoincidentConstraint. It is never returned by
//! [`GeometricConstraints`](crate::collections::GeometricConstraints) — the crate's
//! type separation settles that ([`GeometricConstraint`](crate::constraints::GeometricConstraint)
//! is a closed enum of real constraints; this object is a separate selection-only type).
//! The API class derives from the API base object and has no proxy members (the §3 table:
//! SharedPointCoincident has none of the three).
//!
//! # The glyphs and their delete
//!
//! The public API has no delete for the glyph; deleting it is a UI action, which
//! [`Sketch::delete_shared_point_glyph`] models. [`Sketch::shared_point_glyphs`] lists the
//! glyphs of a point the way the UI shows them: for a point used by N ≥ 2 curves, N − 1
//! glyphs, each pairing the first curve that took the point (`curveOne`) with one of the
//! others (`curveTwo`), in the order the curves took it. Deleting a glyph detaches
//! `curveOne` only: it takes a new point at the same position in the slot that held the
//! shared point (an end, or the centre of an arc), loses its coincident constraints, and
//! every other curve keeps the original point.

use crate::constraints::GeometricConstraint;
use crate::entity::{EntityId, SketchCurve, SketchEntity, SketchPoint};
use crate::error::SketchError;
use crate::sketch::Sketch;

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

impl Sketch {
    /// The shared-point glyphs of the point `point`: with N ≥ 2 curves using it, N − 1
    /// glyphs `(point, first user, other user)`, one per other user in the order the
    /// curves took the point. Empty for a point used by fewer than two curves or an id
    /// that is not a point of this sketch.
    #[must_use]
    pub fn shared_point_glyphs(&self, point: EntityId) -> Vec<SharedPointCoincident> {
        let Some(SketchEntity::Point(p)) = self.entity_by_id(point) else {
            return Vec::new();
        };
        let users: Vec<&SketchCurve> = self
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Curve(c) if c.point_refs.contains(&point) => Some(c),
                _ => None,
            })
            .collect();
        let Some((anchor, others)) = users.split_first() else {
            return Vec::new();
        };
        others
            .iter()
            .map(|other| SharedPointCoincident::new(p.clone(), (*anchor).clone(), (*other).clone()))
            .collect()
    }

    /// Delete a shared-point glyph (the UI action): `curveOne` takes a new visible point
    /// at the shared point's position in the slot that held it and loses the coincident
    /// constraints on it; `curveTwo` and every other curve keep the original point.
    /// Returns the new point.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidGeometry`] `"shared_point_glyph_stale"` when the
    /// glyph's point is no longer a point of this sketch shared by both of its curves;
    /// nothing changes.
    pub fn delete_shared_point_glyph(
        &mut self,
        glyph: &SharedPointCoincident,
    ) -> Result<EntityId, SketchError> {
        let stale = || SketchError::InvalidGeometry("shared_point_glyph_stale");
        let point = glyph.point().id();
        let Some(SketchEntity::Point(p)) = self.entity_by_id(point) else {
            return Err(stale());
        };
        let position = p.point;
        let (one, two) = (glyph.curve_one().id(), glyph.curve_two().id());
        let shares = |id: EntityId| matches!(self.entity_by_id(id), Some(SketchEntity::Curve(c)) if c.point_refs.contains(&point));
        if one == two || !shares(one) || !shares(two) {
            return Err(stale());
        }
        self.entity_index(one).ok_or_else(stale)?;
        Ok(self.give_curve_own_point(point, position, one))
    }

    /// The coincidence removal behind a deleted shared-point glyph and `SketchPoint.detach`:
    /// `curve` takes a new visible point at `position` in every slot that held `point` and
    /// loses the coincident constraints on it; every other curve keeps `point`. Returns
    /// the new point.
    pub(crate) fn give_curve_own_point(
        &mut self,
        point: EntityId,
        position: cw_math::Point3,
        curve: EntityId,
    ) -> EntityId {
        let fresh = self.add_raw_point(position);
        if let Some(index) = self.entity_index(curve)
            && let SketchEntity::Curve(c) = &mut self.entities[index]
        {
            for slot in &mut c.point_refs {
                if *slot == point {
                    *slot = fresh;
                }
            }
        }
        self.constraints.retain(|g| {
            !matches!(g, GeometricConstraint::Coincident { first, second } if *first == curve || *second == curve)
        });
        fresh
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchLine};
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

    /// A point taken by three lines A, B, C in that order shows the glyphs (A, B) and
    /// (A, C); deleting (A, C) gives A a fresh point and leaves B and C on the original.
    #[test]
    fn deleting_a_glyph_detaches_the_first_curve() {
        use crate::sketch::PointArg;
        let mut s = sketch();
        let shared = Point3::new(1.0, 1.0, 0.0);
        let point_id = s.add_raw_point(shared);
        let handle = crate::sketch::SketchPointHandle::new(s.id(), point_id, shared);
        let mut lines = Vec::new();
        for end in [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(3.0, 2.0, 0.0),
            Point3::new(2.0, 4.0, 0.0),
        ] {
            lines.push(
                s.add_line_by_two_points(Some(PointArg::Handle(handle)), Some(PointArg::Raw(end)))
                    .expect("line"),
            );
        }
        let (a, b, c) = (lines[0], lines[1], lines[2]);
        let glyphs = s.shared_point_glyphs(point_id);
        let shape: Vec<(EntityId, EntityId, EntityId)> = glyphs
            .iter()
            .map(|g| (g.point().id(), g.curve_one().id(), g.curve_two().id()))
            .collect();
        assert_eq!(shape, vec![(point_id, a, b), (point_id, a, c)]);
        s.constraints.push(GeometricConstraint::Coincident {
            first: point_id,
            second: a,
        });
        let fresh = s.delete_shared_point_glyph(&glyphs[1]).expect("delete");
        assert_ne!(fresh, point_id);
        let refs = |s: &crate::sketch::Sketch, id: EntityId| match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.point_refs().to_vec(),
            _ => panic!("curve"),
        };
        assert!(refs(&s, a).contains(&fresh));
        assert!(!refs(&s, a).contains(&point_id));
        assert!(refs(&s, b).contains(&point_id));
        assert!(refs(&s, c).contains(&point_id));
        match s.entity_by_id(fresh) {
            Some(SketchEntity::Point(p)) => {
                assert_eq!(p.point, shared);
                assert!(p.is_visible);
            }
            _ => panic!("point"),
        }
        assert!(s.constraints.is_empty());
        // B and C still share the point: one glyph (B, C) remains.
        let left: Vec<(EntityId, EntityId)> = s
            .shared_point_glyphs(point_id)
            .iter()
            .map(|g| (g.curve_one().id(), g.curve_two().id()))
            .collect();
        assert_eq!(left, vec![(b, c)]);
        // The old glyph no longer applies.
        assert_eq!(
            s.delete_shared_point_glyph(&glyphs[0]).unwrap_err(),
            SketchError::InvalidGeometry("shared_point_glyph_stale")
        );
    }

    /// Two arcs sharing a centre: deleting the glyph gives the first arc a new centre.
    #[test]
    fn deleting_a_centre_glyph_gives_a_new_centre() {
        use cw_geom::Arc3D;
        let mut s = sketch();
        let centre = Point3::new(2.0, 2.0, 0.0);
        let centre_id = s.add_raw_point(centre);
        let arc = |r: f64| {
            CurveGeometry::Arc(
                Arc3D::create_proper(
                    centre,
                    cw_math::Vector3::Z,
                    cw_math::Vector3::X,
                    r,
                    0.0,
                    1.0,
                )
                .expect("arc"),
            )
        };
        let one = s.push_curve(CurveKind::Arc, arc(1.0), vec![centre_id]);
        let two = s.push_curve(CurveKind::Arc, arc(2.0), vec![centre_id]);
        let glyphs = s.shared_point_glyphs(centre_id);
        assert_eq!(glyphs.len(), 1);
        let fresh = s.delete_shared_point_glyph(&glyphs[0]).expect("delete");
        let refs = |id: EntityId| match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.point_refs().to_vec(),
            _ => panic!("curve"),
        };
        assert_eq!(refs(one), vec![fresh]);
        assert_eq!(refs(two), vec![centre_id]);
    }
}

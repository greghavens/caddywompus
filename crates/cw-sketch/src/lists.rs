//! §18 read-only result containers: the five `*List` types share one behaviour, modelled
//! here by one generic type. `count` is the number of members; `item(i)` returns the member
//! when `i` is below the count, and null otherwise **without recording an error** (the
//! typed collections of §2.5 record `BadIndex` instead).
//!
//! Membership is captured at query time: a saved list
//! keeps its count while a freshly requested list reflects later changes — §22.7's
//! constraint-list fixture reads zero from a list obtained before the constraint was
//! added, one from a new query.
//!
//! The five §18 producers (entity constraints, entity dimensions, fitted spline points,
//! rectangle and polygon lines, point connections) all produce their members before
//! returning, so when a list is populated is not observable for them; the crate fills
//! eagerly at construction, which is equivalent for all five.
//!
//! # Validity
//!
//! The lists hold their members as they were at query time, and a member deleted after the
//! query reads as invalid: [`ObjectList::is_valid`] answers whether item `i` still exists in
//! the sketch (§22.7: after deleting a member the count is still four, item 0 is invalid
//! and item 3 is still a valid line).
//!
//! # Divergences
//!
//! - **`SketchLineList`'s item type.** The crate has no per-kind curve class (§2.5's
//!   typed curve collections all yield `SketchCurve` filtered by kind), so
//!   `SketchLineList` holds the sketch's Line-kind curves as `SketchCurve`.
//! - **SketchLineList's producers.** The crate's rectangle and polygon creators return the
//!   created lines' ids; tests build the snapshot from the line collection directly — the
//!   snapshot semantics are producer-independent.

use crate::constraints::GeometricConstraint;
use crate::dimensions::SketchDimension;
use crate::entity::{SketchCurve, SketchEntity, SketchPoint};
use crate::sketch::Sketch;

/// A member of a [`ObjectList`]: whether the object it was taken from still exists.
pub trait ListMember {
    /// The object is still part of `sketch`.
    fn is_valid_in(&self, sketch: &Sketch) -> bool;
}

impl ListMember for SketchEntity {
    fn is_valid_in(&self, sketch: &Sketch) -> bool {
        sketch.entity_by_id(self.id()).is_some()
    }
}

impl ListMember for SketchPoint {
    fn is_valid_in(&self, sketch: &Sketch) -> bool {
        matches!(sketch.entity_by_id(self.id), Some(SketchEntity::Point(_)))
    }
}

impl ListMember for SketchCurve {
    fn is_valid_in(&self, sketch: &Sketch) -> bool {
        matches!(sketch.entity_by_id(self.id), Some(SketchEntity::Curve(_)))
    }
}

impl ListMember for SketchDimension {
    fn is_valid_in(&self, sketch: &Sketch) -> bool {
        sketch.dimensions().iter().any(|d| d.id == self.id)
    }
}

impl ListMember for GeometricConstraint {
    fn is_valid_in(&self, sketch: &Sketch) -> bool {
        sketch.constraints().contains(self)
    }
}

/// The shared §18 list behaviour: a snapshot list whose membership
/// and order are frozen at construction. `count` is the stored length; `item(index)`
/// is `None` out of range **without recording an error** — the opposite of the typed
/// collections' `BadIndex`.
#[derive(Clone, Debug)]
pub struct ObjectList<T> {
    items: Vec<T>,
}

impl<T> ObjectList<T> {
    /// A snapshot of `items`: membership and order are captured at construction and
    /// preserved no matter what happens to the source afterwards.
    #[must_use]
    pub fn new(items: Vec<T>) -> Self {
        Self { items }
    }

    /// §18's `count`: the stored vector's length.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// §18's `item(index)`: the stored item when the index is below the length, `None`
    /// otherwise — null without recording an error (the typed collections record
    /// [`BadIndex`](crate::error::SketchError::BadIndex) for the same index).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&T> {
        self.items.get(index)
    }

    /// §18's C++ iteration sugar: iteration stops at `count` and never triggers an
    /// error (the same mapping Python's iteration and `len()` use).
    pub fn iter(&self) -> std::slice::Iter<'_, T> {
        self.items.iter()
    }
}

impl<T: ListMember> ObjectList<T> {
    /// Whether item `index` is still valid: `false` once its object has been deleted from
    /// `sketch`, and for an index at or past the count.
    #[must_use]
    pub fn is_valid(&self, index: usize, sketch: &Sketch) -> bool {
        self.items.get(index).is_some_and(|m| m.is_valid_in(sketch))
    }
}

// §18's five list types, all instances of the one generic list:
//
// `SketchEntityList` holds [`SketchEntity`]s; `SketchPointList` holds
// [`SketchPoint`]s; `SketchLineList` holds the Line-kind curves as
// [`SketchCurve`]s (see the module docs); `SketchDimensionList` holds
// [`SketchDimension`]s; `GeometricConstraintList` holds
// [`GeometricConstraint`]s.

/// §18's entity list: a snapshot of sketch entities.
pub type SketchEntityList = ObjectList<SketchEntity>;
/// §18's point list: a snapshot of sketch points.
pub type SketchPointList = ObjectList<SketchPoint>;
/// §18's line list: a snapshot of the Line-kind curves (as [`SketchCurve`]s — module
/// doc).
pub type SketchLineList = ObjectList<SketchCurve>;
/// §18's dimension list: a snapshot of sketch dimensions.
pub type SketchDimensionList = ObjectList<SketchDimension>;
/// §18's geometric-constraint list: a snapshot of the sketch's constraints.
pub type GeometricConstraintList = ObjectList<GeometricConstraint>;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchLine};
    use crate::error::{SketchError, SketchErrorCode};
    use crate::sketch::Sketch;
    use cw_math::{Matrix4, Point3};

    fn sketch() -> Sketch {
        Sketch::new("Lists", Matrix4::IDENTITY)
    }

    fn line(s: &mut Sketch, start: Point3, end: Point3) -> crate::entity::EntityId {
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(start, end)),
            vec![],
        )
    }

    /// §18's out-of-range rule: `item(i)` beyond the length is null WITHOUT recording an
    /// error — the typed collections record `BadIndex` (code 3) for the same index.
    #[test]
    fn item_out_of_range_is_null_without_error() {
        let mut s = sketch();
        line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        );
        let saved = SketchLineList::new(s.lines().iter().cloned().collect());
        assert_eq!(saved.count(), 2);
        assert!(saved.item(2).is_none());
        assert!(saved.item(999).is_none());
        // Iteration stops at count and never triggers an error.
        assert_eq!(saved.iter().count(), saved.count());
        // The contrast: the typed collection records BadIndex for the same index.
        assert_eq!(s.lines().item(2).unwrap_err(), SketchError::BadIndex);
        assert_eq!(
            s.lines().item(2).unwrap_err().code(),
            SketchErrorCode::BadApiCallError
        );
    }

    /// §22.7's snapshot fixture: delete a line after reading the list — the saved list
    /// keeps its count and membership, the deleted member reads as invalid, and a fresh
    /// query reflects the deletion.
    #[test]
    fn snapshot_preserves_membership_and_order() {
        let mut s = sketch();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(4.0, 3.0, 0.0),
            Point3::new(0.0, 3.0, 0.0),
        ];
        let mut ids = Vec::new();
        for i in 0..4 {
            ids.push(line(&mut s, corners[i], corners[(i + 1) % 4]));
        }
        let saved = SketchLineList::new(s.lines().iter().cloned().collect());
        assert_eq!(saved.count(), 4);
        assert_eq!(saved.item(3).unwrap().id(), ids[3]);
        // Delete the first line, then read the saved list again.
        assert!(s.delete_entity(ids[0]));
        // The count stays four and the items keep their order; item 0 is now invalid and
        // item 3 is still the fourth line.
        assert_eq!(saved.count(), 4);
        assert!(!saved.is_valid(0, &s));
        assert!(saved.is_valid(3, &s));
        assert!(!saved.is_valid(4, &s));
        assert_eq!(saved.item(0).unwrap().id(), ids[0]);
        assert_eq!(saved.item(3).unwrap().id(), ids[3]);
        assert!(matches!(
            saved.item(0).unwrap(),
            SketchCurve {
                kind: CurveKind::Line,
                ..
            }
        ));
        // A freshly requested list reflects the deletion.
        assert_eq!(s.lines().count(), 3);
    }

    /// §22.7's constraint-list fixture: a list obtained before the constraint was added
    /// keeps its first count; a new query counts the new constraint.
    #[test]
    fn constraint_list_snapshot_lags_changes() {
        let mut s = sketch();
        let a = line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        );
        let b = line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
        );
        let saved = GeometricConstraintList::new(s.constraints().to_vec());
        assert_eq!(saved.count(), 0);
        s.add_collinear(Some(a), Some(b)).unwrap();
        // The saved list keeps the first count; the new query counts one.
        assert_eq!(saved.count(), 0);
        assert!(saved.item(0).is_none());
        assert_eq!(s.constraints().len(), 1);
        let fresh = GeometricConstraintList::new(s.constraints().to_vec());
        assert_eq!(fresh.count(), 1);
        assert!(fresh.item(0).is_some());
        assert!(fresh.is_valid(0, &s));
        // Deleting a line removes its constraint, so the saved item becomes invalid.
        assert!(s.delete_entity(a));
        assert!(!fresh.is_valid(0, &s));
    }

    /// The five list types are one template: each exposes `count`, an out-of-range-null
    /// `item` and iteration that stops at `count`.
    #[test]
    fn five_list_types_are_one_template() {
        fn check_template<T: Clone + std::fmt::Debug>(list: &ObjectList<T>) {
            assert!(list.item(list.count()).is_none());
            assert_eq!(list.iter().count(), list.count());
        }
        let s = sketch();
        let entities = SketchEntityList::new(s.iter().cloned().collect());
        let points = SketchPointList::new(s.points().iter().cloned().collect());
        let lines = SketchLineList::new(Vec::new());
        let dimensions = SketchDimensionList::new(s.dimensions().to_vec());
        let constraints = GeometricConstraintList::new(s.constraints().to_vec());
        // The fresh sketch holds only the seeded origin point.
        assert_eq!(entities.count(), s.entity_count());
        assert_eq!(points.count(), 1);
        assert_eq!(lines.count(), 0);
        assert_eq!(dimensions.count(), 0);
        assert_eq!(constraints.count(), 0);
        // Uniform out-of-range rule and count-bounded iteration.
        check_template(&entities);
        check_template(&points);
        check_template(&lines);
        check_template(&dimensions);
        check_template(&constraints);
    }
}

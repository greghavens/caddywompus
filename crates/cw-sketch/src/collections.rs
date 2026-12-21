//! Typed sketch collections with the exact `item` / `itemByName` semantics read off the
//! decompiled bodies: the shared type-filtered lookup and the `Sketches` name lookup.
//!
//! Two index spaces exist and must not be conflated:
//! - collection indices are positional (`item(index)` is 0-based over the collection's own
//!   members, recomputed whenever membership changes);
//! - entity ids are stable per entity and never reused.
//!
//! An out-of-range index fails with a recorded message and code 3 (verified for `Sketches`,
//! `SketchCurves` and every typed curve collection through the shared lookup).

use crate::entity::{CurveKind, EntityId, SketchCurve, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;

/// The sketch's curve collection (§8.1): every curve of every type — points and text are
/// excluded, so collection indices differ from entity indices. Indices are positional over the
/// curves (recomputed whenever membership changes); [`SketchCurves::entity_id`] maps a
/// collection index to the entity's stable id, which is never reused.
#[derive(Debug)]
pub struct SketchCurves<'a> {
    entities: &'a [SketchEntity],
}

impl<'a> SketchCurves<'a> {
    pub(crate) fn new(entities: &'a [SketchEntity]) -> Self {
        Self { entities }
    }

    #[must_use]
    pub fn count(&self) -> usize {
        self.entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Curve(_)))
            .count()
    }

    /// `item(index)`: positional over the curves; out of range records
    /// [`SketchError::BadIndex`] (code 3, `"Bad index parameter"` — the shared type-filtered
    /// lookup's verified behaviour).
    pub fn item(&self, index: usize) -> Result<&SketchCurve, SketchError> {
        self.curve_at(index).ok_or(SketchError::BadIndex)
    }

    /// The stable entity id of the curve at collection index `index`.
    #[must_use]
    pub fn entity_id(&self, index: usize) -> Option<EntityId> {
        self.curve_at(index).map(|c| c.id())
    }

    /// The curves, in creation order.
    pub fn iter(&self) -> impl Iterator<Item = &SketchCurve> + '_ {
        self.entities.iter().filter_map(|e| match e {
            SketchEntity::Curve(c) => Some(c),
            _ => None,
        })
    }

    fn curve_at(&self, index: usize) -> Option<&SketchCurve> {
        self.iter().nth(index)
    }
}

/// Generates an entity-variant collection (§2.5): positional `item` over the entities of one
/// variant, out-of-range records [`SketchError::BadIndex`] (code 3), `entity_id` maps a
/// collection index to the member's stable id.
macro_rules! entity_collection {
    ($name:ident, $item:ty, $variant:ident) => {
        #[derive(Debug)]
        pub struct $name<'a> {
            entities: &'a [SketchEntity],
        }

        impl<'a> $name<'a> {
            pub(crate) fn new(entities: &'a [SketchEntity]) -> Self {
                Self { entities }
            }

            #[must_use]
            pub fn count(&self) -> usize {
                self.iter().count()
            }

            /// `item(index)`: positional over the members; out of range records
            /// [`SketchError::BadIndex`].
            pub fn item(&self, index: usize) -> Result<&$item, SketchError> {
                self.iter().nth(index).ok_or(SketchError::BadIndex)
            }

            /// The stable entity id of the member at collection index `index`.
            #[must_use]
            pub fn entity_id(&self, index: usize) -> Option<EntityId> {
                self.iter().nth(index).map(|e| e.id())
            }

            /// The members, in creation order.
            pub fn iter(&self) -> impl Iterator<Item = &$item> + '_ {
                self.entities.iter().filter_map(|e| match e {
                    SketchEntity::$variant(c) => Some(c),
                    _ => None,
                })
            }
        }
    };
}

/// Generates a curve-kind collection (§2.5): positional `item` over the curves whose kind is
/// `$kind`, out-of-range records [`SketchError::BadIndex`].
macro_rules! curve_kind_collection {
    ($name:ident, $kind:expr) => {
        #[derive(Debug)]
        pub struct $name<'a> {
            entities: &'a [SketchEntity],
        }

        impl<'a> $name<'a> {
            pub(crate) fn new(entities: &'a [SketchEntity]) -> Self {
                Self { entities }
            }

            #[must_use]
            pub fn count(&self) -> usize {
                self.iter().count()
            }

            /// `item(index)`: positional over the members; out of range records
            /// [`SketchError::BadIndex`].
            pub fn item(&self, index: usize) -> Result<&SketchCurve, SketchError> {
                self.iter().nth(index).ok_or(SketchError::BadIndex)
            }

            /// The stable entity id of the member at collection index `index`.
            #[must_use]
            pub fn entity_id(&self, index: usize) -> Option<EntityId> {
                self.iter().nth(index).map(|c| c.id())
            }

            /// The members, in creation order.
            pub fn iter(&self) -> impl Iterator<Item = &SketchCurve> + '_ {
                self.entities.iter().filter_map(|e| match e {
                    SketchEntity::Curve(c) if c.kind() == $kind => Some(c),
                    _ => None,
                })
            }
        }
    };
}

entity_collection!(SketchPoints, crate::entity::SketchPoint, Point);
entity_collection!(SketchTexts, crate::entity::SketchText, Text);
curve_kind_collection!(SketchLines, CurveKind::Line);
curve_kind_collection!(SketchArcs, CurveKind::Arc);
curve_kind_collection!(SketchCircles, CurveKind::Circle);
curve_kind_collection!(SketchEllipses, CurveKind::Ellipse);
curve_kind_collection!(SketchEllipticalArcs, CurveKind::EllipticalArc);
curve_kind_collection!(SketchConicCurves, CurveKind::Conic);
curve_kind_collection!(SketchControlPointSplines, CurveKind::ControlPointSpline);
curve_kind_collection!(SketchFittedSplines, CurveKind::FittedSpline);
curve_kind_collection!(SketchFixedSplines, CurveKind::FixedSpline);

/// The sketch's geometric-constraint collection (§2.5, §11): the constraints the sketch's
/// operations created, in creation order. Out-of-range `item` records [`SketchError::BadIndex`].
#[derive(Debug)]
pub struct GeometricConstraints<'a> {
    constraints: &'a [crate::constraints::GeometricConstraint],
}

impl<'a> GeometricConstraints<'a> {
    pub(crate) fn new(constraints: &'a [crate::constraints::GeometricConstraint]) -> Self {
        Self { constraints }
    }

    #[must_use]
    pub fn count(&self) -> usize {
        self.constraints.len()
    }

    /// `item(index)`: positional over the constraints; out of range records
    /// [`SketchError::BadIndex`].
    pub fn item(
        &self,
        index: usize,
    ) -> Result<&crate::constraints::GeometricConstraint, SketchError> {
        self.constraints.get(index).ok_or(SketchError::BadIndex)
    }

    /// The constraints, in creation order.
    pub fn iter(&self) -> std::slice::Iter<'_, crate::constraints::GeometricConstraint> {
        self.constraints.iter()
    }
}

/// The component's `Sketches` collection (§5). Owned by a component (outside this scope).
///
/// `item(index)` is 0-based; an index at or above `count` returns an error recording
/// [`SketchError::BadIndex`] (code 3). `itemByName` walks the collection in index order and
/// returns the first sketch whose stored name matches exactly — same length, same characters,
/// case-sensitive, no trimming; no match returns `Ok(None)` without an error, while a null or
/// empty name fails with [`SketchError::InvalidName`] (code 3).
#[derive(Clone, Debug, Default)]
pub struct Sketches {
    sketches: Vec<Sketch>,
}

impl Sketches {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, sketch: Sketch) {
        self.sketches.push(sketch);
    }

    #[must_use]
    pub fn count(&self) -> usize {
        self.sketches.len()
    }

    /// `item(index)`: out-of-range records [`SketchError::BadIndex`].
    pub fn item(&self, index: usize) -> Result<&Sketch, SketchError> {
        self.sketches.get(index).ok_or(SketchError::BadIndex)
    }

    /// `item(index)` as a mutable borrow; same out-of-range rule.
    pub fn item_mut(&mut self, index: usize) -> Result<&mut Sketch, SketchError> {
        self.sketches.get_mut(index).ok_or(SketchError::BadIndex)
    }

    /// `itemByName(name)` (§5): exact, case-sensitive match in index order; no match is
    /// `Ok(None)`; null or empty name is [`SketchError::InvalidName`].
    pub fn item_by_name(&self, name: Option<&str>) -> Result<Option<&Sketch>, SketchError> {
        let name = name.ok_or(SketchError::InvalidName)?;
        if name.is_empty() {
            return Err(SketchError::InvalidName);
        }
        Ok(self.sketches.iter().find(|s| s.name() == name))
    }

    pub fn iter(&self) -> std::slice::Iter<'_, Sketch> {
        self.sketches.iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Matrix4;

    fn sketches() -> Sketches {
        let mut c = Sketches::new();
        c.push(Sketch::new("Sketch1", Matrix4::IDENTITY));
        c.push(Sketch::new("Sketch2", Matrix4::IDENTITY));
        c.push(Sketch::new("sketch1", Matrix4::IDENTITY));
        c
    }

    #[test]
    fn item_out_of_range_records_bad_index() {
        let c = sketches();
        let err = c.item(3).unwrap_err();
        assert_eq!(err, SketchError::BadIndex);
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Bad index parameter");
    }

    #[test]
    fn item_by_name_is_exact_and_case_sensitive() {
        let c = sketches();
        assert!(
            matches!(c.item_by_name(Some("Sketch1")).unwrap(), Some(s) if s.name() == "Sketch1")
        );
        assert!(
            matches!(c.item_by_name(Some("sketch1")).unwrap(), Some(s) if s.name() == "sketch1")
        );
        // No trimming, no partial match.
        assert!(c.item_by_name(Some("Sketch1 ")).unwrap().is_none());
        assert!(c.item_by_name(Some("Sketch")).unwrap().is_none());
    }

    #[test]
    fn item_by_name_null_or_empty_is_code_3() {
        let c = sketches();
        assert_eq!(c.item_by_name(None).unwrap_err(), SketchError::InvalidName);
        assert_eq!(
            c.item_by_name(Some("")).unwrap_err(),
            SketchError::InvalidName
        );
        assert_eq!(
            SketchError::InvalidName.code(),
            crate::error::SketchErrorCode::BadApiCallError
        );
        assert_eq!(SketchError::InvalidName.message(), "invalid argument name");
    }

    #[test]
    fn first_match_wins_in_index_order() {
        let mut c = Sketches::new();
        let first = Sketch::new("dup", Matrix4::IDENTITY);
        let first_id = first.id();
        c.push(first);
        c.push(Sketch::new("dup", Matrix4::IDENTITY));
        let found = c.item_by_name(Some("dup")).unwrap().expect("match");
        // Sketch ids are process-wide; the first pushed sketch wins regardless of its value.
        assert_eq!(found.id(), first_id);
    }
}

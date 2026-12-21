//! Typed sketch collections with the exact `item` / `itemByName` semantics read off the
//! decompiled bodies (`Sketches::itemByName_raw` 18085acc0 and the shared type-filtered
//! lookup at 180804c30).

use crate::entity::{EntityId, SketchEntity};
use crate::error::SketchError;

/// A collection over sketch entities of one kind. `item(index)` is 0-based; an index at or
/// above `count` returns null **and records** [`SketchError::IndexOutOfRange`] (code 3) — the
/// verified rule for `Sketches`, `SketchCurves` and every typed curve collection.
#[derive(Clone, Debug, Default)]
pub struct EntityCollection {
    entities: Vec<SketchEntity>,
}

impl EntityCollection {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, entity: SketchEntity) -> EntityId {
        let id = entity.id();
        self.entities.push(entity);
        id
    }

    #[must_use]
    pub fn count(&self) -> usize {
        self.entities.len()
    }

    /// `item(index)`: null plus a recorded [`SketchError::IndexOutOfRange`] when `index >=
    /// count`.
    pub fn item(&self, index: usize) -> Result<&SketchEntity, SketchError> {
        self.entities.get(index).ok_or(SketchError::IndexOutOfRange)
    }

    /// `item(index)` as a mutable borrow; same out-of-range rule.
    pub fn item_mut(&mut self, index: usize) -> Result<&mut SketchEntity, SketchError> {
        self.entities
            .get_mut(index)
            .ok_or(SketchError::IndexOutOfRange)
    }

    /// `itemByName(name)`: walks in index order, returns the first entity whose stored name has
    /// the same length and the same characters — exact, case-sensitive, no trimming. No match →
    /// `Ok(None)` without an error. The name being null or empty is rejected with code 3.
    pub fn item_by_name(&self, name: Option<&str>) -> Result<Option<&SketchEntity>, SketchError> {
        let name = name.ok_or(SketchError::InvalidName)?;
        if name.is_empty() {
            return Err(SketchError::InvalidName);
        }
        Ok(self
            .entities
            .iter()
            .find(|e| entity_name(e).is_some_and(|n| n == name)))
    }

    pub fn iter(&self) -> std::slice::Iter<'_, SketchEntity> {
        self.entities.iter()
    }

    pub fn remove(&mut self, index: usize) -> Result<SketchEntity, SketchError> {
        if index >= self.entities.len() {
            return Err(SketchError::IndexOutOfRange);
        }
        Ok(self.entities.remove(index))
    }

    pub fn len(&self) -> usize {
        self.entities.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }
}

fn entity_name(e: &SketchEntity) -> Option<&str> {
    match e {
        crate::entity::SketchEntity::Point(p) => p.name.as_deref(),
        crate::entity::SketchEntity::Curve(c) => c.name.as_deref(),
        crate::entity::SketchEntity::Text(t) => t.name.as_deref(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchCurve};
    use crate::support::fixtures;

    fn line_entity(id: EntityId, name: Option<&str>) -> SketchEntity {
        SketchEntity::Curve(SketchCurve {
            id,
            name: name.map(str::to_owned),
            kind: CurveKind::Line,
            curve: CurveGeometry::Line(fixtures::line()),
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: true,
            is_projected: false,
        })
    }

    #[test]
    fn item_out_of_range_records_bad_api_call() {
        let mut c = EntityCollection::new();
        c.push(line_entity(0, Some("L1")));
        assert_eq!(c.count(), 1);
        let err = c.item(1).unwrap_err();
        assert_eq!(err, SketchError::IndexOutOfRange);
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
    }

    #[test]
    fn item_by_name_is_exact_and_case_sensitive() {
        let mut c = EntityCollection::new();
        c.push(line_entity(0, Some("Line1")));
        c.push(line_entity(1, Some("line1")));
        assert!(matches!(c.item_by_name(Some("Line1")).unwrap(), Some(e) if e.id() == 0));
        assert!(matches!(c.item_by_name(Some("line1")).unwrap(), Some(e) if e.id() == 1));
        // No trimming, no partial match.
        assert!(c.item_by_name(Some("Line1 ")).unwrap().is_none());
        assert!(c.item_by_name(Some("Line")).unwrap().is_none());
    }

    #[test]
    fn item_by_name_null_or_empty_is_code_3() {
        let c = EntityCollection::new();
        assert_eq!(c.item_by_name(None).unwrap_err(), SketchError::InvalidName);
        assert_eq!(
            c.item_by_name(Some("")).unwrap_err(),
            SketchError::InvalidName
        );
        assert_eq!(
            SketchError::InvalidName.code(),
            crate::error::SketchErrorCode::BadApiCallError
        );
    }

    #[test]
    fn first_match_wins_in_index_order() {
        let mut c = EntityCollection::new();
        c.push(line_entity(0, Some("dup")));
        c.push(line_entity(1, Some("dup")));
        assert!(matches!(c.item_by_name(Some("dup")).unwrap(), Some(e) if e.id() == 0));
    }

    #[test]
    fn unnamed_entities_are_never_matched() {
        let mut c = EntityCollection::new();
        c.push(line_entity(0, None));
        assert!(c.item_by_name(Some("")).is_err());
        assert!(c.item_by_name(Some("anything")).unwrap().is_none());
    }
}

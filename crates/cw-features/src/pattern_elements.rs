// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// PatternElements / PatternElement (M-Z §4.6) — shared by the mirror feature and
// every pattern feature (circular, path and rectangular).
//
// Modelled exactly from the ground truth:
//
// - `PatternElements`: `item(index)`, `count`, iteration (M-Z §4.6).
// - `PatternElement`: `id` (size_t — the values used in `suppressedElementsIds`),
//   `parentFeature`, `isSuppressed` (bool RW — suppressing an element removes its
//   geometry when the model recomputes), `name`, `transform` (Matrix3D — the first
//   element is always identity) and `occurrences` (filled only when the parent's
//   `patternEntityType == OccurrencesPatternType`).
// - A fresh rectangular pattern enumerates zero-based ids along the first direction
//   first; quantity edits can change ids and break index/id equality (§22.1).
//
// The settled surface here is the id list, the parent, the suppression flag and the
// name. `faces`, `transform` and `occurrences` are compute-layer surfaces the model
// layer cannot settle from opaque entity handles: they are capture items
// (`UNCERTAIN.md`), and the identity transform of the first element is modelled as
// a settled flag rather than a matrix value.

use crate::feature::FeatureId;

/// One element of a pattern or mirror (`PatternElement`, M-Z §4.6).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PatternElement {
    /// The id within the pattern: the values used in `suppressedElementsIds`.
    /// Fresh patterns enumerate zero-based ids along the first direction first
    /// (M-Z §4.6); quantity edits can change ids and break index/id equality
    /// (§22.1).
    id: u64,
    /// The mirror or pattern feature that produced this element.
    parent: FeatureId,
    /// The suppression flag: suppressing an element removes its geometry when the
    /// model recomputes.
    is_suppressed: bool,
    /// The element name.
    name: String,
    /// Whether this is the first element: the first element's `transform` is always
    /// identity (M-Z §4.6). The matrix value itself is a capture item
    /// (`UNCERTAIN.md`); the identity flag is the settled observable.
    is_identity_transform: bool,
}

impl PatternElement {
    /// A fresh element with the settled fields.
    pub(crate) fn new(id: u64, parent: FeatureId, name: String) -> Self {
        Self {
            id,
            parent,
            is_suppressed: false,
            name,
            // The first element (id 0) always carries the identity transform.
            is_identity_transform: id == 0,
        }
    }

    /// The id within the pattern (the `suppressedElementsIds` value space).
    #[must_use]
    pub const fn id(&self) -> u64 {
        self.id
    }

    /// The mirror or pattern feature that produced this element.
    #[must_use]
    pub const fn parent_feature(&self) -> FeatureId {
        self.parent
    }

    /// The suppression flag (`isSuppressed`, RW): suppressing an element removes
    /// its geometry when the model recomputes.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.is_suppressed
    }

    /// Sets the suppression flag.
    pub const fn set_is_suppressed(&mut self, suppressed: bool) {
        self.is_suppressed = suppressed;
    }

    /// The element name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether the first element's identity transform applies (the settled
    /// observable of `transform` for element 0; the matrix itself is a capture
    /// item, `UNCERTAIN.md`).
    #[must_use]
    pub const fn is_identity_transform(&self) -> bool {
        self.is_identity_transform
    }
}

/// The element list of a mirror or pattern feature (`PatternElements`, M-Z §4.6):
/// `item(index)`, `count`, iteration.
#[derive(Clone, Debug)]
pub struct PatternElements {
    elements: Vec<PatternElement>,
}

impl PatternElements {
    /// A list over `elements`, in list order.
    #[must_use]
    pub const fn new(elements: Vec<PatternElement>) -> Self {
        Self { elements }
    }

    /// `item(index)`: the element at this index, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&PatternElement> {
        self.elements.get(index)
    }

    /// `count`.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.elements.len()
    }

    /// The elements, in list order.
    pub fn iter(&self) -> std::slice::Iter<'_, PatternElement> {
        self.elements.iter()
    }

    /// The element with this pattern id, when one exists.
    #[must_use]
    pub fn by_id(&self, id: u64) -> Option<&PatternElement> {
        self.elements.iter().find(|e| e.id == id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;

    fn element(id: u64) -> PatternElement {
        PatternElement::new(id, FeatureId(ComponentId::NULL, id), format!("e{id}"))
    }

    #[test]
    fn the_first_element_carries_the_identity_transform() {
        let elements = PatternElements::new(vec![element(0), element(1)]);
        assert!(elements.item(0).unwrap().is_identity_transform());
        assert!(!elements.item(1).unwrap().is_identity_transform());
    }

    #[test]
    fn item_and_count_follow_the_list() {
        let elements = PatternElements::new(vec![element(0), element(1), element(2)]);
        assert_eq!(elements.count(), 3);
        assert_eq!(elements.item(1).unwrap().id(), 1);
        assert!(elements.item(3).is_none());
        assert_eq!(elements.by_id(2).unwrap().name(), "e2");
        assert!(elements.by_id(9).is_none());
    }

    #[test]
    fn suppression_is_a_flag_on_the_element() {
        let mut element = element(1);
        assert!(!element.is_suppressed());
        element.set_is_suppressed(true);
        assert!(element.is_suppressed());
    }
}

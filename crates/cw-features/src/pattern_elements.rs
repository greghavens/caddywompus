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
// The settled surface here is the id list, the parent, the suppression flag,
// the name and the first element's identity transform (§4.6: the first element
// is always identity — `PatternElement::transform` reads it as a matrix).
// `faces` and `occurrences` are compute-layer surfaces the model layer cannot
// settle from opaque entity handles: they are capture items (`UNCERTAIN.md`),
// and a non-first element's transform matrix is kernel output too (CF-229).
// Suppression edits route through the owning pattern feature by element id
// (`set_element_suppressed`, finding 9): the element copy's own setter mutates
// the copy alone, so the routed edit is what survives a re-read.
//
// The element views are lazy (finding 5): a pattern quantity cast from a real
// saturates at `i64::MAX`, so the pattern features enumerate through a span view
// that allocates nothing until an element is read — a huge count stays readable
// without exhausting memory.

use cw_math::Matrix4;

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

    /// Sets the suppression flag. The element is an owned copy (finding 9):
    /// this mutation is lost on the next `pattern_elements` read. To persist
    /// the edit, route it through the owning pattern feature by element id
    /// (`set_element_suppressed` on the circular/path/rectangular features),
    /// which updates `suppressedElementIds` — the value space §4.6 ties to
    /// the element ids.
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

    /// §4.6 `transform` (Matrix3D — cw-math's [`Matrix4`], row-major with the
    /// translation at cells 3/7/11): the element's position relative to the
    /// parent objects. The first element is always identity (§4.6, settled):
    /// the readback returns [`Matrix4::IDENTITY`]. A non-first element's
    /// matrix is kernel output the model layer cannot settle from opaque
    /// entity handles: the readback returns `None` (pin CF-229,
    /// `UNCERTAIN.md`).
    #[must_use]
    pub fn transform(&self) -> Option<Matrix4> {
        self.is_identity_transform.then_some(Matrix4::IDENTITY)
    }
}

/// The element list of a mirror or pattern feature (`PatternElements`, M-Z §4.6):
/// `item(index)`, `count`, iteration.
///
/// Two representations (finding 5): an explicitly materialized list (the `new`
/// constructor — the mirror's fixed two-element enumeration) or a lazy span over
/// the `0..count` element ids. The span view allocates nothing until an element
/// is read, so a saturated (huge) count stays readable.
#[derive(Clone, Debug)]
pub struct PatternElements {
    repr: ElementsRepr,
}

#[derive(Clone, Debug)]
enum ElementsRepr {
    /// An explicitly materialized element list, in list order.
    List(Vec<PatternElement>),
    /// The lazy span: element ids `0..count`, each carrying the parent feature
    /// and the suppression flag from the id list.
    Span {
        parent: FeatureId,
        count: u64,
        suppressed: Vec<u64>,
    },
}

impl PatternElements {
    /// A list over `elements`, in list order.
    #[must_use]
    pub const fn new(elements: Vec<PatternElement>) -> Self {
        Self {
            repr: ElementsRepr::List(elements),
        }
    }

    /// The lazy span view (finding 5): `count` elements with ids `0..count`,
    /// the first (id 0) carrying the identity-transform flag, each element's
    /// suppression flag from `suppressed_element_ids`.
    #[must_use]
    pub fn span(parent: FeatureId, count: u64, suppressed_element_ids: Vec<u64>) -> Self {
        Self {
            repr: ElementsRepr::Span {
                parent,
                count,
                suppressed: suppressed_element_ids,
            },
        }
    }

    /// `item(index)`: the element at this index, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<PatternElement> {
        match &self.repr {
            ElementsRepr::List(elements) => elements.get(index).cloned(),
            ElementsRepr::Span {
                parent,
                count,
                suppressed,
            } => {
                if index >= span_count(*count) {
                    None
                } else {
                    Some(span_element(*parent, index as u64, suppressed))
                }
            }
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        match &self.repr {
            ElementsRepr::List(elements) => elements.len(),
            ElementsRepr::Span { count, .. } => span_count(*count),
        }
    }

    /// The elements, in list order.
    pub fn iter(&self) -> PatternElementsIter<'_> {
        match &self.repr {
            ElementsRepr::List(elements) => PatternElementsIter {
                kind: IterKind::List(elements.iter()),
            },
            ElementsRepr::Span {
                parent,
                count,
                suppressed,
            } => PatternElementsIter {
                kind: IterKind::Span {
                    parent: *parent,
                    suppressed,
                    next: 0,
                    end: *count,
                },
            },
        }
    }

    /// The element with this pattern id, when one exists.
    #[must_use]
    pub fn by_id(&self, id: u64) -> Option<PatternElement> {
        match &self.repr {
            ElementsRepr::List(elements) => elements.iter().find(|e| e.id == id).cloned(),
            ElementsRepr::Span {
                parent,
                count,
                suppressed,
            } => {
                if id < *count {
                    Some(span_element(*parent, id, suppressed))
                } else {
                    None
                }
            }
        }
    }
}

/// The span count as a `usize` (the count space never exceeds the index space
/// on the supported targets; a 32-bit target clamps at its maximum).
fn span_count(count: u64) -> usize {
    usize::try_from(count).unwrap_or(usize::MAX)
}

/// One element of the lazy span view.
fn span_element(parent: FeatureId, id: u64, suppressed: &[u64]) -> PatternElement {
    let mut element = PatternElement::new(id, parent, String::new());
    element.is_suppressed = suppressed.contains(&id);
    element
}

/// The iterator over a [`PatternElements`] view: yields the elements by value.
#[derive(Clone, Debug)]
pub struct PatternElementsIter<'a> {
    kind: IterKind<'a>,
}

#[derive(Clone, Debug)]
enum IterKind<'a> {
    List(std::slice::Iter<'a, PatternElement>),
    Span {
        parent: FeatureId,
        suppressed: &'a [u64],
        next: u64,
        end: u64,
    },
}

impl Iterator for PatternElementsIter<'_> {
    type Item = PatternElement;

    fn next(&mut self) -> Option<PatternElement> {
        match &mut self.kind {
            IterKind::List(iter) => iter.next().cloned(),
            IterKind::Span {
                parent,
                suppressed,
                next,
                end,
            } => {
                if *next >= *end {
                    None
                } else {
                    let id = *next;
                    *next += 1;
                    Some(span_element(*parent, id, suppressed))
                }
            }
        }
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
    fn the_transform_readback_covers_the_first_element() {
        // Finding 9 / §4.6: the first element is always identity — the matrix
        // readback returns it; a non-first element's matrix is kernel output
        // (CF-229), so the readback reads None there.
        let elements = PatternElements::new(vec![element(0), element(1)]);
        assert_eq!(
            elements.item(0).unwrap().transform(),
            Some(Matrix4::IDENTITY)
        );
        assert!(elements.item(1).unwrap().transform().is_none());
        // The span view reads the same settled flag.
        let span = PatternElements::span(FeatureId(ComponentId::NULL, 0), 3, vec![]);
        assert_eq!(span.item(0).unwrap().transform(), Some(Matrix4::IDENTITY));
        assert!(span.item(2).unwrap().transform().is_none());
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

    #[test]
    fn the_span_view_is_lazy_and_carries_the_suppression_flags() {
        // Finding 5: the span view allocates nothing until an element is read,
        // so a saturated (huge) count stays readable.
        let elements = PatternElements::span(FeatureId(ComponentId::NULL, 0), u64::MAX, vec![3]);
        assert_eq!(elements.count(), usize::MAX);
        assert!(elements.item(0).unwrap().is_identity_transform());
        assert!(!elements.item(1).unwrap().is_suppressed());
        assert!(elements.item(3).unwrap().is_suppressed());
        assert!(elements.by_id(u64::MAX - 1).unwrap().id() == u64::MAX - 1);
        assert!(!elements.by_id(u64::MAX - 1).unwrap().is_suppressed());
        assert!(elements.item(usize::MAX).is_none());
        // The iteration covers the span without materializing the whole count.
        let visited = elements.iter().take(5).map(|e| e.id()).collect::<Vec<_>>();
        assert_eq!(visited, vec![0, 1, 2, 3, 4]);
        assert!(!elements.by_id(4).unwrap().is_suppressed());
    }
}

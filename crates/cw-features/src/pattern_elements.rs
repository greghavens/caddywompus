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
#[derive(Clone, Debug, PartialEq)]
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
    /// The element's placement relative to the parent objects, when the
    /// owning pattern supplies one.
    placement: Option<Matrix4>,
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
            placement: None,
        }
    }

    /// The element with its placement matrix.
    #[must_use]
    pub(crate) const fn with_placement(mut self, placement: Matrix4) -> Self {
        self.placement = Some(placement);
        self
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
        if self.is_identity_transform {
            return Some(Matrix4::IDENTITY);
        }
        self.placement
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
    /// A rectangular grid with its quantity history.
    Grid(GridElements),
}

/// The elements of a rectangular grid. Each grid cell (i, j) keeps its place
/// in the list for as long as every later grid still holds it; a quantity
/// edit drops the cells outside the new grid and appends the new cells in
/// increasing id order. The id of cell (i, j) is `i + j × quantityOne` with
/// the current quantity, and its name suffix depends on (i, j) only.
#[derive(Clone, Debug)]
pub(crate) struct GridElements {
    pub(crate) parent: FeatureId,
    /// The (quantityOne, quantityTwo) grids, oldest first; the last is current.
    pub(crate) history: Vec<(u64, u64)>,
    pub(crate) suppressed: Vec<u64>,
    /// The per-step translations along direction one and direction two.
    pub(crate) steps: Option<([f64; 3], [f64; 3])>,
}

impl GridElements {
    /// The current grid.
    fn current(&self) -> (u64, u64) {
        self.history.last().copied().unwrap_or((0, 0))
    }

    /// The cells held by every grid from `k` on.
    fn kept_from(&self, k: usize) -> (u64, u64) {
        self.history[k..]
            .iter()
            .fold((u64::MAX, u64::MAX), |(a, b), &(x, y)| (a.min(x), b.min(y)))
    }

    fn count(&self) -> u64 {
        let (a, b) = self.current();
        a.saturating_mul(b)
    }

    /// The grid cell at list position `index`.
    fn cell(&self, mut index: u64) -> Option<(u64, u64)> {
        let mut before = (0u64, 0u64);
        for k in 0..self.history.len() {
            let (a1, a2) = self.kept_from(k);
            let (b1, b2) = before;
            let narrow = a1 - b1;
            let first = b2.saturating_mul(narrow);
            let added = a1.saturating_mul(a2).saturating_sub(b1.saturating_mul(b2));
            if index < added {
                return Some(if index < first {
                    (b1 + index % narrow, index / narrow)
                } else {
                    let rest = index - first;
                    (rest % a1, b2 + rest / a1)
                });
            }
            index -= added;
            before = (a1, a2);
        }
        None
    }

    fn element(&self, (i, j): (u64, u64)) -> PatternElement {
        let (q1, _) = self.current();
        let id = i.saturating_add(j.saturating_mul(q1));
        let n = u128::from(i) + u128::from(j);
        let suffix = n * (n + 1) / 2 + u128::from(i) + 2;
        let mut element = PatternElement::new(id, self.parent, format!("Occurrence{suffix}"));
        element.is_identity_transform = i == 0 && j == 0;
        element.is_suppressed = self.suppressed.contains(&id);
        if let Some((s1, s2)) = self.steps {
            let (fi, fj) = (i as f64, j as f64);
            let t = [
                fi * s1[0] + fj * s2[0],
                fi * s1[1] + fj * s2[1],
                fi * s1[2] + fj * s2[2],
            ];
            element = element.with_placement(Matrix4::from_translation(cw_math::Vector3::new(
                t[0], t[1], t[2],
            )));
        }
        element
    }

    fn item(&self, index: u64) -> Option<PatternElement> {
        self.cell(index).map(|c| self.element(c))
    }

    fn by_id(&self, id: u64) -> Option<PatternElement> {
        let (q1, q2) = self.current();
        if q1 == 0 {
            return None;
        }
        let (i, j) = (id % q1, id / q1);
        (j < q2).then(|| self.element((i, j)))
    }
}

impl PatternElements {
    /// A rectangular grid's elements.
    #[must_use]
    pub(crate) const fn grid(grid: GridElements) -> Self {
        Self {
            repr: ElementsRepr::Grid(grid),
        }
    }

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
            ElementsRepr::Grid(grid) => grid.item(index as u64),
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        match &self.repr {
            ElementsRepr::List(elements) => elements.len(),
            ElementsRepr::Span { count, .. } => span_count(*count),
            ElementsRepr::Grid(grid) => span_count(grid.count()),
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
            ElementsRepr::Grid(grid) => PatternElementsIter {
                kind: IterKind::Grid {
                    grid,
                    next: 0,
                    end: grid.count(),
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
            ElementsRepr::Grid(grid) => grid.by_id(id),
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
    Grid {
        grid: &'a GridElements,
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
            IterKind::Grid { grid, next, end } => {
                if *next >= *end {
                    return None;
                }
                let index = *next;
                *next += 1;
                grid.item(index)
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

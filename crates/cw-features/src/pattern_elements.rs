//! `PatternElements` / `PatternElement`: the element list shared by the
//! mirror feature and every pattern feature (circular, path and rectangular).
//!
//! - An element carries its id (the values used in `suppressedElementsIds`),
//!   its parent feature, its suppression flag, its name and its transform:
//!   the first element is always the identity; the others carry their
//!   placement relative to the parent objects when the pattern can place
//!   them.
//! - A fresh rectangular pattern numbers its elements along the first
//!   direction first; quantity edits can change ids.
//! - Suppression edits go through the owning pattern feature by element id:
//!   an element is a copy, so its own setter changes only the copy.
//! - The element views are lazy, so a huge count stays readable without
//!   allocating every element.

use cw_math::Matrix4;

use crate::feature::FeatureId;

/// One element of a pattern or mirror (`PatternElement`).
#[derive(Clone, Debug, PartialEq)]
pub struct PatternElement {
    /// The id within the pattern: the values used in `suppressedElementsIds`.
    /// Fresh patterns enumerate zero-based ids along the first direction
    /// first; quantity edits can change ids and break index/id equality.
    id: u64,
    /// The mirror or pattern feature that produced this element.
    parent: FeatureId,
    /// The suppression flag: suppressing an element removes its geometry when the
    /// model recomputes.
    is_suppressed: bool,
    /// The element name.
    name: String,
    /// Whether this is the first element, whose `transform` is the identity.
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

    /// Sets the suppression flag. The element is an owned copy:
    /// this mutation is lost on the next `pattern_elements` read. To persist
    /// the edit, route it through the owning pattern feature by element id
    /// (`set_element_suppressed` on the circular/path/rectangular features),
    /// which updates `suppressedElementIds`, whose values are the element
    /// ids.
    pub const fn set_is_suppressed(&mut self, suppressed: bool) {
        self.is_suppressed = suppressed;
    }

    /// The element name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether this element's transform is the identity (the first element).
    #[must_use]
    pub const fn is_identity_transform(&self) -> bool {
        self.is_identity_transform
    }

    /// `transform` ([`Matrix4`], row-major with the translation at cells
    /// 3/7/11): the element's position relative to the parent objects. The
    /// first element is the identity; another element reads `None` only when
    /// its pattern's placement entities do not resolve.
    #[must_use]
    pub fn transform(&self) -> Option<Matrix4> {
        if self.is_identity_transform {
            return Some(Matrix4::IDENTITY);
        }
        self.placement
    }
}

/// The element list of a mirror or pattern feature (`PatternElements`):
/// `item(index)`, `count`, iteration.
///
/// Two representations: an explicitly materialized list (the `new`
/// constructor — the mirror's fixed two-element enumeration) or a lazy span over
/// the `0..count` element ids. The span view allocates nothing until an element
/// is read, so a saturated (huge) count stays readable.
#[derive(Clone, Debug)]
pub struct PatternElements {
    repr: ElementsRepr,
}

/// The rotation that places the elements of a circular pattern: element
/// positions step by `step` radians about the axis through `point` along
/// `direction` (right-handed), measured from the source position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SpanRotation {
    pub(crate) point: cw_math::Point3,
    pub(crate) direction: cw_math::Vector3,
    pub(crate) step: f64,
    /// The source position: 0 for a one-sided pattern, `⌊n/2⌋` for a
    /// symmetric one.
    pub(crate) source: u64,
}

impl SpanRotation {
    /// The placement of the element with `id`: id 0 is the source; the other
    /// ids take the remaining positions in increasing order.
    fn placement(&self, id: u64) -> Matrix4 {
        let position = if id == 0 {
            self.source
        } else if id <= self.source {
            id - 1
        } else {
            id
        };
        #[allow(clippy::cast_precision_loss)]
        let k = position as f64 - self.source as f64;
        Matrix4::rotation(k * self.step, self.direction, self.point)
    }
}

#[derive(Clone, Debug)]
enum SpanPlacement {
    Circular(SpanRotation),
    Path(Box<crate::path_pattern::PathPlacement>),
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
        placement: Option<SpanPlacement>,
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
    /// Whether each direction is symmetric: its cells run from
    /// −⌊(q − 1)/2⌋ steps to ⌈(q − 1)/2⌉ steps about the source instead of
    /// from 0 to q − 1.
    pub(crate) symmetric: (bool, bool),
}

/// The step position of cell `i` along a direction of `count` cells.
#[must_use]
pub fn grid_position(i: u64, count: u64, symmetric: bool) -> i64 {
    let i = i64::try_from(i).unwrap_or(i64::MAX);
    if symmetric {
        let below = i64::try_from(count.saturating_sub(1) / 2).unwrap_or(i64::MAX);
        i - below
    } else {
        i
    }
}

/// The name order of a step position: 0, then +1, −1, +2, −2, ….
fn name_order(position: i64) -> u128 {
    let p = i128::from(position);
    let m = if p > 0 { 2 * p - 1 } else { -2 * p };
    u128::try_from(m).unwrap_or(0)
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
        let (q1, q2) = self.current();
        let id = i.saturating_add(j.saturating_mul(q1));
        let (p1, p2) = (
            grid_position(i, q1, self.symmetric.0),
            grid_position(j, q2, self.symmetric.1),
        );
        // The names follow the cells (Cantor-paired); a symmetric direction
        // numbers its positions about the source 0, +1, −1, +2, −2, ….
        let order = |cell: u64, position: i64, symmetric: bool| {
            if symmetric {
                name_order(position)
            } else {
                u128::from(cell)
            }
        };
        let (m1, m2) = (
            order(i, p1, self.symmetric.0),
            order(j, p2, self.symmetric.1),
        );
        let n = m1 + m2;
        let suffix = n * (n + 1) / 2 + m1 + 2;
        let mut element = PatternElement::new(id, self.parent, format!("Occurrence{suffix}"));
        element.is_identity_transform = p1 == 0 && p2 == 0;
        element.is_suppressed = self.suppressed.contains(&id);
        if let Some((s1, s2)) = self.steps {
            let (fi, fj) = (p1 as f64, p2 as f64);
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

    /// The lazy span view: `count` elements with ids `0..count`,
    /// the first (id 0) carrying the identity-transform flag, each element's
    /// suppression flag from `suppressed_element_ids`.
    #[must_use]
    pub fn span(parent: FeatureId, count: u64, suppressed_element_ids: Vec<u64>) -> Self {
        Self {
            repr: ElementsRepr::Span {
                parent,
                count,
                suppressed: suppressed_element_ids,
                placement: None,
            },
        }
    }

    /// The lazy span view of a circular pattern whose elements are placed by
    /// `rotation`.
    #[must_use]
    pub(crate) fn rotated_span(
        parent: FeatureId,
        count: u64,
        suppressed_element_ids: Vec<u64>,
        rotation: SpanRotation,
    ) -> Self {
        Self {
            repr: ElementsRepr::Span {
                parent,
                count,
                suppressed: suppressed_element_ids,
                placement: Some(SpanPlacement::Circular(rotation)),
            },
        }
    }

    pub(crate) fn with_path(mut self, path: crate::path_pattern::PathPlacement) -> Self {
        if let ElementsRepr::Span { placement, .. } = &mut self.repr {
            *placement = Some(SpanPlacement::Path(Box::new(path)));
        }
        self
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
                placement,
            } => {
                if index >= span_count(*count) {
                    None
                } else {
                    Some(span_element(
                        *parent,
                        index as u64,
                        suppressed,
                        placement.as_ref(),
                    ))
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
                placement,
            } => PatternElementsIter {
                kind: IterKind::Span {
                    parent: *parent,
                    suppressed,
                    placement: placement.as_ref(),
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
                placement,
            } => {
                if id < *count {
                    Some(span_element(*parent, id, suppressed, placement.as_ref()))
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
fn span_element(
    parent: FeatureId,
    id: u64,
    suppressed: &[u64],
    placement: Option<&SpanPlacement>,
) -> PatternElement {
    let mut element = PatternElement::new(id, parent, String::new());
    element.is_suppressed = suppressed.contains(&id);
    if id == 0 {
        return element;
    }
    match placement {
        Some(SpanPlacement::Path(path)) => {
            if let Some(matrix) = path.placement(id) {
                element.with_placement(matrix)
            } else {
                element
            }
        }
        Some(SpanPlacement::Circular(rotation)) => element.with_placement(rotation.placement(id)),
        _ => element,
    }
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
        placement: Option<&'a SpanPlacement>,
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
                placement,
                next,
                end,
            } => {
                if *next >= *end {
                    None
                } else {
                    let id = *next;
                    *next += 1;
                    Some(span_element(*parent, id, suppressed, *placement))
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
        // The first element is always the identity; an element built without
        // a placement reads None.
        let elements = PatternElements::new(vec![element(0), element(1)]);
        assert_eq!(
            elements.item(0).unwrap().transform(),
            Some(Matrix4::IDENTITY)
        );
        assert!(elements.item(1).unwrap().transform().is_none());
        // A span without a placement rule reads the same.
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
        // The span view allocates nothing until an element is read,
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

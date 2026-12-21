//! The typed collection pattern (§1.2, settled): one shared implementation drives every
//! feature-scoped collection, so every class inherits the same boundary behavior for free.
//!
//! - `item(index)` is zero-based; the index is compared **unsigned**, so a negative
//!   `i32::MIN`-style index (e.g. `SIZE_MAX` arriving as a wrapped value) is out of range →
//!   `None` + code 3.
//! - The index space is the collection's **live view** (finding 7): the recorded feature
//!   entries in creation order, tombstones skipped. `count()` is the live view's length, so
//!   `item(i)` resolves for every `i` below it that is not a broken entry.
//! - A broken entry — a recorded id whose feature is no longer live — → code 2
//!   (`EmptySlot`), reserved for exactly that case.
//! - `itemByName(name)` returns `None` + code 3 for a null name; otherwise the first exact
//!   case-sensitive match in collection order. An unknown or empty name returns `None`
//!   **without** an error; a broken entry met before a match returns code 2.
//! - `copyTo(target)` takes the header-only template, loops `i < count()` **re-reading
//!   `count()` each pass** (the target's list may grow during the loop) and forwards the
//!   indexed lookup's actual result — an item failure propagates (finding 8).
//!
//! Signed-int collections (LoftSections, LoftCenterLineOrRails) pass negative indices
//! through: a negative index is out of range → code 3, like any other miss.
//! Read-only collections (Box, Cylinder, Coil) expose `item`/`itemByName`/`count` only.
//! Sub-collections (FilletEdgeSets, FilletEdgeSetInputs, ChamferEdgeSets,
//! FullRoundFilletFaceSets, BRepCells) have no `itemByName`.
//!
//! Exception: `CombineFeatures.item` in a direct design returns `None` for every index
//! **without** recording an error (m-z §2).

use crate::error::FeatureError;
use crate::feature::FeatureId;

/// The kind of lookup a collection supports (drives which error a miss records).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollectionKind {
    /// A plain feature collection: misses record errors.
    Standard,
    /// A signed-int collection (LoftSections, LoftCenterLineOrRails): negative indices are
    /// in the domain but out of range → code 3, like any other miss.
    SignedInt,
    /// `CombineFeatures` in a direct design: `item` returns `None` for every index without
    /// recording an error (m-z §2).
    CombineDirect,
}

impl CollectionKind {
    /// Resolves a zero-based index against the collection's live view: the `Some(_)`
    /// entries in slot order, tombstones skipped (finding 7 — the arena keeps its
    /// tombstones for handle stability; the collection indexes the recorded entries).
    /// A broken entry (its feature is no longer live) records code 2; an out-of-range
    /// index records code 3. Returns `None` when the lookup failed.
    pub fn item(
        self,
        slots: &[Option<FeatureId>],
        live: impl Fn(FeatureId) -> bool,
        index: usize,
    ) -> Result<Option<&FeatureId>, FeatureError> {
        // Every recorded entry occupies one index, live or broken; tombstones occupy
        // none.
        for (seen, slot) in slots.iter().filter_map(Option::as_ref).enumerate() {
            if seen == index {
                return if live(*slot) {
                    Ok(Some(slot))
                } else {
                    Err(FeatureError::EmptySlot)
                };
            }
        }
        Err(FeatureError::BadIndex)
    }

    /// Resolves a name lookup against the live view's recorded entries, in slot order
    /// (tombstones skipped, finding 7). Returns `Ok(Some(id))` on the first exact
    /// case-sensitive match, `Ok(None)` for an unknown or empty name (no error), and
    /// `Err` for a broken entry met before a match.
    pub fn by_name(
        self,
        slots: &[Option<FeatureId>],
        name_of: impl Fn(FeatureId) -> String,
        live: impl Fn(FeatureId) -> bool,
        name: &str,
    ) -> Result<Option<FeatureId>, FeatureError> {
        for slot in slots.iter().filter_map(Option::as_ref) {
            if !live(*slot) {
                return Err(FeatureError::EmptySlot);
            }
            if name_of(*slot) == name {
                return Ok(Some(*slot));
            }
        }
        Ok(None)
    }
}

/// A typed, live-feature view over a slot vector. The shared implementation: every
/// feature-scoped collection in the map reuses this.
#[derive(Debug, Clone, Copy)]
pub struct TypedCollection<'a> {
    kind: CollectionKind,
    slots: &'a [Option<FeatureId>],
    live: fn(FeatureId) -> bool,
    name_of: fn(FeatureId) -> String,
}

impl<'a> TypedCollection<'a> {
    /// A collection view over `slots`. `live` tests whether an id is still a live feature;
    /// `name_of` reads a live feature's collection name.
    #[must_use]
    pub const fn new(
        kind: CollectionKind,
        slots: &'a [Option<FeatureId>],
        live: fn(FeatureId) -> bool,
        name_of: fn(FeatureId) -> String,
    ) -> Self {
        Self {
            kind,
            slots,
            live,
            name_of,
        }
    }

    /// The kind of collection this view is.
    #[must_use]
    pub const fn kind(self) -> CollectionKind {
        self.kind
    }

    /// The raw slot slice, in collection order.
    #[must_use]
    pub const fn slots(self) -> &'a [Option<FeatureId>] {
        self.slots
    }

    /// The number of entries in the collection's live view: the recorded feature ids in
    /// creation order, tombstones skipped (finding 7 — `item(i)` resolves for every `i`
    /// below `count()` that is not a broken entry, which reports code 2).
    #[must_use]
    pub fn count(&self) -> usize {
        self.slots.iter().filter(|s| s.is_some()).count()
    }

    /// `item(index)`: zero-based, unsigned-compared. `Err` carries the failure the call
    /// records (code 2 or 3) and the caller returns `None`.
    ///
    /// The `CombineDirect` kind is the m-z §2 exception: every index yields `None` with no
    /// error recorded — the caller skips recording on that path.
    pub fn item(&self, index: usize) -> Result<Option<FeatureId>, FeatureError> {
        match self.kind {
            CollectionKind::CombineDirect => Ok(None),
            _ => self
                .kind
                .item(self.slots, self.live, index)
                .map(|opt| opt.copied()),
        }
    }

    /// `itemByName(name)`: first exact case-sensitive match in collection order; `Ok(None)`
    /// (no error) for an unknown or empty name.
    pub fn item_by_name(&self, name: &str) -> Result<Option<FeatureId>, FeatureError> {
        if name.is_empty() {
            // An empty name matches nothing and records no error (§1.2).
            return Ok(None);
        }
        self.kind.by_name(self.slots, self.name_of, self.live, name)
    }
}

/// The `copyTo` loop (§1.2): `copyTo(target)` takes the header-only template and loops
/// `i < count()` **re-reading `count()` each pass**, because copying a feature may append
/// to the target (linked features), which the loop must keep up with. `item` is the
/// collection's indexed lookup — the loop forwards its actual result to `push` (finding
/// 8: a collection holding feature ID 7 copies ID 7, never an index-fabricated id), and
/// an item failure propagates instead of being swallowed. `push` appends one feature id
/// to the target; it returns `false` when the target refused the append.
pub fn copy_to<F, G>(
    count: F,
    mut item: G,
    mut push: impl FnMut(FeatureId) -> bool,
) -> Result<usize, FeatureError>
where
    F: Fn() -> usize,
    G: FnMut(usize) -> Result<FeatureId, FeatureError>,
{
    let mut copied = 0;
    let mut i = 0;
    loop {
        let n = count();
        if i >= n {
            break;
        }
        let id = item(i)?;
        if !push(id) {
            break;
        }
        i += 1;
        copied += 1;
    }
    Ok(copied)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;

    fn live(_: FeatureId) -> bool {
        true
    }
    fn name_of(_: FeatureId) -> String {
        String::new()
    }

    #[test]
    fn unsigned_comparison_sends_size_max_out_of_range() {
        let slots = [
            Some(FeatureId(ComponentId::NULL, 0)),
            Some(FeatureId(ComponentId::NULL, 1)),
        ];
        let coll = TypedCollection::new(CollectionKind::Standard, &slots, live, name_of);
        assert_eq!(coll.count(), 2);
        let err = coll.item(usize::MAX).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // Signed collections treat a negative index the same way.
        let coll = TypedCollection::new(CollectionKind::SignedInt, &slots, live, name_of);
        let err = coll.item(usize::MAX).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn tombstones_drop_out_of_the_index_space() {
        // Finding 7: add two features and delete the first — the surviving feature is
        // reachable through the tombstone: count() stays 1, item(0) and itemByName reach
        // it, and the index above the live view is out of range (code 3).
        let slots = [None, Some(FeatureId(ComponentId::NULL, 1))];
        fn named(id: FeatureId) -> String {
            format!("Extrude{}", id.index() + 1)
        }
        let coll = TypedCollection::new(CollectionKind::Standard, &slots, live, named);
        assert_eq!(coll.count(), 1);
        assert_eq!(coll.item(0).unwrap(), Some(FeatureId(ComponentId::NULL, 1)));
        assert_eq!(
            coll.item(1).unwrap_err().code(),
            crate::error::FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            coll.item_by_name("Extrude2").unwrap(),
            Some(FeatureId(ComponentId::NULL, 1))
        );
    }

    #[test]
    fn broken_entry_before_match_records_code_2() {
        // Finding 7: EmptySlot is reserved for the broken entry — a recorded id whose
        // feature is no longer live. Tombstones are skipped, not errors.
        let slots = [
            None,
            Some(FeatureId(ComponentId::NULL, 7)),
            Some(FeatureId(ComponentId::NULL, 8)),
        ];
        fn dead(id: FeatureId) -> bool {
            id.index() != 7
        }
        let coll = TypedCollection::new(CollectionKind::Standard, &slots, dead, name_of);
        let err = coll.item_by_name("anything").unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        // The broken entry occupies index 0 of the live view; item() reaches it and
        // records code 2, the entry after it resolves.
        assert_eq!(
            coll.item(0).unwrap_err().code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        assert_eq!(coll.count(), 2);
        assert!(coll.item(1).is_ok());
    }

    #[test]
    fn empty_name_matches_nothing_without_error() {
        let slots = [Some(FeatureId(ComponentId::NULL, 0))];
        let coll = TypedCollection::new(CollectionKind::Standard, &slots, live, name_of);
        assert_eq!(coll.item_by_name("").unwrap(), None);
    }

    #[test]
    fn combine_direct_item_returns_none_without_error() {
        // m-z §2: CombineFeatures.item in a direct design.
        let slots = [Some(FeatureId(ComponentId::NULL, 0))];
        let coll = TypedCollection::new(CollectionKind::CombineDirect, &slots, live, name_of);
        assert_eq!(coll.item(0).unwrap(), None);
    }

    #[test]
    fn copy_to_rereads_count_each_pass() {
        // The target grows while copying: the loop must keep up.
        use std::cell::Cell;
        let pushed = Cell::new(0);
        let n = Cell::new(2);
        let copied = copy_to(
            || n.get(),
            |i| Ok(FeatureId(ComponentId::NULL, i as u64)),
            |_id| {
                pushed.set(pushed.get() + 1);
                if pushed.get() == 2 {
                    n.set(5); // the target appended more features mid-copy
                }
                true
            },
        )
        .unwrap();
        assert_eq!(copied, 5);
        assert_eq!(pushed.get(), 5);
    }

    #[test]
    fn copy_to_forwards_actual_ids_not_indices() {
        // Finding 8: a one-element collection holding feature ID 7 forwards ID 7 — the
        // old helper fabricated ID 0 from the collection index. The destination sees the
        // actual id.
        let slots = [None, Some(FeatureId(ComponentId::NULL, 7))];
        let coll = TypedCollection::new(CollectionKind::Standard, &slots, live, name_of);
        let mut received = Vec::new();
        let copied = copy_to(
            || coll.count(),
            |i| {
                coll.item(i)
                    .and_then(|id| id.ok_or(FeatureError::EmptySlot))
            },
            |id| {
                received.push(id);
                true
            },
        )
        .unwrap();
        assert_eq!(copied, 1);
        assert_eq!(received, vec![FeatureId(ComponentId::NULL, 7)]);
    }

    #[test]
    fn copy_to_propagates_the_item_failure() {
        // Finding 8: the loop forwards item()'s failure instead of swallowing it — the
        // entries before the failure were pushed, then the loop stops with the error.
        let mut received = Vec::new();
        let err = copy_to(
            || 3,
            |i| match i {
                2 => Err(FeatureError::EmptySlot),
                i => Ok(FeatureId(ComponentId::NULL, i as u64)),
            },
            |id| {
                received.push(id);
                true
            },
        )
        .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        assert_eq!(received.len(), 2);
    }
}

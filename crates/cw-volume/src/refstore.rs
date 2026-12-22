//! `refstore`: `NaVF::AvkRefStore` — the reference store of one model and the custom-SDF
//! callback registry (sections 10.1/10.2).
//!
//! `registerCustomSDFCallback(id, callback)` registers a client-implemented SDF provider
//! under a string id, referenced by `GeometryGraphNodeProperty.customSDFCallbackID`. The
//! id is hashed and looked up in the model's reference store (lookup layout and
//! **existing-entry reuse** recorded in the registry): the new handler replaces the old
//! one on that entry, so a duplicate id silently rebinds and the call returns true
//! (UNCERTAIN-51 resolved). Registration is per model (per reference store), not global,
//! and the call has **no timeline-marker precondition**. The raw API stores a non-owning
//! raw pointer (storage recorded in the registry), so the client must keep the handler
//! alive until it is unregistered — modelled here with the `'store` lifetime on
//! [`AvkRefStore`].
//!
//! The handler's two pure virtuals (§10.2): `boundingBox` writes the extent of the field
//! into a box object and returns true when that extent is meaningful (the host queries it
//! only occasionally and ignores the bool); `signedDistanceAt` returns the signed distance
//! at a point — every built-in SDF node is negative inside and positive outside, and the
//! host forwards the callback value unchanged (no sign flip). The host may call the
//! distance method many times and may call it concurrently, so implementations must be
//! fast and safe to run in parallel (`Send + Sync` here). The coordinate frame passed to
//! the callback, how downstream evaluation uses the box and the call count/order/batching/
//! threading are open (U-52/U-52b, test `uncertain_callback_frame`).

use std::sync::Arc;

use crate::error::VolumeError;
use crate::types::Point3D;

/// The client-implemented handler (`CustomSDFCallbackEventHandler`, §10.2): two pure
/// virtuals the client subclasses.
pub trait CustomSDFCallbackEventHandler: Send + Sync {
    /// `boundingBox(bboxOut)`: writes the extent of the field into the box and returns
    /// true when that extent is meaningful. The host queries it only occasionally and
    /// ignores the returned bool: a handler that returns false without writing the box
    /// yields a degenerate box at the origin rather than an error.
    fn bounding_box(&self, bbox_out: &mut BoundingBoxOut) -> bool;

    /// `signedDistanceAt(x, y, z)`: the signed distance at the point, in cm in the
    /// model's component space. Negative inside, positive outside (the host does not
    /// flip the sign). The host may call it many times and concurrently.
    fn signed_distance_at(&self, x: f64, y: f64, z: f64) -> f64;
}

/// The box object the host passes to `boundingBox` (§10.2). The box adapter creates it
/// with both corner points at (0, 0, 0), passes it to the handler, ignores the returned
/// bool and then reads the corner points back (the adapter sequence and readback layout
/// recorded in the registry).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBoxOut {
    /// The minimum corner.
    pub min: Point3D,
    /// The maximum corner.
    pub max: Point3D,
}

impl BoundingBoxOut {
    /// The box the adapter creates before calling the handler: both corners at the
    /// origin, so a handler that never writes it yields this degenerate box.
    #[must_use]
    pub fn new() -> Self {
        Self {
            min: Point3D {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            max: Point3D {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        }
    }
}

impl Default for BoundingBoxOut {
    fn default() -> Self {
        Self::new()
    }
}

/// One reference-store entry: the id the client registered under and the handler the
/// entry currently points at (the raw API's non-owning pointer, modelled as a shared
/// reference so the entry can replace it on re-registration).
#[derive(Clone)]
struct Entry {
    id: String,
    handler: Arc<dyn CustomSDFCallbackEventHandler>,
}

impl std::fmt::Debug for Entry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Entry")
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

/// `NaVF::AvkRefStore`: the reference store of one model. Registration is per model (per
/// reference store), not global.
#[derive(Clone, Debug, Default)]
pub struct AvkRefStore {
    entries: Vec<Entry>,
}

impl AvkRefStore {
    /// An empty store.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `ensureRefFromCustomCallback`: the id is hashed and looked up; an entry that
    /// already exists is **reused** and the new handler replaces the old one on it
    /// (`setCustomCallbackSDF`), so a duplicate id silently rebinds. Returns true on
    /// success; the call only fails through internal errors (code 2), which the local
    /// model does not produce.
    pub fn ensure_ref_from_custom_callback(
        &mut self,
        id: &str,
        handler: Arc<dyn CustomSDFCallbackEventHandler>,
    ) -> Result<bool, VolumeError> {
        if let Some(entry) = self.entries.iter_mut().find(|e| e.id == id) {
            entry.handler = handler;
        } else {
            self.entries.push(Entry {
                id: id.to_owned(),
                handler,
            });
        }
        Ok(true)
    }

    /// `removeRefFromCustomCallback`: true when an entry with that id existed and was
    /// removed, **false for an unknown id** (not an error).
    pub fn remove_ref_from_custom_callback(&mut self, id: &str) -> bool {
        let before = self.entries.len();
        self.entries.retain(|e| e.id != id);
        self.entries.len() != before
    }

    /// The handler registered under the id, if any: the distance adapter forwards
    /// (x, y, z) unchanged to it.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&Arc<dyn CustomSDFCallbackEventHandler>> {
        self.entries.iter().find(|e| e.id == id).map(|e| &e.handler)
    }

    /// The ids currently registered, in insertion order.
    #[must_use]
    pub fn ids(&self) -> Vec<&str> {
        self.entries.iter().map(|e| e.id.as_str()).collect()
    }

    /// How many distinct ids are registered.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether no id is registered.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A handler that counts calls.
    struct CountingHandler {
        calls: AtomicUsize,
    }

    impl CountingHandler {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                calls: AtomicUsize::new(0),
            })
        }
    }

    impl CustomSDFCallbackEventHandler for CountingHandler {
        fn bounding_box(&self, _bbox_out: &mut BoundingBoxOut) -> bool {
            // Returns false without writing the box (the degenerate-box case).
            false
        }

        fn signed_distance_at(&self, x: f64, y: f64, z: f64) -> f64 {
            self.calls.fetch_add(1, Ordering::Relaxed);
            x + y + z
        }
    }

    /// A handler that writes a real extent into the box.
    struct WritingHandler;

    impl CustomSDFCallbackEventHandler for WritingHandler {
        fn bounding_box(&self, bbox_out: &mut BoundingBoxOut) -> bool {
            bbox_out.min = Point3D {
                x: -1.0,
                y: -2.0,
                z: -3.0,
            };
            bbox_out.max = Point3D {
                x: 4.0,
                y: 5.0,
                z: 6.0,
            };
            true
        }

        fn signed_distance_at(&self, _x: f64, _y: f64, _z: f64) -> f64 {
            -1.0
        }
    }

    #[test]
    fn register_then_lookup_forwards_unchanged() {
        let mut store = AvkRefStore::new();
        let handler = CountingHandler::new();
        assert!(
            store
                .ensure_ref_from_custom_callback("cb1", handler.clone())
                .unwrap()
        );
        assert_eq!(store.len(), 1);
        assert_eq!(store.ids(), vec!["cb1"]);
        // The distance adapter forwards (x, y, z) unchanged: the value comes back as the
        // handler returned it (negative inside is the handler's own convention).
        let found = store.get("cb1").unwrap();
        assert_eq!(found.signed_distance_at(1.0, 2.0, 3.0), 6.0);
        assert_eq!(handler.calls.load(Ordering::Relaxed), 1);
        // An unknown id is None.
        assert!(store.get("other").is_none());
    }

    #[test]
    fn duplicate_id_silently_rebinds() {
        let mut store = AvkRefStore::new();
        let first = CountingHandler::new();
        let second = CountingHandler::new();
        assert!(
            store
                .ensure_ref_from_custom_callback("cb", first.clone())
                .unwrap()
        );
        // The existing entry is reused and the new handler replaces the old one: the
        // call returns true and the store still holds one entry.
        assert!(
            store
                .ensure_ref_from_custom_callback("cb", second.clone())
                .unwrap()
        );
        assert_eq!(store.len(), 1);
        assert_eq!(store.ids(), vec!["cb"]);
        let found = store.get("cb").unwrap();
        found.signed_distance_at(1.0, 0.0, 0.0);
        // Only the new handler sees the call.
        assert_eq!(first.calls.load(Ordering::Relaxed), 0);
        assert_eq!(second.calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn unregister_unknown_id_is_false_not_an_error() {
        let mut store = AvkRefStore::new();
        let handler = CountingHandler::new();
        store
            .ensure_ref_from_custom_callback("cb", handler)
            .unwrap();
        // True when an entry existed and was removed.
        assert!(store.remove_ref_from_custom_callback("cb"));
        assert!(store.is_empty());
        // False for an unknown id — not an error.
        assert!(!store.remove_ref_from_custom_callback("cb"));
        assert!(!store.remove_ref_from_custom_callback("never"));
    }

    #[test]
    fn box_adapter_ignores_the_bool_and_reads_the_corners() {
        // The degenerate case: a handler that returns false without writing the box
        // yields the degenerate box at the origin rather than an error.
        let mut store = AvkRefStore::new();
        store
            .ensure_ref_from_custom_callback("deg", CountingHandler::new())
            .unwrap();
        let mut box_out = BoundingBoxOut::new();
        assert_eq!(box_out, BoundingBoxOut::new()); // both corners (0, 0, 0)
        let handler = store.get("deg").unwrap().clone();
        let returned = handler.bounding_box(&mut box_out);
        assert!(!returned); // the bool is ignored by the adapter
        assert_eq!(box_out.min.x, 0.0);
        assert_eq!(box_out.max.z, 0.0);
        // A handler that writes the box: the written corners are read back.
        let mut store2 = AvkRefStore::new();
        store2
            .ensure_ref_from_custom_callback("w", Arc::new(WritingHandler))
            .unwrap();
        let mut box_out2 = BoundingBoxOut::new();
        let handler2 = store2.get("w").unwrap().clone();
        assert!(handler2.bounding_box(&mut box_out2));
        assert_eq!(
            box_out2.min,
            Point3D {
                x: -1.0,
                y: -2.0,
                z: -3.0
            }
        );
        assert_eq!(
            box_out2.max,
            Point3D {
                x: 4.0,
                y: 5.0,
                z: 6.0
            }
        );
    }

    #[test]
    fn concurrent_calls_are_tolerated() {
        // The host may call the handler concurrently; implementations must be safe to
        // run in parallel (the trait is Send + Sync).
        let handler = CountingHandler::new();
        let mut store = AvkRefStore::new();
        store
            .ensure_ref_from_custom_callback("cb", handler.clone())
            .unwrap();
        let shared = store.get("cb").unwrap().clone();
        let mut handles = Vec::new();
        for _ in 0..4 {
            let h = shared.clone();
            handles.push(std::thread::spawn(move || {
                for i in 0..25 {
                    h.signed_distance_at(i as f64, 0.0, 0.0);
                }
            }));
        }
        for h in handles {
            h.join().unwrap();
        }
        assert_eq!(handler.calls.load(Ordering::Relaxed), 100);
    }

    // --- UNCERTAIN pins (ignored; differential confirmation) -------------------------------

    /// U-52/U-52b: the coordinate frame passed to the callback, whether evaluation or
    /// rendering is clipped to the reported box, how downstream evaluation uses the box
    /// (including the degenerate box at the origin), what happens when the callback
    /// throws, and the call count/order/batching/threading are open. The crate forwards
    /// the callback value unchanged and tolerates concurrent calls. Compare against
    /// Fusion with a logging handler: the frame the callback receives, the box the host
    /// clips to, the throw behaviour and the call pattern.
    /// U-52/U-52b (item 8): the callback shape is settled; frame, clipping, throw
    /// behaviour and scheduling stand open. Settled (2026-12-21, decompiled):
    /// `NaVF::CustomCallbackSDF` (NaVolField10; dump-line locator and member layout
    /// recorded in the registry) carries a box
    /// callback `()→SDFBBox` plus an SDF callback `(double,double,double)→double`.
    /// `AvkRefSDFCustom::getCustomCallbackSDF` /
    /// `setCustomCallbackSDF` wrap/unwrap it. Callbacks receive bare
    /// (x, y, z) triples; the coordinate frame, box clipping, throw behaviour and call
    /// count/order/batching/threading are kernel-side and runtime-only. The crate
    /// forwards the callback value unchanged and tolerates concurrent calls. Compare
    /// against Fusion with a logging handler: the frame the callback receives, the box
    /// the host clips to, the throw behaviour and the call pattern.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_callback_frame() {
        let mut store = AvkRefStore::new();
        let handler = CountingHandler::new();
        store
            .ensure_ref_from_custom_callback("cb", handler.clone())
            .unwrap();
        // Settled part: value forwarding and the degenerate-box read-back.
        let found = store.get("cb").unwrap();
        assert_eq!(found.signed_distance_at(1.0, 1.0, 1.0), 3.0);
        let mut box_out = BoundingBoxOut::new();
        found.bounding_box(&mut box_out);
        assert_eq!(box_out, BoundingBoxOut::new());
        // Open part: the frame, the clipping, the throw behaviour and the call pattern.
    }
}

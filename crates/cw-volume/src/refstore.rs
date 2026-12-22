//! `refstore`: [`ReferenceStore`] — the reference store of one model and the custom-SDF
//! callback registry.
//!
//! `registerCustomSDFCallback(id, callback)` registers a client-implemented SDF provider
//! under a string id, referenced by `GeometryGraphNodeProperty.customSDFCallbackID`.
//! Registering an id that is already registered succeeds and returns true; the new handler
//! replaces the old one. Registration is per model, not global, and the call has **no
//! timeline-marker precondition**. The client must keep the handler alive until it is
//! unregistered.
//!
//! The handler's two methods: `boundingBox` writes the extent of the field into a box that
//! starts with both corners at the origin; the returned bool is ignored and the corners are
//! read back unchanged. The box only reports the field's extent: evaluation is never
//! clipped to it. `signedDistanceAt` receives the point of the `ReferencedGeometrySDF` node
//! that references the id, already mapped by the node's transform references (see
//! [`crate::eval::referenced`]), in centimetres; its value is passed through unchanged — no
//! clipping, no NaN check, no sign flip. Evaluation calls it once per sample point per path
//! through the node, in sample order, on the calling thread; a handler that panics fails
//! the evaluation with code 1. Handlers are `Send + Sync` so hosts may share them.
//!
//! An entry restored from a saved model whose id has not been registered again in this
//! session is **blank**: distance 0 everywhere and the box (0, 0, 0)–(1, 1, 1). Unregistering
//! removes the entry, so nodes that still reference the id become unusable (code 22).

use std::sync::Arc;

use crate::error::VolumeError;
use crate::properties::StoredPath;
use crate::types::Point3D;

/// What a referenced-geometry node needs its stored paths to resolve to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryNeed {
    /// Geometry with a signed distance field (`ReferencedGeometrySDF`).
    DistanceField,
    /// A curve (`ReferencedCurveLength`, `ReferencedCurveUVW`).
    Curve,
    /// A surface (`ReferencedSurfaceUVW`).
    Surface,
    /// A bounded surface (`ReferencedBoundedSurfaceUVW`).
    BoundedSurface,
    /// Geometry with an axis (`ReferencedAxialDistance`).
    Axis,
}

/// The host's geometry queries behind the referenced-geometry and texture nodes. The
/// volumetric model stores geometry as object paths; the host resolves them against the
/// document and answers the distance and parameter queries in model space (cm). Points are
/// already mapped by the node's transform references.
pub trait GeometryResolver: Send + Sync {
    /// Whether the stored paths resolve to geometry of the needed kind.
    fn resolves(&self, paths: &[StoredPath], need: GeometryNeed) -> bool;

    /// The signed distance (negative inside) of the referenced geometry at `q`. `band` is the
    /// half-width `|thin band limit|` of the band the distance is built for, `None` when the
    /// limit is 0.
    fn signed_distance(&self, paths: &[StoredPath], q: Point3D, band: Option<f64>) -> f64;

    /// The length along the referenced curve to the point closest to `q` (normalised to the
    /// curve length, or the curve parameter, when asked).
    fn curve_length(
        &self,
        paths: &[StoredPath],
        q: Point3D,
        normalize: bool,
        use_param: bool,
    ) -> f64;

    /// The curve coordinates of `q` about the referenced curve.
    fn curve_uvw(&self, paths: &[StoredPath], q: Point3D, normalize_length: bool) -> Point3D;

    /// The surface coordinates of `q` about the referenced surface and, for a bounded surface,
    /// the in-bounds distance.
    fn surface_uvw(
        &self,
        paths: &[StoredPath],
        q: Point3D,
        normalize_uv: bool,
        thin_band: f64,
    ) -> (Point3D, f64);

    /// The closest point on the referenced axis and the signed distance from it.
    fn axial_distance(
        &self,
        paths: &[StoredPath],
        q: Point3D,
        axis: i64,
        perpendicular: bool,
        thin_band: f64,
    ) -> (Point3D, f64);

    /// Whether a texture reference id resolves to an image.
    fn texture_resolves(&self, id: &str) -> bool;
}

/// The references an evaluation resolves against: the model's reference store and the
/// host's geometry resolver, if one is installed (without one, no geometry path resolves).
#[derive(Clone, Copy)]
pub struct ReferenceEnv<'a> {
    /// The custom SDF callback store.
    pub store: &'a ReferenceStore,
    /// The host's geometry resolver.
    pub geometry: Option<&'a dyn GeometryResolver>,
}

/// The store of an environment with no references.
static EMPTY_STORE: ReferenceStore = ReferenceStore::new();

impl ReferenceEnv<'static> {
    /// An environment with no custom SDFs and no geometry resolver.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            store: &EMPTY_STORE,
            geometry: None,
        }
    }
}

impl std::fmt::Debug for ReferenceEnv<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ReferenceEnv")
            .field("store", self.store)
            .field("geometry", &self.geometry.is_some())
            .finish()
    }
}

/// The client-implemented handler (`CustomSDFCallbackEventHandler`): two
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

/// The box object passed to `boundingBox`. A handler that never writes the box yields a
/// degenerate box at the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBoxOut {
    /// The minimum corner.
    pub min: Point3D,
    /// The maximum corner.
    pub max: Point3D,
}

impl BoundingBoxOut {
    /// A new box: both corners at the origin, so a handler that never writes it yields
    /// this degenerate box.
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

/// One store entry: the id and its current handler (replaced on re-registration), or no
/// handler for a blank entry restored from a saved model.
#[derive(Clone)]
struct Entry {
    id: String,
    handler: Option<Arc<dyn CustomSDFCallbackEventHandler>>,
}

impl std::fmt::Debug for Entry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Entry")
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

/// The reference store of one model. Registration is per model, not global.
#[derive(Clone, Debug, Default)]
pub struct ReferenceStore {
    entries: Vec<Entry>,
}

impl ReferenceStore {
    /// An empty store.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    /// Registers `handler` under `id`. An id that is already registered gets the new
    /// handler. Returns true on success; the call only fails through internal errors
    /// (code 2), which this crate does not produce.
    pub fn register_callback(
        &mut self,
        id: &str,
        handler: Arc<dyn CustomSDFCallbackEventHandler>,
    ) -> Result<bool, VolumeError> {
        if let Some(entry) = self.entries.iter_mut().find(|e| e.id == id) {
            entry.handler = Some(handler);
        } else {
            self.entries.push(Entry {
                id: id.to_owned(),
                handler: Some(handler),
            });
        }
        Ok(true)
    }

    /// Restores an entry from a saved model: blank until its id is registered again.
    pub fn restore_blank(&mut self, id: &str) {
        if !self.contains(id) {
            self.entries.push(Entry {
                id: id.to_owned(),
                handler: None,
            });
        }
    }

    /// Whether an entry (registered or blank) exists for the id.
    #[must_use]
    pub fn contains(&self, id: &str) -> bool {
        self.entries.iter().any(|e| e.id == id)
    }

    /// The signed distance of the entry at `(x, y, z)`: `None` when no entry has the id;
    /// 0 for a blank entry; otherwise the handler's value unchanged. A handler that panics
    /// fails with code 1.
    pub fn signed_distance(
        &self,
        id: &str,
        x: f64,
        y: f64,
        z: f64,
    ) -> Option<Result<f64, VolumeError>> {
        let entry = self.entries.iter().find(|e| e.id == id)?;
        Some(match &entry.handler {
            None => Ok(0.0),
            Some(h) => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                h.signed_distance_at(x, y, z)
            }))
            .map_err(|_| VolumeError::Unexpected("the custom SDF handler failed")),
        })
    }

    /// The extent the entry reports: `None` when no entry has the id; (0, 0, 0)–(1, 1, 1)
    /// for a blank entry; otherwise the box the handler wrote into a box starting at the
    /// origin (its bool is ignored). A handler that panics fails with code 1.
    pub fn bounding_box(&self, id: &str) -> Option<Result<BoundingBoxOut, VolumeError>> {
        let entry = self.entries.iter().find(|e| e.id == id)?;
        Some(match &entry.handler {
            None => Ok(BoundingBoxOut {
                min: Point3D::new(0.0, 0.0, 0.0),
                max: Point3D::new(1.0, 1.0, 1.0),
            }),
            Some(h) => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let mut out = BoundingBoxOut::new();
                h.bounding_box(&mut out);
                out
            }))
            .map_err(|_| VolumeError::Unexpected("the custom SDF handler failed")),
        })
    }

    /// Unregisters `id`: true when an entry with that id existed and was
    /// removed, **false for an unknown id** (not an error).
    pub fn unregister_callback(&mut self, id: &str) -> bool {
        let before = self.entries.len();
        self.entries.retain(|e| e.id != id);
        self.entries.len() != before
    }

    /// The handler registered under the id, if any (a blank entry has none).
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&Arc<dyn CustomSDFCallbackEventHandler>> {
        self.entries
            .iter()
            .find(|e| e.id == id)
            .and_then(|e| e.handler.as_ref())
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
        let mut store = ReferenceStore::new();
        let handler = CountingHandler::new();
        assert!(store.register_callback("cb1", handler.clone()).unwrap());
        assert_eq!(store.len(), 1);
        assert_eq!(store.ids(), vec!["cb1"]);
        // The host forwards (x, y, z) unchanged: the value comes back as the
        // handler returned it (negative inside is the handler's own convention).
        let found = store.get("cb1").unwrap();
        assert_eq!(found.signed_distance_at(1.0, 2.0, 3.0), 6.0);
        assert_eq!(handler.calls.load(Ordering::Relaxed), 1);
        // An unknown id is None.
        assert!(store.get("other").is_none());
    }

    #[test]
    fn duplicate_id_silently_rebinds() {
        let mut store = ReferenceStore::new();
        let first = CountingHandler::new();
        let second = CountingHandler::new();
        assert!(store.register_callback("cb", first.clone()).unwrap());
        // Crate behaviour: re-registering replaces the handler; the call returns true and
        // the store still holds one entry.
        assert!(store.register_callback("cb", second.clone()).unwrap());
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
        let mut store = ReferenceStore::new();
        let handler = CountingHandler::new();
        store.register_callback("cb", handler).unwrap();
        // True when an entry existed and was removed.
        assert!(store.unregister_callback("cb"));
        assert!(store.is_empty());
        // False for an unknown id — not an error.
        assert!(!store.unregister_callback("cb"));
        assert!(!store.unregister_callback("never"));
    }

    #[test]
    fn box_adapter_ignores_the_bool_and_reads_the_corners() {
        // The degenerate case: a handler that returns false without writing the box
        // yields the degenerate box at the origin rather than an error.
        let mut store = ReferenceStore::new();
        store
            .register_callback("deg", CountingHandler::new())
            .unwrap();
        let mut box_out = BoundingBoxOut::new();
        assert_eq!(box_out, BoundingBoxOut::new()); // both corners (0, 0, 0)
        let handler = store.get("deg").unwrap().clone();
        let returned = handler.bounding_box(&mut box_out);
        assert!(!returned); // the bool is ignored
        assert_eq!(box_out.min.x, 0.0);
        assert_eq!(box_out.max.z, 0.0);
        // A handler that writes the box: the written corners are read back.
        let mut store2 = ReferenceStore::new();
        store2
            .register_callback("w", Arc::new(WritingHandler))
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
        let mut store = ReferenceStore::new();
        store.register_callback("cb", handler.clone()).unwrap();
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

    /// A handler that panics.
    struct PanickingHandler;

    impl CustomSDFCallbackEventHandler for PanickingHandler {
        fn bounding_box(&self, _bbox_out: &mut BoundingBoxOut) -> bool {
            panic!("box failure")
        }

        fn signed_distance_at(&self, _x: f64, _y: f64, _z: f64) -> f64 {
            panic!("distance failure")
        }
    }

    #[test]
    fn distance_is_passed_through_unclipped_and_the_box_is_read_back() {
        let mut store = ReferenceStore::new();
        store
            .register_callback("cb", CountingHandler::new())
            .unwrap();
        assert_eq!(
            store.signed_distance("cb", 1.0, 1.0, 1.0).unwrap().unwrap(),
            3.0
        );
        // Far outside any box: no clipping.
        assert_eq!(
            store
                .signed_distance("cb", 100.0, 0.0, 0.0)
                .unwrap()
                .unwrap(),
            100.0
        );
        // A handler that writes nothing reads back the box at the origin.
        assert_eq!(
            store.bounding_box("cb").unwrap().unwrap(),
            BoundingBoxOut::new()
        );
        assert!(store.signed_distance("other", 0.0, 0.0, 0.0).is_none());
    }

    #[test]
    fn blank_entries_and_panicking_handlers() {
        let mut store = ReferenceStore::new();
        store.restore_blank("saved");
        assert!(store.contains("saved"));
        assert!(store.get("saved").is_none());
        assert_eq!(
            store
                .signed_distance("saved", 5.0, 6.0, 7.0)
                .unwrap()
                .unwrap(),
            0.0
        );
        let b = store.bounding_box("saved").unwrap().unwrap();
        assert_eq!(b.min, Point3D::new(0.0, 0.0, 0.0));
        assert_eq!(b.max, Point3D::new(1.0, 1.0, 1.0));
        // Registering the id again replaces the blank entry.
        store
            .register_callback("saved", CountingHandler::new())
            .unwrap();
        assert_eq!(
            store
                .signed_distance("saved", 1.0, 2.0, 3.0)
                .unwrap()
                .unwrap(),
            6.0
        );
        assert_eq!(store.len(), 1);
        // A panicking handler fails with code 1.
        store
            .register_callback("bad", Arc::new(PanickingHandler))
            .unwrap();
        let err = store
            .signed_distance("bad", 0.0, 0.0, 0.0)
            .unwrap()
            .unwrap_err();
        assert_eq!(err.code(), crate::error::VolumeErrorCode::UnexpectedError);
        let err = store.bounding_box("bad").unwrap().unwrap_err();
        assert_eq!(err.code(), crate::error::VolumeErrorCode::UnexpectedError);
    }
}

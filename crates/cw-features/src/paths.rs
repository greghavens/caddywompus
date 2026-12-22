//! The path-chaining surface (M-Z §6): the `ChainedCurveOptions` enum and the
//! `Path::create` / `Path::addCurves` single-entity builder rules, settled
//! from the round-3 catch-up (`FusionXLayer10` single-entity path builder
//! `1804b19f0`, factory check `1804b0fb0`, source `XLayerPath.cpp`).
//!
//! The `Path` and `PathEntity` types themselves live in [`crate::loft`] (§6.1
//! is where they are documented; loft/sweep/pipe consume them). This module
//! adds the chaining API surface:
//!
//! - §6.1 `ChainedCurveOptions` values 0..=4: `noChainedCurves`,
//!   `connectedChainedCurves`, `tangentChainedCurves`, `openEdgesChainedCurves`,
//!   `tangentAndOpenEdgesChainedCurves`.
//! - §6.1 `create(curves, chainOptions)`: `curves` is one SketchCurve, one
//!   BRepEdge or an ObjectCollection of sketch entities and BRep edges; an
//!   object that is none of those is rejected with code 3 naming the curves
//!   argument (factory check `1804b0fb0`), and the factory requires
//!   `chainOptions` to be passed as an enum argument. A wrong option for the
//!   input kind is an error, not a silent fallback (builder `1804b19f0`):
//!   - SketchCurve: option 0 uses the curve alone; 1 and 2 call
//!     `Sketch::findConnectedCurvesImp` ("tangent only" true for 2); **3 and 4
//!     fail with code 3**.
//!   - BRepEdge: if the edge's curve is closed, or the option is 0, the edge
//!     alone is used and the option is otherwise ignored (a closed edge never
//!     fails on the option). 2 gathers tangent-connected edges. 3 requires the
//!     edge to be a free (boundary) edge of an open body, otherwise code 3,
//!     then gathers the connected free edges. 4 requires a free edge as well
//!     and keeps only tangent-connected free edges. **Option 1 with a
//!     non-closed edge fails with code 3.**
//!   - ObjectCollection: `chainOptions` is ignored; exactly the given curves
//!     are used, and they must meet end to end.
//! - §6.1 `addCurves(curves, chainOptions) -> bool`: appends curves using the
//!   same rules.
//!
//! The neighbour search (connected/tangent curves, free-edge gathering, the
//! closed-curve and free-edge preconditions) is a BRep property this layer
//! cannot read: the model stores the input entities alone and applies the
//! option/kind validity rules only (capture items, `UNCERTAIN.md`).
//!
//! §6.2 `PathEntity` members `curve`/`curveType` (Curve3D geometry),
//! `parentPath` and `isOpposedToEntity` are kernel properties; the handle
//! layer carries no geometry (the existing `PathEntity` already carries the
//! source entity via its variants).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the neighbour-search results (CF-142), the BRepEdge
//! option-1 closed-edge exception (CF-143), the BRepEdge option-3/4 free-edge
//! precondition (CF-144) and the collection end-to-end/closedness rules
//! (CF-145).

use cw_topology::EdgeId;

use crate::error::{FeatureError, record_feature_error};
use crate::loft::{Path, PathEntity, SketchCurveId};

// ---------------------------------------------------------------------------
// The chain-options enum (§6.1)
// ---------------------------------------------------------------------------

/// `ChainedCurveOptions` (§6.1): which neighbours a single-curve input pulls
/// in. The factory requires the argument to be one of these enum values
/// (`1804b0fb0`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum ChainedCurveOptions {
    /// `noChainedCurves` (0): none; the path is just the input curve. Applies
    /// to sketch curves and edges.
    #[default]
    NoChainedCurves = 0,
    /// `connectedChainedCurves` (1): every curve touching end to end,
    /// whatever the angle at the joint. Sketch curves only (option 1 with a
    /// non-closed BRep edge fails with code 3, `1804b19f0`).
    ConnectedChainedCurves = 1,
    /// `tangentChainedCurves` (2): curves touching end to end **and** tangent
    /// at the joint. Sketch curves and edges.
    TangentChainedCurves = 2,
    /// `openEdgesChainedCurves` (3): edges touching end to end that are open
    /// (boundary) edges of an open BRepBody. Edges only.
    OpenEdgesChainedCurves = 3,
    /// `tangentAndOpenEdgesChainedCurves` (4): like 3, but the joint must also
    /// be tangent. Edges only.
    TangentAndOpenEdgesChainedCurves = 4,
}

impl ChainedCurveOptions {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=4) gives
    /// `None` (the factory rejects anything that is not an enum argument,
    /// `1804b0fb0`).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NoChainedCurves),
            1 => Some(Self::ConnectedChainedCurves),
            2 => Some(Self::TangentChainedCurves),
            3 => Some(Self::OpenEdgesChainedCurves),
            4 => Some(Self::TangentAndOpenEdgesChainedCurves),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The input kinds (§6.1 `curves`)
// ---------------------------------------------------------------------------

/// The `curves` argument of `create`/`addCurves` (§6.1): one SketchCurve, one
/// BRepEdge or an ObjectCollection of sketch entities and BRep edges. An
/// object that is none of these is rejected with code 3 naming the curves
/// argument (factory check `1804b0fb0`) — the type system rules that out here.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ChainedCurveSource {
    /// A single sketch curve.
    SketchCurve(SketchCurveId),
    /// A single BRep edge.
    BRepEdge(EdgeId),
    /// An ObjectCollection of sketch curves and BRep edges.
    Collection(Vec<PathEntity>),
}

// ---------------------------------------------------------------------------
// The builder rules (§6.1, `1804b19f0`)
// ---------------------------------------------------------------------------

/// The shared builder: applies the option/kind validity rules and returns the
/// entities the path carries. The neighbour search (connected/tangent curves,
/// free-edge gathering) is a BRep property this layer cannot read: options
/// 1/2 on a sketch curve and 2/3/4 on a BRep edge store the input entities
/// alone (capture items, `UNCERTAIN.md`).
fn build_chain(
    source: &ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<Vec<PathEntity>, FeatureError> {
    match source {
        // SketchCurve: 0 uses the curve alone; 1 and 2 call
        // findConnectedCurvesImp (the search is a kernel property); 3 and 4
        // fail with code 3 (§6.1, settled).
        ChainedCurveSource::SketchCurve(curve) => match options {
            ChainedCurveOptions::NoChainedCurves
            | ChainedCurveOptions::ConnectedChainedCurves
            | ChainedCurveOptions::TangentChainedCurves => {
                Ok(vec![PathEntity::SketchCurve(*curve)])
            }
            ChainedCurveOptions::OpenEdgesChainedCurves
            | ChainedCurveOptions::TangentAndOpenEdgesChainedCurves => {
                Err(FeatureError::InvalidArgument("chainOptions"))
            }
        },
        // BRepEdge: option 0 (and a closed curve, a kernel property this layer
        // cannot read) uses the edge alone. 2 gathers tangent-connected edges
        // (kernel); 3 and 4 require a free boundary edge of an open body
        // (kernel precondition) and gather free edges. Option 1 with a
        // non-closed edge fails with code 3 — the model assumes non-closed
        // (the closed-edge exception is a capture item).
        ChainedCurveSource::BRepEdge(edge) => match options {
            ChainedCurveOptions::NoChainedCurves
            | ChainedCurveOptions::TangentChainedCurves
            | ChainedCurveOptions::OpenEdgesChainedCurves
            | ChainedCurveOptions::TangentAndOpenEdgesChainedCurves => {
                Ok(vec![PathEntity::BRepEdge(*edge)])
            }
            ChainedCurveOptions::ConnectedChainedCurves => {
                Err(FeatureError::InvalidArgument("chainOptions"))
            }
        },
        // ObjectCollection: chainOptions is ignored; exactly the given curves
        // are used, and they must meet end to end (a kernel property this
        // layer cannot check).
        ChainedCurveSource::Collection(entities) => Ok(entities.clone()),
    }
}

/// §6.1 `static create(curves, chainOptions) -> Path`: the typed form. The
/// option/kind rules run as settled (`1804b19f0`); a failed call is recorded
/// into the last-error sink (§24) before it is returned. The resulting path
/// carries the entities alone — `isClosed` stays false because the original
/// computes it from the geometry (the handle layer carries none).
///
/// # Errors
/// Code 3 for a wrong option for the input kind (SketchCurve with 3/4,
/// BRepEdge with 1 on a non-closed edge).
pub fn create_path(
    source: ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<Path, FeatureError> {
    match create_inner(&source, options) {
        Ok(path) => Ok(path),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// §6.1 `create` from the raw API: a null `curves` argument fails with code 3
/// naming it first (§24.7 general rule), then the option must be a valid enum
/// value (the factory requires an enum argument, `1804b0fb0`), then the
/// per-kind rules run.
///
/// # Errors
/// Code 3 for a null curves argument, an option outside 0..=4, or a wrong
/// option for the input kind.
pub fn create_path_raw(
    source: Option<ChainedCurveSource>,
    options: i32,
) -> Result<Path, FeatureError> {
    let Some(source) = source else {
        let err = FeatureError::NullArgument("curves");
        record_feature_error(&err);
        return Err(err);
    };
    let Some(options) = ChainedCurveOptions::from_api_value(options) else {
        let err = FeatureError::InvalidArgument("chainOptions");
        record_feature_error(&err);
        return Err(err);
    };
    create_path(source, options)
}

/// §6.1 `addCurves(curves, chainOptions) -> bool`: the same rules as
/// [`create_path`]; on success the entities are appended to `path` (the
/// closure flag is untouched — the original recomputes it from the geometry).
/// A failed call is recorded into the last-error sink (§24) and leaves the
/// path unchanged.
///
/// # Errors
/// Code 3 for a wrong option for the input kind; the path is unchanged.
pub fn add_curves(
    path: &mut Path,
    source: ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<bool, FeatureError> {
    match add_curves_inner(path, source, options) {
        Ok(result) => Ok(result),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// §6.1 `addCurves` from the raw API: the same order as [`create_path_raw`]
/// (null curves first, then the enum range, then the per-kind rules).
///
/// # Errors
/// Code 3 for a null curves argument, an option outside 0..=4, or a wrong
/// option for the input kind; the path is unchanged.
pub fn add_curves_raw(
    path: &mut Path,
    source: Option<ChainedCurveSource>,
    options: i32,
) -> Result<bool, FeatureError> {
    let Some(source) = source else {
        let err = FeatureError::NullArgument("curves");
        record_feature_error(&err);
        return Err(err);
    };
    let Some(options) = ChainedCurveOptions::from_api_value(options) else {
        let err = FeatureError::InvalidArgument("chainOptions");
        record_feature_error(&err);
        return Err(err);
    };
    add_curves(path, source, options)
}

/// The create body (§6.1): the builder result becomes the path; `isClosed`
/// stays false (kernel-computed in the original).
fn create_inner(
    source: &ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<Path, FeatureError> {
    let entities = build_chain(source, options)?;
    Ok(Path::from_entities(entities))
}

/// The addCurves body (§6.1): the builder result is appended; a failure leaves
/// the path untouched.
fn add_curves_inner(
    path: &mut Path,
    source: ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<bool, FeatureError> {
    let entities = build_chain(&source, options)?;
    path.append_entities(entities);
    Ok(true)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use crate::{clear_last_error, get_last_error};

    fn curve(id: u64) -> SketchCurveId {
        SketchCurveId(ComponentId::NULL, id)
    }

    #[test]
    fn chained_curve_options_values() {
        // §6.1: values 0..=4 in order; the factory rejects anything else.
        assert_eq!(ChainedCurveOptions::NoChainedCurves.api_value(), 0);
        assert_eq!(ChainedCurveOptions::ConnectedChainedCurves.api_value(), 1);
        assert_eq!(ChainedCurveOptions::TangentChainedCurves.api_value(), 2);
        assert_eq!(ChainedCurveOptions::OpenEdgesChainedCurves.api_value(), 3);
        assert_eq!(
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves.api_value(),
            4
        );
        for value in 0..=4 {
            assert_eq!(
                ChainedCurveOptions::from_api_value(value).map(ChainedCurveOptions::api_value),
                Some(value)
            );
        }
        assert!(ChainedCurveOptions::from_api_value(5).is_none());
        assert!(ChainedCurveOptions::from_api_value(-1).is_none());
    }

    #[test]
    fn create_sketch_curve_options() {
        // §6.1 (1804b19f0): 0 uses the curve alone; 1 and 2 run the connected
        // search (the model stores the input alone); 3 and 4 fail code 3.
        clear_last_error();
        let path = create_path(
            ChainedCurveSource::SketchCurve(curve(1)),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.entities(), &[PathEntity::SketchCurve(curve(1))]);
        assert!(!path.is_closed());
        let path = create_path(
            ChainedCurveSource::SketchCurve(curve(1)),
            ChainedCurveOptions::ConnectedChainedCurves,
        )
        .unwrap();
        assert_eq!(path.entities(), &[PathEntity::SketchCurve(curve(1))]);
        let path = create_path(
            ChainedCurveSource::SketchCurve(curve(1)),
            ChainedCurveOptions::TangentChainedCurves,
        )
        .unwrap();
        assert_eq!(path.entities(), &[PathEntity::SketchCurve(curve(1))]);
        for options in [
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let err = create_path(ChainedCurveSource::SketchCurve(curve(1)), options).unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        // The failure was recorded into the sink (§24).
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn create_brep_edge_options() {
        // §6.1: option 0 (and a closed curve) uses the edge alone; 2 gathers
        // tangent-connected edges (kernel); 3/4 require a free boundary edge
        // (kernel precondition); option 1 with a non-closed edge fails code 3.
        let path = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(2)),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(2))]);
        for options in [
            ChainedCurveOptions::TangentChainedCurves,
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let path = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(2)), options).unwrap();
            assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(2))]);
        }
        let err = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(2)),
            ChainedCurveOptions::ConnectedChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn create_collection_ignores_options() {
        // §6.1: an ObjectCollection ignores chainOptions; exactly the given
        // curves are used.
        let entities = vec![
            PathEntity::SketchCurve(curve(0)),
            PathEntity::BRepEdge(EdgeId::new(1)),
        ];
        for options in [
            ChainedCurveOptions::NoChainedCurves,
            ChainedCurveOptions::ConnectedChainedCurves,
            ChainedCurveOptions::TangentChainedCurves,
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let path =
                create_path(ChainedCurveSource::Collection(entities.clone()), options).unwrap();
            assert_eq!(path.entities(), entities.as_slice());
        }
    }

    #[test]
    fn create_raw_check_order() {
        // §24.7 + 1804b0fb0: a null curves argument fails first, then the
        // option must be a valid enum value, then the per-kind rules.
        clear_last_error();
        let err = create_path_raw(None, 9).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("curves")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = create_path_raw(Some(ChainedCurveSource::SketchCurve(curve(0))), 5).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        let err = create_path_raw(Some(ChainedCurveSource::SketchCurve(curve(0))), -1).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        // A valid option passes through.
        let path = create_path_raw(Some(ChainedCurveSource::BRepEdge(EdgeId::new(0))), 0).unwrap();
        assert_eq!(path.count(), 1);
    }

    #[test]
    fn add_curves_appends() {
        // §6.1 addCurves: the same rules; on success the entities are
        // appended, on failure the path is unchanged.
        let mut path = Path::from_entities(vec![PathEntity::SketchCurve(curve(0))]);
        assert!(
            add_curves(
                &mut path,
                ChainedCurveSource::BRepEdge(EdgeId::new(1)),
                ChainedCurveOptions::NoChainedCurves
            )
            .unwrap()
        );
        assert_eq!(
            path.entities(),
            &[
                PathEntity::SketchCurve(curve(0)),
                PathEntity::BRepEdge(EdgeId::new(1))
            ]
        );
        // The wrong-option rule applies on append too, and the path is
        // unchanged after the failure.
        let err = add_curves(
            &mut path,
            ChainedCurveSource::SketchCurve(curve(1)),
            ChainedCurveOptions::OpenEdgesChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        assert_eq!(path.len(), 2);
        // A collection appends its entities verbatim.
        let entities = vec![
            PathEntity::BRepEdge(EdgeId::new(2)),
            PathEntity::SketchCurve(curve(3)),
        ];
        assert!(
            add_curves(
                &mut path,
                ChainedCurveSource::Collection(entities.clone()),
                ChainedCurveOptions::TangentChainedCurves
            )
            .unwrap()
        );
        assert_eq!(path.len(), 4);
        assert_eq!(path.item(3), Some(PathEntity::SketchCurve(curve(3))));
    }

    #[test]
    fn add_curves_raw_order() {
        // The raw addCurves order matches create: null curves first, then the
        // enum range.
        let mut path = Path::new();
        let err = add_curves_raw(&mut path, None, 0).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("curves")));
        let err = add_curves_raw(
            &mut path,
            Some(ChainedCurveSource::BRepEdge(EdgeId::new(0))),
            7,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        assert_eq!(path.len(), 0);
        assert!(
            add_curves_raw(
                &mut path,
                Some(ChainedCurveSource::BRepEdge(EdgeId::new(0))),
                2
            )
            .unwrap()
        );
        assert_eq!(path.count(), 1);
    }

    #[test]
    fn path_item_and_count() {
        // §6.1: item(index) returns null for an out-of-range index (no
        // error); count is the number of entities.
        let path = Path::from_entities_closed(
            vec![
                PathEntity::SketchCurve(curve(0)),
                PathEntity::BRepEdge(EdgeId::new(1)),
            ],
            true,
        );
        assert_eq!(path.count(), 2);
        assert_eq!(path.item(0), Some(PathEntity::SketchCurve(curve(0))));
        assert_eq!(path.item(1), Some(PathEntity::BRepEdge(EdgeId::new(1))));
        assert_eq!(path.item(2), None);
        assert!(path.is_closed());
    }

    #[test]
    fn failed_calls_recorded() {
        // §24: a failed create/addCurves records the error into the sink.
        clear_last_error();
        let _ = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(0)),
            ChainedCurveOptions::ConnectedChainedCurves,
        );
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        clear_last_error();
        let mut path = Path::new();
        let _ = add_curves(
            &mut path,
            ChainedCurveSource::SketchCurve(curve(0)),
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        );
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        clear_last_error();
        // A successful call records nothing.
        let _ = create_path(
            ChainedCurveSource::SketchCurve(curve(0)),
            ChainedCurveOptions::NoChainedCurves,
        );
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    }
}

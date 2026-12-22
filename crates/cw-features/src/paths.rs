//! The path-chaining surface (M-Z §6): the `ChainedCurveOptions` enum and the
//! `Path::create` / `Path::addCurves` single-entity builder rules, settled
//! from the round-3 catch-up (the single-entity path builder and the factory
//! check).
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
//!   argument (the factory check), and the factory requires
//!   `chainOptions` to be passed as an enum argument. A wrong option for the
//!   input kind is an error, not a silent fallback (the builder):
//!   - SketchCurve: option 0 uses the curve alone; 1 and 2 run
//!     the connected-curve search ("tangent only" true for 2); **3 and 4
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
//! The neighbour search (connected/tangent curves, free-edge gathering) is a
//! BRep property this layer cannot read: options 1/2 on a sketch curve and 2
//! on a BRep edge store the gathered input alone. The connectivity,
//! closed-edge and free-edge rules are settled from the registered curve
//! geometry ([`record_path_entity_geometry`], the volumetric `BODY_OWNERS`
//! precedent): when every entity of a chain has registered geometry the
//! builder validates the chain end to end with one oriented traversal — the
//! same traversal that settles `isClosed` and `isOpposedToEntity`, so the
//! validation and the readback cannot disagree (finding 7) — applies the
//! closed-edge exception before the free-edge precondition, and validates an
//! append's join with the existing path before the mutation; an unregistered
//! entity keeps the settled handle-layer assumptions (the CF-142–145 pins).
//!
//! §6.2 `PathEntity` readbacks: [`PathEntityView`] (`Path::entity_view`)
//! exposes `curve`, `curveType`, `parentPath` and `isOpposedToEntity`. The
//! curve readback resolves the registered geometry (a fresh copy each call,
//! as the original makes a new Curve3D each call); an unregistered entity
//! has no geometry in the handle layer and reads none.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the neighbour-search results (CF-142), the BRepEdge
//! option-1 closed-edge exception and the option-3/4 free-edge precondition
//! on unregistered edges (CF-143, CF-144), the collection end-to-end rule on
//! unregistered entities (CF-145) and the untraced `curve` getter null-flag
//! state at offset `0x58` (CF-228).

use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard, OnceLock};

use cw_geom::Curve3D;
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Tolerance};
use cw_topology::EdgeId;

use crate::error::{FeatureError, record_feature_error};
use crate::loft::{Path, PathEntity, SketchCurveId};

// ---------------------------------------------------------------------------
// The chain-options enum (§6.1)
// ---------------------------------------------------------------------------

/// `ChainedCurveOptions` (§6.1): which neighbours a single-curve input pulls
/// in. The factory requires the argument to be one of these enum values.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum ChainedCurveOptions {
    /// `noChainedCurves` (0): none; the path is just the input curve. Applies
    /// to sketch curves and edges.
    #[default]
    NoChainedCurves = 0,
    /// `connectedChainedCurves` (1): every curve touching end to end,
    /// whatever the angle at the joint. Sketch curves only (option 1 with a
    /// non-closed BRep edge fails with code 3).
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
    /// `None` (the factory rejects anything that is not an enum argument).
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
/// argument (the factory check) — the type system rules that out here.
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
// The curve-geometry registry (§6.1/§6.2; the `record_boundary_body` precedent)
// ---------------------------------------------------------------------------

/// The settled curve geometry registered for one path entity (§6.2 `curve`):
/// the curve the entity resolves to, and — for a BRep edge — whether the edge
/// is a free (boundary) edge of an open body (§6.1's option-3/4 precondition
/// reads that BRep property). The registry is the only place this layer can
/// carry the geometry: the id types do not.
#[derive(Clone, Debug)]
pub struct PathEntityGeometry {
    curve: Curve3D,
    free_edge: bool,
}

impl PathEntityGeometry {
    /// The geometry with its curve and free-edge flag.
    #[must_use]
    pub fn new(curve: Curve3D, free_edge: bool) -> Self {
        Self { curve, free_edge }
    }

    /// The settled Curve3D geometry (§6.2 `curve`).
    #[must_use]
    pub fn curve(&self) -> &Curve3D {
        &self.curve
    }

    /// Whether the entity is a free (boundary) edge of an open body (the
    /// option-3/4 precondition, §6.1).
    #[must_use]
    pub fn is_free_edge(&self) -> bool {
        self.free_edge
    }
}

/// The process-wide registry of the path entities' curve geometries (finding
/// 8; the volumetric `BODY_OWNERS` precedent): §6.1's connectivity,
/// closed-edge and free-edge rules, the `isClosed` computation and §6.2's
/// `curve` readback all need curve geometry the id types do not carry, so the
/// topology/sketch layer registers it here (a registration event; the API
/// layer only resolves). An unregistered entity keeps the settled
/// handle-layer assumptions: the option rules run without the geometry
/// checks and the path stays open with natural traversal directions.
static PATH_GEOMETRY: OnceLock<Mutex<HashMap<PathEntity, PathEntityGeometry>>> = OnceLock::new();

fn path_geometry_registry() -> &'static Mutex<HashMap<PathEntity, PathEntityGeometry>> {
    PATH_GEOMETRY.get_or_init(|| Mutex::new(HashMap::new()))
}

fn path_geometry_lock() -> MutexGuard<'static, HashMap<PathEntity, PathEntityGeometry>> {
    path_geometry_registry()
        .lock()
        .expect("the path-geometry registry is not poisoned")
}

/// Records the settled curve geometry of `entity` (the topology/sketch
/// layer's registration event; the API layer only resolves).
pub fn record_path_entity_geometry(entity: PathEntity, geometry: PathEntityGeometry) {
    path_geometry_lock().insert(entity, geometry);
}

/// The registered geometry of `entity`, when the registry knows it.
fn registered_geometry(entity: &PathEntity) -> Option<PathEntityGeometry> {
    path_geometry_lock().get(entity).cloned()
}

/// The registered curve of `entity`, when the registry knows it.
pub(crate) fn registered_curve(entity: &PathEntity) -> Option<Curve3D> {
    registered_geometry(entity).map(|geometry| geometry.curve().clone())
}

/// Two points agree within the global point tolerance — the same convention
/// the evaluator's `is_closed` reads (squared distance at most
/// `equal_point²`).
fn points_agree(a: Point3, b: Point3) -> bool {
    let tol = Tolerance::GLOBAL.equal_point;
    a.distance_squared_to(b) <= tol * tol
}

/// The natural-direction endpoints `(start, end)` of a curve, or `None` when
/// the curve has no endpoints to read (an unbounded line): the connectivity
/// and closure rules need them.
fn curve_endpoints(curve: &Curve3D) -> Option<(Point3, Point3)> {
    let (start, end) = curve.end_points().ok()?;
    Some((start?, end?))
}

/// The traversal `(start, end)` of a curve's endpoint pair in one orientation:
/// the natural direction, or reversed when `opposed`.
const fn traversed((start, end): (Point3, Point3), opposed: bool) -> (Point3, Point3) {
    if opposed { (end, start) } else { (start, end) }
}

/// The oriented traversal of a chain of registered curve endpoint pairs
/// (finding 7): every entity, entity 0 included, may be traversed in its
/// natural direction or reversed, and each joint agrees when the previous
/// entity's traversal end meets the next entity's traversal start. The
/// orientations are searched over the whole chain, so a joint where the
/// traversal end meets both endpoints of the next curve does not commit to
/// one of them: a choice that stalls later is undone. Among the connected
/// orientations the natural direction is preferred entity by entity (entity
/// 0 first), so a chain that connects naturally reports no opposed entity.
///
/// The result is the opposed flags (parallel to `curves`), the traversal
/// start point of entity 0 and the final traversal end point. `None` when no
/// orientation connects the chain: it is disconnected. This is the one
/// traversal the connectivity validation and the `isClosed` /
/// `isOpposedToEntity` readbacks settle from, so validation and readback
/// cannot disagree.
fn oriented_traversal(curves: &[(Point3, Point3)]) -> Option<(Vec<bool>, Point3, Point3)> {
    let n = curves.len();
    if n == 0 {
        return None;
    }
    let joint = |index: usize, from: bool, to: bool| {
        points_agree(
            traversed(curves[index], from).1,
            traversed(curves[index + 1], to).0,
        )
    };
    // completes[i][o]: entity i traversed with orientation `o` (0 natural,
    // 1 reversed) reaches the end of the chain through agreeing joints. The
    // table is filled from the last entity back, so the search is linear in
    // the chain length.
    let mut completes = vec![[false; 2]; n];
    completes[n - 1] = [true, true];
    for index in (0..n - 1).rev() {
        for from in [false, true] {
            completes[index][usize::from(from)] = [false, true]
                .into_iter()
                .any(|to| joint(index, from, to) && completes[index + 1][usize::from(to)]);
        }
    }
    // Walk forward, preferring the natural direction at every entity.
    let mut opposed = Vec::with_capacity(n);
    let first = [false, true]
        .into_iter()
        .find(|&o| completes[0][usize::from(o)])?;
    opposed.push(first);
    for index in 0..n - 1 {
        let from = opposed[index];
        let next = [false, true]
            .into_iter()
            .find(|&to| joint(index, from, to) && completes[index + 1][usize::from(to)])?;
        opposed.push(next);
    }
    let start = traversed(curves[0], opposed[0]).0;
    let end = traversed(curves[n - 1], opposed[n - 1]).1;
    Some((opposed, start, end))
}

/// The code-3 rejection for a collection whose registered curves do not meet
/// end to end (§6.1: "exactly the given curves are used, and they must meet
/// end to end"), or `None` when the chain is connected — or when any
/// entity's geometry is unregistered or endpoint-less (the settled
/// handle-layer assumption: the collection is accepted verbatim, the CF-145
/// pin). The joints settle with the same oriented traversal the readbacks use
/// (finding 7): every curve, the first included, may be traversed in either
/// direction, so a chain that connects only once a curve is reversed is
/// accepted, and one that no orientation connects is rejected.
fn collection_disconnection(entities: &[PathEntity]) -> Option<FeatureError> {
    if entities.len() < 2 {
        return None;
    }
    let chains: Option<Vec<(Point3, Point3)>> = entities
        .iter()
        .map(|entity| {
            registered_geometry(entity).and_then(|geometry| curve_endpoints(geometry.curve()))
        })
        .collect();
    let chains = chains?;
    oriented_traversal(&chains)
        .is_none()
        .then_some(FeatureError::InvalidArgument("curves"))
}

/// The code-3 rejection for an append whose registered curves do not meet the
/// path's traversal end (§6.1 `addCurves`: the appended curves use the same
/// end-to-end rule as `create`, so the join with the existing path is
/// validated before the mutation), or `None` when the combined chain is
/// connected — or when any entity (path or appended) is unregistered or
/// endpoint-less (the settled handle-layer assumption: the append is accepted,
/// the CF-145 pin). The whole combined chain settles with the one oriented
/// traversal (finding 7).
fn append_disconnection(path: &Path, appended: &[PathEntity]) -> Option<FeatureError> {
    if path.is_empty() || appended.is_empty() {
        return None;
    }
    let chains: Option<Vec<(Point3, Point3)>> = path
        .entities()
        .iter()
        .chain(appended.iter())
        .map(|entity| {
            registered_geometry(entity).and_then(|geometry| curve_endpoints(geometry.curve()))
        })
        .collect();
    let chains = chains?;
    oriented_traversal(&chains)
        .is_none()
        .then_some(FeatureError::InvalidArgument("curves"))
}

// ---------------------------------------------------------------------------
// The builder rules (§6.1)
// ---------------------------------------------------------------------------

/// The shared builder: applies the option/kind validity rules and returns the
/// entities the path carries. The neighbour search (connected/tangent curves,
/// free-edge gathering) is a BRep property this layer cannot read: options 1/2
/// on a sketch curve and 2 on a BRep edge store the input entities alone
/// (capture items, `UNCERTAIN.md`). The connectivity, closed-edge exception
/// and free-edge precondition settle from the registered curve geometry; an
/// unregistered entity keeps the settled handle-layer assumptions.
fn build_chain(
    source: &ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<Vec<PathEntity>, FeatureError> {
    match source {
        // SketchCurve: 0 uses the curve alone; 1 and 2 run the
        // connected-curve search (the search is a kernel property); 3 and 4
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
        // BRepEdge: option 0 uses the edge alone; option 2 gathers
        // tangent-connected edges (the search is a kernel property — the
        // input edge alone is stored); option 1 fails with code 3 unless the
        // edge's curve is closed, in which case the option is ignored and the
        // edge alone is used; options 3/4 apply the closed-edge exception
        // first (a closed edge never fails on the option and is used alone),
        // otherwise they require the edge to be a free (boundary) edge of an
        // open body, failing code 3, then gather the connected free edges
        // (kernel). The registered geometry settles the closed-edge exception
        // and the free-edge precondition; an unregistered edge keeps the
        // settled handle-layer assumptions — option 1 reads it non-closed and
        // fails (CF-143), options 3/4 skip the free gate and accept it (CF-144).
        ChainedCurveSource::BRepEdge(edge) => {
            let entity = PathEntity::BRepEdge(*edge);
            let geometry = registered_geometry(&entity);
            match options {
                ChainedCurveOptions::NoChainedCurves
                | ChainedCurveOptions::TangentChainedCurves => Ok(vec![entity]),
                ChainedCurveOptions::ConnectedChainedCurves => {
                    if geometry.is_some_and(|g| g.curve().is_closed()) {
                        Ok(vec![entity])
                    } else {
                        Err(FeatureError::InvalidArgument("chainOptions"))
                    }
                }
                ChainedCurveOptions::OpenEdgesChainedCurves
                | ChainedCurveOptions::TangentAndOpenEdgesChainedCurves => {
                    // The closed-edge exception applies before the free-edge
                    // gate (finding 7): a closed edge never fails on the
                    // option (§6.1), so a closed edge is used alone even when
                    // it is not a free edge.
                    let closed = geometry.as_ref().is_some_and(|g| g.curve().is_closed());
                    let not_free = geometry.as_ref().is_some_and(|g| !g.is_free_edge());
                    if closed {
                        Ok(vec![entity])
                    } else if not_free {
                        Err(FeatureError::InvalidArgument("chainOptions"))
                    } else {
                        Ok(vec![entity])
                    }
                }
            }
        }
        // ObjectCollection: chainOptions is ignored; exactly the given curves
        // are used, and they must meet end to end (§6.1). The registered
        // geometry settles the endpoint agreement; an unregistered collection
        // keeps the settled assumption (accepted verbatim — the CF-145 pin).
        ChainedCurveSource::Collection(entities) => match collection_disconnection(entities) {
            Some(err) => Err(err),
            None => Ok(entities.clone()),
        },
    }
}

/// §6.1 `static create(curves, chainOptions) -> Path`: the typed form. The
/// option/kind rules run as settled; a failed call is recorded
/// into the last-error sink (§24) before it is returned. The closure and
/// orientation flags settle from the registered curve geometry when the whole
/// chain has it (§6.1 `isClosed`, §6.2 `isOpposedToEntity`); a handle-only
/// chain stays open with natural traversal directions.
///
/// # Errors
/// Code 3 for a wrong option for the input kind (SketchCurve with 3/4,
/// BRepEdge with 1 on a non-closed edge), a registered non-free edge with
/// option 3/4, or a collection whose registered curves do not meet end to
/// end.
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
/// value (the factory requires an enum argument), then the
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
/// [`create_path`]; on success the entities are appended to `path` and the
/// whole chain re-settles its closure and orientation flags from the
/// registered geometry. A failed call is recorded into the last-error sink
/// (§24) and leaves the path unchanged.
///
/// # Errors
/// Code 3 for a wrong option for the input kind, a disconnected registered
/// collection, or an append whose registered curves do not meet the path's
/// traversal end; the path is unchanged.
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

/// The start and end points of the path's traversal, when every entity has
/// registered geometry with end points and the chain connects; `None` for a
/// handle-only path.
pub(crate) fn path_end_points(path: &Path) -> Option<(Point3, Point3)> {
    let curves = path
        .entities()
        .iter()
        .map(|entity| registered_geometry(entity).and_then(|g| curve_endpoints(g.curve())))
        .collect::<Option<Vec<_>>>()?;
    if curves.is_empty() {
        return None;
    }
    oriented_traversal(&curves).map(|(_, start, end)| (start, end))
}

/// Settles the traversal-orientation flags (§6.2 `isOpposedToEntity`) and the
/// closure flag (§6.1 `isClosed`) of `path` from the registered geometry:
/// every entity, entity 0 included, is oriented by the one oriented traversal
/// (natural preferred, reversed where only that connects the chain); the chain
/// closes when the traversal start of entity 0 agrees with the final traversal
/// end (a single closed curve closes on itself). When any entity is
/// unregistered — or a registered curve has no endpoints — the path stays
/// handle-only: every entity reports the natural direction and the closure
/// flag keeps its stored value.
fn settle_path(path: &mut Path) {
    let entities = path.entities();
    if entities.is_empty() {
        return;
    }
    let Some(curves) = entities
        .iter()
        .map(|entity| registered_geometry(entity).and_then(|g| curve_endpoints(g.curve())))
        .collect::<Option<Vec<_>>>()
    else {
        return;
    };
    match oriented_traversal(&curves) {
        Some((opposed, start, end)) => {
            // The chain closes when its start point agrees with the final
            // traversal end point of the orientation that succeeded (a single
            // closed curve closes on itself).
            let closed = points_agree(start, end);
            path.set_opposed_flags(opposed);
            path.set_closed(closed);
        }
        None => {
            // Traversal stalls: the chain is disconnected. The connectivity
            // validation rejects a disconnected registered chain before it
            // reaches here, so this is defensive — a handle-only chain reports
            // the natural direction everywhere and never reports closed.
            path.set_opposed_flags(vec![false; curves.len()]);
            path.set_closed(false);
        }
    }
}

/// The create body (§6.1): the builder result becomes the path; the closure
/// and orientation flags settle from the registered geometry when the whole
/// chain has it (kernel-computed in the original).
fn create_inner(
    source: &ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<Path, FeatureError> {
    let entities = build_chain(source, options)?;
    let mut path = Path::from_entities(entities);
    settle_path(&mut path);
    Ok(path)
}

/// The addCurves body (§6.1): the builder result is appended and the whole
/// chain re-settles; a failure leaves the path untouched.
fn add_curves_inner(
    path: &mut Path,
    source: ChainedCurveSource,
    options: ChainedCurveOptions,
) -> Result<bool, FeatureError> {
    let entities = build_chain(&source, options)?;
    // The join with the existing path is validated before the mutation
    // (finding 7): a disconnected append fails with code 3 and leaves the
    // path unchanged.
    if let Some(err) = append_disconnection(path, &entities) {
        return Err(err);
    }
    path.append_entities(entities);
    settle_path(path);
    Ok(true)
}

// ---------------------------------------------------------------------------
// The §6.2 readbacks
// ---------------------------------------------------------------------------

/// The settled §6.2 readbacks of one path entity: `curve`, `curveType`,
/// `parentPath` and `isOpposedToEntity`. The view borrows its path (as the
/// API object does); [`Path::entity_view`] builds it.
#[derive(Debug)]
pub struct PathEntityView<'a> {
    path: &'a Path,
    index: usize,
}

impl<'a> PathEntityView<'a> {
    pub(crate) fn new(path: &'a Path, index: usize) -> Self {
        Self { path, index }
    }

    /// The source entity (§6.2 `entity`): the sketch curve or BRep edge the
    /// path entity carries.
    #[must_use]
    pub fn entity(&self) -> PathEntity {
        self.path.entities()[self.index]
    }

    /// The settled curve (§6.2 `curve`): the registered geometry's curve — a
    /// fresh copy each call, as the original makes a new Curve3D each call.
    /// `None` while the entity's geometry is unregistered: the handle layer
    /// carries no geometry (the untraced null-flag state of the original
    /// getter is the CF-228 pin).
    #[must_use]
    pub fn curve(&self) -> Option<Curve3D> {
        registered_geometry(&self.entity()).map(|geometry| geometry.curve().clone())
    }

    /// The curve type (§6.2 `curveType`: `Line3DCurveType`=0 …
    /// `Polyline3DCurveType`=7), or `None` while the geometry is
    /// unregistered.
    #[must_use]
    pub fn curve_type(&self) -> Option<i32> {
        self.curve().map(|curve| curve.curve_type() as i32)
    }

    /// The path the entity belongs to (§6.2 `parentPath`).
    #[must_use]
    pub fn parent_path(&self) -> &'a Path {
        self.path
    }

    /// §6.2 `isOpposedToEntity`: true when the chain traverses this entity
    /// opposite to the source curve's natural direction. The path builder
    /// settles the flags; a handle-only path reports the natural direction.
    #[must_use]
    pub fn is_opposed_to_entity(&self) -> bool {
        self.path.is_opposed_at(self.index)
    }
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
    use cw_geom::{Circle3D, Line3D};
    use cw_math::Vector3;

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
        // §6.1: 0 uses the curve alone; 1 and 2 run the connected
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
        // §24.7 + the factory check: a null curves argument fails first, then the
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

    // --- the registered-geometry rules (finding 8) ------------------------
    //
    // The registered-geometry fixtures live in their own id ranges (edges
    // 700000+) so they never collide with the handle-only fixtures above or
    // with the pins' ids.

    fn point(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    /// Registers a line segment on edge `id` (free-edge flag false) and
    /// returns the entity.
    fn segment(id: u32, a: Point3, b: Point3) -> PathEntity {
        let entity = PathEntity::BRepEdge(EdgeId::new(id));
        record_path_entity_geometry(
            entity,
            PathEntityGeometry::new(
                Line3D::create_proper(a, b)
                    .map(Curve3D::Line)
                    .expect("a test segment with distinct points"),
                false,
            ),
        );
        entity
    }

    /// Registers a free (boundary) line segment on edge `id` and returns the
    /// entity.
    fn free_segment(id: u32, a: Point3, b: Point3) -> PathEntity {
        let entity = PathEntity::BRepEdge(EdgeId::new(id));
        record_path_entity_geometry(
            entity,
            PathEntityGeometry::new(
                Line3D::create_proper(a, b)
                    .map(Curve3D::Line)
                    .expect("a test segment with distinct points"),
                true,
            ),
        );
        entity
    }

    /// Registers a full circle on edge `id` and returns the entity.
    fn closed_circle(id: u32) -> PathEntity {
        let entity = PathEntity::BRepEdge(EdgeId::new(id));
        record_path_entity_geometry(
            entity,
            PathEntityGeometry::new(
                Circle3D::create_proper(
                    Point3::new(0.0, 0.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    1.0,
                )
                .map(Curve3D::Circle)
                .expect("a test circle"),
                false,
            ),
        );
        entity
    }

    #[test]
    fn registered_collection_connectivity() {
        // §6.1: a collection's curves must meet end to end; the registered
        // geometry settles that.
        let a = segment(700_001, point(0.0, 0.0), point(1.0, 0.0));
        let b = segment(700_002, point(1.0, 0.0), point(1.0, 1.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.len(), 2);

        // The joint also agrees when the next entity's END meets the previous
        // one (its traversal orientation settles with the path).
        let b_reversed = segment(700_004, point(1.0, 1.0), point(1.0, 0.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b_reversed]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.len(), 2);

        // A gap at the joint is code 3, naming the curves argument.
        let c = segment(700_003, point(5.0, 5.0), point(6.0, 5.0));
        clear_last_error();
        let err = create_path(
            ChainedCurveSource::Collection(vec![a, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("curves")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        clear_last_error();
    }

    #[test]
    fn registered_closed_edge_exception() {
        // §6.1: a closed edge ignores option 1 (the edge alone is used); a
        // registered non-closed edge fails it.
        closed_circle(700_005);
        let path = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(700_005)),
            ChainedCurveOptions::ConnectedChainedCurves,
        )
        .unwrap();
        assert_eq!(
            path.entities(),
            &[PathEntity::BRepEdge(EdgeId::new(700_005))]
        );
        // A single closed curve closes on itself (§6.1 isClosed).
        assert!(path.is_closed());

        // A registered non-closed edge still fails option 1.
        segment(700_006, point(0.0, 0.0), point(1.0, 0.0));
        let err = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(700_006)),
            ChainedCurveOptions::ConnectedChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn registered_free_edge_precondition() {
        // §6.1: options 3/4 require a free boundary edge; the registered
        // geometry carries that property.
        free_segment(700_007, point(0.0, 0.0), point(1.0, 0.0));
        for options in [
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let path =
                create_path(ChainedCurveSource::BRepEdge(EdgeId::new(700_007)), options).unwrap();
            assert_eq!(path.len(), 1);
        }

        // A registered non-free edge is code 3 for both options.
        segment(700_008, point(0.0, 0.0), point(1.0, 0.0));
        for options in [
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let err = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(700_008)), options)
                .unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn registered_closure_and_orientation() {
        // §6.1 isClosed + §6.2 isOpposedToEntity: the builder settles both
        // from the registered geometry. A: (0,0)→(1,0); B: (0,0)→(1,0) — the
        // chain traverses B reversed to close the loop.
        let a = segment(700_009, point(0.0, 0.0), point(1.0, 0.0));
        let b = segment(700_010, point(0.0, 0.0), point(1.0, 0.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(path.is_closed());
        assert!(!path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(path.entity_view(1).unwrap().is_opposed_to_entity());

        // An open chain stays open with natural directions.
        let c = segment(700_011, point(1.0, 0.0), point(2.0, 0.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(!path.is_closed());
        assert!(!path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(1).unwrap().is_opposed_to_entity());
    }

    #[test]
    fn entity_view_readbacks() {
        // §6.2: curve/curveType resolve the registered geometry; parentPath
        // is the path; an unregistered entity reads no curve.
        let a = segment(700_012, point(0.0, 0.0), point(1.0, 0.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        let view = path.entity_view(0).unwrap();
        assert_eq!(view.entity(), a);
        assert!(view.curve().is_some());
        assert_eq!(view.curve_type(), Some(0)); // Line3DCurveType
        assert!(std::ptr::eq(view.parent_path(), &path));
        assert!(!view.is_opposed_to_entity());
        assert!(path.entity_view(1).is_none());

        // An unregistered entity: no geometry to read.
        let unregistered = PathEntity::BRepEdge(EdgeId::new(700_099));
        let path = create_path(
            ChainedCurveSource::BRepEdge(EdgeId::new(700_099)),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        let view = path.entity_view(0).unwrap();
        assert_eq!(view.entity(), unregistered);
        assert!(view.curve().is_none());
        assert!(view.curve_type().is_none());
        assert!(!view.is_opposed_to_entity());
    }

    #[test]
    fn add_curves_settles_registered_chain() {
        // addCurves re-settles the whole chain: appending the closing
        // segment closes the loop and orients the reversed entity.
        let a = segment(700_013, point(0.0, 0.0), point(1.0, 0.0));
        segment(700_014, point(0.0, 0.0), point(1.0, 0.0));
        let mut path = create_path(
            ChainedCurveSource::Collection(vec![a]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(!path.is_closed());
        assert!(
            add_curves(
                &mut path,
                ChainedCurveSource::BRepEdge(EdgeId::new(700_014)),
                ChainedCurveOptions::NoChainedCurves
            )
            .unwrap()
        );
        assert!(path.is_closed());
        assert!(path.entity_view(1).unwrap().is_opposed_to_entity());
    }

    #[test]
    fn oriented_traversal_accepts_a_reversed_middle_joint() {
        // Finding 7: A→B, C→B, C→D is connected when the middle curve is
        // traversed reversed (B→C), yet the old symmetric endpoint check
        // rejected it because the previous entity's natural end (B) met
        // neither natural endpoint of C→D. The oriented traversal accepts it.
        let a = segment(700_020, point(0.0, 0.0), point(1.0, 0.0));
        let b = segment(700_021, point(1.0, 1.0), point(1.0, 0.0)); // C→B
        let c = segment(700_022, point(1.0, 1.0), point(2.0, 1.0)); // C→D
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.len(), 3);
        // The middle curve is traversed reversed; the chain stays open.
        assert!(!path.is_closed());
        assert!(!path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(path.entity_view(1).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(2).unwrap().is_opposed_to_entity());
    }

    #[test]
    fn oriented_traversal_reverses_the_first_curve_when_only_that_connects() {
        // Finding 7: B→A, B→C meets end to end once the first curve is
        // traversed reversed (A→B, B→C). Entity 0 is not forced into its
        // natural direction: the collection is accepted, entity 0 reports
        // opposed, and the closure settles from that orientation.
        let first = segment(700_040, point(1.0, 0.0), point(0.0, 0.0)); // B→A
        let second = segment(700_041, point(1.0, 0.0), point(2.0, 0.0)); // B→C
        let path = create_path(
            ChainedCurveSource::Collection(vec![first, second]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(1).unwrap().is_opposed_to_entity());
        assert!(!path.is_closed());
    }

    #[test]
    fn oriented_traversal_backtracks_an_ambiguous_joint() {
        // Finding 7: the traversal end of the first curve meets both
        // endpoints of a short second curve. Its natural direction stalls
        // at the third curve, the reversed one connects; the traversal
        // undoes the first choice instead of rejecting the chain.
        let tol = Tolerance::GLOBAL.equal_point;
        let near_start = point(1.0 - 0.9 * tol, 0.0);
        let near_end = point(1.0 + 0.9 * tol, 0.0);
        let a = segment(700_042, point(0.0, 0.0), point(1.0, 0.0));
        let b = segment(700_043, near_start, near_end);
        let c = segment(700_044, near_start, point(1.0, 5.0));
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(!path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(path.entity_view(1).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(2).unwrap().is_opposed_to_entity());
        assert!(!path.is_closed());
    }

    #[test]
    fn oriented_traversal_closes_a_loop_that_starts_reversed() {
        // A triangle whose first edge runs against the loop: the closure is
        // read from the orientation that connects, so the loop closes.
        let a = segment(700_045, point(1.0, 0.0), point(0.0, 0.0)); // B→A
        let b = segment(700_046, point(1.0, 0.0), point(0.0, 1.0)); // B→C
        let c = segment(700_047, point(0.0, 1.0), point(0.0, 0.0)); // C→A
        let path = create_path(
            ChainedCurveSource::Collection(vec![a, b, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert!(path.entity_view(0).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(1).unwrap().is_opposed_to_entity());
        assert!(!path.entity_view(2).unwrap().is_opposed_to_entity());
        assert!(path.is_closed());
    }

    #[test]
    fn oriented_traversal_rejects_a_stalled_joint() {
        // Finding 7: A→B, C→B, B→D passes the old symmetric check (each
        // previous natural end meets some endpoint of the next), yet the
        // oriented traversal stalls at C: after reversing C→B the traversal
        // ends at C, which B→D does not meet. The oriented traversal rejects.
        let a = segment(700_023, point(0.0, 0.0), point(1.0, 0.0));
        let b = segment(700_024, point(1.0, 1.0), point(1.0, 0.0)); // C→B
        let c = segment(700_025, point(1.0, 0.0), point(2.0, 0.0)); // B→D
        clear_last_error();
        let err = create_path(
            ChainedCurveSource::Collection(vec![a, b, c]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("curves")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        clear_last_error();
    }

    #[test]
    fn append_validates_the_join_before_mutation() {
        // Finding 7: addCurves validates the join with the existing path
        // before the mutation. A disconnected append fails with code 3 and
        // leaves the path unchanged; a connected append succeeds.
        let a = segment(700_026, point(0.0, 0.0), point(1.0, 0.0));
        let mut path = create_path(
            ChainedCurveSource::Collection(vec![a]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap();
        assert_eq!(path.len(), 1);

        // A disjoint entity does not meet the path's traversal end.
        let disconnected = segment(700_027, point(5.0, 5.0), point(6.0, 5.0));
        clear_last_error();
        let err = add_curves(
            &mut path,
            ChainedCurveSource::Collection(vec![disconnected]),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("curves")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(path.len(), 1); // unchanged
        clear_last_error();

        // An entity meeting the path's traversal end appends.
        let connected = segment(700_028, point(1.0, 0.0), point(2.0, 0.0));
        assert!(
            add_curves(
                &mut path,
                ChainedCurveSource::Collection(vec![connected]),
                ChainedCurveOptions::NoChainedCurves
            )
            .unwrap()
        );
        assert_eq!(path.len(), 2);
    }

    #[test]
    fn closed_edge_exception_precedes_the_free_edge_gate() {
        // Finding 7: a closed edge never fails on the option (§6.1), so the
        // closed-edge exception applies before the free-edge gate: a closed,
        // non-free edge passes options 3/4. A non-closed non-free edge still
        // fails them.
        closed_circle(700_029); // registered, is_free_edge = false
        for options in [
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let path =
                create_path(ChainedCurveSource::BRepEdge(EdgeId::new(700_029)), options).unwrap();
            assert_eq!(path.len(), 1);
        }

        // A non-closed, non-free edge is still code 3 for both options.
        segment(700_030, point(0.0, 0.0), point(1.0, 0.0));
        for options in [
            ChainedCurveOptions::OpenEdgesChainedCurves,
            ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
        ] {
            let err = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(700_030)), options)
                .unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
    }
}

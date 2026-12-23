//! §16 spun profile — the input data model with its constructor and setter gates.
//!
//! `Sketch.createSpunProfileInput(entities, axis)` (§16.1) only constructs the input: the
//! constructor stores the defaults and runs the axis setter, then the entities setter, so
//! a gate failure fails the whole call (code 3, null result) and a bad axis is reported
//! before bad entities. The entity **types**, null entries and the perpendicular-axis rule
//! are checked later, by `createSpunProfile` (§16.3) — not by the constructor.
//!
//! # The compute
//!
//! `Sketch.createSpunProfile` (§16.3) computes, per body or face, the outline of its
//! rotation about the axis in the half-plane through the axis, and inserts it the way a
//! projection does. The outline needs the B-Rep model, so it is computed beside the bodies;
//! this module holds the input object and the sketch side of the insertion
//! ([`Sketch::insert_spun_profile`](crate::sketch::Sketch::insert_spun_profile)): placing
//! each chain in the sketch, the closing centerline, shared end points and reference
//! curves. The argument enums below carry the spec's type tags; the geometry-carrying
//! variants stand in for BRep sources.

use crate::entity::EntityId;
use crate::error::SketchError;
use cw_math::{Point3, Vector3};

/// An entity argument of [`SpunProfileInput`] (§16.1: `vector<Base>` of BRepBody or
/// BRepFace objects).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpunProfileEntityArg {
    /// A BRepBody — an accepted type (§16.1); validity is checked by `createSpunProfile`'s
    /// `readyToCompute` (§16.3, the absent arm).
    Body,
    /// A BRepFace — an accepted type.
    Face,
    /// A null entry: kept in place by the setter; `createSpunProfile` rejects it.
    Null,
    /// An object type the input does not accept — the entity type is checked later, by
    /// `createSpunProfile` (§16.1), not by the constructor.
    Unsupported,
}

/// The axis argument of [`SpunProfileInput`] (§16.1: a SketchLine, ConstructionAxis or
/// linear BRepEdge). An axis **normal to the sketch plane is invalid** — that rule is
/// checked by `createSpunProfile` (§16.3), not by the constructor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpunProfileAxisArg {
    /// A SketchLine (of the target sketch at apply time).
    Line(EntityId),
    /// A ConstructionAxis: a point and a direction in world space.
    ConstructionAxis {
        /// A point on the axis.
        point: Point3,
        /// The axis direction.
        direction: Vector3,
    },
    /// A linear BRepEdge: a point and a direction in world space.
    LinearEdge {
        /// A point on the edge's line.
        point: Point3,
        /// The edge's line direction.
        direction: Vector3,
    },
    /// A BRepEdge whose geometry is not linear — the setter rejects it (code 3, §16.1).
    NonLinearEdge,
    /// An object type that is not an axis — construction does not gate on the type
    /// (§16.1 lists only the three accepted kinds); the absent compute arm would reject it
    /// as an invalid axis (§16.3).
    Unsupported,
}

/// The default silhouette tolerance (§16.2): 0.001 cm, the linear tolerance of the
/// silhouette approximation.
pub const DEFAULT_SPUN_TOLERANCE_CM: f64 = 0.001;

/// The setter's lower bound (§16.2): values not at least 1e-6 cm (NaN included) fail
/// code 3.
pub const MIN_SPUN_TOLERANCE_CM: f64 = 1e-6;

/// [`Sketch.createSpunProfileInput`](§16.1)'s input: the spin entities, the axis and
/// the four spin flags. The constructor runs the two value setters (§16.1), so the
/// gates live in [`SpunProfileInput::set_entities`] and [`SpunProfileInput::set_axis`].
#[derive(Clone, Debug, PartialEq)]
pub struct SpunProfileInput {
    /// §16.1/§16.2: BRepBody/BRepFace objects, null entries kept in place.
    entities: Vec<SpunProfileEntityArg>,
    /// §16.2: the spin axis; never null after construction (the setter rejects null).
    axis: Option<SpunProfileAxisArg>,
    /// §16.2: true (the default) projects the axis onto the sketch plane before
    /// spinning; false spins about the actual 3D axis.
    is_axis_projected: bool,
    /// §16.2: the silhouette tolerance in cm (default 0.001; the setter rejects below
    /// 1e-6).
    tolerance: f64,
    /// §16.2: false (the default); true puts the result in the half-plane across the
    /// axis from the default.
    flip_result: bool,
    /// §16.2: true (the default) closes an open result with a segment along the axis,
    /// so it is ready to revolve.
    is_centerline_added: bool,
}

impl SpunProfileInput {
    /// `createSpunProfileInput(entities, axis)` (§16.1): stores the defaults, then runs
    /// the axis setter and the entities setter in that order, so either gate fails the
    /// whole call (code 3, null result) and the axis failure wins when both are bad.
    ///
    /// # Errors
    /// Code 3 when `axis` is null or a non-linear BRepEdge, then when `entities` is
    /// empty (an array of nulls is accepted).
    pub fn new(
        entities: Vec<SpunProfileEntityArg>,
        axis: Option<SpunProfileAxisArg>,
    ) -> Result<Self, SketchError> {
        let mut input = Self {
            entities: Vec::new(),
            axis: None,
            is_axis_projected: true,
            tolerance: DEFAULT_SPUN_TOLERANCE_CM,
            flip_result: false,
            is_centerline_added: true,
        };
        input.set_axis(axis)?;
        input.set_entities(entities)?;
        Ok(input)
    }

    /// `entities` setter (§16.2, get/set). Every entry is stored in order, null entries
    /// included; only an empty array fails. A rejected value leaves the input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("spun_entities")`) for an empty array.
    pub fn set_entities(&mut self, entities: Vec<SpunProfileEntityArg>) -> Result<(), SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidArgument("spun_entities"));
        }
        self.entities = entities;
        Ok(())
    }

    /// `entities` getter (§16.2): the stored entities, null slots included.
    #[must_use]
    pub fn entities(&self) -> &[SpunProfileEntityArg] {
        &self.entities
    }

    /// `axis` setter (§16.2; the constructor runs it, §16.1). A
    /// null axis fails; a BRepEdge axis whose geometry is not linear fails. A rejected
    /// value leaves the input unchanged. The perpendicular-axis rule is checked later,
    /// by `createSpunProfile` (§16.1).
    ///
    /// # Errors
    /// Code 3: `InvalidArgument("spun_axis")` for null, `InvalidArgument
    /// ("spun_axis_not_linear")` for a non-linear edge.
    pub fn set_axis(&mut self, axis: Option<SpunProfileAxisArg>) -> Result<(), SketchError> {
        let Some(axis) = axis else {
            return Err(SketchError::InvalidArgument("spun_axis"));
        };
        if matches!(axis, SpunProfileAxisArg::NonLinearEdge) {
            return Err(SketchError::InvalidArgument("spun_axis_not_linear"));
        }
        self.axis = Some(axis);
        Ok(())
    }

    /// `axis` getter (§16.2). Always `Some` after construction (the setter rejects
    /// null).
    #[must_use]
    pub fn axis(&self) -> Option<&SpunProfileAxisArg> {
        self.axis.as_ref()
    }

    /// `isAxisProjected` getter (§16.2).
    #[must_use]
    pub fn is_axis_projected(&self) -> bool {
        self.is_axis_projected
    }

    /// `isAxisProjected` setter (§16.2): no gate.
    pub fn set_is_axis_projected(&mut self, is_axis_projected: bool) {
        self.is_axis_projected = is_axis_projected;
    }

    /// `tolerance` getter (§16.2), in cm.
    #[must_use]
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// `tolerance` setter (§16.2): accepted only when at least 1e-6 cm, so NaN fails and
    /// +∞ passes; the message names the limit as 0.000001. A rejected value leaves the
    /// input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("spun_tolerance")`) unless `tolerance >= 1e-6`.
    pub fn set_tolerance(&mut self, tolerance: f64) -> Result<(), SketchError> {
        if tolerance.is_nan() || tolerance < MIN_SPUN_TOLERANCE_CM {
            return Err(SketchError::InvalidArgument("spun_tolerance"));
        }
        self.tolerance = tolerance;
        Ok(())
    }

    /// `flipResult` getter (§16.2; default false).
    #[must_use]
    pub fn flip_result(&self) -> bool {
        self.flip_result
    }

    /// `flipResult` setter (§16.2): no gate.
    pub fn set_flip_result(&mut self, flip_result: bool) {
        self.flip_result = flip_result;
    }

    /// `isCenterlineAdded` getter (§16.2).
    #[must_use]
    pub fn is_centerline_added(&self) -> bool {
        self.is_centerline_added
    }

    /// `isCenterlineAdded` setter (§16.2): no gate.
    pub fn set_is_centerline_added(&mut self, is_centerline_added: bool) {
        self.is_centerline_added = is_centerline_added;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::SketchErrorCode;

    fn axis() -> SpunProfileAxisArg {
        SpunProfileAxisArg::ConstructionAxis {
            point: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::X,
        }
    }

    /// §16.2's defaults: isAxisProjected true, tolerance 0.001 cm, flipResult false,
    /// isCenterlineAdded true.
    #[test]
    fn defaults_match_the_table() {
        let input = SpunProfileInput::new(vec![SpunProfileEntityArg::Body], Some(axis())).unwrap();
        assert!(input.is_axis_projected());
        assert_eq!(input.tolerance(), DEFAULT_SPUN_TOLERANCE_CM);
        assert!(!input.flip_result());
        assert!(input.is_centerline_added());
        assert_eq!(input.entities().len(), 1);
        assert_eq!(input.entities()[0], SpunProfileEntityArg::Body);
        assert_eq!(input.axis(), Some(&axis()));
    }

    /// §16.1's constructor gates: the axis first, then the entities; null entries are
    /// kept in place and an all-null array passes.
    #[test]
    fn constructor_gates() {
        assert_eq!(
            SpunProfileInput::new(Vec::new(), None).unwrap_err(),
            SketchError::InvalidArgument("spun_axis")
        );
        let err = SpunProfileInput::new(Vec::new(), Some(axis())).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("spun_entities"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(
            SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                Some(SpunProfileAxisArg::NonLinearEdge)
            )
            .unwrap_err(),
            SketchError::InvalidArgument("spun_axis_not_linear")
        );
        let nulls = SpunProfileInput::new(
            vec![SpunProfileEntityArg::Null, SpunProfileEntityArg::Null],
            Some(axis()),
        )
        .unwrap();
        assert_eq!(
            nulls.entities(),
            &[SpunProfileEntityArg::Null, SpunProfileEntityArg::Null]
        );
        // The entity types and the perpendicular rule are the compute arm's checks
        // (§16.1), so every entity tag and the Unsupported axis pass here.
        let input = SpunProfileInput::new(
            vec![
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Face,
                SpunProfileEntityArg::Unsupported,
            ],
            Some(SpunProfileAxisArg::Unsupported),
        )
        .unwrap();
        assert_eq!(input.entities().len(), 3);
        assert_eq!(input.axis(), Some(&SpunProfileAxisArg::Unsupported));
    }

    /// Null entries stay in their slots; a rejected setter leaves the previous value.
    #[test]
    fn null_entries_stay_and_rejections_leave_the_input_unchanged() {
        let mut input = SpunProfileInput::new(
            vec![
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Null,
                SpunProfileEntityArg::Face,
            ],
            Some(axis()),
        )
        .unwrap();
        assert_eq!(
            input.entities(),
            &[
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Null,
                SpunProfileEntityArg::Face
            ]
        );
        assert_eq!(
            input.set_entities(Vec::new()).unwrap_err(),
            SketchError::InvalidArgument("spun_entities")
        );
        assert_eq!(input.entities().len(), 3);
        assert_eq!(
            input.set_axis(None).unwrap_err(),
            SketchError::InvalidArgument("spun_axis")
        );
        assert_eq!(input.axis(), Some(&axis()));
        assert!(
            input
                .set_axis(Some(SpunProfileAxisArg::NonLinearEdge))
                .is_err()
        );
        assert_eq!(input.axis(), Some(&axis()));
        input
            .set_entities(vec![SpunProfileEntityArg::Null])
            .unwrap();
        assert_eq!(input.entities(), &[SpunProfileEntityArg::Null]);
    }

    /// §16.2's tolerance gate: the bound itself passes; below it fails and the value
    /// stays.
    #[test]
    fn tolerance_gate() {
        let mut input =
            SpunProfileInput::new(vec![SpunProfileEntityArg::Face], Some(axis())).unwrap();
        assert!(input.set_tolerance(MIN_SPUN_TOLERANCE_CM).is_ok());
        assert_eq!(input.tolerance(), MIN_SPUN_TOLERANCE_CM);
        assert!(input.set_tolerance(MIN_SPUN_TOLERANCE_CM * 0.999).is_err());
        assert_eq!(input.tolerance(), MIN_SPUN_TOLERANCE_CM);
        assert!(input.set_tolerance(0.5).is_ok());
        assert_eq!(input.tolerance(), 0.5);
        let err = input.set_tolerance(9.99e-7).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(err.message().contains("0.000001"), "{}", err.message());
        assert!(input.set_tolerance(f64::NAN).is_err());
        assert_eq!(input.tolerance(), 0.5);
        assert!(input.set_tolerance(f64::INFINITY).is_ok());
        assert_eq!(input.tolerance(), f64::INFINITY);
    }

    /// The flag setters round-trip (§16.2).
    #[test]
    fn flag_setters_round_trip() {
        let mut input =
            SpunProfileInput::new(vec![SpunProfileEntityArg::Body], Some(axis())).unwrap();
        input.set_is_axis_projected(false);
        input.set_flip_result(true);
        input.set_is_centerline_added(false);
        assert!(!input.is_axis_projected());
        assert!(input.flip_result());
        assert!(!input.is_centerline_added());
    }

    /// The three setter failures carry distinct messages.
    #[test]
    fn gate_messages_are_distinct() {
        let messages = [
            SketchError::InvalidArgument("spun_axis").message(),
            SketchError::InvalidArgument("spun_axis_not_linear").message(),
            SketchError::InvalidArgument("spun_entities").message(),
        ];
        assert_ne!(messages[0], messages[1]);
        assert_ne!(messages[1], messages[2]);
        assert_ne!(messages[0], messages[2]);
    }
}

/// One piece of a spun-profile chain in the profile's own frame: x is the position along
/// the axis, y the distance from it (z is 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpunProfilePiece {
    /// A straight segment.
    Line {
        /// The segment's start.
        start: Point3,
        /// The segment's end.
        end: Point3,
    },
    /// A circular arc through three points.
    Arc {
        /// The arc's start.
        start: Point3,
        /// A point on the arc between its ends.
        mid: Point3,
        /// The arc's end.
        end: Point3,
    },
}

impl SpunProfilePiece {
    fn start(&self) -> Point3 {
        match *self {
            Self::Line { start, .. } | Self::Arc { start, .. } => start,
        }
    }

    fn end(&self) -> Point3 {
        match *self {
            Self::Line { end, .. } | Self::Arc { end, .. } => end,
        }
    }
}

/// The distance below which a chain piece ends where the chain already is and is dropped.
const SPUN_PIECE_TOL: f64 = 1e-7;
/// The kernel's absolute resolution: the inserted curves share an end point found within it.
const SPUN_POINT_RESOLUTION: f64 = 1e-6;

/// A chain cleaned for insertion: pieces that end where the chain already is are dropped,
/// and an arc whose middle point lies on its chord becomes a line.
fn clean_chain(chain: &[SpunProfilePiece]) -> Vec<SpunProfilePiece> {
    let Some(first) = chain.first() else {
        return Vec::new();
    };
    let mut current = first.start();
    let mut out = Vec::new();
    for piece in chain {
        if piece.end().distance_to(current) <= SPUN_PIECE_TOL {
            continue;
        }
        let piece = match *piece {
            SpunProfilePiece::Arc { start, mid, end } if on_chord(start, mid, end) => {
                SpunProfilePiece::Line { start, end }
            }
            p => p,
        };
        current = piece.end();
        out.push(piece);
    }
    out
}

/// True when `mid` lies on the segment from `a` to `b` within the global point tolerance.
fn on_chord(a: Point3, mid: Point3, b: Point3) -> bool {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let t = if len2 > 0.0 {
        ((mid - a).dot(ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + ab * t).distance_to(mid) <= cw_math::Tolerance::GLOBAL.equal_point
}

/// A curve of the placed profile in sketch space, before insertion.
#[derive(Clone, Debug)]
enum PlacedCurve {
    Line(Point3, Point3),
    Arc(cw_geom::Arc3D),
    EllipticalArc(cw_geom::EllipticalArc3D, Point3, Point3),
}

/// The arc from `start` through `mid` to `end` in the sketch plane, counter-clockwise about
/// +Z.
fn plane_arc(start: Point3, mid: Point3, end: Point3) -> Option<cw_geom::Arc3D> {
    let arc = cw_geom::Arc3D::create_by_three_points(start, mid, end).ok()?;
    if arc.normal().z >= 0.0 {
        Some(arc)
    } else {
        cw_geom::Arc3D::create_by_three_points(end, mid, start).ok()
    }
}

/// The orthographic image on the sketch plane of the arc from `start` through `mid` to `end`
/// (in 3D): an arc when the arc's plane is the sketch plane's, otherwise an elliptical arc
/// (the affine image of its circle).
fn projected_arc(start: Point3, mid: Point3, end: Point3) -> Option<PlacedCurve> {
    let flat = |p: Point3| Point3::new(p.x, p.y, 0.0);
    let arc = cw_geom::Arc3D::create_by_three_points(start, mid, end).ok()?;
    let n = arc.normal();
    if (n.x * n.x + n.y * n.y).sqrt() <= cw_math::Tolerance::GLOBAL.equal_vector {
        return plane_arc(flat(start), flat(mid), flat(end)).map(PlacedCurve::Arc);
    }
    // The circle c + r(cos t·x + sin t·y) maps to c' + M(cos t, sin t), M = r[x' y'].
    let x = arc.reference_vector();
    let y = n.cross(x);
    let r = arc.radius();
    let (a, b, c, d) = (r * x.x, r * y.x, r * x.y, r * y.y);
    // The singular values and the left singular vectors of M = [[a, b], [c, d]].
    let e = (a + d) / 2.0;
    let f = (a - d) / 2.0;
    let g = (c + b) / 2.0;
    let h = (c - b) / 2.0;
    let q = (e * e + h * h).sqrt();
    let w = (f * f + g * g).sqrt();
    let (major, minor) = (q + w, (q - w).abs());
    if minor <= cw_math::Tolerance::GLOBAL.equal_point {
        return None;
    }
    let phi = (g.atan2(f) + h.atan2(e)) / 2.0;
    let u = Vector3::new(phi.cos(), phi.sin(), 0.0);
    let centre = flat(arc.center());
    let v = Vector3::Z.cross(u);
    let angle = |p: Point3| {
        let k = flat(p) - centre;
        (k.dot(v) / minor).atan2(k.dot(u) / major)
    };
    let (s, m, t) = (angle(start), angle(mid), angle(end));
    let tau = std::f64::consts::TAU;
    let ccw = |from: f64, to: f64| (to - from).rem_euclid(tau);
    let (from, to, first, last) = if ccw(s, m) < ccw(s, t) {
        (s, s + ccw(s, t), flat(start), flat(end))
    } else {
        (t, t + ccw(t, s), flat(end), flat(start))
    };
    cw_geom::EllipticalArc3D::create_proper(centre, Vector3::Z, u, major, minor, from, to)
        .ok()
        .map(|e| PlacedCurve::EllipticalArc(e, first, last))
}

impl crate::sketch::Sketch {
    /// Insert the chains of a spun profile, one per source entity, the way projected
    /// geometry is inserted. Each chain is in the profile's own frame (x along the axis, y
    /// the distance from it). The axis is in sketch space: on the sketch plane when the
    /// axis was projected, the real axis otherwise (then every placed curve is projected
    /// onto the sketch plane).
    ///
    /// Per chain: pieces that end where the chain already is (within 1e-7 cm) are dropped
    /// and an arc whose middle lies on its chord becomes a line. When `is_centerline_added`
    /// and the chain's first start and last end differ and both lie within `tolerance` of
    /// the axis, a centerline from the first start to the last end closes it. The frame's
    /// y direction is `d × n` (d the axis direction, n the sketch normal), turned to the side
    /// the sketch's (+1, +1) diagonal points to (kept when exactly across it);
    /// `flip_result` mirrors the profile across the axis.
    ///
    /// The curves are reference geometry and add no constraint. Line and arc ends found
    /// within the kernel resolution (1e-6 cm) are shared within the call, never with points
    /// already in the sketch; a line whose ends would share a point gets a separate end
    /// point; arc centres are always new. Returns every new entity (curves and points) in
    /// creation order. An axis along the sketch normal fails with code 3
    /// (`InvalidArgument("axis")`).
    #[allow(clippy::too_many_arguments)]
    pub fn insert_spun_profile(
        &mut self,
        axis_point: Point3,
        axis_direction: Vector3,
        is_axis_projected: bool,
        flip_result: bool,
        is_centerline_added: bool,
        tolerance: f64,
        chains: &[Vec<SpunProfilePiece>],
    ) -> Result<Vec<EntityId>, SketchError> {
        use crate::entity::{CurveGeometry, CurveKind, SketchEntity, SketchLine};
        let bad_axis = SketchError::InvalidArgument("axis");
        let d = axis_direction;
        let length = d.length();
        if length.is_nan() || length <= 0.0 {
            return Err(bad_axis);
        }
        let d = d.normalized();
        let side = d.cross(Vector3::Z);
        if side.length() <= cw_math::Tolerance::GLOBAL.equal_vector {
            return Err(bad_axis);
        }
        let mut y_dir = side.normalized();
        if y_dir.dot(Vector3::new(1.0, 1.0, 0.0)) < 0.0 {
            y_dir = -y_dir;
        }
        // The local point in 3D (before any projection onto the sketch plane).
        let spin = |p: Point3| {
            let y = if flip_result { -p.y } else { p.y };
            axis_point + d * p.x + y_dir * y
        };
        let place = |p: Point3| {
            let q = spin(p);
            if is_axis_projected {
                q
            } else {
                Point3::new(q.x, q.y, 0.0)
            }
        };
        // Place every chain before inserting anything.
        let mut placed: Vec<(PlacedCurve, bool)> = Vec::new();
        for chain in chains {
            let pieces = clean_chain(chain);
            let closing = match (pieces.first(), pieces.last()) {
                (Some(first), Some(last))
                    if is_centerline_added
                        && first.start() != last.end()
                        && first.start().y.abs() <= tolerance
                        && last.end().y.abs() <= tolerance =>
                {
                    Some(SpunProfilePiece::Line {
                        start: first.start(),
                        end: last.end(),
                    })
                }
                _ => None,
            };
            for (piece, centerline) in pieces
                .iter()
                .map(|p| (*p, false))
                .chain(closing.map(|p| (p, true)))
            {
                let curve = match piece {
                    SpunProfilePiece::Line { start, end } => {
                        PlacedCurve::Line(place(start), place(end))
                    }
                    SpunProfilePiece::Arc { start, mid, end } => {
                        let (s, m, e) = (spin(start), spin(mid), spin(end));
                        let arc = if is_axis_projected {
                            plane_arc(s, m, e).map(PlacedCurve::Arc)
                        } else {
                            projected_arc(s, m, e)
                        };
                        arc.ok_or(SketchError::InvalidGeometry("spun_profile_arc"))?
                    }
                };
                placed.push((curve, centerline));
            }
        }
        // Insert: shared end points within the call, new centres, reference curves.
        let before: Vec<EntityId> = self.iter().map(SketchEntity::id).collect();
        let mut shared: Vec<(Point3, EntityId)> = Vec::new();
        let mut end_point = |s: &mut Self, at: Point3| -> EntityId {
            if let Some((_, id)) = shared
                .iter()
                .find(|(q, _)| q.distance_to(at) <= SPUN_POINT_RESOLUTION)
            {
                return *id;
            }
            let id = s.add_raw_point(at);
            shared.push((at, id));
            id
        };
        for (curve, centerline) in placed {
            let (kind, geometry, refs) = match curve {
                PlacedCurve::Line(a, b) => {
                    let pa = end_point(self, a);
                    let mut pb = end_point(self, b);
                    if pb == pa {
                        pb = self.add_raw_point(b);
                    }
                    (
                        CurveKind::Line,
                        CurveGeometry::Line(SketchLine::new(a, b)),
                        vec![pa, pb],
                    )
                }
                PlacedCurve::Arc(arc) => {
                    let ps = end_point(self, arc.start_point());
                    let pe = end_point(self, arc.end_point());
                    let pc = self.add_raw_point(arc.center());
                    (CurveKind::Arc, CurveGeometry::Arc(arc), vec![pc, ps, pe])
                }
                PlacedCurve::EllipticalArc(arc, first, last) => {
                    let ps = end_point(self, first);
                    let pe = end_point(self, last);
                    let pc = self.add_raw_point(arc.center());
                    (
                        CurveKind::EllipticalArc,
                        CurveGeometry::EllipticalArc(arc),
                        vec![pc, ps, pe],
                    )
                }
            };
            let id = self.push_curve(kind, geometry, refs.clone());
            if let Some(i) = self.entity_index(id)
                && let SketchEntity::Curve(c) = &mut self.entities[i]
            {
                c.is_reference = true;
                c.is_projected = true;
                c.is_centerline = centerline;
            }
            for r in refs {
                if let Some(i) = self.entity_index(r)
                    && let SketchEntity::Point(p) = &mut self.entities[i]
                {
                    p.is_reference = true;
                    p.is_projected = true;
                }
            }
        }
        Ok(self
            .iter()
            .map(SketchEntity::id)
            .filter(|id| !before.contains(id))
            .collect())
    }
}

#[cfg(test)]
mod insert_tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchEntity};
    use crate::sketch::Sketch;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn line(a: Point3, b: Point3) -> SpunProfilePiece {
        SpunProfilePiece::Line { start: a, end: b }
    }

    /// The cylinder of radius 1 and height 2 about the axis: (0,0) → (0,1) → (2,1) → (2,0)
    /// in the profile frame (along the axis, distance from it).
    fn cylinder() -> Vec<SpunProfilePiece> {
        vec![
            line(p(0.0, 0.0), p(0.0, 1.0)),
            line(p(0.0, 1.0), p(2.0, 1.0)),
            line(p(2.0, 1.0), p(2.0, 0.0)),
        ]
    }

    fn lines(s: &Sketch, ids: &[EntityId]) -> Vec<(Point3, Point3, bool)> {
        ids.iter()
            .filter_map(|id| match s.entity_by_id(*id) {
                Some(SketchEntity::Curve(c)) => match c.geometry() {
                    CurveGeometry::Line(l) => Some((l.start(), l.end(), c.is_centerline())),
                    _ => None,
                },
                _ => None,
            })
            .collect()
    }

    fn near(a: Point3, b: Point3) -> bool {
        a.distance_to(b) <= 1e-12
    }

    #[test]
    fn a_cylinder_profile_lies_on_the_diagonal_side_and_closes_on_the_axis() {
        for (flip, sx) in [(false, 1.0), (true, -1.0)] {
            let mut s = Sketch::new("Spun", cw_math::Matrix4::IDENTITY);
            let before = s.entity_count();
            let out = s
                .insert_spun_profile(
                    Point3::ORIGIN,
                    Vector3::Y,
                    true,
                    flip,
                    true,
                    0.001,
                    &[cylinder()],
                )
                .expect("profile");
            // Three lines, the centerline and four shared points.
            assert_eq!(out.len(), 8);
            assert_eq!(s.entity_count(), before + 8);
            let got = lines(&s, &out);
            let want = [
                (p(0.0, 0.0), p(sx, 0.0), false),
                (p(sx, 0.0), p(sx, 2.0), false),
                (p(sx, 2.0), p(0.0, 2.0), false),
                (p(0.0, 0.0), p(0.0, 2.0), true),
            ];
            assert_eq!(got.len(), 4);
            for ((a, b, c), (wa, wb, wc)) in got.iter().zip(want) {
                assert!(near(*a, wa) && near(*b, wb), "{a:?}→{b:?} vs {wa:?}→{wb:?}");
                assert_eq!(*c, wc);
            }
            // Reference geometry, no constraints, ends shared within the call.
            for id in &out {
                match s.entity_by_id(*id) {
                    Some(SketchEntity::Curve(c)) => {
                        assert!(c.is_reference());
                        assert_eq!(c.point_refs().len(), 2);
                    }
                    Some(SketchEntity::Point(q)) => assert!(q.is_reference()),
                    _ => panic!("unexpected entity"),
                }
            }
            assert!(s.constraints().is_empty());
        }
        // Without the centerline: three lines and four points.
        let mut s = Sketch::new("Spun", cw_math::Matrix4::IDENTITY);
        let out = s
            .insert_spun_profile(
                Point3::ORIGIN,
                Vector3::Y,
                true,
                false,
                false,
                0.001,
                &[cylinder()],
            )
            .expect("profile");
        assert_eq!(out.len(), 7);
    }

    #[test]
    fn a_horizontal_axis_puts_the_profile_above_it_and_a_normal_axis_fails() {
        let mut s = Sketch::new("Spun", cw_math::Matrix4::IDENTITY);
        let out = s
            .insert_spun_profile(
                Point3::ORIGIN,
                Vector3::X,
                true,
                false,
                false,
                0.001,
                &[cylinder()],
            )
            .expect("profile");
        let got = lines(&s, &out);
        assert!(near(got[1].0, p(0.0, 1.0)) && near(got[1].1, p(2.0, 1.0)));
        assert_eq!(
            s.insert_spun_profile(
                Point3::ORIGIN,
                Vector3::Z,
                true,
                false,
                true,
                0.001,
                &[cylinder()]
            )
            .unwrap_err(),
            SketchError::InvalidArgument("axis")
        );
    }

    #[test]
    fn a_sphere_arc_runs_counter_clockwise_and_shares_the_centerline_ends() {
        let mut s = Sketch::new("Spun", cw_math::Matrix4::IDENTITY);
        let half = vec![SpunProfilePiece::Arc {
            start: p(-1.0, 0.0),
            mid: p(0.0, 1.0),
            end: p(1.0, 0.0),
        }];
        let out = s
            .insert_spun_profile(
                Point3::ORIGIN,
                Vector3::X,
                true,
                false,
                true,
                0.001,
                &[half],
            )
            .expect("profile");
        let curves: Vec<_> = out
            .iter()
            .filter_map(|id| match s.entity_by_id(*id) {
                Some(SketchEntity::Curve(c)) => Some(c.clone()),
                _ => None,
            })
            .collect();
        assert_eq!(curves.len(), 2);
        match curves[0].geometry() {
            CurveGeometry::Arc(a) => {
                assert!(near(a.center(), Point3::ORIGIN));
                assert!(a.normal().z > 0.0);
                assert!(near(a.start_point(), p(1.0, 0.0)));
                assert!(near(a.end_point(), p(-1.0, 0.0)));
            }
            other => panic!("not an arc: {other:?}"),
        }
        // The centerline shares the arc's two end points; the arc's centre is its own.
        let arc_refs = curves[0].point_refs();
        let centerline_refs = curves[1].point_refs();
        assert!(curves[1].is_centerline());
        assert!(centerline_refs.iter().all(|r| arc_refs[1..].contains(r)));
        assert!(!centerline_refs.contains(&arc_refs[0]));
        // Arc centre, two shared ends, the arc and the centerline.
        assert_eq!(out.len(), 5);
    }

    #[test]
    fn a_tilted_real_axis_foreshortens_along_the_axis() {
        let mut s = Sketch::new("Spun", cw_math::Matrix4::IDENTITY);
        let tilted = Vector3::new(1.0, 0.0, 1.0);
        let half = vec![SpunProfilePiece::Arc {
            start: p(-1.0, 0.0),
            mid: p(0.0, 1.0),
            end: p(1.0, 0.0),
        }];
        let out = s
            .insert_spun_profile(Point3::ORIGIN, tilted, false, false, true, 0.001, &[half])
            .expect("profile");
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let curves: Vec<_> = out
            .iter()
            .filter_map(|id| match s.entity_by_id(*id) {
                Some(SketchEntity::Curve(k)) => Some(k.clone()),
                _ => None,
            })
            .collect();
        match curves[0].geometry() {
            CurveGeometry::EllipticalArc(e) => {
                assert_eq!(curves[0].kind(), CurveKind::EllipticalArc);
                assert!(near(e.center(), Point3::ORIGIN));
                assert!((e.major_radius() - 1.0).abs() <= 1e-12);
                assert!((e.minor_radius() - c).abs() <= 1e-12);
                // The radial distance is kept along +Y; the axis part shrinks by cos 45°.
                let at = |r: EntityId| match s.entity_by_id(r) {
                    Some(SketchEntity::Point(q)) => q.geometry(),
                    _ => panic!("not a point"),
                };
                let refs = curves[0].point_refs();
                let ends = [at(refs[1]), at(refs[2])];
                assert!(ends.iter().any(|q| near(*q, p(c, 0.0))));
                assert!(ends.iter().any(|q| near(*q, p(-c, 0.0))));
            }
            other => panic!("not an elliptical arc: {other:?}"),
        }
        let got = lines(&s, &out);
        assert!(near(got[0].0, p(-c, 0.0)) && near(got[0].1, p(c, 0.0)) && got[0].2);
    }

    #[test]
    fn cleaning_drops_returning_pieces_and_straightens_flat_arcs() {
        let chain = vec![
            line(p(0.0, 0.0), p(0.0, 5e-8)),
            SpunProfilePiece::Arc {
                start: p(0.0, 0.0),
                mid: p(1.0, 0.0),
                end: p(2.0, 0.0),
            },
        ];
        assert_eq!(clean_chain(&chain), vec![line(p(0.0, 0.0), p(2.0, 0.0))]);
    }
}

//! §13 offset constraints: the input, the constraint record, the verified sign convention
//! and the two creation calls.
//!
//! Two-phase flow follows the reference: `GeometricConstraints.createOffsetInput(curves,
//! offset)` builds an [`OffsetConstraintInput`] (§13.1), its setters validate each
//! assignment, then [`Sketch::add_offset2`] applies the input (§13.3). The reference's
//! null-array and null-offset rejections map to the empty-vector and unevaluable-expression
//! failures below (a Rust `Vec`/`ValueInput` cannot be null).
//!
//! Sign convention checked against the spec's evidence:
//! - positive offset = right of the flow direction, negative = left (§13.1); the flow runs
//!   from curve 1 to curve 2 in the chain order (§13.1).
//! - for a line the right-of-flow direction is the flow direction rotated −90° about the
//!   sketch normal: `direction × Z`. §22.5 pins it: the two-sided offset of AB (A=(1,1),
//!   B=(5,1), §22.1 — flow +X at y=1) by .3 returns y=.7 for the first constraint, whose
//!   parameter is +0.30, i.e. the positive side moved along −Y = (+X) × Z.
//! - a single closed circle or ellipse always flows CCW, so positive = outward (§13.1):
//!   the child radius is `r + d`. The crate's arcs travel CCW about their stored normal
//!   (the stored-angle parameterisation), so the same outward rule is applied to arcs —
//!   an extrapolation from the recorded circle/ellipse rule (item 29).
//! - a spline offset produces a SketchControlPointSpline without a displayed control frame
//!   (§8.9, §22.5); the crate has no NURBS offset algorithm, so splines, conics, ellipses
//!   and elliptical arcs are rejected at apply time (item 28).
//!
//! The input's `offset` property is the same `ValueInput` type as §12.1 (numeric or
//! expression); it lives in [`crate::patterns`] until a shared home exists.

use cw_geom::{Arc3D, Circle3D};
use cw_math::{Point3, Tolerance, Vector3};

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::patterns::ValueInput;
use crate::sketch::Sketch;

/// §13.1: the offset input, created by
/// `GeometricConstraints.createOffsetInput(curves, offset)`.
#[derive(Clone, Debug)]
pub struct OffsetConstraintInput {
    /// The end-connected chain of curves to offset; `Sketch.findConnectedCurves` is the
    /// usual source (§13.1). Fusion's code-3 rejection of a null array (§13.3) maps to the
    /// empty vector; a null or non-curve entry and a curve from another sketch are
    /// unrepresentable in Rust (owned values — noted in the report).
    curves: Vec<SketchCurve>,
    /// Real = cm, or an expression (§13.1). Sign: positive = right of the flow direction.
    /// Fusion's code-3 rejection of a null value is unrepresentable (the value is passed
    /// directly); an unevaluable expression fails code 3 at apply time (§13.3).
    offset: ValueInput,
    /// A point **on one of the input curves** where the offset dimension is attached;
    /// null = Fusion picks a default spot (§13.1). A point not on any input curve makes
    /// the add fail with code 3 (§13.3 — the check runs for both `addOffset2` and
    /// `addTwoSidesOffset`, DT confirms).
    dimension_point: Option<Point3>,
    /// When true, every input curve must still have its own counterpart in the result, in
    /// the same sequence; an offset in which some curve would vanishes fails (§13.1).
    /// When false, such curves may drop out and the result may have fewer segments.
    /// Zero distance and self-intersecting results are U-70 (§13.1).
    is_topology_matched: bool,
}

impl OffsetConstraintInput {
    /// `createOffsetInput(curves, offset)` — the verified constructor (§13.1). A null
    /// (here: empty) curves array fails code 3 (§13.3). §22.5's fresh input carries the
    /// given offset; the dimension point is null and `isTopologyMatched` is true by
    /// default (§13.1).
    pub fn new(curves: Vec<SketchCurve>, offset: ValueInput) -> Result<Self, SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidParameter("curves"));
        }
        Ok(Self {
            curves,
            offset,
            dimension_point: None,
            is_topology_matched: true,
        })
    }

    /// `curves` setter (§13.1: get/set): a null (here: empty) array fails code 3 (§13.3).
    pub fn set_curves(&mut self, curves: Vec<SketchCurve>) -> Result<(), SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidParameter("curves"));
        }
        self.curves = curves;
        Ok(())
    }

    /// `curves` getter (§13.1).
    #[must_use]
    pub fn curves(&self) -> &[SketchCurve] {
        &self.curves
    }

    /// `offset` setter (§13.1: get/set). The value is stored unevaluated; an unevaluable
    /// expression fails code 3 at apply time (§13.3, item 22's pattern).
    pub fn set_offset(&mut self, offset: ValueInput) {
        self.offset = offset;
    }

    /// `offset` getter (§13.1).
    #[must_use]
    pub fn offset(&self) -> &ValueInput {
        &self.offset
    }

    /// `dimensionPoint` setter (§13.1: get/set, default null). No check runs at set time —
    /// the on-curve test runs when the input is applied (§13.3).
    pub fn set_dimension_point(&mut self, point: Option<Point3>) {
        self.dimension_point = point;
    }

    /// `dimensionPoint` getter (§13.1).
    #[must_use]
    pub fn dimension_point(&self) -> Option<Point3> {
        self.dimension_point
    }

    /// `isTopologyMatched` setter (§13.1: get/set, default true).
    pub fn set_is_topology_matched(&mut self, matched: bool) {
        self.is_topology_matched = matched;
    }

    /// `isTopologyMatched` getter (§13.1).
    #[must_use]
    pub fn is_topology_matched(&self) -> bool {
        self.is_topology_matched
    }
}

/// §13.2: the offset constraint created by `addOffset2`/`addTwoSidesOffset`. The
/// reference's `dimension` member (normally a SketchOffsetCurvesDimension, or a
/// SketchOffsetDimension after the user deleted it, or null) is the id of the dimension the
/// creator made automatically (§13.2: it has no creator of its own; §10); the retired paths
/// (§11.2 `addOffset`, §6.5 `offset`) record `None` — §13.2's null arm (item 64). The
/// SketchOffsetDimension-after-deletion arm is unconstructible here: the
/// OffsetCurves dimension cannot become an offset dimension, and deleting the dimension
/// nulls the link instead. `childCurves` is stored
/// as ids resolvable through [`Sketch::entity_by_id`] (the pattern precedent stores the
/// created copies as ids too); the reference's parent/child orders are unspecified (§13.2),
/// so the crate stores both in chain order.
#[derive(Clone, Debug)]
pub struct OffsetConstraint {
    /// The originals' ids, live references into the owning sketch, in chain order (the
    /// reference's order is unspecified). Deleting a parent removes its id here.
    parent_curve_ids: Vec<EntityId>,
    /// The created child curves' ids, in chain order; a curve that dropped out (§13.1
    /// `isTopologyMatched = false`) has no entry, and deleting a child removes its id.
    child_curve_ids: Vec<EntityId>,
    /// The current offset in cm; read-only (change it through the dimension's parameter —
    /// §10's dimension records the value; the crate has no parameter table).
    distance: f64,
    /// Get-only (§13.2): mirrors the input's flag.
    is_topology_matched: bool,
    /// The automatically created §10 offset dimension's id (§13.2), or `None` on the
    /// retired paths; deleting the dimension nulls the link (§13.2's null arm).
    pub(crate) dimension: Option<crate::dimensions::DimensionId>,
}

impl OffsetConstraint {
    /// `parentCurves` getter (§13.2): the originals' ids; resolve each through
    /// [`Sketch::entity_by_id`] for its current geometry.
    #[must_use]
    pub fn parent_curve_ids(&self) -> &[EntityId] {
        &self.parent_curve_ids
    }

    /// Drop a deleted entity from the parent and child lists. Returns true when the
    /// constraint no longer relates anything — no parent or no child left — and must be
    /// retired together with its dimension.
    pub(crate) fn forget(&mut self, id: EntityId) -> bool {
        self.parent_curve_ids.retain(|p| *p != id);
        self.child_curve_ids.retain(|c| *c != id);
        self.parent_curve_ids.is_empty() || self.child_curve_ids.is_empty()
    }

    /// `childCurves` getter (§13.2): the created children's ids; resolve each through
    /// [`Sketch::entity_by_id`].
    #[must_use]
    pub fn child_curve_ids(&self) -> &[EntityId] {
        &self.child_curve_ids
    }

    /// `distance` getter (§13.2: read-only, cm).
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// `isTopologyMatched` getter (§13.2: get-only).
    #[must_use]
    pub fn is_topology_matched(&self) -> bool {
        self.is_topology_matched
    }

    /// `dimension` getter (§13.2): the automatically created offset dimension's id, or
    /// `None` on the retired paths or after the dimension was deleted.
    #[must_use]
    pub fn dimension(&self) -> Option<crate::dimensions::DimensionId> {
        self.dimension
    }
}

/// The right-of-flow direction of a flow `direction` in the sketch plane: the direction
/// rotated −90° about the sketch normal +Z, i.e. `direction × Z` (§13.1; §22.5 fixture:
/// flow +X at y=1 offset +0.3 lands at y=0.7, along −Y). `None` when the direction is
/// parallel to the sketch normal — a vertical line has no in-plane perpendicular, so the
/// offset direction is undefined (item 29).
fn right_of_flow(direction: Vector3) -> Option<Vector3> {
    let right = direction.cross(Vector3::Z);
    if right.length_squared() <= f64::EPSILON {
        return None;
    }
    Some(right.normalized())
}

/// The planned child geometry of one parent curve at signed distance `d`, or `None` when
/// the curve vanishes (§13.1: an inward offset whose radius is non-positive — a fillet arc
/// smaller than the offset distance). Unsupported variants fail: Fusion offsets them
/// (§22.5: a spline offset yields a SketchControlPointSpline with a hidden frame) but the
/// crate has no offset algorithm for them (item 28).
fn plan_child(
    curve: &SketchCurve,
    d: f64,
) -> Result<Option<(CurveKind, CurveGeometry)>, SketchError> {
    match &curve.curve {
        CurveGeometry::Line(l) => {
            if l.is_zero_length() {
                return Err(SketchError::InvalidGeometry("zero_length"));
            }
            // A line parallel to the sketch normal has no in-plane perpendicular
            // (direction × Z vanishes): unreachable in a 2D sketch, kept as a guard.
            let Some(right) = right_of_flow(l.direction().normalized()) else {
                return Err(SketchError::InvalidGeometry("offset_direction_undefined"));
            };
            let child = SketchLine::new(l.start() + right * d, l.end() + right * d);
            Ok(Some((CurveKind::Line, CurveGeometry::Line(child))))
        }
        CurveGeometry::Arc(a) => {
            // The arc travels CCW about its stored normal (the stored-angle parameterisation),
            // so right of flow = radially outward (§13.1's circle rule extrapolated — item 29).
            let radius = a.radius() + d;
            if radius <= 0.0 {
                return Ok(None);
            }
            let child = Arc3D::create_by_center(
                a.center(),
                a.normal(),
                a.reference_vector(),
                radius,
                a.start_angle(),
                a.end_angle(),
            )
            .map_err(|_| SketchError::InvalidGeometry("offset_curve_vanished"))?;
            Ok(Some((CurveKind::Arc, CurveGeometry::Arc(child))))
        }
        CurveGeometry::Circle(c) => {
            // A closed circle always flows CCW, so positive = outward (§13.1).
            let radius = c.radius() + d;
            if radius <= 0.0 {
                return Ok(None);
            }
            let child = Circle3D::create_by_center(c.center(), c.normal(), radius)
                .map_err(|_| SketchError::InvalidGeometry("offset_curve_vanished"))?;
            Ok(Some((CurveKind::Circle, CurveGeometry::Circle(child))))
        }
        // Ellipses, elliptical arcs, conics and splines: rejected (item 28).
        _ => Err(SketchError::InvalidGeometry("offset_unsupported_curve")),
    }
}

/// True when `p` lies on any of `curves` within the global point tolerance (§13.3's
/// dimension-point check). Unsupported curve variants are skipped: the
/// crate cannot evaluate them, and an add over a chain containing one fails on the variant
/// anyway (item 28) — the divergence is unreachable in outcomes. A non-finite point fails
/// every distance test and is rejected.
fn point_on_any_curve(p: Point3, curves: &[SketchCurve]) -> bool {
    let tol = Tolerance::GLOBAL.equal_point;
    for curve in curves {
        match &curve.curve {
            CurveGeometry::Line(l) => {
                let start = l.start();
                if l.is_zero_length() {
                    if start.distance_to(p) <= tol {
                        return true;
                    }
                    continue;
                }
                // Clamp the projection parameter so the endpoints count as on-curve.
                let dir = l.direction();
                let dd = dir.dot(dir);
                let t = ((p - start).dot(dir) / dd).clamp(0.0, 1.0);
                if (start + dir * t).distance_to(p) <= tol {
                    return true;
                }
            }
            CurveGeometry::Arc(a) => {
                // The split's on-arc test: the angle from the arc's frame plus the positional
                // distance to the evaluated arc (the angle test alone accepts points off the
                // circle or off the plane). Endpoints count as on-curve.
                let b = a.normal().cross(a.reference_vector());
                let offset = p - a.center();
                let t = offset.dot(b).atan2(offset.dot(a.reference_vector()));
                if cw_geom::conventions::arc_sweep(a.start_angle(), t) > a.sweep() + tol {
                    continue;
                }
                let on_arc = a.center()
                    + a.reference_vector() * (a.radius() * t.cos())
                    + b * (a.radius() * t.sin());
                if on_arc.distance_to(p) <= tol {
                    return true;
                }
            }
            CurveGeometry::Circle(c) => {
                // Drop the out-of-plane component, then test the radius.
                let v = p - c.center();
                let in_plane = v - c.normal() * v.dot(c.normal());
                if (in_plane.length() - c.radius()).abs() <= tol {
                    return true;
                }
            }
            // Ellipses, elliptical arcs, conics and splines: no on-curve test available
            // (item 28); skip — the add fails on the variant anyway.
            _ => {}
        }
    }
    false
}

/// The retired `Sketch.offset`'s offset-usability threshold (an offset counts only when
/// `1e-6 < |offset|`): an offset within the threshold counts as 0/omitted and the distance
/// comes from the direction point instead.
const RETIRED_OFFSET_EPSILON: f64 = 1e-6;

/// The distance from `p` to one curve: a line's nearest point clamps to the segment,
/// an arc's candidate falls back to its endpoints outside the sweep, a circle's nearest
/// point is the in-plane radial projection. `None` for variants the crate cannot measure
/// (item 28's convention: the add fails on the variant anyway).
fn distance_to_curve(p: Point3, curve: &SketchCurve) -> Option<f64> {
    match &curve.curve {
        CurveGeometry::Line(l) => {
            let start = l.start();
            let dir = l.direction();
            let dd = dir.dot(dir);
            if dd <= f64::EPSILON {
                return Some(start.distance_to(p));
            }
            let t = ((p - start).dot(dir) / dd).clamp(0.0, 1.0);
            Some((start + dir * t).distance_to(p))
        }
        CurveGeometry::Arc(a) => {
            // The same frame angle as `point_on_any_curve`; inside the sweep the nearest
            // point is the circle point at that angle (the out-of-plane offset carries
            // through the distance), outside it the nearest arc point is an endpoint.
            let b = a.normal().cross(a.reference_vector());
            let offset = p - a.center();
            let t = offset.dot(b).atan2(offset.dot(a.reference_vector()));
            if cw_geom::conventions::arc_sweep(a.start_angle(), t) <= a.sweep() {
                let on_circle = a.center()
                    + a.reference_vector() * (a.radius() * t.cos())
                    + b * (a.radius() * t.sin());
                Some(on_circle.distance_to(p))
            } else {
                Some(
                    a.start_point()
                        .distance_to(p)
                        .min(a.end_point().distance_to(p)),
                )
            }
        }
        CurveGeometry::Circle(c) => {
            // The nearest circle point lies along the in-plane radial direction; the
            // out-of-plane offset carries through. On the axis every circle point is
            // equidistant.
            let v = p - c.center();
            let in_plane = v - c.normal() * v.dot(c.normal());
            let d = in_plane.length();
            let z = v.dot(c.normal());
            if d <= f64::EPSILON {
                Some((c.radius() * c.radius() + z * z).sqrt())
            } else {
                Some(((d - c.radius()).powi(2) + z * z).sqrt())
            }
        }
        // Ellipses, elliptical arcs, conics and splines: not measured (item 28).
        _ => None,
    }
}

/// The smallest distance from `p` to any of `curves`, or `None` when no curve is one the
/// crate can measure (the retired `Sketch.offset`'s offset-0 distance derivation).
fn distance_to_chain(p: Point3, curves: &[SketchCurve]) -> Option<f64> {
    let mut best: Option<f64> = None;
    for curve in curves {
        if let Some(d) = distance_to_curve(p, curve) {
            best = Some(best.map_or(d, |b| b.min(d)));
        }
    }
    best
}

/// The side of the chain `direction_point` indicates, as a sign on the crate's per-curve
/// positive direction (§13.1: a line offsets along right-of-flow, an arc/circle radially
/// outward). The spec records the selection only as the side `directionPoint`
/// indicates (item 48): the crate reads it off the first curve's flow — a
/// connected chain's flow is dominated by its seed curve. `None` when the first curve is
/// one the crate cannot orient (unsupported variant, or a zero-length line whose
/// right-of-flow vanishes).
fn chain_side(curves: &[SketchCurve], direction_point: Point3) -> Option<f64> {
    let curve = curves.first()?;
    match &curve.curve {
        CurveGeometry::Line(l) => {
            let right = right_of_flow(l.direction())?;
            Some((direction_point - l.start()).dot(right).signum())
        }
        CurveGeometry::Arc(a) => {
            let v = direction_point - a.center();
            let in_plane = v - a.normal() * v.dot(a.normal());
            let d = in_plane.length();
            Some(if d > a.radius() {
                1.0
            } else if d < a.radius() {
                -1.0
            } else {
                0.0
            })
        }
        CurveGeometry::Circle(c) => {
            let v = direction_point - c.center();
            let in_plane = v - c.normal() * v.dot(c.normal());
            let d = in_plane.length();
            Some(if d > c.radius() {
                1.0
            } else if d < c.radius() {
                -1.0
            } else {
                0.0
            })
        }
        _ => None,
    }
}

impl Sketch {
    /// Resolve the input curves against this sketch: each entry names a curve by id and the
    /// offset is computed from that curve's current geometry. An entry that names no curve
    /// of this sketch (deleted, a point, or from another sketch) fails code 3 (§13.3: a
    /// non-curve entry or a curve from another sketch).
    fn live_offset_curves(&self, curves: &[SketchCurve]) -> Result<Vec<SketchCurve>, SketchError> {
        curves
            .iter()
            .map(|c| match self.entity_by_id(c.id()) {
                Some(SketchEntity::Curve(live)) => Ok(live.clone()),
                _ => Err(SketchError::InvalidArgument("curves")),
            })
            .collect()
    }

    /// The §13.3 input checks, in the spec's order: the curves array (null/empty → code 3;
    /// an entry that is not a curve of this sketch → code 3), the offset (unevaluable or
    /// non-finite → code 3), then the dimension point (not on any input curve → code 3).
    /// Returns the live curves and the evaluated distance.
    fn validate_offset_input(
        &self,
        input: &OffsetConstraintInput,
    ) -> Result<(Vec<SketchCurve>, f64), SketchError> {
        if input.curves().is_empty() {
            return Err(SketchError::InvalidParameter("curves"));
        }
        let curves = self.live_offset_curves(input.curves())?;
        let distance = match input.offset().as_real() {
            Some(v) if v.is_finite() => v,
            _ => return Err(SketchError::InvalidArgument("offset")),
        };
        if let Some(point) = input.dimension_point()
            && !point_on_any_curve(point, &curves)
        {
            return Err(SketchError::InvalidArgument("dimensionPoint"));
        }
        Ok((curves, distance))
    }

    /// Plan one side's child geometries: every curve is planned before any mutation, so a
    /// failure leaves the sketch untouched. A vanishing curve fails when
    /// `is_topology_matched` (§13.1) and drops out otherwise; `None` entries mark the
    /// dropped curves.
    fn plan_offset(
        &self,
        curves: &[SketchCurve],
        distance: f64,
        is_topology_matched: bool,
    ) -> Result<Vec<Option<(CurveKind, CurveGeometry)>>, SketchError> {
        let mut planned = Vec::with_capacity(curves.len());
        for curve in curves {
            match plan_child(curve, distance)? {
                Some(child) => planned.push(Some(child)),
                None => {
                    if is_topology_matched {
                        return Err(SketchError::InvalidGeometry("offset_curve_vanished"));
                    }
                    planned.push(None);
                }
            }
        }
        Ok(planned)
    }

    /// Create the planned child curves (fresh flags, empty point references — the pattern
    /// precedent) and record the constraint (§13.2). `dimension_text_position` is `Some` on
    /// the §13.3 paths, which create the linked SketchOffsetCurvesDimension (§13.2:
    /// it has no creator of its own); the retired paths pass `None` and record no dimension
    /// (§13.2's null arm — item 64). The dimension is created before the constraint is
    /// pushed and holds the index the constraint will occupy; retiring an offset (all its
    /// parents or children deleted) removes its dimension and renumbers the later ones, so
    /// the index stays valid. Each offset gets its own dimension, so the signatures never
    /// collide and the duplicate-driving check never fires (item 64).
    fn commit_offset(
        &mut self,
        curves: &[SketchCurve],
        planned: Vec<Option<(CurveKind, CurveGeometry)>>,
        distance: f64,
        is_topology_matched: bool,
        dimension_text_position: Option<Point3>,
    ) -> OffsetConstraint {
        let mut child_curve_ids = Vec::new();
        for (kind, geometry) in planned.into_iter().flatten() {
            let id = self.push_curve(kind, geometry, Vec::new());
            child_curve_ids.push(id);
        }
        let mut dimension = None;
        if let Some(text_position) = dimension_text_position {
            let dim = self
                .commit_dimension(
                    crate::dimensions::DimensionKind::OffsetCurves {
                        offset_constraint: self.offsets.len(),
                    },
                    distance,
                    text_position,
                    true,
                )
                .expect("each offset dimension has a unique signature");
            dimension = Some(dim.id());
        }
        let constraint = OffsetConstraint {
            parent_curve_ids: curves.iter().map(SketchCurve::id).collect(),
            child_curve_ids,
            distance,
            is_topology_matched,
            dimension,
        };
        self.offsets.push(constraint.clone());
        constraint
    }

    /// §13.3: `addOffset2(input) → OffsetConstraint` — creates the child curves, the
    /// offset constraint and the linked SketchOffsetCurvesDimension (§13.2: the creator
    /// makes it automatically; its text position is the input's `dimensionPoint`, or the
    /// origin when null — item 64). The reference also creates the dimension's
    /// ModelParameter (§10); the crate has no parameter table (module doc).
    pub fn add_offset2(
        &mut self,
        input: &OffsetConstraintInput,
    ) -> Result<OffsetConstraint, SketchError> {
        let (curves, distance) = self.validate_offset_input(input)?;
        let planned = self.plan_offset(&curves, distance, input.is_topology_matched())?;
        Ok(self.commit_offset(
            &curves,
            planned,
            distance,
            input.is_topology_matched(),
            Some(input.dimension_point().unwrap_or(Point3::ORIGIN)),
        ))
    }

    /// §13.3: `addTwoSidesOffset(input, linkOffsets) → vector of 2 OffsetConstraints`: one
    /// constraint per side, the same input definition applying to both. The first side is
    /// the positive distance (§22.5: the two-sided offset of AB by .3 returns y=.7 then
    /// 1.3, the first parameter being 0.30 cm), the second the negated distance. With
    /// `linkOffsets = true` the reference creates the second side's parameter with an
    /// expression that negates the first side's parameter (§13.3, §22.5); the crate has no
    /// parameter table, so both sides are stored independently and the flag only records
    /// the caller's intent (item 33). Both sides
    /// are planned before any entity is created: a failing second side leaves the sketch
    /// untouched (the header only states that the call fails — U-3).
    pub fn add_two_sides_offset(
        &mut self,
        input: &OffsetConstraintInput,
        link_offsets: bool,
    ) -> Result<Vec<OffsetConstraint>, SketchError> {
        let _ = link_offsets; // item 33: the expression link is unrepresentable.
        let (curves, distance) = self.validate_offset_input(input)?;
        let first = self.plan_offset(&curves, distance, input.is_topology_matched())?;
        let second = self.plan_offset(&curves, -distance, input.is_topology_matched())?;
        let text_position = Some(input.dimension_point().unwrap_or(Point3::ORIGIN));
        let first_constraint = self.commit_offset(
            &curves,
            first,
            distance,
            input.is_topology_matched(),
            text_position,
        );
        let second_constraint = self.commit_offset(
            &curves,
            second,
            -distance,
            input.is_topology_matched(),
            text_position,
        );
        Ok(vec![first_constraint, second_constraint])
    }

    /// §11.2 (retired): `GeometricConstraints.addOffset(curves, offset, basePoint) →
    /// OffsetConstraint` — the pre-`OffsetConstraintInput` form (§11.2), replaced by
    /// `createOffsetInput`/`addOffset2`. The check order matches the reference behaviour
    /// (checked 2026-12-21): null-or-empty curves → code 3 `InvalidArgument("curves")`;
    /// null offset → code 3 `InvalidArgument("offset")`; null basePoint → code 3
    /// `InvalidArgument("basePoint")`; basePoint not a Point3D → code 2; a foreign sketch →
    /// code 2; per entry: null or not a curve → code 3, a foreign curve → code 3; basePoint
    /// on no input curve → code 3 `InvalidGeometry("base_point_not_on_curve")` (the first
    /// containing curve becomes the constraint's reference curve). The offset is evaluated
    /// to a number after the on-curve test, so the on-curve rejection beats an unevaluable
    /// offset here — unlike §13.3's `addOffset2` order. The retired form never matches
    /// topology, so the constraint always reports `isTopologyMatched = false` — §22.4: the
    /// retired addOffset([AB], .1, A) reports no topology matching — and a curve that
    /// vanishes drops out instead of failing. The null/foreign/non-curve arms are
    /// unrepresentable through the crate's value-based curve inputs (Fusion's checks
    /// compare object handles; the inputs are owned values — the §12.1 precedent notes the
    /// same conflation), and the two internal checks are unreachable from the typed API;
    /// all are listed above rather than modelled.
    pub fn add_offset(
        &mut self,
        curves: &[SketchCurve],
        offset: &ValueInput,
        base_point: Point3,
    ) -> Result<OffsetConstraint, SketchError> {
        // The single curves check: a null or empty curves array.
        if curves.is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        // Each entry must still name a curve of this sketch (null, non-curve or foreign
        // entries → code 3); the live geometry is used from here on.
        let curves = &self.live_offset_curves(curves)?;
        // basePoint on some input curve (at the crate's global point tolerance, §13.3's
        // convention). The first containing curve is the constraint's reference curve — not
        // exposed, so only the on-test matters.
        if !point_on_any_curve(base_point, curves) {
            return Err(SketchError::InvalidGeometry("base_point_not_on_curve"));
        }
        // The offset is evaluated to a number; an unevaluable expression or a non-finite
        // value fails code 3 (the crate's §13.3 convention).
        let distance = match offset.as_real() {
            Some(v) if v.is_finite() => v,
            _ => return Err(SketchError::InvalidArgument("offset")),
        };
        // The retired form never matches topology.
        let planned = self.plan_offset(curves, distance, false)?;
        // The retired path records no dimension (§13.2's null arm — item 64).
        Ok(self.commit_offset(curves, planned, distance, false, None))
    }

    /// §6.5 (retired): `Sketch.offset(curves, directionPoint, offset = 0) →
    /// ObjectCollection` — offsets a connected chain to the side indicated by
    /// `directionPoint`; with `offset` 0 or omitted the distance comes from the
    /// direction point (its distance to the chain). §6.5 lists it as retired in favour of
    /// `createOffsetInput`/`addOffset2`. The crate returns the new curves' ids (its
    /// "created entities" convention — §6.4/§6.6 return ids too); the reference's
    /// ObjectCollection holds the new SketchCurve entities.
    ///
    /// Checked (2026-12-21): null curves → code 3; null directionPoint → code 3; an empty
    /// ordered chain → code 2 `InternalValidation("empty_curve_chain")`. The crate's slice
    /// input cannot carry null, so an empty input models the code-2 arm (the null arms are
    /// noted here, not modelled). The retired form never matches topology, so the recorded
    /// constraint always reports `isTopologyMatched = false` and a vanishing curve drops
    /// out.
    ///
    /// The side and distance conventions are recorded by the spec only (items 48–49): the
    /// crate takes the direction point's side of the first curve's flow (`chain_side`) and,
    /// with `offset` 0/omitted or within the 1e-6 threshold (`RETIRED_OFFSET_EPSILON`), the
    /// direction point's distance to the chain (`distance_to_chain`).
    pub fn offset(
        &mut self,
        curves: &[SketchCurve],
        direction_point: Point3,
        offset: Option<f64>,
    ) -> Result<Vec<EntityId>, SketchError> {
        // The empty ordered chain.
        if curves.is_empty() {
            return Err(SketchError::InternalValidation("empty_curve_chain"));
        }
        // Each entry must still name a curve of this sketch; the live geometry is used.
        let curves = &self.live_offset_curves(curves)?;
        // The side and the distance. With a usable offset (beyond the threshold) the
        // distance is the offset; otherwise it comes from the direction point's distance to
        // the chain. The side is the direction point's side of the chain (items 48–49); a
        // direction point on the chain's flow gives side 0 — a zero-distance offset
        // (item 49).
        let side = chain_side(curves, direction_point)
            .ok_or(SketchError::InvalidGeometry("offset_unsupported_curve"))?;
        let distance = match offset {
            Some(d) if d.is_finite() && d.abs() > RETIRED_OFFSET_EPSILON => d,
            _ => distance_to_chain(direction_point, curves)
                .ok_or(SketchError::InvalidGeometry("offset_unsupported_curve"))?,
        };
        let signed = side * distance;
        // The retired form never matches topology.
        let planned = self.plan_offset(curves, signed, false)?;
        // The retired path records no dimension (§13.2's null arm — item 64).
        let constraint = self.commit_offset(curves, planned, signed, false, None);
        Ok(constraint.child_curve_ids().to_vec())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchEntity;
    use crate::error::SketchErrorCode;
    use crate::sketch::Sketch;
    use cw_math::Matrix4;

    fn sketch() -> Sketch {
        Sketch::new("Offsets", Matrix4::IDENTITY)
    }

    fn curve_of(s: &Sketch, id: EntityId) -> SketchCurve {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => c.clone(),
            _ => panic!("not a curve"),
        }
    }

    /// Pushes the §22.1/§22.5 seed line AB (A=(1, 1), B=(5, 1)) and returns an input over
    /// it with the given offset.
    fn ab_input(s: &mut Sketch, offset: ValueInput) -> OffsetConstraintInput {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        OffsetConstraintInput::new(vec![curve_of(s, id)], offset).expect("input")
    }

    /// The §22.1/§22.5 seed line AB (A=(1, 1), B=(5, 1)) as a curve value.
    fn ab_curve(s: &mut Sketch) -> SketchCurve {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        curve_of(s, id)
    }

    fn line_of(curve: &SketchCurve) -> &SketchLine {
        match &curve.curve {
            CurveGeometry::Line(l) => l,
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn fresh_input_defaults_match_13_1() {
        let line = SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let input = OffsetConstraintInput::new(
            vec![SketchCurve::fresh(
                0,
                CurveKind::Line,
                CurveGeometry::Line(line),
                vec![],
            )],
            ValueInput::Real(0.0),
        )
        .expect("input");
        assert_eq!(input.curves().len(), 1);
        assert_eq!(input.offset(), &ValueInput::Real(0.0));
        assert_eq!(input.dimension_point(), None);
        assert!(input.is_topology_matched());
    }

    #[test]
    fn empty_curves_fail_code_3() {
        // §13.3: a null (here: empty) curves array fails code 3, at creation and at the setter.
        let err = OffsetConstraintInput::new(Vec::new(), ValueInput::Real(0.1))
            .expect_err("empty curves");
        assert!(matches!(err, SketchError::InvalidParameter("curves")));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let mut input = OffsetConstraintInput::new(
            vec![SketchCurve::fresh(
                0,
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))),
                vec![],
            )],
            ValueInput::Real(0.1),
        )
        .expect("input");
        let err = input.set_curves(Vec::new()).expect_err("empty setter");
        assert!(matches!(err, SketchError::InvalidParameter("curves")));
        assert_eq!(input.curves().len(), 1); // the old array is kept
    }

    #[test]
    fn line_positive_moves_right_of_flow_22_5() {
        // §22.5: AB (A=(1,1), B=(5,1)) offset +0.3 → the child at y = 1 − 0.3 = 0.7.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let before = s.entity_count();
        let constraint = s.add_offset2(&input).expect("offset");
        assert_eq!(constraint.distance(), 0.3);
        assert!(constraint.is_topology_matched());
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        assert_eq!(constraint.child_curve_ids().len(), 1);
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(1.0, 1.0 - 0.3, 0.0));
        assert_eq!(line.end(), Point3::new(5.0, 1.0 - 0.3, 0.0));
        assert_eq!(s.entity_count(), before + 1);
        assert_eq!(s.offset_constraints().len(), 1);
    }

    #[test]
    fn line_negative_moves_left_of_flow() {
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(-0.3));
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(1.0, 1.0 + 0.3, 0.0));
        assert_eq!(line.end(), Point3::new(5.0, 1.0 + 0.3, 0.0));
    }

    #[test]
    fn line_follows_its_own_direction() {
        // A +Y line's right of flow is +X: (+Y) × Z = +X.
        let mut s = sketch();
        let line = SketchLine::new(Point3::ORIGIN, Point3::new(0.0, 2.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(0.0 + 0.3, 0.0, 0.0));
        assert_eq!(line.end(), Point3::new(0.0 + 0.3, 2.0, 0.0));
    }

    #[test]
    fn unevaluable_offset_fails_code_3() {
        // §13.3: a value that cannot be evaluated as a length fails code 3.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Expression("d".into()));
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("expression");
        assert!(matches!(err, SketchError::InvalidArgument("offset")));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        // A non-finite real fails the same way (not a length).
        let input = ab_input(&mut s, ValueInput::Real(f64::NAN));
        assert!(matches!(
            s.add_offset2(&input).expect_err("nan"),
            SketchError::InvalidArgument("offset")
        ));
    }

    #[test]
    fn circle_positive_grows_radius() {
        // §13.1: a closed circle always flows CCW, so positive = outward.
        let mut s = sketch();
        let circle = Circle3D::create_by_center(Point3::new(1.0, 1.0, 0.0), Vector3::Z, 2.0)
            .expect("circle");
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(child.kind, CurveKind::Circle);
        match &child.curve {
            CurveGeometry::Circle(c) => {
                assert_eq!(c.radius(), 2.3);
                assert_eq!(c.center(), Point3::new(1.0, 1.0, 0.0));
            }
            _ => panic!("not a circle"),
        }
        // Negative: inward.
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.7))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        match &child.curve {
            CurveGeometry::Circle(c) => assert_eq!(c.radius(), 1.3),
            _ => panic!("not a circle"),
        }
    }

    #[test]
    fn arc_positive_grows_radius() {
        let mut s = sketch();
        let arc = Arc3D::create_by_center(
            Point3::new(1.0, 1.0, 0.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(child.kind, CurveKind::Arc);
        match &child.curve {
            CurveGeometry::Arc(a) => {
                assert_eq!(a.radius(), 2.3);
                assert_eq!(a.center(), Point3::new(1.0, 1.0, 0.0));
                assert_eq!(a.start_angle(), 0.0);
                assert_eq!(a.end_angle(), std::f64::consts::FRAC_PI_2);
            }
            _ => panic!("not an arc"),
        }
    }

    #[test]
    fn vanished_arc_fails_when_matched() {
        // §13.1: an inward offset larger than the radius fails when topology is matched.
        let mut s = sketch();
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("vanished");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_curve_vanished")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
    }

    #[test]
    fn unmatched_drops_vanished_child() {
        // §13.1: with isTopologyMatched = false such curves may drop out.
        let mut s = sketch();
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let mut input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        input.set_is_topology_matched(false);
        let before = s.entity_count();
        let constraint = s.add_offset2(&input).expect("offset");
        assert!(constraint.child_curve_ids().is_empty());
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        assert!(!constraint.is_topology_matched());
        assert_eq!(s.entity_count(), before); // no child created
    }

    #[test]
    fn dimension_point_off_curve_fails_code_3() {
        // §13.3: a dimensionPoint not on any input curve fails code 3.
        let mut s = sketch();
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(3.0, 5.0, 0.0)));
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("off curve");
        assert!(matches!(
            err,
            SketchError::InvalidArgument("dimensionPoint")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn dimension_point_on_curve_accepted() {
        let mut s = sketch();
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        // (3, 1) lies on AB; an endpoint and a point off the segment both test too.
        input.set_dimension_point(Some(Point3::new(3.0, 1.0, 0.0)));
        assert!(s.add_offset2(&input).is_ok());
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(5.0, 1.0, 0.0))); // endpoint B
        assert!(s.add_offset2(&input).is_ok());
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(6.0, 1.0, 0.0))); // beyond B
        assert!(matches!(
            s.add_offset2(&input).expect_err("beyond"),
            SketchError::InvalidArgument("dimensionPoint")
        ));
    }

    #[test]
    fn two_sides_first_positive_second_negative_22_5() {
        // §22.5: the two-sided offset of AB by .3 returns y=.7 then 1.3; the first
        // parameter is 0.30 cm, the second −0.30 cm when independent.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let before = s.entity_count();
        let constraints = s.add_two_sides_offset(&input, false).expect("two sides");
        assert_eq!(constraints.len(), 2);
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
        let first = curve_of(&s, constraints[0].child_curve_ids()[0]);
        let second = curve_of(&s, constraints[1].child_curve_ids()[0]);
        assert_eq!(line_of(&first).start().y, 1.0 - 0.3);
        assert_eq!(line_of(&second).start().y, 1.0 + 0.3);
        assert_eq!(s.entity_count(), before + 2);
        assert_eq!(s.offset_constraints().len(), 2);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_children_are_fresh_flags() {
        // Item 30: §13.2 does not record the children's entity flags; the crate gives
        // them fresh flags (the mirror/pattern precedent) and empty point references.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert!(child.is_visible);
        assert!(!child.is_fixed);
        assert!(!child.is_reference);
        assert!(!child.is_construction);
        assert!(!child.is_projected);
        assert!(child.point_refs.is_empty());
        assert_eq!(child.name, None);
    }

    #[test]
    fn chain_children_follow_chain_order() {
        // Two end-connected lines: each child follows its own parent's right vector.
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        assert_eq!(constraint.child_curve_ids().len(), 2);
        let first_curve = curve_of(&s, constraint.child_curve_ids()[0]);
        let second_curve = curve_of(&s, constraint.child_curve_ids()[1]);
        let first = line_of(&first_curve);
        let second = line_of(&second_curve);
        // +X flow → right is −Y; +Y flow → right is +X.
        assert_eq!(first.start(), Point3::new(0.0, -0.3, 0.0));
        assert_eq!(first.end(), Point3::new(2.0, -0.3, 0.0));
        assert_eq!(second.start(), Point3::new(2.3, 0.0, 0.0));
        assert_eq!(second.end(), Point3::new(2.3, 2.0, 0.0));
    }

    #[test]
    fn two_sides_link_flag_does_not_change_storage() {
        // Item 33: linkOffsets = true stores the same independent sides (the expression
        // link is unrepresentable without a parameter table).
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraints = s.add_two_sides_offset(&input, true).expect("linked");
        assert_eq!(constraints.len(), 2);
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
    }

    #[test]
    fn zero_distance_coincides_with_parent() {
        // Item 30 (U-70, §13.1): zero distance is unresolved in the reference; the crate
        // allows it and the children coincide with the parents.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.0));
        let constraint = s.add_offset2(&input).expect("zero");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(line_of(&child).start(), Point3::new(1.0, 1.0, 0.0));
        assert_eq!(line_of(&child).end(), Point3::new(5.0, 1.0, 0.0));
    }

    // --- Ignored pins: the crate's choice for each unconfirmed convention. ---

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_unsupported_variants_are_rejected() {
        // Item 28: Fusion offsets ellipses, conics and splines (§22.5: a spline offset
        // yields a SketchControlPointSpline with a hidden frame and zero listed controls
        // and frame lines); the crate rejects them at apply time.
        let mut s = sketch();
        let ellipse = cw_geom::Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0)
            .expect("ellipse");
        let id = s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(ellipse), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.1))
            .expect("input");
        let err = s.add_offset2(&input).expect_err("ellipse");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_unsupported_curve")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(s.entity_count() == 2); // origin + the ellipse only
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_arc_direction_is_extrapolated() {
        // Item 29: §13.1 records the outward rule for closed circles/ellipses only; the
        // crate applies it to arcs (travel CCW about the stored normal). A line parallel to
        // the sketch normal has no in-plane perpendicular: the crate rejects it.
        let mut s = sketch();
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("arc offset");
        match &curve_of(&s, constraint.child_curve_ids()[0]).curve {
            CurveGeometry::Arc(a) => assert_eq!(a.radius(), 2.3),
            _ => panic!("not an arc"),
        }
        // A vertical line: direction × Z is zero, so the offset direction is undefined.
        let vertical = SketchLine::new(Point3::ORIGIN, Point3::new(0.0, 0.0, 1.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(vertical), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let err = s.add_offset2(&input).expect_err("vertical");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_direction_undefined")
        ));
    }

    #[test]
    fn a_vanishing_offset_fails_and_leaves_the_sketch_untouched() {
        // Item 31: the vanish failure is verified as a failure (§13.1); Fusion's code for it
        // is not recorded, and the crate reports code 3 (the InvalidGeometry family).
        let mut s = sketch();
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("vanished");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_curve_vanished")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_chain_children_are_per_curve() {
        // Item 32: the crate offsets each curve by its own right vector, so chain children
        // need not be end-connected at a corner (a miter would join them). §13.1's
        // per-curve counterpart rule supports the per-curve reading; Fusion's corner
        // handling is not recorded.
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let first_curve = curve_of(&s, constraint.child_curve_ids()[0]);
        let second_curve = curve_of(&s, constraint.child_curve_ids()[1]);
        let first = line_of(&first_curve);
        let second = line_of(&second_curve);
        // The corner (2, 0) offsets to (2, −0.3) on the first side and (2.3, 0) on the
        // second: a gap, not a miter joint.
        assert_ne!(first.end(), second.start());
        assert_eq!(first.end(), Point3::new(2.0, -0.3, 0.0));
        assert_eq!(second.start(), Point3::new(2.3, 0.0, 0.0));
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_link_offsets_stores_independent_sides() {
        // Item 33: §13.3/§22.5 — with linkOffsets = true the second side's parameter is
        // created with an expression that negates the first side's parameter; the crate
        // has no parameter table, so both sides are stored independently.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraints = s.add_two_sides_offset(&input, true).expect("linked");
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
        // Nothing records the link: the two constraints are independent.
        assert_eq!(s.offset_constraints().len(), 2);
    }

    #[test]
    fn offset_rejections_report_code_3_and_leave_the_sketch_untouched() {
        // Item 34: the §13 rejections are code-3 failures (§13.3) that change nothing.
        let mut s = sketch();
        let expr = ab_input(&mut s, ValueInput::Expression("d".into()));
        let mut off_curve = ab_input(&mut s, ValueInput::Real(0.3));
        off_curve.set_dimension_point(Some(Point3::new(9.0, 9.0, 0.0)));
        let nonfinite = ab_input(&mut s, ValueInput::Real(f64::NAN));
        let before = s.entity_count();
        for input in [&expr, &off_curve, &nonfinite] {
            let err = s.add_offset2(input).expect_err("rejected");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
            let err = s.add_two_sides_offset(input, true).expect_err("rejected");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert!(matches!(
            s.add_offset2(&expr).expect_err("expression"),
            SketchError::InvalidArgument("offset")
        ));
        assert!(matches!(
            s.add_offset2(&off_curve).expect_err("off-curve point"),
            SketchError::InvalidArgument("dimensionPoint")
        ));
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
    }

    #[test]
    fn offset_parents_are_live_and_deletion_updates_the_constraint() {
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let ab = input.curves()[0].id();
        // Move AB up by 2 after the input was built: the child follows the live geometry.
        s.move_entities(
            &[crate::sketch::SketchEntityArg::Entity(ab)],
            &Matrix4::from_translation(Vector3::new(0.0, 2.0, 0.0)),
        )
        .expect("move AB");
        let constraints = s.add_two_sides_offset(&input, false).expect("offset");
        assert_eq!(constraints[0].parent_curve_ids(), &[ab]);
        let child = curve_of(&s, constraints[0].child_curve_ids()[0]);
        assert_eq!(line_of(&child).start().y, 3.0 - 0.3);
        assert_eq!(s.offset_constraints().len(), 2);
        assert_eq!(s.dimensions().len(), 2);
        // Deleting the first side's child retires that offset and its dimension; the
        // second side's dimension now points at index 0.
        assert!(s.delete_entity(constraints[0].child_curve_ids()[0]));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.dimensions().len(), 1);
        assert_eq!(s.dimensions()[0].offset_constraint(), Some(0));
        assert_eq!(
            s.offset_constraints()[0].dimension(),
            Some(s.dimensions()[0].id())
        );
        assert_eq!(
            s.offset_constraints()[0].child_curve_ids(),
            constraints[1].child_curve_ids()
        );
        // Deleting the parent retires the remaining offset and its dimension.
        assert!(s.delete_entity(ab));
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
        // The input now names a deleted curve → code 3, untouched.
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("deleted parent");
        assert!(matches!(err, SketchError::InvalidArgument("curves")));
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn deleting_one_child_of_a_chain_keeps_the_rest() {
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let children = constraint.child_curve_ids().to_vec();
        assert!(s.delete_entity(children[0]));
        assert_eq!(s.offset_constraints()[0].child_curve_ids(), &children[1..]);
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id1, id2]);
        assert_eq!(s.dimensions().len(), 1);
        assert!(s.delete_entity(id1));
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id2]);
        assert!(s.offset_constraints()[0].dimension().is_some());
    }
    // --- STEP 4c: the retired GeometricConstraints.addOffset (§11.2). ---

    #[test]
    fn retired_add_offset_topology_matched_false_22_4() {
        // §22.4: the retired addOffset([AB], .1, A) reports no topology matching — the
        // retired form never matches topology.
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let constraint = s
            .add_offset(
                std::slice::from_ref(&ab),
                &ValueInput::Real(0.1),
                Point3::new(1.0, 1.0, 0.0),
            )
            .expect("retired addOffset");
        assert!(!constraint.is_topology_matched());
        assert_eq!(constraint.distance(), 0.1);
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 0.1),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_add_offset_check_order() {
        // Empty curves → code 3; basePoint on no curve → code 3;
        // the on-curve rejection beats an unevaluable offset (the offset is evaluated
        // only after the on-curve test).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), Point3::new(1.0, 1.0, 0.0))
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "curves has an unacceptable value");

        let far = Point3::new(9.0, 9.0, 0.0);
        let err = s
            .add_offset(std::slice::from_ref(&ab), &ValueInput::Real(0.1), far)
            .expect_err("off-curve");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "basePoint does not lie on any of the curves");

        // Off-curve basePoint with an unevaluable offset: the on-curve arm wins.
        let err = s
            .add_offset(
                std::slice::from_ref(&ab),
                &ValueInput::Expression("bogus".into()),
                far,
            )
            .expect_err("order");
        assert_eq!(err.message(), "basePoint does not lie on any of the curves");

        // On-curve basePoint with an unevaluable offset: code 3.
        let err = s
            .add_offset(
                &[ab],
                &ValueInput::Expression("bogus".into()),
                Point3::new(1.0, 1.0, 0.0),
            )
            .expect_err("offset");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "offset has an unacceptable value");
        // Nothing was committed by any failure.
        assert!(s.offset_constraints().is_empty());
    }

    // --- STEP 4c: the retired Sketch.offset (§6.5). ---

    #[test]
    fn retired_offset_side_from_direction_point() {
        // §6.5: the direction point picks the side the chain is offset to.
        // AB flows +X at y=1; the right-of-flow side is −Y (§22.5), so a direction
        // point below the line selects the negative-offset side.
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let below = Point3::new(3.0, 0.0, 0.0);
        let ids = s.offset(&[ab], below, Some(0.3)).expect("offset");
        assert_eq!(ids.len(), 1);
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 0.3),
            _ => panic!("not a line"),
        }
        let above = Point3::new(3.0, 2.0, 0.0);
        let mut s2 = sketch();
        let ab2 = ab_curve(&mut s2);
        let ids = s2.offset(&[ab2], above, Some(0.3)).expect("offset");
        let child = curve_of(&s2, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 + 0.3),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_offset_zero_offset_derives_distance_from_direction_point() {
        // §6.5: with no offset (or 0) the direction point sets the distance.
        // The direction point (3, -1) sits 2 units below the chain; the crate's reading
        // is the minimum distance to any input curve (item 49).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let dp = Point3::new(3.0, -1.0, 0.0);
        let ids = s.offset(&[ab], dp, None).expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 2.0),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_offset_empty_chain_is_code_2() {
        // The empty ordered chain is an internal check (code 2), unlike
        // the null arms (code 3, quoted in the doc comment — item 50).
        let mut s = sketch();
        let err = s
            .offset(&[], Point3::new(3.0, 0.0, 0.0), None)
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(
            err.message(),
            "internal check failed: the ordered curve chain is empty"
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_side_unconfirmed() {
        // Item 48: the spec records the side only as the side directionPoint
        // indicates (§6.5). The crate reads it off the first curve's flow;
        // the multi-curve-chain and arc/circle radial generalisations are unverified.
        // This pin records the crate's choice on a circle: a direction point farther
        // than the radius is outward (positive, radius grows).
        let mut s = sketch();
        let circle = Circle3D::create_by_center(Point3::new(0.0, 0.0, 0.0), Vector3::Z, 1.0)
            .expect("circle");
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let ids = s
            .offset(&[curve_of(&s, id)], Point3::new(3.0, 0.0, 0.0), Some(0.3))
            .expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Circle(c) => assert_eq!(c.radius(), 1.3),
            _ => panic!("not a circle"),
        }
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_zero_distance_unconfirmed() {
        // Item 49: the direction point on the chain gives a zero-distance offset —
        // Fusion's behaviour there is not recorded. The crate commits a zero
        // offset constraint (the child coincides with the parent).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let on_chain = Point3::new(3.0, 1.0, 0.0);
        let ids = s.offset(&[ab], on_chain, None).expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start(), Point3::new(1.0, 1.0, 0.0)),
            _ => panic!("not a line"),
        }
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_null_empty_conflation() {
        // Item 50: Fusion distinguishes null (code 3) from empty (code 2 for
        // Sketch.offset); the crate's slice input cannot carry null, so every empty
        // input models the empty arm.
        let mut s = sketch();
        let err = s
            .offset(&[], Point3::new(3.0, 0.0, 0.0), None)
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        // The retired addOffset's per-entry foreign/non-curve arms are unrepresentable
        // through value-based inputs; the empty array is the only modelled arm.
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), Point3::new(1.0, 1.0, 0.0))
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "curves has an unacceptable value");
    }
}

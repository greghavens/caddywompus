//! The `Sketch` object: entity storage, the point-like creation inputs (§2.3), the creators
//! with the validation order that matches the reference behaviour, and the editing operations
//! (mirror §6.6, split/trim §7.2).
//!
//! Two index spaces are kept separate: collection indices are positional (recomputed whenever
//! membership changes) while [`EntityId`]s are stable and never reused, so deleting an entity
//! shifts collection indices but leaves every other id intact.

use cw_geom::{Arc3D, Circle3D, NurbsCurve3};
use cw_math::{Matrix4, Point3, Tolerance, Vector3};
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::collections::{
    GeometricConstraints, SketchArcs, SketchCircles, SketchConicCurves, SketchControlPointSplines,
    SketchCurves, SketchEllipses, SketchEllipticalArcs, SketchFittedSplines, SketchFixedSplines,
    SketchLines, SketchPoints, SketchTexts,
};
use crate::constraints::GeometricConstraint;
use crate::entity::{
    CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchId, SketchLine,
    SketchPoint, TextPlane,
};
use crate::error::SketchError;

/// Sketch ids come from a process-wide counter so cross-sketch references (a SketchPoint
/// handle naming its owning sketch) can be checked against the receiving sketch.
static NEXT_SKETCH_ID: AtomicUsize = AtomicUsize::new(0);

/// A point-like creation input (§2.3): a `Point3D` or a `SketchPoint`.
///
/// `Raw` is used as-is in sketch space (creation inputs are already in sketch space, §2.2 —
/// they are never transformed through the placement on the way in); the new geometry gets a
/// fresh SketchPoint at that location. `Handle` shares an existing SketchPoint: the new
/// geometry uses that point object, and its owning sketch is checked against the receiving
/// sketch (the check differs per creator: the midpoint-style creators reject a foreign point
/// with code 3 `NotOnSketch(<name>)`, while the two-point line creator rejects it
/// with the internal check code 2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PointArg {
    /// A `Point3D` input.
    Raw(Point3),
    /// A `SketchPoint` handle: owning sketch, entity id and a position snapshot.
    Handle(SketchPointHandle),
}

/// A handle to a SketchPoint in another (or the same) sketch. The handle's identity is the
/// owning sketch plus the point's entity id; the position is the point's sketch-space location
/// captured when the handle was taken and is never authoritative — resolution reads the point's
/// live geometry at use time, as the original does (a handle reads the point's current
/// coordinates).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchPointHandle {
    /// The sketch owning the point.
    sketch: SketchId,
    /// The point's entity id in its owning sketch.
    id: EntityId,
    /// The point's sketch-space position captured when the handle was taken.
    point: Point3,
}

impl SketchPointHandle {
    /// A handle to the SketchPoint `id` in the sketch `sketch`, capturing its
    /// sketch-space position `point` at capture time.
    #[must_use]
    pub fn new(sketch: SketchId, id: EntityId, point: Point3) -> Self {
        Self { sketch, id, point }
    }

    /// The sketch owning the point.
    #[must_use]
    pub fn sketch(&self) -> SketchId {
        self.sketch
    }

    /// The point's entity id in its owning sketch.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The point's sketch-space position captured when the handle was taken.
    #[must_use]
    pub fn point(&self) -> Point3 {
        self.point
    }
}

impl PointArg {
    /// The sketch-space position of this input. For a handle this is the position captured
    /// when the handle was taken — resolution reads the live point's current geometry, so
    /// this snapshot is informational only.
    #[must_use]
    pub fn position(&self) -> Point3 {
        match self {
            Self::Raw(p) => *p,
            Self::Handle(h) => h.point(),
        }
    }

    /// The owning sketch of a handle input; `None` for a raw point.
    #[must_use]
    pub fn owner(&self) -> Option<SketchId> {
        match self {
            Self::Raw(_) => None,
            Self::Handle(h) => Some(h.sketch()),
        }
    }
}

/// A point-like input in a mirror call (§6.6). The original does not skip bad entries; every
/// variant below fails the whole call with code 3 and an empty result (checked in this order:
/// empty array, null mirrorLine, null entry, non-point/curve entry, foreign entry, unsupported
/// mirrorLine type, unreducible mirrorLine, foreign mirrorLine, mirrorLine among the entities).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MirrorInput {
    /// An entity of this sketch. Resolves at call time: a SketchPoint or SketchCurve is
    /// supported; a SketchText is rejected (neither point nor curve).
    Entity(EntityId),
    /// An entity of another sketch — rejected by the foreign-entry check.
    Foreign(SketchId, EntityId),
    /// A null entry in the input array.
    Null,
}

/// An entry of the `ObjectCollection` passed to the §6.5 editing methods (`move`, `copy`,
/// `scale`). The methods react differently per variant: `move` filters the unusable entries
/// (Null, Foreign, an id that does not resolve in this sketch) and fails only when nothing
/// usable remains; `copy` and `scale` reject every unusable entry with code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SketchEntityArg {
    /// An entity of this sketch (point, curve or text).
    Entity(EntityId),
    /// An entity of another sketch — `move` filters it, `copy`/`scale` reject it.
    Foreign(SketchId, EntityId),
    /// A null entry in the input array.
    Null,
}

/// The `SketchCurveConstructionStates` of `Sketch::setConstructionState` (§6.5; the
/// public API's `SketchCurveConstructionStates` values in order).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum SketchCurveConstructionState {
    /// Toggle the state from its current value.
    Toggle = 0,
    /// Set to construction.
    Construction = 1,
    /// Set to normal.
    Normal = 2,
}

/// The `SketchLineCenterlineStates` of `Sketch::setCenterlineState` (§6.5; the
/// public API's `SketchLineCenterlineStates` values in order).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum SketchLineCenterlineState {
    /// Toggle the state from its current value.
    Toggle = 0,
    /// Set to centerline.
    Centerline = 1,
    /// Set to normal.
    Normal = 2,
}

/// The mirror axis of a mirror call (§6.6). The call fails (code 3, empty result) when the
/// given object cannot be reduced to a straight line lying in the sketch plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MirrorLineArg {
    /// A SketchLine of this sketch, used as is.
    Line(EntityId),
    /// A SketchLine of another sketch — rejected by the foreign-mirrorLine check.
    Foreign(SketchId),
    /// An object type mirror does not support.
    Unsupported,
    /// A projectable non-sketch source (linear BRepEdge, ConstructionAxis, …): its projection
    /// onto the sketch plane is used. The direction is projected onto the plane (a direction
    /// normal to the plane projects to a point and is unreducible); the crate takes the
    /// projected line (a point and a direction in sketch space) and adds a fresh axis line to
    /// the sketch — the side effect every call has for non-SketchLine sources; the axis line
    /// is not returned. An axis normal to the plane leaves its projected point in the sketch
    /// before the call fails.
    Projected {
        /// A point on the projected line, sketch space.
        point: Point3,
        /// The projected line's direction.
        direction: Vector3,
    },
    /// A source that cannot be projected or does not reduce to a line in the sketch plane
    /// (e.g. a face parallel to the sketch plane, an axis normal to it).
    Unreducible,
}

/// Which error a foreign point input produces, per creator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ForeignStyle {
    /// Code 3, [`SketchError::NotOnSketch`] naming the argument (the midpoint-style creators:
    /// addByMidpoint, addByCenterStartEnd and the §8 creators that share their check).
    NotOnSketch,
    /// Code 2, [`SketchError::InternalValidation`] naming the argument (the two-point line
    /// creator, the center/start/sweep arc creator, the center/radius circle creator and the
    /// rectangle creators).
    Internal,
}

impl ForeignStyle {
    fn error(&self, name: &'static str) -> SketchError {
        match self {
            Self::NotOnSketch => SketchError::NotOnSketch(name),
            Self::Internal => SketchError::InternalValidation(match name {
                "startPoint" => "start_point_foreign",
                "endPoint" => "end_point_foreign",
                "centerPoint" => "center_point_foreign",
                "pointOne" => "point_one_foreign",
                "pointTwo" => "point_two_foreign",
                "cornerPoint" => "corner_point_foreign",
                _ => "point_foreign",
            }),
        }
    }
}

/// A sketch owned by a component. Entities are stored in creation order; the origin point is
/// always present as automatically added, invisible reference geometry (the sketch always
/// projects the origin).
#[derive(Debug)]
pub struct Sketch {
    id: SketchId,
    name: String,
    /// The sketch placement in world space (sketch-local → world).
    placement: Matrix4,
    pub(crate) entities: Vec<SketchEntity>,
    pub(crate) constraints: Vec<GeometricConstraint>,
    /// §12 pattern constraints: a distinct API class from the pairwise
    /// [`GeometricConstraint`] enum, so they get their own store.
    pub(crate) patterns: Vec<crate::patterns::RectangularPatternConstraint>,
    /// §13 offset constraints: likewise a distinct API class, with their own store.
    pub(crate) offsets: Vec<crate::offsets::OffsetConstraint>,
    /// §10 dimensions: likewise a distinct API class (dimensions are not entities), with
    /// their own store and their own id counter (counting from 0 per sketch).
    pub(crate) dimensions: Vec<crate::dimensions::SketchDimension>,
    next_id: EntityId,
    /// The next dimension id (the dimensions' own counter, independent of [`Self::next_id`]).
    pub(crate) next_dimension_id: crate::dimensions::DimensionId,
    /// The design parameters and units that value expressions (pattern quantities and
    /// distances, offset distances) are evaluated against.
    pub(crate) parameters: cw_expr::ParameterTable,
    /// Whether recorded edits are being applied again (see [`Self::set_replaying`]).
    pub(crate) replaying: bool,
}

impl Clone for Sketch {
    /// A clone is an independent sketch: it takes a fresh id from the same process-wide
    /// counter, so handles captured from one copy are foreign to the other and the two never
    /// share sketch (or point) identity.
    fn clone(&self) -> Self {
        Self {
            id: NEXT_SKETCH_ID.fetch_add(1, Ordering::Relaxed),
            name: self.name.clone(),
            placement: self.placement,
            entities: self.entities.clone(),
            constraints: self.constraints.clone(),
            patterns: self.patterns.clone(),
            offsets: self.offsets.clone(),
            dimensions: self.dimensions.clone(),
            next_id: self.next_id,
            next_dimension_id: self.next_dimension_id,
            parameters: self.parameters.clone(),
            replaying: self.replaying,
        }
    }
}

impl Sketch {
    /// A new empty sketch on the given placement, with the projected origin point. Sketch ids
    /// come from a process-wide counter.
    pub fn new(name: impl Into<String>, placement: Matrix4) -> Self {
        let mut s = Self {
            id: NEXT_SKETCH_ID.fetch_add(1, Ordering::Relaxed),
            name: name.into(),
            placement,
            entities: Vec::new(),
            constraints: Vec::new(),
            patterns: Vec::new(),
            offsets: Vec::new(),
            dimensions: Vec::new(),
            next_id: 0,
            next_dimension_id: 0,
            parameters: cw_expr::ParameterTable::new(cw_units::UnitContext::default()),
            replaying: false,
        };
        // The origin point is always projected: invisible, reference, fixed.
        let origin = SketchPoint {
            id: s.alloc(),
            name: Some("sketch origin".into()),
            point: Point3::ORIGIN,
            is_fixed: true,
            is_reference: true,
            is_visible: false,
            is_projected: true,
        };
        s.entities.push(SketchEntity::Point(origin));
        s
    }

    /// The parameters and units value expressions are evaluated against (an empty table in
    /// centimetres for a new sketch).
    #[must_use]
    pub fn parameters(&self) -> &cw_expr::ParameterTable {
        &self.parameters
    }

    /// Replace the parameters and units value expressions are evaluated against: the owning
    /// design's user parameters and default units.
    pub fn set_parameters(&mut self, parameters: cw_expr::ParameterTable) {
        self.parameters = parameters;
    }

    pub(crate) fn alloc(&mut self) -> EntityId {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// The sketch's id (unique per process; used by cross-sketch checks).
    #[must_use]
    pub fn id(&self) -> SketchId {
        self.id
    }

    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The sketch placement (sketch space → world).
    #[must_use]
    pub fn placement(&self) -> &Matrix4 {
        &self.placement
    }

    /// Sets the sketch placement (the `transform` setter; also what a redefinition onto a
    /// new plane applies). The geometry keeps its sketch-space coordinates and moves with
    /// the sketch.
    ///
    /// The matrix must be a rigid transform: with its translation removed, its three axes
    /// pairwise perpendicular and equally long, the longest one unit length, and X × Y
    /// equal to Z, all under the global tolerance. Any other matrix fails with code 2 and
    /// leaves the placement unchanged. Whether the sketch may be moved at all (a parametric
    /// sketch may not) is the owning design's check.
    pub fn set_placement(&mut self, placement: Matrix4) -> Result<(), SketchError> {
        if !is_valid_non_scaled_transform(&placement) {
            return Err(SketchError::InternalValidation("transform_not_rigid"));
        }
        self.placement = placement;
        Ok(())
    }

    /// A sketch-space point in world space.
    #[must_use]
    pub fn world_point(&self, p: Point3) -> Point3 {
        self.placement.transform_point(p)
    }

    /// The number of entities (points, curves and text).
    #[must_use]
    pub fn entity_count(&self) -> usize {
        self.entities.len()
    }

    /// The entity at a positional index (all entity kinds).
    pub fn entity(&self, index: usize) -> Result<&SketchEntity, SketchError> {
        self.entities.get(index).ok_or(SketchError::BadIndex)
    }

    /// The entities, in creation order.
    pub fn iter(&self) -> std::slice::Iter<'_, SketchEntity> {
        self.entities.iter()
    }

    /// The entity with this id, if present.
    #[must_use]
    pub fn entity_by_id(&self, id: EntityId) -> Option<&SketchEntity> {
        self.entities.iter().find(|e| e.id() == id)
    }

    /// The positional index of the entity with this id.
    #[must_use]
    pub fn entity_index(&self, id: EntityId) -> Option<usize> {
        self.entities.iter().position(|e| e.id() == id)
    }

    /// Deletes the entity with this id. Returns false when no such entity exists. Ids are
    /// never reused; positional collection indices shift. Every constraint referencing the
    /// deleted entity and every point reference to it is removed with the entity.
    pub fn delete_entity(&mut self, id: EntityId) -> bool {
        match self.entities.iter().position(|e| e.id() == id) {
            Some(index) => {
                self.remove_entity_at(index);
                true
            }
            None => false,
        }
    }

    /// Removes the entity at `index`, dropping every constraint that referenced it and every
    /// point reference to it (a deleted entity must not leave dangling references behind).
    pub(crate) fn remove_entity_at(&mut self, index: usize) {
        let id = self.entities[index].id();
        self.entities.remove(index);
        self.constraints.retain(|c| !c.entities().contains(&id));
        // Dimensions dimensioning the deleted entity go with it (§10; the dangling-
        // reference invariant extends to the dimensions store).
        self.dimensions.retain(|d| !d.kind.references(id));
        for entity in &mut self.entities {
            if let SketchEntity::Curve(c) = entity {
                c.point_refs.retain(|r| *r != id);
                // A curve whose helper line goes loses the whole set (an ellipse without one
                // of its axes, a spline whose frame is broken).
                if c.helper_lines.contains(&id) {
                    c.helper_lines.clear();
                }
            }
        }
        // Pattern and offset records hold live references: the deleted id leaves them, and a
        // record left with nothing to relate is retired (an offset together with its
        // dimension, renumbering the later offset dimensions).
        self.patterns.retain_mut(|p| !p.forget(id));
        let mut index = 0;
        while index < self.offsets.len() {
            if self.offsets[index].forget(id) {
                self.retire_offset(index);
            } else {
                index += 1;
            }
        }
        // A dimension removed above may have been an offset's own dimension: null the link
        // (§13.2's null arm).
        for offset in &mut self.offsets {
            if let Some(dim) = offset.dimension
                && !self.dimensions.iter().any(|d| d.id() == dim)
            {
                offset.dimension = None;
            }
        }
        // Path text follows its path curve: deleting the curve deletes the text with it.
        while let Some(text) = self
            .entities
            .iter()
            .position(|e| matches!(e, SketchEntity::Text(t) if t.format.path() == Some(id)))
        {
            self.remove_entity_at(text);
        }
    }

    /// Remove the offset record at `index` and its offset-curves dimension; later offset
    /// dimensions point one index lower afterwards.
    fn retire_offset(&mut self, index: usize) {
        use crate::dimensions::DimensionKind;
        self.offsets.remove(index);
        self.dimensions.retain(|d| {
            !matches!(d.kind, DimensionKind::OffsetCurves { offset_constraint } if offset_constraint == index)
        });
        for d in &mut self.dimensions {
            if let DimensionKind::OffsetCurves { offset_constraint } = &mut d.kind
                && *offset_constraint > index
            {
                *offset_constraint -= 1;
            }
        }
    }

    /// The curve collection (§8.1): all curves of every type; points and text are excluded,
    /// so curve indices differ from entity indices.
    #[must_use]
    pub fn curves(&self) -> SketchCurves<'_> {
        SketchCurves::new(&self.entities)
    }

    /// The point collection (§2.5): all SketchPoints, in creation order.
    #[must_use]
    pub fn points(&self) -> SketchPoints<'_> {
        SketchPoints::new(&self.entities)
    }

    /// The line collection (§2.5).
    #[must_use]
    pub fn lines(&self) -> SketchLines<'_> {
        SketchLines::new(&self.entities)
    }

    /// The arc collection (§2.5).
    #[must_use]
    pub fn arcs(&self) -> SketchArcs<'_> {
        SketchArcs::new(&self.entities)
    }

    /// The circle collection (§2.5).
    #[must_use]
    pub fn circles(&self) -> SketchCircles<'_> {
        SketchCircles::new(&self.entities)
    }

    /// The ellipse collection (§2.5).
    #[must_use]
    pub fn ellipses(&self) -> SketchEllipses<'_> {
        SketchEllipses::new(&self.entities)
    }

    /// The elliptical-arc collection (§2.5).
    #[must_use]
    pub fn elliptical_arcs(&self) -> SketchEllipticalArcs<'_> {
        SketchEllipticalArcs::new(&self.entities)
    }

    /// The conic-curve collection (§2.5).
    #[must_use]
    pub fn conic_curves(&self) -> SketchConicCurves<'_> {
        SketchConicCurves::new(&self.entities)
    }

    /// The control-point-spline collection (§2.5).
    #[must_use]
    pub fn control_point_splines(&self) -> SketchControlPointSplines<'_> {
        SketchControlPointSplines::new(&self.entities)
    }

    /// The fitted-spline collection (§2.5).
    #[must_use]
    pub fn fitted_splines(&self) -> SketchFittedSplines<'_> {
        SketchFittedSplines::new(&self.entities)
    }

    /// The fixed-spline collection (§2.5).
    #[must_use]
    pub fn fixed_splines(&self) -> SketchFixedSplines<'_> {
        SketchFixedSplines::new(&self.entities)
    }

    /// The text collection (§2.5): all SketchTexts, in creation order.
    #[must_use]
    pub fn texts(&self) -> SketchTexts<'_> {
        SketchTexts::new(&self.entities)
    }

    /// Whether the sketch is a 3D sketch: some point, curve or text of it fails its `is2D`
    /// test (§9.5, U-29). A sketch is not 3D by kind; it becomes 3D as soon as one of its
    /// entities leaves the sketch X-Y plane, and 2D again when none does.
    #[must_use]
    pub fn is_3d(&self) -> bool {
        self.entities.iter().any(|e| !e.is2d())
    }

    /// The geometric constraints the sketch's operations created.
    #[must_use]
    pub fn constraints(&self) -> &[GeometricConstraint] {
        &self.constraints
    }

    /// The §12 pattern constraints the sketch's operations created (a distinct API class
    /// from the pairwise geometric constraints).
    #[must_use]
    pub fn pattern_constraints(&self) -> &[crate::patterns::RectangularPatternConstraint] {
        &self.patterns
    }

    /// The §13 offset constraints the sketch's operations created (likewise a distinct API
    /// class; each carries the id of its automatically created §10 offset dimension, or
    /// `None` on the retired paths — §13.2).
    #[must_use]
    pub fn offset_constraints(&self) -> &[crate::offsets::OffsetConstraint] {
        &self.offsets
    }

    /// The §10 dimensions, in creation order.
    #[must_use]
    pub fn dimensions(&self) -> &[crate::dimensions::SketchDimension] {
        &self.dimensions
    }

    /// The dimension with this id, if present.
    #[must_use]
    pub fn dimension_by_id(
        &self,
        id: crate::dimensions::DimensionId,
    ) -> Option<&crate::dimensions::SketchDimension> {
        self.dimensions.iter().find(|d| d.id == id)
    }

    /// The computed regions of the sketch (§14): closed loops of non-construction
    /// geometry, nested into profiles with void loops. The collection is a snapshot
    /// (recomputed on each call); enumeration order is the engine's (§22.4/§22.5).
    #[must_use]
    pub fn profiles(&self) -> crate::profiles::Profiles<'_> {
        crate::profiles::Profiles::from_sketch(self)
    }

    /// §17.1 `Sketch.createAutoConstrainInput()`: a new input populated with the default
    /// options (§17.2). It cannot fail — every option field starts at 0 and `datumPoint`
    /// at null; validation (entity count, entitlement or licensing, already fully
    /// constrained, 3D vs 2D, …) is deferred to `autoConstrain` (§17.3).
    #[must_use]
    pub fn create_auto_constrain_input(&self) -> crate::auto_constrain::AutoConstrainInput<'_> {
        crate::auto_constrain::AutoConstrainInput::new(self)
    }

    /// The geometric-constraint collection (§2.5).
    #[must_use]
    pub fn geometric_constraints(&self) -> GeometricConstraints<'_> {
        GeometricConstraints::new(&self.constraints)
    }

    /// Null-check a point input: the required-argument checks run first, in argument order,
    /// before any ownership check (matches the reference behaviour).
    pub(crate) fn require_point(
        name: &'static str,
        arg: Option<PointArg>,
    ) -> Result<PointArg, SketchError> {
        arg.ok_or(SketchError::InvalidParameter(name))
    }

    /// Validate-and-resolve one non-null point-like input: the owning-sketch check for
    /// handles, in the style checked per creator. Raw inputs are used as-is — no placement
    /// inverse is applied (§2.2). A same-sketch handle resolves to the live SketchPoint's
    /// current geometry; a handle naming a deleted id or a non-point entity does not resolve
    /// and fails the creator's internal point check (code 2), as in the reference. `cond` is
    /// the `InternalValidation` key for this creator's point check.
    pub(crate) fn resolve_owned(
        &self,
        name: &'static str,
        cond: &'static str,
        arg: PointArg,
        foreign: ForeignStyle,
    ) -> Result<(Point3, Option<EntityId>), SketchError> {
        match arg {
            PointArg::Raw(p) => Ok((p, None)),
            PointArg::Handle(h) => {
                if h.sketch != self.id {
                    return Err(foreign.error(name));
                }
                match self.entity_by_id(h.id) {
                    Some(SketchEntity::Point(p)) => Ok((p.geometry(), Some(h.id))),
                    _ => Err(SketchError::InternalValidation(cond)),
                }
            }
        }
    }

    /// Creates a fresh SketchPoint (the §2.3 behaviour for a Point3D input: the new geometry
    /// gets a point at that location) and returns its id.
    pub(crate) fn add_raw_point(&mut self, point: Point3) -> EntityId {
        let id = self.alloc();
        self.entities.push(SketchEntity::Point(SketchPoint {
            id,
            name: None,
            point,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            is_projected: false,
        }));
        id
    }

    /// The SketchPoint id a curve should reference for an input at `position`: the shared
    /// point when the input was a handle, a fresh point otherwise.
    pub(crate) fn point_for(&mut self, input: Option<EntityId>, position: Point3) -> EntityId {
        input.unwrap_or_else(|| self.add_raw_point(position))
    }

    pub(crate) fn push_curve(
        &mut self,
        kind: CurveKind,
        curve: CurveGeometry,
        point_refs: Vec<EntityId>,
    ) -> EntityId {
        let id = self.alloc();
        self.entities.push(SketchEntity::Curve(SketchCurve::fresh(
            id, kind, curve, point_refs,
        )));
        id
    }

    /// `SketchLines::addByMidpoint(midPoint, secondPoint)` — matches the reference behaviour.
    /// Validation order: both required nulls first — null midPoint → code 3
    /// `InvalidParameter("midPoint")`, null secondPoint → code 3
    /// `InvalidParameter("secondPoint")` — then the foreign SketchPoint handle checks, code 3
    /// `NotOnSketch("midPoint")` / `NotOnSketch("secondPoint")`. The other endpoint is the
    /// reflection of `secondPoint` through `midPoint`: the endpoints are `(2·mid − second,
    /// second)`. There is no coincident-point check — identical inputs give a valid
    /// zero-length line.
    ///
    /// A MidPoint constraint is created between a point and the new line:
    /// for a raw Point3D input the original makes a sketch point at the line's middle
    /// and constrains it to the new line; for a SketchPoint input it constrains the caller's
    /// point. The crate matches: it constrains the point at the midpoint's location — the
    /// caller's point when the input was a handle, a fresh point otherwise.
    pub fn add_line_by_midpoint(
        &mut self,
        mid_point: Option<PointArg>,
        second_point: Option<PointArg>,
    ) -> Result<EntityId, SketchError> {
        // Nulls first, then the ownership checks.
        let mid_arg = Self::require_point("midPoint", mid_point)?;
        let second_arg = Self::require_point("secondPoint", second_point)?;
        let (mid, _) = self.resolve_owned(
            "midPoint",
            "mid_point_unresolved",
            mid_arg,
            ForeignStyle::NotOnSketch,
        )?;
        let (second, second_shared) = self.resolve_owned(
            "secondPoint",
            "second_point_unresolved",
            second_arg,
            ForeignStyle::NotOnSketch,
        )?;
        // Endpoints: (2·mid − second, second). The reflected endpoint is always a fresh
        // point; the second endpoint shares the input point when it was a handle.
        let reflected = Point3::new(
            2.0 * mid.x - second.x,
            2.0 * mid.y - second.y,
            2.0 * mid.z - second.z,
        );
        let end_id = self.point_for(second_shared, second);
        let start_id = self.add_raw_point(reflected);
        // The constrained point: the caller's point for a handle midpoint, a fresh point at
        // the midpoint's location otherwise.
        let mid_id = match mid_point {
            Some(PointArg::Handle(h)) if h.sketch == self.id => h.id,
            _ => self.add_raw_point(mid),
        };
        let line = SketchLine::new(reflected, second);
        let id = self.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(line),
            vec![start_id, end_id],
        );
        self.constraints.push(GeometricConstraint::MidPoint {
            line: id,
            point: mid_id,
        });
        Ok(id)
    }

    /// `SketchLines::addByTwoPoints(startPoint, endPoint)` — matches the reference behaviour.
    /// Null start or end first → code 3 `InvalidParameter("startPoint")` /
    /// `InvalidParameter("endPoint")`; a SketchPoint from another sketch then fails the
    /// internal check: code 2 `InternalValidation("start_point_foreign")` (and the
    /// `end_point_foreign` variant). There is no coincident-point check: identical Point3D
    /// inputs produce a valid zero-length line.
    pub fn add_line_by_two_points(
        &mut self,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
    ) -> Result<EntityId, SketchError> {
        // Nulls first, then the ownership checks.
        let start_arg = Self::require_point("startPoint", start_point)?;
        let end_arg = Self::require_point("endPoint", end_point)?;
        let (start, start_shared) = self.resolve_owned(
            "startPoint",
            "start_point_unresolved",
            start_arg,
            ForeignStyle::Internal,
        )?;
        let (end, end_shared) = self.resolve_owned(
            "endPoint",
            "end_point_unresolved",
            end_arg,
            ForeignStyle::Internal,
        )?;
        let start_id = self.point_for(start_shared, start);
        let end_id = self.point_for(end_shared, end);
        let line = SketchLine::new(start, end);
        Ok(self.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(line),
            vec![start_id, end_id],
        ))
    }

    /// `SketchCircles::addByCenterRadius(centerPoint, radius)` — matches the reference
    /// behaviour: the circle is parallel to the sketch X-Y (normal +Z). Validation order: null
    /// centre → code 3 `InvalidArgument("centerPoint")`; radius ≤ 0 next → code 3
    /// `InvalidArgument("radius")`; a foreign SketchPoint centre then fails with code 2
    /// `InternalValidation("center_point_foreign")`.
    pub fn add_circle_by_center_radius(
        &mut self,
        center_point: Option<PointArg>,
        radius: f64,
    ) -> Result<EntityId, SketchError> {
        // Null centre first, then the radius, then the foreign centre. The crate also rejects
        // a NaN radius here, which the original only refuses later.
        let center_arg = center_point.ok_or(SketchError::InvalidArgument("centerPoint"))?;
        if radius.is_nan() || radius <= 0.0 {
            return Err(SketchError::InvalidArgument("radius"));
        }
        let (center, center_shared) = self.resolve_owned(
            "centerPoint",
            "center_point_unresolved",
            center_arg,
            ForeignStyle::Internal,
        )?;
        let circle = Circle3D::create_proper(center, Vector3::Z, radius)
            .map_err(|_| SketchError::InvalidGeometry("circle"))?;
        let center_id = self.point_for(center_shared, center);
        Ok(self.push_curve(
            CurveKind::Circle,
            CurveGeometry::Circle(circle),
            vec![center_id],
        ))
    }

    /// `SketchArcs::addByCenterStartSweep(centerPoint, startPoint, sweepAngle)` — `sweepAngle`
    /// in radians, positive = CCW about the sketch normal. Validation: either required null
    /// → code 3 `InvalidArgument("")` (the rejection names no single argument); a foreign
    /// SketchPoint handle then fails with code 2 `InternalValidation("center_point_foreign")`
    /// / `"start_point_foreign"`. Nothing else is checked up front.
    ///
    /// The computed end is the start turned by `sweepAngle` about the axis through the centre
    /// along the sketch normal (it keeps the start's height). The arc lies in the sketch
    /// plane through the centre, its radius the full distance from centre to start, its
    /// reference direction towards the start seen along the normal, and its sweep the angle
    /// from its start to its end in [0, 2π) — so a sweep beyond a full turn wraps. A
    /// positive sweep runs from the given start to the computed end; a zero or negative one
    /// is stored CCW from the computed end to the given start, the given start's SketchPoint
    /// becoming the arc's end point. The centre always gets a new point, even when a
    /// SketchPoint is passed; the computed end gets a new point. An arc that cannot be built
    /// (the start on the centre's axis, or a sweep that wraps to nothing) fails with code 3.
    pub fn add_arc_by_center_start_sweep(
        &mut self,
        center_point: Option<PointArg>,
        start_point: Option<PointArg>,
        sweep_angle: f64,
    ) -> Result<EntityId, SketchError> {
        // Nulls first (both the generic argument rejection), then the ownership checks.
        let center_arg = center_point.ok_or(SketchError::InvalidArgument(""))?;
        let start_arg = start_point.ok_or(SketchError::InvalidArgument(""))?;
        let (center, _) = self.resolve_owned(
            "centerPoint",
            "center_point_unresolved",
            center_arg,
            ForeignStyle::Internal,
        )?;
        let (start, start_shared) = self.resolve_owned(
            "startPoint",
            "start_point_unresolved",
            start_arg,
            ForeignStyle::Internal,
        )?;
        let tau = std::f64::consts::TAU;
        let across = Vector3::new(start.x - center.x, start.y - center.y, 0.0);
        if across.length() <= 0.0 || !sweep_angle.is_finite() {
            return Err(SketchError::InvalidArgument("radius"));
        }
        let radius = start.distance_to(center);
        let reference = across.normalized();
        let (sin, cos) = sweep_angle.sin_cos();
        let end = Point3::new(
            center.x + across.x * cos - across.y * sin,
            center.y + across.x * sin + across.y * cos,
            start.z,
        );
        let (start_angle, sweep) = if sweep_angle > 0.0 {
            (0.0, sweep_angle.rem_euclid(tau))
        } else {
            (sweep_angle.rem_euclid(tau), (-sweep_angle).rem_euclid(tau))
        };
        let arc = Arc3D::create_proper(
            center,
            Vector3::Z,
            reference,
            radius,
            start_angle,
            start_angle + sweep,
        )
        .map_err(|_| SketchError::InvalidGeometry("arc"))?;
        let center_id = self.add_raw_point(center);
        let point_refs = if sweep_angle > 0.0 {
            let given_start_id = self.point_for(start_shared, start);
            vec![center_id, given_start_id, self.add_raw_point(end)]
        } else {
            let computed_end_id = self.add_raw_point(end);
            let given_start_id = self.point_for(start_shared, start);
            vec![center_id, computed_end_id, given_start_id]
        };
        Ok(self.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), point_refs))
    }

    /// `SketchArcs::addByCenterStartEnd(centerPoint, startPoint, endPoint, normal)` — matches
    /// the reference behaviour: `normal` defaults to the sketch +Z and sets the arc plane (any
    /// orientation is allowed); the sweep is CCW from start to end by the right-hand rule
    /// about the normal. If the input describes a clockwise arc, the stored start and end
    /// points are swapped — the normal is never flipped to −Z.
    ///
    /// Validation order: all three required nulls first — code 3 `InvalidParameter` naming
    /// centerPoint/startPoint/endPoint — then the foreign SketchPoint handle checks, code 3
    /// `NotOnSketch` naming the argument — then the point-set checks: pairwise coincident
    /// points and codirectional start/end rays from the centre both fail code 3
    /// `InvalidGeometry("arc_points")`; a supplied zero-length normal fails code 3
    /// `InvalidGeometry("arc_normal_zero")`; collinear input rays require a normal
    /// perpendicular to the line through the points, otherwise the normal must be parallel
    /// to the plane's normal. The tolerances are the global geometric tolerance.
    ///
    /// If endPoint is not on the circle, the original builds the circle from (centre, normal,
    /// |start − centre|), takes its closest point to the given end — the radial projection
    /// along the centre→end ray — and shares the caller's SketchPoint only when the computed
    /// point equals the given one within the tolerance; otherwise the passed point is not
    /// shared and a fresh point is created at the projected position.
    /// The crate models exactly that. The point refs are stored in geometric order
    /// `[centre, stored start, stored end]` along the arc's own CCW traversal, so a
    /// clockwise input's refs follow the swap (§8.3); the fresh points are created in input
    /// order — centre, given start, arc end.
    pub fn add_arc_by_center_start_end(
        &mut self,
        center_point: Option<PointArg>,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
        normal: Option<Vector3>,
    ) -> Result<EntityId, SketchError> {
        // Nulls first, then the ownership checks, then the point-set and normal validation.
        let center_arg = Self::require_point("centerPoint", center_point)?;
        let start_arg = Self::require_point("startPoint", start_point)?;
        let end_arg = Self::require_point("endPoint", end_point)?;
        let (center, center_shared) = self.resolve_owned(
            "centerPoint",
            "center_point_unresolved",
            center_arg,
            ForeignStyle::NotOnSketch,
        )?;
        let (start, start_shared) = self.resolve_owned(
            "startPoint",
            "start_point_unresolved",
            start_arg,
            ForeignStyle::NotOnSketch,
        )?;
        let (end, end_shared) = self.resolve_owned(
            "endPoint",
            "end_point_unresolved",
            end_arg,
            ForeignStyle::NotOnSketch,
        )?;
        // The point and direction checks use the modelling kernel's resolution (1e-6 cm,
        // 1e-10 for directions); the zero-normal check the global vector tolerance.
        let tol = Tolerance::new(
            cw_math::tolerance::application_point_tolerance(),
            cw_math::tolerance::application_vector_angle_tolerance(),
        );
        // Pairwise coincident points and codirectional start/end rays from the centre both
        // fail with the same arc_points error. The codirectional test is
        // parallel-and-same-direction.
        if center.is_equal_to_with(start, tol)
            || center.is_equal_to_with(end, tol)
            || start.is_equal_to_with(end, tol)
        {
            return Err(SketchError::InvalidGeometry("arc_points"));
        }
        let to_start = start - center;
        let to_end = end - center;
        if to_start.is_parallel_to_with(to_end, tol) && to_start.dot(to_end) > 0.0 {
            return Err(SketchError::InvalidGeometry("arc_points"));
        }
        // A supplied zero-length normal, under the global vector tolerance. The normal is
        // normalised before any angle is computed, so its magnitude cannot change the arc.
        let normal = normal.unwrap_or(Vector3::Z);
        if normal.is_zero_length_with(Tolerance::GLOBAL) {
            return Err(SketchError::InvalidGeometry("arc_normal_zero"));
        }
        let normal = normal.normalized();
        // Collinear input rays: the normal must be perpendicular to the line through the
        // points. Otherwise the normal must be parallel to the plane's normal.
        if to_start.is_parallel_to_with(to_end, tol) {
            if !to_start.is_perpendicular_to_with(normal, tol) {
                return Err(SketchError::InvalidGeometry("arc_normal_line"));
            }
        } else if !to_start.cross(to_end).is_parallel_to_with(normal, tol) {
            return Err(SketchError::InvalidGeometry("arc_normal_plane"));
        }
        let radius = start.distance_to(center);
        // endPoint on the circle? Within the global equal-point tolerance.
        let end_on_circle =
            (end.distance_to(center) - radius).abs() <= Tolerance::GLOBAL.equal_point;
        let (end_position, end_shared) = if end_on_circle {
            (end, end_shared)
        } else {
            // The closest point on the circle: the radial projection along the
            // centre→end ray; the passed point is not shared. The
            // coincident check above keeps `end − centre` away from zero.
            let offset = end - center;
            (center + offset.normalized() * radius, None)
        };
        let reference = (start - center).normalized();
        // Angles about the normal, measured from the reference direction.
        let b = normal.cross(reference);
        let end_offset = end_position - center;
        let t_end = end_offset.dot(b).atan2(end_offset.dot(reference));
        // The stored arc is always CCW about its own normal: for a clockwise input the start
        // and end are swapped (the normal stays the caller's).
        let (start_angle, end_angle) = if t_end >= 0.0 {
            (0.0, t_end)
        } else {
            (t_end, 0.0)
        };
        let arc = Arc3D::create_proper(center, normal, reference, radius, start_angle, end_angle)
            .map_err(|_| SketchError::InvalidGeometry("arc"))?;
        // Point refs in geometric order — [centre, stored start, stored end] along the
        // arc's own CCW traversal. Fresh points are created in input order (centre, given
        // start, arc end); the stored order follows the swap. The arc's end position shares
        // the input SketchPoint only when endPoint lies on the circle and was passed as a
        // handle; an off-circle end always gets a fresh
        // point at its projected position and the input is never shared.
        let center_id = self.point_for(center_shared, center);
        let given_start_id = self.point_for(start_shared, start);
        let end_id = match end_shared {
            Some(id) => id,
            None => self.add_raw_point(end_position),
        };
        let point_refs = if t_end >= 0.0 {
            vec![center_id, given_start_id, end_id]
        } else {
            vec![center_id, end_id, given_start_id]
        };
        Ok(self.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), point_refs))
    }

    /// Takes the state of `to`, a clone of this sketch, and stays the same sketch.
    pub(crate) fn restore(&mut self, mut to: Self) {
        to.id = self.id;
        *self = to;
    }

    /// Says that recorded edits are being applied again. A constraint that was accepted when
    /// it was recorded is then taken also where it breaks a contact, which is refused in a
    /// new edit.
    pub fn set_replaying(&mut self, replaying: bool) {
        self.replaying = replaying;
    }

    /// Makes `point` the centre (0), start (1) or end (2) point of the arc `arc`, in place
    /// of the arc's own; the two lie at one place.
    pub fn share_arc_point(
        &mut self,
        arc: EntityId,
        slot: usize,
        point: EntityId,
    ) -> Result<(), SketchError> {
        let at = match self.entity_by_id(point) {
            Some(SketchEntity::Point(p)) => p.point,
            _ => return Err(SketchError::InvalidArgument("point")),
        };
        let own = match self.entity_by_id(arc) {
            Some(SketchEntity::Curve(c)) if c.kind == CurveKind::Arc => c.point_refs.get(slot),
            _ => None,
        };
        let own = *own.ok_or(SketchError::InvalidArgument("arc"))?;
        if own == point {
            return Ok(());
        }
        let near = matches!(self.entity_by_id(own), Some(SketchEntity::Point(p))
            if p.point.distance_to(at) <= Tolerance::GLOBAL.equal_point);
        if !near {
            return Err(SketchError::InvalidGeometry("arc_points"));
        }
        for e in &mut self.entities {
            if let SketchEntity::Curve(c) = e
                && c.id == arc
            {
                c.point_refs[slot] = point;
            }
        }
        self.entities.retain(|e| e.id() != own);
        Ok(())
    }

    /// `Sketch::mirror(sketchEntities, mirrorLine)` — spec §6.6. Every input check fails the
    /// whole call with code 3 and an empty result (the crate returns `Err`; the API-level
    /// empty array is §2.4), checked in this order:
    ///
    /// 1. empty array; 2. null mirrorLine; 3. a null entry; 4. an entry that is neither a
    ///    SketchPoint nor a SketchCurve (a SketchText is rejected); 5. an entry from another
    ///    sketch — the original validates the entries in input order before it
    ///    resolves the axis; 6. a mirrorLine of an unsupported type; 7. a mirrorLine that
    ///    cannot be projected or does not reduce to a line in the sketch plane; 8. a
    ///    SketchLine mirrorLine from another sketch; 9. a mirrorLine that also appears in
    ///    `sketchEntities`.
    ///
    /// Mirrored points are fresh points; mirrored curves copy the source's construction and
    /// centerline flags and are otherwise fresh (not fixed, not reference, visible).
    ///
    /// Point inputs are mirrored first, in input order; then each curve input, in input
    /// order, creates the mirrors of its points and then the mirrored curve: a line its start
    /// and end; an arc its centre, start and end (the mirrored arc runs counter-clockwise
    /// from the mirror of the source's end to the mirror of its start); a circle or ellipse
    /// its centre; an elliptical arc its centre, then the mirrors of its end and its start; a
    /// conic its start, end and apex; a spline each of its points in order. A source point
    /// is mirrored once per call, so curves sharing a point (or a point that is also an
    /// input) share its mirror, and a repeated curve input creates a second curve but no new
    /// points.
    ///
    /// The return is the direct mirrors, one per input in input order, then every other
    /// entity the call created, in creation order. A symmetry constraint about the mirror
    /// line is added for every mirrored point other than a centre and every mirrored curve
    /// other than a line, oldest source first; a pair with geometry off the sketch plane gets
    /// none (symmetry is not supported there). For a non-SketchLine mirrorLine every call
    /// adds a fresh axis line to the sketch; the constraints use it and it is not returned.
    ///
    /// The projection of a non-SketchLine mirrorLine is its own step, kept whatever happens
    /// next: an axis normal to the sketch plane leaves its projected point behind (check 7
    /// then fails), and a mirror that fails after the axis line exists keeps that line.
    /// Otherwise a failure leaves the sketch untouched: every mirror is built before the
    /// mirror step changes anything.
    pub fn mirror(
        &mut self,
        entities: &[MirrorInput],
        mirror_line: Option<MirrorLineArg>,
    ) -> Result<Vec<EntityId>, SketchError> {
        // --- Check order (§6.6); only the projection of a non-SketchLine axis is kept on a
        // failure. ---
        if entities.is_empty() {
            return Err(SketchError::MirrorInput("empty_input"));
        }
        let mirror_line = mirror_line.ok_or(SketchError::MirrorInput("null_mirror_line"))?;

        // Entries first: the original validates every entry in input order before it resolves
        // the axis, so a null entry beats a bad axis.
        let mut sources: Vec<SketchEntity> = Vec::with_capacity(entities.len());
        for entry in entities {
            match entry {
                MirrorInput::Null => return Err(SketchError::MirrorInput("null_entry")),
                MirrorInput::Foreign(..) => {
                    return Err(SketchError::MirrorInput("foreign_entry"));
                }
                MirrorInput::Entity(id) => match self.entity_by_id(*id) {
                    Some(SketchEntity::Point(_) | SketchEntity::Curve(_)) => {
                        sources.push(self.entity_by_id(*id).expect("resolves").clone());
                    }
                    // A null entry (unresolvable) and a SketchText entry (neither point nor
                    // curve) both fail here, in the original's order.
                    Some(SketchEntity::Text(_)) => {
                        return Err(SketchError::MirrorInput("not_point_or_curve"));
                    }
                    None => return Err(SketchError::MirrorInput("null_entry")),
                },
            }
        }

        // Then resolve the mirror axis (type, projection, sketch
        // ownership).
        let (axis_point, axis_dir) = match mirror_line {
            MirrorLineArg::Line(id) => {
                // Unsupported type: the mirrorLine must be a SketchLine.
                let curve = match self.entity_by_id(id) {
                    Some(SketchEntity::Curve(c)) => c,
                    _ => return Err(SketchError::MirrorInput("unsupported_mirror_line")),
                };
                // Foreign SketchLine check: the crate stores entities in one sketch, so a
                // foreign line arrives as MirrorLineArg::Foreign; a Line id resolving to a
                // non-line curve is the unsupported-type failure.
                let line = match &curve.curve {
                    CurveGeometry::Line(l) => *l,
                    _ => return Err(SketchError::MirrorInput("unsupported_mirror_line")),
                };
                // A mirrorLine that does not reduce to a line in the sketch plane: a
                // non-finite, zero-length or off-plane line cannot serve as the axis. The
                // off-plane test follows the curve-family is2D tolerance (a mirror line must
                // be a 2D line).
                if !all_finite(line.start())
                    || !all_finite(line.end())
                    || line.is_zero_length()
                    || line.start().z.abs() > crate::entity::IS_2D_CURVE_TOLERANCE
                    || line.end().z.abs() > crate::entity::IS_2D_CURVE_TOLERANCE
                {
                    return Err(SketchError::MirrorInput("unreducible_mirror_line"));
                }
                let dir = line.direction();
                let dir = dir.normalized();
                (line.start(), dir)
            }
            MirrorLineArg::Foreign(_) => {
                return Err(SketchError::MirrorInput("foreign_mirror_line"));
            }
            MirrorLineArg::Unsupported => {
                return Err(SketchError::MirrorInput("unsupported_mirror_line"));
            }
            MirrorLineArg::Projected { point, direction } => {
                // The axis is the source's projection onto the sketch plane: a direction
                // normal to the plane projects to a point and cannot reduce to a line
                // (the unreducible_mirror_line check). A
                // non-finite input cannot reduce either.
                if !all_finite(point)
                    || !direction.x.is_finite()
                    || !direction.y.is_finite()
                    || !direction.z.is_finite()
                {
                    return Err(SketchError::MirrorInput("unreducible_mirror_line"));
                }
                let projected = Vector3::new(direction.x, direction.y, 0.0);
                if projected.is_zero_length() {
                    // The projection runs (and is kept) before its result is checked: an
                    // axis normal to the plane leaves its projected point in the sketch.
                    self.add_raw_point(Point3::new(point.x, point.y, 0.0));
                    return Err(SketchError::MirrorInput("unreducible_mirror_line"));
                }
                (point, projected.normalized())
            }
            MirrorLineArg::Unreducible => {
                return Err(SketchError::MirrorInput("unreducible_mirror_line"));
            }
        };

        // mirrorLine also among the entities (after the axis is resolved).
        if let MirrorLineArg::Line(id) = mirror_line
            && sources.iter().any(|e| e.id() == id)
        {
            return Err(SketchError::MirrorInput("mirror_line_in_entities"));
        }

        // A non-SketchLine source adds a fresh axis line to the sketch on every call. The
        // projection is its own step, kept even when the mirror then fails; the line is
        // created before the call's other entities and is never returned.
        let axis_line = match mirror_line {
            MirrorLineArg::Projected { point, direction } => self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(point, point + direction)),
                Vec::new(),
            ),
            MirrorLineArg::Line(id) => id,
            _ => unreachable!("rejected above"),
        };

        // The mirror step is atomic: every mirror is built before it changes anything, and a
        // reflection that cannot be stored (one that overflows) fails it with code 3, leaving
        // only the axis line.
        let mut mirrors = Vec::with_capacity(sources.len());
        for src in &sources {
            mirrors.push(mirror_entity(src, axis_point, axis_dir)?);
        }
        let first_new = self.next_id;
        let n = axis_dir.cross(Vector3::Z).normalized();
        let reflect = |p: Point3| -> Point3 {
            let d = (p - axis_point).dot(n);
            Point3::new(p.x - 2.0 * d * n.x, p.y - 2.0 * d * n.y, p.z)
        };
        // Each source point is mirrored once per call; later uses share its mirror.
        let mut point_cache: Vec<(EntityId, EntityId)> = Vec::new();
        // The source → mirror pairs that get a symmetry constraint (first pair wins).
        let mut pairs: Vec<(EntityId, EntityId)> = Vec::new();
        let mut slots: Vec<Option<EntityId>> = vec![None; sources.len()];
        // Pass 1: point inputs, in input order.
        for (slot, src) in slots.iter_mut().zip(&sources) {
            if let SketchEntity::Point(p) = src {
                let id = match point_cache.iter().find(|(s, _)| *s == p.id) {
                    Some((_, m)) => *m,
                    None => {
                        let m = self.add_raw_point(reflect(p.point));
                        point_cache.push((p.id, m));
                        m
                    }
                };
                if !pairs.iter().any(|(s, _)| *s == p.id) {
                    pairs.push((p.id, id));
                }
                *slot = Some(id);
            }
        }
        // Pass 2: curve inputs, in input order — the curve's points first (in the kind's
        // order), then the curve.
        for ((slot, src), mirror) in slots.iter_mut().zip(&sources).zip(mirrors) {
            let (SketchEntity::Curve(c), SketchEntity::Curve(mut m)) = (src, mirror) else {
                continue;
            };
            let plan = mirror_point_plan(c);
            let mut created = Vec::with_capacity(plan.points.len());
            for (source, position, centre) in plan.points {
                let cached =
                    source.and_then(|s| point_cache.iter().find(|(k, _)| *k == s).map(|(_, v)| *v));
                let id = match cached {
                    Some(id) => id,
                    None => {
                        let id = self.add_raw_point(reflect(position));
                        if let Some(s) = source {
                            point_cache.push((s, id));
                        }
                        id
                    }
                };
                if let Some(s) = source
                    && !centre
                    && !pairs.iter().any(|(k, _)| *k == s)
                {
                    pairs.push((s, id));
                }
                created.push(id);
            }
            m.point_refs = plan.refs.iter().map(|&i| created[i]).collect();
            let id = self.alloc();
            m.id = id;
            m.is_frame_displayed = c.is_frame_displayed;
            let frame = match &m.curve {
                CurveGeometry::ControlPointSpline { control_points, .. }
                    if m.is_frame_displayed && control_points.len() >= 2 =>
                {
                    Some((control_points.clone(), created[0], created[1]))
                }
                _ => None,
            };
            self.entities.push(SketchEntity::Curve(m));
            // A displayed control frame is rebuilt: a new point at each interior control
            // vertex, each followed by the frame line ending at it, then the last frame line
            // to the spline's end.
            if let Some((vertices, start, end)) = frame {
                let mut previous = (start, vertices[0]);
                let last = vertices.len() - 1;
                for (i, v) in vertices.iter().enumerate().skip(1) {
                    let point = if i == last {
                        end
                    } else {
                        self.add_raw_point(*v)
                    };
                    let line = self.push_curve(
                        CurveKind::Line,
                        CurveGeometry::Line(SketchLine::new(previous.1, *v)),
                        vec![previous.0, point],
                    );
                    if let Some(SketchEntity::Curve(l)) = self.entities.last_mut() {
                        debug_assert_eq!(l.id, line);
                        l.is_construction = true;
                    }
                    previous = (point, *v);
                }
            }
            if c.kind != CurveKind::Line && !pairs.iter().any(|(k, _)| *k == c.id) {
                pairs.push((c.id, id));
            }
            *slot = Some(id);
        }
        // One symmetry constraint per pair, oldest source first. Symmetry is not supported off
        // the sketch plane: a pair with geometry off it gets none, and the call still succeeds.
        pairs.sort_by_key(|(s, _)| self.entity_index(*s).unwrap_or(usize::MAX));
        pairs.retain(|(a, b)| {
            [a, b]
                .iter()
                .all(|id| self.entity_by_id(**id).is_some_and(SketchEntity::is2d))
        });
        for (first, second) in pairs {
            self.constraints.push(GeometricConstraint::Symmetry {
                first,
                second,
                line: axis_line,
            });
        }
        let mut out: Vec<EntityId> = slots.into_iter().flatten().collect();
        let auxiliary: Vec<EntityId> = self
            .entities
            .iter()
            .map(SketchEntity::id)
            .filter(|id| *id >= first_new && !out.contains(id))
            .collect();
        out.extend(auxiliary);
        Ok(out)
    }

    // ------------------------------------------------------------------
    // §6.5 editing methods (move/copy/scale + the bulk state setters)
    // ------------------------------------------------------------------

    /// `Sketch::move(sketchEntities, transform)`: applies a rigid-plus-uniform-scale
    /// transform to the entities in place; the supported way to move and rotate text.
    ///
    /// A transform that only translates drags the selection: the entities tied to it by
    /// coincident, midpoint and concentric constraints follow, and geometry held by a fixed
    /// point or curve moves only as far as that allows (a dragged line with a held end
    /// stretches from it; another curve with a held point stays), and an unselected line or
    /// arc sharing a moved end point follows it (`edit_plan` rules). Any other transform first
    /// removes the horizontal and vertical constraints and the horizontal and vertical linear
    /// dimensions on the moved geometry, then transforms it.
    ///
    /// Every remaining constraint and driving dimension on the changed geometry must still
    /// hold. A drag they (or a fixed curve that would have to follow) hold back moves nothing
    /// and still succeeds; any other transform that breaks one fails with code 3
    /// (`InvalidGeometry("constraint_conflict")`) and nothing changes. A transform that is not rigid-plus-uniform-scale fails with code
    /// 3; unusable entries (null, foreign, an id that does not resolve) are skipped and the
    /// call fails when nothing is left (`EditInput("nothing_left")`).
    pub fn move_entities(
        &mut self,
        entities: &[SketchEntityArg],
        transform: &Matrix4,
    ) -> Result<(), SketchError> {
        if !is_similarity(transform) {
            return Err(SketchError::EditInput("non_similarity_transform"));
        }
        // Filter the unusable entries: null, foreign and unresolvable ids drop; every
        // resolvable entity moves (text included — §6.5: move is the supported way to move
        // and rotate text).
        let mut edits: Vec<EntityId> = Vec::new();
        for entry in entities {
            let SketchEntityArg::Entity(id) = *entry else {
                continue;
            };
            if self.entity_by_id(id).is_some() {
                edits.push(id);
            }
        }
        if edits.is_empty() {
            return Err(SketchError::EditInput("nothing_left"));
        }
        // Plan everything before any mutation: the moved curves' defining points travel
        // with them and the curves sharing those points stay attached; a degenerate result,
        // an attachment that cannot follow or a broken constraint fails the whole call.
        let translation = is_pure_translation(transform);
        let plan = if translation {
            // A blocked drag leaves the sketch as it is and still succeeds.
            match self.plan_drag(&edits, transform) {
                Ok(plan) => plan,
                Err(SketchError::EditInput("blocked_by_fixed" | "attached_curve_conflict")) => {
                    return Ok(());
                }
                Err(e) => return Err(e),
            }
        } else {
            self.plan_transform(&edits, transform)?
        };
        let (dropped_constraints, dropped_dimensions) = if translation {
            (Vec::new(), Vec::new())
        } else {
            // The moved geometry: the selection and the points of its curves.
            let mut touched = edits.clone();
            for id in &edits {
                if let Some(SketchEntity::Curve(c)) = self.entity_by_id(*id) {
                    touched.extend(c.point_refs.iter().copied());
                }
            }
            let constraints: Vec<usize> = self
                .constraints
                .iter()
                .enumerate()
                .filter(|(_, c)| {
                    matches!(
                        c,
                        GeometricConstraint::Horizontal { line } | GeometricConstraint::Vertical { line }
                            if touched.contains(line)
                    )
                })
                .map(|(i, _)| i)
                .collect();
            let dimensions: Vec<crate::dimensions::DimensionId> = self
                .dimensions
                .iter()
                .filter(|d| d.kind.is_axis_bound() && touched.iter().any(|e| d.kind.references(*e)))
                .map(|d| d.id())
                .collect();
            (constraints, dimensions)
        };
        match self.verify_plan_without(&plan, None, None, &dropped_constraints, &dropped_dimensions)
        {
            // A drag the constraints hold back moves nothing and still succeeds.
            Err(SketchError::InvalidGeometry("constraint_conflict")) if translation => {
                return Ok(());
            }
            other => other?,
        }
        for i in dropped_constraints.into_iter().rev() {
            self.constraints.remove(i);
        }
        self.dimensions
            .retain(|d| !dropped_dimensions.contains(&d.id()));
        self.commit_plan(plan);
        Ok(())
    }

    /// `Sketch::copy(sketchEntities, transform, targetSketch)`: duplicates the entities with
    /// the transform applied, into this sketch (`targetSketch` = null) or into
    /// `targetSketch`; the entities must all belong to this sketch. An empty collection or a
    /// transform that is not rigid-plus-uniform-scale fails with code 3, and so does a null
    /// or foreign entry.
    ///
    /// The copies keep the originals' flags. The constraints and dimensions whose entities
    /// are all copied are copied with them, except that a transform that does more than
    /// translate (a rotation, mirror or scale) drops the horizontal and vertical constraints
    /// and the horizontal and vertical linear dimensions. A copied dimension measures the
    /// copied geometry. Point references remap to copied points; a reference to a point that
    /// was not copied is dropped. The returned ids are the copies', in input order.
    pub fn copy_entities(
        &mut self,
        entities: &[SketchEntityArg],
        transform: &Matrix4,
        mut target: Option<&mut Sketch>,
    ) -> Result<Vec<EntityId>, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::EditInput("empty_entities"));
        }
        if !is_similarity(transform) {
            return Err(SketchError::EditInput("non_similarity_transform"));
        }
        let mut sources: Vec<SketchEntity> = Vec::with_capacity(entities.len());
        for entry in entities {
            match *entry {
                SketchEntityArg::Null => return Err(SketchError::EditInput("null_entry")),
                SketchEntityArg::Foreign(..) => {
                    return Err(SketchError::EditInput("foreign_entry"));
                }
                SketchEntityArg::Entity(id) => match self.entity_by_id(id) {
                    Some(entity) => sources.push(entity.clone()),
                    None => return Err(SketchError::EditInput("foreign_entry")),
                },
            }
        }
        let mut copies: Vec<SketchEntity> = Vec::with_capacity(sources.len());
        for src in &sources {
            copies.push(transform_entity(src, transform)?);
        }
        // Fresh ids for the copies, allocated up front on the destination so the
        // constraint remap can use them while the originals are still readable.
        let mut ids: Vec<EntityId> = Vec::with_capacity(sources.len());
        if let Some(t) = target.as_deref_mut() {
            for _ in 0..sources.len() {
                ids.push(t.alloc());
            }
        } else {
            for _ in 0..sources.len() {
                ids.push(self.alloc());
            }
        }
        // Constraints and dimensions between copied entities follow the copies; anything
        // tied to the sketch axes survives only a pure translation.
        let keeps_axes = is_pure_translation(transform);
        let remap = remap_pairs(&sources, &ids);
        let scale = transform.transform_vector(Vector3::X).length();
        let dimensions: Vec<(crate::dimensions::DimensionKind, Point3, bool, f64)> = self
            .dimensions
            .iter()
            .filter_map(|d| {
                let kind = d.kind.remapped(|e| remap_of(&remap, e))?;
                (keeps_axes || !kind.is_axis_bound()).then(|| {
                    (
                        kind,
                        transform.transform_point(d.text_position),
                        d.is_driving,
                        d.value * scale,
                    )
                })
            })
            .collect();
        let mut added: Vec<GeometricConstraint> = Vec::new();
        for c in &self.constraints {
            let refs = c.entities();
            let axis_bound = matches!(
                c,
                GeometricConstraint::Horizontal { .. } | GeometricConstraint::Vertical { .. }
            );
            if refs.iter().all(|e| remap_of(&remap, *e).is_some()) && (keeps_axes || !axis_bound) {
                added.push(remap_constraint(c, &remap));
            }
        }
        let dest: &mut Sketch = match target {
            Some(t) => t,
            None => self,
        };
        let mut out = Vec::with_capacity(sources.len());
        for ((src, copy), new_id) in sources.into_iter().zip(copies).zip(ids) {
            let mut copy = copy;
            copy.set_id(new_id);
            if let SketchEntity::Curve(c) = &mut copy {
                c.point_refs = match &src {
                    SketchEntity::Curve(s) => s
                        .point_refs
                        .iter()
                        .filter_map(|r| remap_of(&remap, *r))
                        .collect(),
                    _ => Vec::new(),
                };
            }
            out.push(new_id);
            dest.entities.push(copy);
        }
        dest.constraints.extend(added);
        for (kind, text, is_driving, scaled) in dimensions {
            let value = dest
                .measure_dimension(&crate::edit_plan::EditPlan::default(), &kind, text)
                .unwrap_or(scaled);
            dest.commit_dimension(kind, value, text, is_driving)
                .expect("a copied dimension dimensions new entities only");
        }
        Ok(out)
    }

    /// Shows or hides the control frame of the control-point spline `id`. Any other id
    /// fails with code 3 (`InvalidArgument("sketchCurve")`).
    pub fn set_control_frame_displayed(
        &mut self,
        id: EntityId,
        displayed: bool,
    ) -> Result<(), SketchError> {
        match self.entity_index(id).map(|i| &mut self.entities[i]) {
            Some(SketchEntity::Curve(c)) if c.kind == CurveKind::ControlPointSpline => {
                c.is_frame_displayed = displayed;
                Ok(())
            }
            _ => Err(SketchError::InvalidArgument("sketchCurve")),
        }
    }

    /// `Sketch::scale(sketchEntities, referencePoint, scaleFactor)`: uniform scale of points
    /// and curves about the reference point. Checked in this order, each failing with code 3:
    /// a null referencePoint; `scaleFactor <= 0` (a NaN or infinite factor and a non-finite
    /// reference point are not refused here); then one pass over the entries in order, where
    /// the first entry that belongs to another sketch, is a text or is fixed decides the
    /// failure; and finally nothing collected (an empty array included) →
    /// `EditInput("nothing_left")`. A scale whose result is not finite fails with code 3
    /// (`EditInput("degenerate_transform")`) and changes nothing.
    pub fn scale_entities(
        &mut self,
        entities: &[EntityId],
        reference_point: Option<Point3>,
        scale_factor: f64,
    ) -> Result<(), SketchError> {
        let reference = reference_point.ok_or(SketchError::EditInput("null_reference_point"))?;
        // Only a factor at or below zero is refused here: NaN and infinity pass, as does any
        // reference point, and fail later if the scaled geometry is not usable.
        if scale_factor <= 0.0 {
            return Err(SketchError::EditInput("nonpositive_scale_factor"));
        }
        let mut targets: Vec<EntityId> = Vec::with_capacity(entities.len());
        for id in entities {
            match self.entity_by_id(*id) {
                None => return Err(SketchError::EditInput("foreign_entry")),
                Some(SketchEntity::Text(_)) => {
                    return Err(SketchError::EditInput("text_entry"));
                }
                Some(SketchEntity::Point(p)) if p.is_fixed() => {
                    return Err(SketchError::EditInput("fixed_entry"));
                }
                Some(SketchEntity::Curve(c)) if c.is_fixed() => {
                    return Err(SketchError::EditInput("fixed_entry"));
                }
                Some(SketchEntity::Point(_) | SketchEntity::Curve(_)) => targets.push(*id),
            }
        }
        if targets.is_empty() {
            return Err(SketchError::EditInput("nothing_left"));
        }
        // Uniform scale about the reference point: p ↦ center + s (p − center).
        // The scaled curves' defining points scale with them and the curves sharing those
        // points stay attached (planned in full, committed together).
        let m = scale_about_point(reference, scale_factor);
        let plan = self.plan_transform(&targets, &m)?;
        self.commit_plan(plan);
        Ok(())
    }

    /// `Sketch::setConstructionState(sketchCurves, constructionState)` — §6.5. Bulk
    /// construction toggle/set, applied entry by entry in order (toggle flips each curve's
    /// current flag). An empty collection fails with code 3. An id that is not a curve of
    /// this sketch (the stand-in for a null entry) stops the call with code 2; the entries
    /// before it stay changed.
    pub fn set_construction_state(
        &mut self,
        curves: &[EntityId],
        state: SketchCurveConstructionState,
    ) -> Result<(), SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidParameter("sketchCurves"));
        }
        for id in curves {
            let Some(SketchEntity::Curve(c)) = self.entities.iter_mut().find(|e| e.id() == *id)
            else {
                return Err(SketchError::InternalValidation("state_entry"));
            };
            c.is_construction = match state {
                SketchCurveConstructionState::Toggle => !c.is_construction,
                SketchCurveConstructionState::Construction => true,
                SketchCurveConstructionState::Normal => false,
            };
        }
        Ok(())
    }

    /// The `isFixed` setter of the entity `id`. Setting the value it already has changes
    /// nothing. Fixing or unfixing a curve writes the same flag to the points it holds by
    /// kind: none for a line or a fixed spline; the centre of an arc, circle, ellipse or
    /// elliptical arc; the start, apex and end of a conic; the fit points of a fitted spline;
    /// the control points of a control-point spline, together with its control-frame lines.
    /// Unfixing clears those points whether or not they were fixed on their own before.
    ///
    /// Some points stay fixed: the sketch origin, and a control point of a fixed
    /// control-point spline. An id that names no entity of this sketch fails with code 3.
    pub fn set_is_fixed(&mut self, id: EntityId, value: bool) -> Result<(), SketchError> {
        let entity = self
            .entity_by_id(id)
            .ok_or(SketchError::InvalidArgument("sketchEntity"))?
            .clone();
        let must_stay = |s: &Self, point: EntityId| {
            s.entities.first().is_some_and(|o| o.id() == point)
                || s.iter().any(|e| {
                    matches!(e, SketchEntity::Curve(c)
                        if c.kind == CurveKind::ControlPointSpline
                            && c.is_fixed
                            && c.point_refs.contains(&point))
                })
        };
        let mut targets: Vec<EntityId> = vec![id];
        if let SketchEntity::Curve(c) = &entity {
            if c.is_fixed == value {
                return Ok(());
            }
            let held: &[EntityId] = match c.kind {
                CurveKind::Line | CurveKind::FixedSpline => &[],
                CurveKind::Arc
                | CurveKind::Circle
                | CurveKind::Ellipse
                | CurveKind::EllipticalArc => &c.point_refs[..c.point_refs.len().min(1)],
                CurveKind::Conic | CurveKind::FittedSpline | CurveKind::ControlPointSpline => {
                    &c.point_refs
                }
            };
            targets.extend(held.iter().copied());
            if c.kind == CurveKind::ControlPointSpline {
                targets.extend(c.helper_lines.iter().copied());
            }
        } else if !value && must_stay(self, id) {
            return Ok(());
        }
        // The entity itself first, so an unfixed spline no longer holds its own points.
        for target in targets {
            if target != id && !value && must_stay(self, target) {
                continue;
            }
            if let Some(i) = self.entity_index(target) {
                self.entities[i].set_is_fixed(value);
            }
        }
        Ok(())
    }

    /// `Sketch::setCenterlineState(sketchLines, centerlineState)` — §6.5. Bulk centerline
    /// toggle/set; the state is the centerline flag (it leaves the construction flag and
    /// the profile participation unchanged). Empty collections and bad entries fail as in
    /// [`Sketch::set_construction_state`] (code 3 / code 2, not atomic).
    pub fn set_centerline_state(
        &mut self,
        lines: &[EntityId],
        state: SketchLineCenterlineState,
    ) -> Result<(), SketchError> {
        if lines.is_empty() {
            return Err(SketchError::InvalidParameter("sketchLines"));
        }
        for id in lines {
            let Some(SketchEntity::Curve(c)) = self.entities.iter_mut().find(|e| e.id() == *id)
            else {
                return Err(SketchError::InternalValidation("state_entry"));
            };
            c.is_centerline = match state {
                SketchLineCenterlineState::Toggle => !c.is_centerline,
                SketchLineCenterlineState::Centerline => true,
                SketchLineCenterlineState::Normal => false,
            };
        }
        Ok(())
    }
}

/// A curve mirrored about a line of the sketch plane, turned back to a +Z normal; `None`
/// for one that cannot be built.
pub(crate) fn reflect_curve(
    g: &CurveGeometry,
    axis_point: Point3,
    axis_dir: Vector3,
) -> Option<CurveGeometry> {
    let n = axis_dir.cross(Vector3::Z).normalized();
    upright(transform_curve(g, &reflection_matrix(axis_point, n)).ok()?)
}

/// Mirror one entity about the line (axis_point, axis_dir) in the sketch plane: reflection
/// through the vertical plane containing the line (in-plane components reflect, z is kept).
/// The mirrored curve copies the source's construction and centerline flags and is
/// otherwise fresh; circles, arcs, ellipses and elliptical arcs are turned back to a +Z
/// normal (the reflection flips it), which reverses an open arc's direction. The id is 0
/// and the point references are empty: the caller assigns both.
fn mirror_entity(
    e: &SketchEntity,
    axis_point: Point3,
    axis_dir: Vector3,
) -> Result<SketchEntity, SketchError> {
    // The mirror plane's normal: perpendicular to the axis within the sketch plane.
    let n = axis_dir.cross(Vector3::Z).normalized();
    let reflect = |p: Point3| -> Point3 {
        let v = p - axis_point;
        let d = v.dot(n);
        Point3::new(p.x - 2.0 * d * n.x, p.y - 2.0 * d * n.y, p.z)
    };
    let degenerate = SketchError::MirrorInput("degenerate_mirror");
    let m = reflection_matrix(axis_point, n);
    let mirrored = match e {
        SketchEntity::Point(p) => SketchEntity::Point(SketchPoint {
            id: 0,
            name: None,
            point: reflect(p.point),
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            is_projected: false,
        }),
        SketchEntity::Curve(c) => {
            let geometry = match &c.curve {
                CurveGeometry::Line(l) => {
                    CurveGeometry::Line(SketchLine::new(reflect(l.start()), reflect(l.end())))
                }
                CurveGeometry::Arc(a) => {
                    let mut a2 = *a;
                    a2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    upright(CurveGeometry::Arc(a2)).ok_or_else(|| degenerate.clone())?
                }
                CurveGeometry::Circle(cir) => {
                    let mut cir2 = *cir;
                    cir2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    upright(CurveGeometry::Circle(cir2)).ok_or_else(|| degenerate.clone())?
                }
                CurveGeometry::Ellipse(el) => {
                    let mut el2 = *el;
                    el2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    upright(CurveGeometry::Ellipse(el2)).ok_or_else(|| degenerate.clone())?
                }
                CurveGeometry::EllipticalArc(ea) => {
                    let mut ea2 = *ea;
                    ea2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    upright(CurveGeometry::EllipticalArc(ea2)).ok_or_else(|| degenerate.clone())?
                }
                CurveGeometry::Conic {
                    rho,
                    control_points,
                    ..
                } => {
                    // Rebuilt from the reflected defining points with the same rho.
                    let reflected: Vec<Point3> =
                        control_points.iter().map(|p| reflect(*p)).collect();
                    CurveGeometry::Conic {
                        nurbs: conic_nurbs(reflected[0], reflected[1], reflected[2], *rho),
                        rho: *rho,
                        control_points: reflected,
                    }
                }
                CurveGeometry::ControlPointSpline {
                    degree,
                    control_points,
                    knots,
                } => CurveGeometry::ControlPointSpline {
                    degree: *degree,
                    control_points: control_points.iter().map(|p| reflect(*p)).collect(),
                    knots: knots.clone(),
                },
                CurveGeometry::FittedSpline {
                    degree,
                    fit_points,
                    conditions,
                    curve,
                } => {
                    // A spline with no conditions gains tangent conditions at its start and
                    // end (a closed one at its start) equal to its own tangents there, so
                    // its shape is unchanged; the conditions and any stored curve are then
                    // reflected with the fit points.
                    let mut kept = conditions.clone();
                    if kept.is_empty() {
                        let source = crate::spline_fit::fitted_spline_curve(&c.curve)
                            .ok_or_else(|| degenerate.clone())?;
                        let last = fit_points.len() - 1;
                        let ends: &[usize] = if crate::spline_fit::is_closed(fit_points) {
                            &[0]
                        } else {
                            &[0, last]
                        };
                        for &index in ends {
                            let tangent =
                                crate::spline_fit::handle_tangent(fit_points, &source, index)
                                    .ok_or_else(|| degenerate.clone())?;
                            kept.push(crate::entity::FitCondition {
                                index,
                                tangent,
                                curvature: None,
                            });
                        }
                    }
                    let stored = match curve {
                        Some(n) => {
                            let mut n = n.clone();
                            n.transform_by(&m);
                            Some(n)
                        }
                        None => None,
                    };
                    CurveGeometry::FittedSpline {
                        degree: *degree,
                        fit_points: fit_points.iter().map(|p| reflect(*p)).collect(),
                        conditions: kept.iter().map(|k| k.transformed(&m)).collect(),
                        curve: stored,
                    }
                }
                CurveGeometry::FixedSpline {
                    degree,
                    control_points,
                    knots,
                    weights,
                    fit_points,
                } => CurveGeometry::FixedSpline {
                    degree: *degree,
                    control_points: control_points.iter().map(|p| reflect(*p)).collect(),
                    knots: knots.clone(),
                    // A reflection maps the control points; the weights are unchanged.
                    weights: weights.clone(),
                    fit_points: fit_points.iter().map(|p| reflect(*p)).collect(),
                },
            };
            let mut mirror = SketchCurve::fresh(0, c.kind, geometry, Vec::new());
            // The geometry is the source's, so its ellipse labelling carries over; the line
            // style is copied from the source.
            mirror.ellipse_axes_swapped = c.ellipse_axes_swapped;
            mirror.is_construction = c.is_construction;
            mirror.is_centerline = c.is_centerline;
            SketchEntity::Curve(mirror)
        }
        // Text cannot be a mirror input (rejected before this point).
        SketchEntity::Text(_) => return Err(SketchError::MirrorInput("not_point_or_curve")),
    };
    let finite = match &mirrored {
        SketchEntity::Point(p) => all_finite(p.point),
        SketchEntity::Curve(c) => geometry_is_finite(&c.curve),
        SketchEntity::Text(_) => true,
    };
    if !finite {
        return Err(degenerate);
    }
    Ok(mirrored)
}

/// The points a mirrored curve creates, in creation order, and the mirrored curve's point
/// references as indices into them.
struct MirrorPointPlan {
    /// `(source point, source position, is a centre)` in creation order. The source point
    /// is the source curve's SketchPoint at that position, when it has one.
    points: Vec<(Option<EntityId>, Point3, bool)>,
    refs: Vec<usize>,
}

/// The mirror point plan of `c` (see [`Sketch::mirror`] for the per-kind order).
fn mirror_point_plan(c: &SketchCurve) -> MirrorPointPlan {
    let feats = crate::solve::features(&c.curve);
    let r = |i: usize| c.point_refs.get(i).copied();
    let at = |i: usize| feats.get(i).copied().unwrap_or(Point3::ORIGIN);
    let (points, refs) = match &c.curve {
        CurveGeometry::Line(_) => (vec![(r(0), at(0), false), (r(1), at(1), false)], vec![0, 1]),
        CurveGeometry::Arc(_) => (
            vec![
                (r(0), at(0), true),
                (r(1), at(1), false),
                (r(2), at(2), false),
            ],
            vec![0, 2, 1],
        ),
        CurveGeometry::Circle(_) | CurveGeometry::Ellipse(_) => {
            (vec![(r(0), at(0), true)], vec![0])
        }
        // The crate's elliptical arcs reference only their centre: their end points have no
        // source point and are created fresh, end first.
        CurveGeometry::EllipticalArc(_) => (
            vec![
                (r(0), at(0), true),
                (r(2), at(2), false),
                (r(1), at(1), false),
            ],
            vec![0, 1, 2],
        ),
        CurveGeometry::Conic { .. } => (
            vec![
                (r(0), at(0), false),
                (r(2), at(2), false),
                (r(1), at(1), false),
            ],
            vec![0, 2, 1],
        ),
        // A control-point spline's defining points are its two ends.
        CurveGeometry::ControlPointSpline { control_points, .. } => {
            let end = |p: Point3| {
                let source = feats
                    .iter()
                    .position(|f| *f == p)
                    .and_then(|i| c.point_refs.get(i).copied());
                (source, p, false)
            };
            let first = control_points.first().copied().unwrap_or(Point3::ORIGIN);
            let last = control_points.last().copied().unwrap_or(Point3::ORIGIN);
            (vec![end(first), end(last)], vec![0, 1])
        }
        CurveGeometry::FittedSpline { .. } | CurveGeometry::FixedSpline { .. } => {
            let n = c.point_refs.len().min(feats.len());
            (
                (0..n).map(|i| (r(i), at(i), false)).collect(),
                (0..n).collect(),
            )
        }
    };
    MirrorPointPlan { points, refs }
}

/// `g` with a +Z normal: a circle, arc, ellipse or elliptical arc whose normal points to −Z
/// is turned over (the same point set, the parameter reversed); other curves and curves
/// already facing +Z are returned unchanged. `None` when the kernel refuses the result.
pub(crate) fn upright(g: CurveGeometry) -> Option<CurveGeometry> {
    Some(match g {
        CurveGeometry::Arc(a) if a.normal().z < 0.0 => {
            let (centre, normal, reference, radius, start, end) = a.get_data();
            CurveGeometry::Arc(
                Arc3D::create_proper(centre, -normal, reference, radius, -end, -start).ok()?,
            )
        }
        CurveGeometry::Circle(c) if c.normal().z < 0.0 => {
            let (centre, normal, radius) = c.get_data();
            CurveGeometry::Circle(Circle3D::create_proper(centre, -normal, radius).ok()?)
        }
        CurveGeometry::Ellipse(e) if e.normal().z < 0.0 => {
            let (centre, normal, major, a, b) = e.get_data();
            CurveGeometry::Ellipse(
                cw_geom::Ellipse3D::create_proper(centre, -normal, major, a, b).ok()?,
            )
        }
        CurveGeometry::EllipticalArc(e) if e.normal().z < 0.0 => {
            let (centre, normal, major, a, b, start, end) = e.get_data();
            CurveGeometry::EllipticalArc(
                cw_geom::EllipticalArc3D::create_proper(centre, -normal, major, a, b, -end, -start)
                    .ok()?,
            )
        }
        other => other,
    })
}

/// The 4×4 reflection matrix through the plane with normal `n` containing `axis_point`.
fn reflection_matrix(axis_point: Point3, n: Vector3) -> Matrix4 {
    // M = I − 2 n nᵀ with translation 2 n (n · axis_point).
    let t = 2.0 * n.dot(Vector3::new(axis_point.x, axis_point.y, axis_point.z));
    let mut m = Matrix4::from_rows([
        [
            1.0 - 2.0 * n.x * n.x,
            -2.0 * n.x * n.y,
            -2.0 * n.x * n.z,
            0.0,
        ],
        [
            -2.0 * n.y * n.x,
            1.0 - 2.0 * n.y * n.y,
            -2.0 * n.y * n.z,
            0.0,
        ],
        [
            -2.0 * n.z * n.x,
            -2.0 * n.z * n.y,
            1.0 - 2.0 * n.z * n.z,
            0.0,
        ],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    m.set_cell(0, 3, t * n.x).expect("valid cell");
    m.set_cell(1, 3, t * n.y).expect("valid cell");
    m.set_cell(2, 3, t * n.z).expect("valid cell");
    m
}

/// The rational quadratic NURBS of a conic segment (§8.7, §22.5): control points are the
/// start, apex and end points, weights are `1, ρ/(1−ρ), 1`, degree 2, and the clamped knot
/// vector repeats each end three times over `[0, L]`. `L` is the length of the polyline
/// through the shoulder point `M = (1−ρ)·m + ρ·apex`, `m` the midpoint of start and end:
/// `L = |start − M| + |M − end|`. A ρ within 1e-10 of ½ is taken as exactly ½.
///
/// A span whose ends move at very different speeds is then split: while the slower end's
/// speed is under a tenth of the faster's (or the weights at its ends differ more than
/// tenfold), a knot goes in at `(s_a·u_a + s_b·u_b)/(s_a + s_b)`, `s` the square root of an
/// end's speed times its weight, and the first half is checked again. The shape is
/// unchanged.
///
/// `None` — the curve is not built — when ρ lies outside [1e-11, 1 − 1e-11], when the three
/// points are collinear (`|(apex − start) × (end − start)| < 1e-10`), or when the parts
/// are not finite.
pub(crate) fn conic_nurbs(
    start: Point3,
    apex: Point3,
    end: Point3,
    rho: f64,
) -> Option<NurbsCurve3> {
    if !(1e-11..=1.0 - 1e-11).contains(&rho) {
        return None;
    }
    if ![start, apex, end].into_iter().all(all_finite) {
        return None;
    }
    if (apex - start).cross(end - start).length() < 1e-10 {
        return None;
    }
    let rho = if (rho - 0.5).abs() <= 1e-10 { 0.5 } else { rho };
    let w_mid = rho / (1.0 - rho);
    let mid = start + (end - start) * 0.5;
    let shoulder = mid + (apex - mid) * rho;
    let length = start.distance_to(shoulder) + shoulder.distance_to(end);
    let mut curve = NurbsCurve3::create_rational(
        &[start, apex, end],
        2,
        &[0.0, 0.0, 0.0, length, length, length],
        &[1.0, w_mid, 1.0],
        false,
    )
    .ok()?;
    split_uneven_spans(&mut curve)?;
    Some(curve)
}

/// The knot insertions of [`conic_nurbs`].
fn split_uneven_spans(curve: &mut NurbsCurve3) -> Option<()> {
    const MAX_INSERTIONS: usize = 64;
    let speed = |c: &NurbsCurve3, u: f64| {
        let d = c.eval_at(u, 1)[1];
        Vector3::new(d[0], d[1], d[2]).length()
    };
    let weight = |c: &NurbsCurve3, u: f64| {
        let (Some(w), p) = (c.weights(), c.degree()) else {
            return 1.0;
        };
        let knots = c.knots();
        let n = c.control_point_count();
        let span = cw_nurbs::basis::find_span(p, knots, n, u);
        let mut basis = vec![0.0; p + 1];
        cw_nurbs::basis::basis_functions(p, knots, span, u, &mut basis);
        basis
            .iter()
            .enumerate()
            .map(|(j, b)| b * w[span - p + j])
            .sum::<f64>()
    };
    let mut inserted = 0;
    let mut i = 0;
    loop {
        let mut knots: Vec<f64> = curve.knots().to_vec();
        knots.dedup();
        if i + 1 >= knots.len() {
            return Some(());
        }
        let (u0, u1) = (knots[i], knots[i + 1]);
        let (va, vb) = (speed(curve, u0), speed(curve, u1));
        let (wa, wb) = (weight(curve, u0), weight(curve, u1));
        let uneven = va.min(vb) < 0.1 * va.max(vb) || wa.max(wb) > 10.0 * wa.min(wb);
        if uneven && inserted < MAX_INSERTIONS {
            let (sa, sb) = (va.sqrt() * wa, vb.sqrt() * wb);
            if sa + sb > 0.0 {
                curve.insert_knot((sa * u0 + sb * u1) / (sa + sb), 1).ok()?;
                inserted += 1;
                continue;
            }
        }
        i += 1;
    }
}

/// True when every coordinate of `p` is finite.
pub(crate) fn all_finite(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// True when every point that defines the curve is finite (endpoints, centres, control and
/// fit points). Analytic curves validate their own frames on construction; this catches the
/// line and spline cases, whose storage accepts any coordinates.
pub(crate) fn geometry_is_finite(g: &CurveGeometry) -> bool {
    match g {
        CurveGeometry::Line(l) => all_finite(l.start()) && all_finite(l.end()),
        CurveGeometry::Arc(a) => all_finite(a.center()) && a.radius().is_finite(),
        CurveGeometry::Circle(c) => all_finite(c.center()) && c.radius().is_finite(),
        CurveGeometry::Ellipse(e) => {
            all_finite(e.center()) && e.major_radius().is_finite() && e.minor_radius().is_finite()
        }
        CurveGeometry::EllipticalArc(e) => {
            all_finite(e.center()) && e.major_radius().is_finite() && e.minor_radius().is_finite()
        }
        CurveGeometry::Conic { control_points, .. }
        | CurveGeometry::ControlPointSpline { control_points, .. } => {
            control_points.iter().all(|p| all_finite(*p))
        }
        CurveGeometry::FittedSpline { fit_points, .. } => fit_points.iter().all(|p| all_finite(*p)),
        CurveGeometry::FixedSpline {
            control_points,
            fit_points,
            ..
        } => {
            control_points.iter().all(|p| all_finite(*p))
                && fit_points.iter().all(|p| all_finite(*p))
        }
    }
}

/// Deduplicate sorted boundary values: entries within the global point tolerance of their
/// predecessor collapse onto the first — the same cut reached through two cutters keeps the
/// first cutter.
pub(crate) fn dedupe_boundaries(sorted: Vec<(f64, EntityId)>) -> Vec<(f64, EntityId)> {
    let tol = Tolerance::GLOBAL.equal_point;
    let mut out: Vec<(f64, EntityId)> = Vec::new();
    for (value, cutter) in sorted {
        if out
            .last()
            .is_none_or(|(prev, _)| (value - prev).abs() > tol)
        {
            out.push((value, cutter));
        }
    }
    out
}

/// The parameter on `l1` (0..1) where the two finite segments come closest, provided the
/// closest points coincide: two segments crossing in the XY projection at different z are
/// not an intersection. `None` when they are parallel, zero-length, or cross outside either
/// segment.
pub(crate) fn line_line_param(l1: &SketchLine, l2: &SketchLine) -> Option<f64> {
    let d1 = l1.direction();
    let d2 = l2.direction();
    let s1 = l1.start();
    let s2 = l2.start();
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    if a <= 0.0 || e <= 0.0 {
        return None; // zero-length segment
    }
    let b = d1.dot(d2);
    let w = s1 - s2;
    let c = w.dot(d1);
    let d = w.dot(d2);
    let denom = a * e - b * b;
    if denom.abs() <= Tolerance::GLOBAL.equal_vector * a * e {
        return None; // parallel
    }
    let t = (b * d - c * e) / denom;
    let u = (a * d - b * c) / denom;
    if !(0.0..=1.0).contains(&t) || !(0.0..=1.0).contains(&u) {
        return None;
    }
    // The closest points must coincide within the point tolerance.
    let p1 = s1 + d1 * t;
    let p2 = s2 + d2 * u;
    if p1.distance_to(p2) > Tolerance::GLOBAL.equal_point {
        return None;
    }
    Some(t)
}

/// The parameters on the segment `l` where it crosses the circle `c` (0..1 each). The
/// sphere roots are filtered to the circle's plane: a line piercing the sphere above or
/// below the plane does not cut the circle.
pub(crate) fn line_circle_params(l: &SketchLine, c: &Circle3D) -> Vec<f64> {
    let s = l.start();
    let d = l.direction();
    let m = s - c.center();
    // |s + t·d − centre|² = r²
    let a = d.dot(d);
    if a <= 0.0 {
        return Vec::new(); // zero-length segment
    }
    let b = 2.0 * d.dot(m);
    let cc = m.dot(m) - c.radius() * c.radius();
    let disc = b * b - 4.0 * a * cc;
    if disc < 0.0 {
        return Vec::new();
    }
    let root = disc.sqrt();
    let mut out = Vec::new();
    for t in [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)] {
        if (0.0..=1.0).contains(&t) {
            let p = s + d * t;
            if (p - c.center()).dot(c.normal()).abs() <= Tolerance::GLOBAL.equal_point {
                out.push(t);
            }
        }
    }
    out
}

/// The intersection points of the two circles. Circles whose planes do not coincide share
/// no isolated intersection point.
pub(crate) fn circle_circle_intersections(c1: &Circle3D, c2: &Circle3D) -> Vec<Point3> {
    // Coplanarity: parallel normals and coplanar centres.
    let n1 = c1.normal();
    if n1.cross(c2.normal()).length() > Tolerance::GLOBAL.equal_vector {
        return Vec::new();
    }
    let delta = c2.center() - c1.center();
    if delta.dot(n1).abs() > Tolerance::GLOBAL.equal_point {
        return Vec::new();
    }
    let d = delta.length();
    let r1 = c1.radius();
    let r2 = c2.radius();
    if d <= 0.0 || d > r1 + r2 || d < (r1 - r2).abs() {
        return Vec::new(); // coincident or separated/nested: no isolated intersections
    }
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h_sq = r1 * r1 - a * a;
    if h_sq < 0.0 {
        return Vec::new();
    }
    let h = h_sq.sqrt();
    let base = c1.center() + delta * (a / d);
    // In-plane direction perpendicular to the centre line (|perp| = d for unit n1).
    let perp = n1.cross(delta);
    let mut out = Vec::new();
    for sign in [1.0, -1.0] {
        let p = base + perp * (sign * h / d);
        // Keep both roots only when they differ (tangent counts once).
        if !out.contains(&p) {
            out.push(p);
        }
    }
    out
}

// ------------------------------------------------------------------
// §6.5 editing helpers
// ------------------------------------------------------------------

/// The §6.5 transform validation: mirrors cw-geom's `similarity4` (cw-geom's own similarity
/// test, which cw-geom keeps `pub(crate)`): the matrix must be affine (bottom row `0 0 0 1`,
/// all cells finite), and the three columns of its linear part must have equal squared
/// lengths within `UNIFORM_SCALE_RELATIVE_TOLERANCE` × l0 (l0 = the first column's squared
/// length, finite and positive) and be mutually orthogonal within the same tolerance.
/// True when the linear part of `m` is the identity: the transform only translates.
pub(crate) fn is_pure_translation(m: &Matrix4) -> bool {
    let a = &m.m;
    (0..3).all(|i| (0..3).all(|j| (a[i][j] - if i == j { 1.0 } else { 0.0 }).abs() <= 1e-12))
}

fn is_similarity(m: &Matrix4) -> bool {
    let r = m.m[3];
    if r != [0.0, 0.0, 0.0, 1.0] || !m.m.iter().flatten().all(|x| x.is_finite()) {
        return false;
    }
    let a = &m.m;
    let cols = [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ];
    let len2 = |c: [f64; 3]| c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    let l0 = len2(cols[0]);
    if !(l0.is_finite() && l0 > 0.0) {
        return false;
    }
    let tol = cw_geom::conventions::UNIFORM_SCALE_RELATIVE_TOLERANCE * l0;
    for i in 0..3 {
        if (len2(cols[i]) - l0).abs() > tol {
            return false;
        }
        for j in (i + 1)..3 {
            let d = cols[i][0] * cols[j][0] + cols[i][1] * cols[j][1] + cols[i][2] * cols[j][2];
            if d.abs() > tol {
                return false;
            }
        }
    }
    true
}

/// Uniform scale about a point: p ↦ center + factor·(p − center). The linear part is
/// factor·I and the translation is (1 − factor)·center.
pub(crate) fn scale_about_point(center: Point3, factor: f64) -> Matrix4 {
    Matrix4 {
        m: [
            [factor, 0.0, 0.0, center.x * (1.0 - factor)],
            [0.0, factor, 0.0, center.y * (1.0 - factor)],
            [0.0, 0.0, factor, center.z * (1.0 - factor)],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }
}

/// Applies a §6.5 transform to one entity. Points move by the transform; curves are
/// transformed variant by variant — analytic curves via `transform_by` (which carries the
/// parameterisation and fails on a degenerate result), splines transform their control and
/// fit points while keeping degree, knots and the stored weights unchanged, and conics are
/// rebuilt from their transformed defining points the way the mirror rebuilds a mirrored
/// conic. Text moves its placement: the transform composes in front of the stored placement
/// matrix (new = transform · placement) and a placement plane's origin moves as a point;
/// the placement's directions turn with the transform but stay unit length, and a uniform
/// scale in the transform scales the text's height and box instead.
pub(crate) fn transform_entity(e: &SketchEntity, m: &Matrix4) -> Result<SketchEntity, SketchError> {
    match e {
        SketchEntity::Point(p) => {
            let mut q = p.clone();
            q.point = m.transform_point(p.point);
            if !all_finite(q.point) {
                return Err(SketchError::EditInput("degenerate_transform"));
            }
            Ok(SketchEntity::Point(q))
        }
        SketchEntity::Curve(c) => {
            let mut c2 = c.clone();
            c2.curve = transform_curve(&c2.curve, m)?;
            if !geometry_is_finite(&c2.curve) {
                return Err(SketchError::EditInput("degenerate_transform"));
            }
            Ok(SketchEntity::Curve(c2))
        }
        SketchEntity::Text(t) => {
            let mut t2 = t.clone();
            let scale = m.transform_vector(Vector3::X).length();
            if !(scale.is_finite() && scale > 0.0) {
                return Err(SketchError::EditInput("degenerate_transform"));
            }
            match (&mut t2.matrix, &mut t2.plane) {
                (Some(matrix), _) => {
                    *matrix = *m * *matrix;
                    for row in matrix.m.iter_mut().take(3) {
                        for v in row.iter_mut().take(3) {
                            *v /= scale;
                        }
                    }
                }
                (_, Some(plane)) => {
                    let origin = m.transform_point(plane.origin());
                    let normal = m.transform_vector(plane.normal()) * (1.0 / scale);
                    *plane = TextPlane::new(origin, normal);
                }
                _ => {}
            }
            if scale != 1.0 {
                t2.format.height = match &t2.format.height {
                    crate::patterns::ValueInput::Real(h) => {
                        crate::patterns::ValueInput::Real(h * scale)
                    }
                    crate::patterns::ValueInput::Expression(e) => {
                        crate::patterns::ValueInput::Expression(format!("({e}) * {scale}"))
                    }
                };
            }
            // The multi-line box moves with the text; path text follows its own curve.
            if let Some(crate::text::TextLayout::MultiLine {
                corner, diagonal, ..
            }) = &mut t2.format.layout
            {
                *corner = m.transform_point(*corner);
                *diagonal = m.transform_point(*diagonal);
                if !all_finite(*corner) || !all_finite(*diagonal) {
                    return Err(SketchError::EditInput("degenerate_transform"));
                }
            }
            Ok(SketchEntity::Text(t2))
        }
    }
}

/// The curve geometry transform of [`transform_entity`]. `transform_by` fails only on a
/// degenerate result (overflow or a non-finite/invalid radius); the failure fails the whole
/// §6.5 call atomically (`degenerate_transform`).
pub(crate) fn transform_curve(
    g: &CurveGeometry,
    m: &Matrix4,
) -> Result<CurveGeometry, SketchError> {
    match g {
        CurveGeometry::Line(l) => {
            // Sketch lines have no transform_by; rebuild from the transformed endpoints.
            let start = m.transform_point(l.start());
            let end = m.transform_point(l.end());
            Ok(CurveGeometry::Line(SketchLine::new(start, end)))
        }
        CurveGeometry::Arc(a) => {
            let mut a2 = *a;
            a2.transform_by(m)
                .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
            Ok(CurveGeometry::Arc(a2))
        }
        CurveGeometry::Circle(cir) => {
            let mut cir2 = *cir;
            cir2.transform_by(m)
                .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
            Ok(CurveGeometry::Circle(cir2))
        }
        CurveGeometry::Ellipse(el) => {
            let mut el2 = *el;
            el2.transform_by(m)
                .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
            Ok(CurveGeometry::Ellipse(el2))
        }
        CurveGeometry::EllipticalArc(ea) => {
            let mut ea2 = *ea;
            ea2.transform_by(m)
                .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
            Ok(CurveGeometry::EllipticalArc(ea2))
        }
        CurveGeometry::Conic {
            rho,
            control_points,
            ..
        } => {
            // Rebuild the rational NURBS from the transformed defining points with the
            // same rho (the §22.5 form).
            let moved: Vec<Point3> = control_points
                .iter()
                .map(|p| m.transform_point(*p))
                .collect();
            let nurbs = conic_nurbs(moved[0], moved[1], moved[2], *rho);
            Ok(CurveGeometry::Conic {
                nurbs,
                rho: *rho,
                control_points: moved,
            })
        }
        CurveGeometry::ControlPointSpline {
            degree,
            control_points,
            knots,
        } => {
            let moved: Vec<Point3> = control_points
                .iter()
                .map(|p| m.transform_point(*p))
                .collect();
            Ok(CurveGeometry::ControlPointSpline {
                degree: *degree,
                control_points: moved,
                knots: knots.clone(),
            })
        }
        CurveGeometry::FittedSpline {
            degree,
            fit_points,
            conditions,
            curve,
        } => {
            let moved: Vec<Point3> = fit_points.iter().map(|p| m.transform_point(*p)).collect();
            let stored = match curve {
                Some(n) => {
                    let mut n = n.clone();
                    n.transform_by(m);
                    Some(n)
                }
                None => None,
            };
            Ok(CurveGeometry::FittedSpline {
                degree: *degree,
                fit_points: moved,
                conditions: conditions.iter().map(|k| k.transformed(m)).collect(),
                curve: stored,
            })
        }
        CurveGeometry::FixedSpline {
            degree,
            control_points,
            knots,
            weights,
            fit_points,
        } => {
            // Transform the control and fit points; keep degree, knots and the stored
            // weights unchanged (an affine map of a NURBS curve is exact with the same
            // weights).
            let moved: Vec<Point3> = control_points
                .iter()
                .map(|p| m.transform_point(*p))
                .collect();
            let moved_fit: Vec<Point3> = fit_points.iter().map(|p| m.transform_point(*p)).collect();
            Ok(CurveGeometry::FixedSpline {
                degree: *degree,
                control_points: moved,
                knots: knots.clone(),
                weights: weights.clone(),
                fit_points: moved_fit,
            })
        }
    }
}

/// The (source, copy) id pairs of the copied entities, in copy order.
fn remap_pairs(sources: &[SketchEntity], ids: &[EntityId]) -> Vec<(EntityId, EntityId)> {
    sources
        .iter()
        .zip(ids)
        .map(|(s, &id)| (s.id(), id))
        .collect()
}

/// The copy of `e` under `remap`, or `None` when `e` was not copied.
fn remap_of(remap: &[(EntityId, EntityId)], e: EntityId) -> Option<EntityId> {
    remap.iter().find(|(src, _)| *src == e).map(|(_, dst)| *dst)
}

/// A constraint with every referenced entity replaced by its copy.
fn remap_constraint(
    c: &GeometricConstraint,
    remap: &[(EntityId, EntityId)],
) -> GeometricConstraint {
    c.map_entities(|e| remap_of(remap, e).expect("all references copied"))
}

/// Whether `m` is a rigid transform: its 3×3 part (the translation removed) has pairwise
/// perpendicular columns of equal length, the longest column is unit length, and X × Y
/// equals Z, all under the global tolerance.
fn is_valid_non_scaled_transform(m: &Matrix4) -> bool {
    let tol = Tolerance::GLOBAL;
    let column = |c: usize| Vector3::new(m.m[0][c], m.m[1][c], m.m[2][c]);
    let (x, y, z) = (column(0), column(1), column(2));
    // Every pair of columns perpendicular and equally long.
    for (p, q) in [(y, z), (x, z), (x, y)] {
        if !p.is_perpendicular_to_with(q, tol) {
            return false;
        }
        if (q.length() - p.length()).abs() > tol.equal_vector {
            return false;
        }
    }
    // The scale: the longest column.
    let mut longest = x.length_squared();
    if longest <= 0.0 {
        longest = 0.0;
    }
    let mut second = y.length_squared();
    if second <= longest {
        second = longest;
    }
    let mut third = z.length_squared();
    if third <= second {
        third = second;
    }
    let longest = third.sqrt();
    (longest - 1.0).abs() <= tol.equal_vector && x.cross(y).is_equal_to_with(z, tol)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchText;

    fn sketch() -> Sketch {
        Sketch::new("Draft", Matrix4::IDENTITY)
    }

    #[test]
    fn set_placement_takes_only_rigid_transforms() {
        let mut s = sketch();
        let p = s.add_point(Some(Point3::new(1.0, 2.0, 0.0))).unwrap();
        let mut moved = Matrix4::rotation_about_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        moved.m[0][3] = 5.0;
        assert_eq!(s.set_placement(moved), Ok(()));
        assert_eq!(s.placement(), &moved);
        // The geometry keeps its sketch-space position and moves with the sketch.
        let Some(SketchEntity::Point(q)) = s.entity_by_id(p) else {
            panic!("point")
        };
        assert_eq!(q.geometry(), Point3::new(1.0, 2.0, 0.0));
        let mut scaled = Matrix4::IDENTITY;
        scaled.m[0][0] = 2.0;
        scaled.m[1][1] = 2.0;
        scaled.m[2][2] = 2.0;
        let mut mirrored = Matrix4::IDENTITY;
        mirrored.m[2][2] = -1.0;
        let mut sheared = Matrix4::IDENTITY;
        sheared.m[0][1] = 0.5;
        for bad in [scaled, mirrored, sheared] {
            assert_eq!(
                s.set_placement(bad),
                Err(SketchError::InternalValidation("transform_not_rigid"))
            );
            assert_eq!(s.placement(), &moved);
        }
    }
    fn raw(x: f64, y: f64) -> PointArg {
        PointArg::Raw(Point3::new(x, y, 0.0))
    }

    fn foreign_handle(sketch_id: SketchId) -> PointArg {
        PointArg::Handle(SketchPointHandle::new(
            sketch_id,
            1,
            Point3::new(1.0, 0.0, 0.0),
        ))
    }

    fn curve_line(s: &Sketch, id: EntityId) -> SketchLine {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(l) => *l,
                _ => panic!("not a line"),
            },
            _ => panic!("not a curve"),
        }
    }

    fn curve_arc(s: &Sketch, id: EntityId) -> Arc3D {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Arc(a) => *a,
                _ => panic!("not an arc"),
            },
            _ => panic!("not a curve"),
        }
    }

    fn point_refs_of(s: &Sketch, id: EntityId) -> Vec<EntityId> {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => c.point_refs.clone(),
            _ => panic!("not a curve"),
        }
    }

    /// Every point reference of every curve in `ids` resolves to a live SketchPoint.
    fn assert_point_refs_resolve(s: &Sketch, ids: &[EntityId]) {
        for id in ids {
            for r in point_refs_of(s, *id) {
                assert!(
                    matches!(s.entity_by_id(r), Some(SketchEntity::Point(_))),
                    "point ref {r} of curve {id} does not resolve"
                );
            }
        }
    }

    /// Every constraint references entities that still exist.
    fn assert_constraints_resolve(s: &Sketch) {
        for c in s.constraints() {
            for e in c.entities() {
                assert!(
                    s.entity_by_id(e).is_some(),
                    "constraint references deleted entity {e}"
                );
            }
        }
    }

    /// The boundary points a cut tied to `cutter` (one coincident per new boundary point).
    fn points_tied_to(s: &Sketch, cutter: EntityId) -> Vec<EntityId> {
        s.constraints()
            .iter()
            .filter_map(|c| match c {
                GeometricConstraint::Coincident { first, second } if *second == cutter => {
                    Some(*first)
                }
                _ => None,
            })
            .collect()
    }

    fn fixed(s: &Sketch, id: EntityId) -> bool {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.is_fixed,
            Some(SketchEntity::Curve(c)) => c.is_fixed,
            Some(SketchEntity::Text(t)) => t.is_fixed,
            None => panic!("no entity {id}"),
        }
    }

    #[test]
    fn fixing_a_curve_fixes_the_points_its_kind_holds() {
        let mut s = sketch();
        let line = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        s.set_is_fixed(line, true).expect("fix line");
        assert!(fixed(&s, line));
        assert!(point_refs_of(&s, line).iter().all(|p| !fixed(&s, *p)));
        let arc = s
            .add_arc_by_center_start_sweep(Some(raw(5.0, 0.0)), Some(raw(6.0, 0.0)), 1.0)
            .expect("arc");
        s.set_is_fixed(arc, true).expect("fix arc");
        let refs = point_refs_of(&s, arc);
        assert!(fixed(&s, refs[0]));
        assert!(!fixed(&s, refs[1]) && !fixed(&s, refs[2]));
        let conic = s
            .add_conic(
                Point3::new(0.0, 5.0, 0.0),
                Point3::new(4.0, 5.0, 0.0),
                Point3::new(2.0, 7.0, 0.0),
                0.5,
            )
            .expect("conic");
        s.set_is_fixed(conic, true).expect("fix conic");
        assert!(point_refs_of(&s, conic).iter().all(|p| fixed(&s, *p)));
        let args: Vec<crate::creators::SplinePointArg<'_>> = [(0.0, 9.0), (1.0, 10.0), (2.0, 9.0)]
            .iter()
            .map(|(x, y)| crate::creators::SplinePointArg::Raw(Point3::new(*x, *y, 0.0)))
            .collect();
        let spline = s.add_fitted_spline(&args).expect("spline");
        s.set_is_fixed(spline, true).expect("fix spline");
        assert!(point_refs_of(&s, spline).iter().all(|p| fixed(&s, *p)));
        // Unfixing clears the same points, including one fixed on its own before.
        let start = point_refs_of(&s, conic)[0];
        s.set_is_fixed(start, true).expect("fix point");
        s.set_is_fixed(conic, false).expect("unfix conic");
        assert!(point_refs_of(&s, conic).iter().all(|p| !fixed(&s, *p)));
        // Setting the current value again changes nothing.
        s.set_is_fixed(arc, true).expect("again");
        assert!(fixed(&s, point_refs_of(&s, arc)[0]));
        // The origin stays fixed; an unknown id is code 3.
        let origin = s.points().entity_id(0).expect("origin");
        s.set_is_fixed(origin, false).expect("origin");
        assert!(fixed(&s, origin));
        assert_eq!(
            s.set_is_fixed(9_999, true).unwrap_err().code(),
            crate::error::SketchErrorCode::BadApiCallError
        );
    }

    #[test]
    fn a_fixed_control_point_spline_keeps_its_control_points_fixed() {
        let mut s = sketch();
        let args: Vec<crate::creators::SplinePointArg<'_>> =
            [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)]
                .iter()
                .map(|(x, y)| crate::creators::SplinePointArg::Raw(Point3::new(*x, *y, 0.0)))
                .collect();
        let spline = s.add_control_point_spline(&args, 3).expect("spline");
        s.set_is_fixed(spline, true).expect("fix");
        let refs = point_refs_of(&s, spline);
        assert!(refs.iter().all(|p| fixed(&s, *p)));
        s.set_is_fixed(refs[1], false)
            .expect("unfix a control point");
        assert!(fixed(&s, refs[1]));
        s.set_is_fixed(spline, false).expect("unfix");
        assert!(refs.iter().all(|p| !fixed(&s, *p)));
    }

    #[test]
    fn new_sketch_has_projected_origin() {
        let s = sketch();
        assert_eq!(s.entity_count(), 1);
        match s.entity(0).unwrap() {
            SketchEntity::Point(p) => {
                assert!(!p.is_visible());
                assert!(p.is_reference());
                assert!(p.is_fixed());
                assert!(p.is_projected());
            }
            _ => panic!("origin must be a point"),
        }
    }

    #[test]
    fn add_line_by_midpoint_validation_order() {
        let mut s = sketch();
        // Null midPoint first.
        assert_eq!(
            s.add_line_by_midpoint(None, Some(raw(1.0, 0.0)))
                .unwrap_err(),
            SketchError::InvalidParameter("midPoint")
        );
        // Null secondPoint second.
        assert_eq!(
            s.add_line_by_midpoint(Some(raw(0.0, 0.0)), None)
                .unwrap_err(),
            SketchError::InvalidParameter("secondPoint")
        );
        // A foreign SketchPoint handle fails the ownership check with code 3.
        let other = sketch();
        assert_eq!(
            s.add_line_by_midpoint(Some(foreign_handle(other.id())), Some(raw(1.0, 0.0)))
                .unwrap_err(),
            SketchError::NotOnSketch("midPoint")
        );
        assert_eq!(
            s.add_line_by_midpoint(Some(raw(0.0, 0.0)), Some(foreign_handle(other.id())))
                .unwrap_err(),
            SketchError::NotOnSketch("secondPoint")
        );
        // Failures left the sketch untouched (atomicity).
        assert_eq!(s.entity_count(), 1);
    }

    #[test]
    fn add_line_by_midpoint_endpoints_are_2mid_minus_second_and_second() {
        let mut s = sketch();
        let id = s
            .add_line_by_midpoint(Some(raw(1.0, 0.0)), Some(raw(3.0, 0.0)))
            .unwrap();
        let line = curve_line(&s, id);
        // Endpoints (2·1 − 3, 3) = (−1, 3): the line is centred on the midpoint.
        assert!((line.start().x + 1.0).abs() < 1e-12);
        assert!((line.end().x - 3.0).abs() < 1e-12);
        // A MidPoint constraint was created.
        assert!(matches!(
            s.constraints(),
            cs if cs.iter().any(|c| matches!(c, GeometricConstraint::MidPoint { .. }))
        ));
    }

    #[test]
    fn add_line_by_two_points_foreign_handle_is_code_2() {
        let mut s = sketch();
        let other = sketch();
        assert_eq!(
            s.add_line_by_two_points(Some(foreign_handle(other.id())), Some(raw(1.0, 0.0)))
                .unwrap_err(),
            SketchError::InternalValidation("start_point_foreign")
        );
        assert_eq!(
            s.add_line_by_two_points(Some(raw(0.0, 0.0)), Some(foreign_handle(other.id())))
                .unwrap_err(),
            SketchError::InternalValidation("end_point_foreign")
        );
        assert_eq!(
            SketchError::InternalValidation("start_point_foreign").code(),
            crate::error::SketchErrorCode::InternalValidationError
        );
    }

    /// Paired-invalid-input precedence: the original checks all required nulls first, so a null
    /// argument beats a foreign handle in the same call; the foreign-handle errors follow
    /// the per-creator mapping checked against the reference (codes and messages
    /// asserted).
    #[test]
    fn creator_paired_invalid_inputs_check_nulls_first() {
        use crate::error::SketchErrorCode;
        let mut s = sketch();
        let other = sketch();
        let foreign = foreign_handle(other.id());

        // Midpoint: nulls first, then the first foreign check (code 3 NotOnSketch).
        assert_eq!(
            s.add_line_by_midpoint(Some(foreign), None).unwrap_err(),
            SketchError::InvalidParameter("secondPoint")
        );
        assert_eq!(
            s.add_line_by_midpoint(None, Some(foreign)).unwrap_err(),
            SketchError::InvalidParameter("midPoint")
        );
        let err = s
            .add_line_by_midpoint(Some(foreign), Some(foreign))
            .unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("midPoint"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "midPoint belongs to a different sketch");

        // Two-point line: (foreign, null) → the null endPoint; (foreign, foreign) → the
        // first internal check (code 2).
        let err = s.add_line_by_two_points(Some(foreign), None).unwrap_err();
        assert_eq!(err, SketchError::InvalidParameter("endPoint"));
        assert_eq!(err.message(), "required argument endPoint was not supplied");
        let err = s
            .add_line_by_two_points(Some(foreign), Some(foreign))
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("start_point_foreign"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);

        // Circle: null centre → InvalidArgument("centerPoint") (code 3); the radius is
        // checked before the foreign centre; (foreign, valid radius) → code 2.
        let err = s.add_circle_by_center_radius(None, 1.0).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("centerPoint"));
        assert_eq!(err.message(), "centerPoint has an unacceptable value");
        let err = s
            .add_circle_by_center_radius(Some(foreign), -1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("radius"));
        assert_eq!(err.message(), "radius has an unacceptable value");
        let err = s
            .add_circle_by_center_radius(Some(foreign), 1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("center_point_foreign"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);

        // Sweep: either null → the generic InvalidArgument("") (code 3); (foreign, null) → the
        // null start wins; foreign handles → code 2 naming the argument.
        let err = s
            .add_arc_by_center_start_sweep(None, Some(raw(1.0, 0.0)), 1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument(""));
        assert_eq!(err.message(), "an argument has an unacceptable value");
        let err = s
            .add_arc_by_center_start_sweep(Some(foreign), None, 1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument(""));
        let err = s
            .add_arc_by_center_start_sweep(Some(foreign), Some(raw(1.0, 0.0)), 1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("center_point_foreign"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        let err = s
            .add_arc_by_center_start_sweep(Some(raw(0.0, 0.0)), Some(foreign), 1.0)
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("start_point_foreign"));

        // CSE: all three nulls come before any ownership check; the foreign checks are code
        // 3 NotOnSketch in centre/start/end order.
        let err = s
            .add_arc_by_center_start_end(Some(foreign), None, None, None)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidParameter("startPoint"));
        let err = s
            .add_arc_by_center_start_end(
                Some(foreign),
                Some(raw(1.0, 0.0)),
                Some(raw(0.0, 1.0)),
                None,
            )
            .unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("centerPoint"));
        assert_eq!(err.message(), "centerPoint belongs to a different sketch");

        // Every failure left the sketch untouched.
        assert_eq!(s.entity_count(), 1);
    }

    #[test]
    fn handle_resolution_is_live_and_clones_are_independent() {
        // Live resolution (as in the original, a handle reads the point's current coordinates): the
        // handle's captured position is not authoritative — resolution reads the SketchPoint's
        // current geometry.
        let mut s = sketch();
        let origin_id = s.points().entity_id(0).expect("projected origin");
        let handle = SketchPointHandle::new(s.id(), origin_id, Point3::ORIGIN);
        // Simulate the solver moving the point away from the captured snapshot (there is no
        // public setter; the point's live geometry is what resolution must read), and capture a
        // second handle with a deliberately wrong position: both must resolve to the live
        // position.
        if let Some(SketchEntity::Point(p)) = s.entities.iter_mut().find(|e| e.id() == origin_id) {
            p.point = Point3::new(2.0, 0.0, 0.0);
        }
        let lying_handle = SketchPointHandle::new(s.id(), origin_id, Point3::new(9.0, 9.0, 9.0));
        let line = s
            .add_line_by_two_points(Some(PointArg::Handle(handle)), Some(raw(3.0, 0.0)))
            .unwrap();
        let start = curve_line(&s, line).start();
        assert!(start.is_equal_to(Point3::new(2.0, 0.0, 0.0)));
        let refs = point_refs_of(&s, line);
        assert_eq!(refs[0], origin_id); // the shared handle's point
        assert_ne!(refs[1], origin_id); // the raw end's fresh point
        let lying = s
            .add_line_by_two_points(Some(PointArg::Handle(lying_handle)), Some(raw(4.0, 0.0)))
            .unwrap();
        assert!(
            curve_line(&s, lying)
                .start()
                .is_equal_to(Point3::new(2.0, 0.0, 0.0))
        );

        // A deleted id and a curve id do not resolve as points: as in the reference, the
        // creator fails its internal point check (code 2, start_point_unresolved for the
        // two-point line).
        s.delete_entity(origin_id);
        assert_eq!(
            s.add_line_by_two_points(Some(PointArg::Handle(handle)), Some(raw(1.0, 0.0)))
                .unwrap_err(),
            SketchError::InternalValidation("start_point_unresolved")
        );
        let circle = s
            .add_circle_by_center_radius(Some(raw(0.0, 0.0)), 1.0)
            .unwrap();
        let circle_handle = SketchPointHandle::new(s.id(), circle, Point3::ORIGIN);
        assert_eq!(
            s.add_line_by_two_points(Some(PointArg::Handle(circle_handle)), Some(raw(1.0, 0.0)))
                .unwrap_err(),
            SketchError::InternalValidation("start_point_unresolved")
        );

        // Clones are independent sketches: a fresh id from the same counter, so handles
        // captured from one copy are foreign to the other.
        let mut clone = s.clone();
        assert_ne!(clone.id(), s.id());
        let foreign = SketchPointHandle::new(s.id(), origin_id, Point3::ORIGIN);
        let err = clone
            .add_line_by_two_points(Some(PointArg::Handle(foreign)), Some(raw(1.0, 0.0)))
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("start_point_foreign"));
        // Mutating the clone leaves the original untouched (distinct entity stores).
        // Original store: origin(0, deleted), two line endpoint points, two lines, the
        // circle's centre point and the circle — 6 entities after the circle.
        let clone_before = clone.entity_count();
        assert_eq!(clone_before, 6);
        clone
            .add_line_by_two_points(Some(raw(5.0, 5.0)), Some(raw(6.0, 6.0)))
            .unwrap();
        assert_eq!(clone.entity_count(), clone_before + 3); // line + 2 fresh endpoints
        assert_eq!(s.entity_count(), 6); // untouched by the clone's mutation
    }

    #[test]
    fn add_line_by_two_points_zero_length_is_valid() {
        let mut s = sketch();
        let id = s
            .add_line_by_two_points(Some(raw(2.0, 1.0)), Some(raw(2.0, 1.0)))
            .unwrap();
        let line = curve_line(&s, id);
        assert!(line.is_zero_length());
    }

    #[test]
    fn raw_inputs_are_not_transformed_by_placement() {
        // A translated placement does not affect sketch-space creation inputs (§2.2).
        let mut placement = Matrix4::IDENTITY;
        placement.set_cell(0, 3, 100.0).expect("valid cell");
        placement.set_cell(1, 3, -50.0).expect("valid cell");
        let mut s = Sketch::new("Moved", placement);
        let id = s
            .add_line_by_two_points(Some(raw(1.0, 2.0)), Some(raw(3.0, 4.0)))
            .unwrap();
        let line = curve_line(&s, id);
        assert!((line.start().x - 1.0).abs() < 1e-12);
        assert!((line.start().y - 2.0).abs() < 1e-12);
        // World geometry goes through the placement.
        let world = s.world_point(line.start());
        assert!((world.x - 101.0).abs() < 1e-12);
        assert!((world.y + 48.0).abs() < 1e-12);
    }

    #[test]
    fn circle_radius_and_normal_validation() {
        let mut s = sketch();
        let c = Point3::ORIGIN;
        assert_eq!(
            s.add_circle_by_center_radius(Some(PointArg::Raw(c)), 0.0)
                .unwrap_err(),
            SketchError::InvalidArgument("radius")
        );
        assert_eq!(
            s.add_circle_by_center_radius(Some(PointArg::Raw(c)), -1.0)
                .unwrap_err(),
            SketchError::InvalidArgument("radius")
        );
        assert!(s.add_circle_by_center_radius(None, 1.0).is_err());
        let id = s
            .add_circle_by_center_radius(Some(PointArg::Raw(c)), 2.0)
            .unwrap();
        // Parallel to the sketch X-Y: normal +Z, centre at the input.
        match s.entity_by_id(id).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Circle(cir) => {
                    assert!((cir.normal() - Vector3::Z).length() < 1e-12);
                    assert!(cir.center().is_equal_to(Point3::ORIGIN));
                }
                _ => panic!("not a circle"),
            },
            _ => panic!("not a curve"),
        }
    }

    #[test]
    fn arc_center_start_sweep_positive_is_ccw_from_start() {
        let mut s = sketch();
        let id = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                1.0,
            )
            .unwrap();
        match s.entity_by_id(id).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Arc(a) => {
                    assert!((a.normal() - Vector3::Z).length() < 1e-12);
                    assert!((a.radius() - 1.0).abs() < 1e-12);
                    // start at angle 0 (reference = centre→start), end at +1 rad CCW.
                    assert!(a.start_point().is_equal_to(Point3::new(1.0, 0.0, 0.0)));
                }
                _ => panic!("not an arc"),
            },
            _ => panic!("not a curve"),
        }
    }

    #[test]
    fn arc_center_start_sweep_negative_swaps_stored_endpoints() {
        let mut s = sketch();
        // Negative sweep: still CCW, from the computed end back to the given start — the
        // given start's SketchPoint becomes the arc's end point.
        let id = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                -1.0,
            )
            .unwrap();
        match s.entity_by_id(id).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Arc(a) => {
                    assert!((a.normal() - Vector3::Z).length() < 1e-12);
                    // The arc's end point is the given start (angle 0); its start point is
                    // the computed end (angle −1 ≡ 2π−1).
                    assert!(a.end_point().is_equal_to(Point3::new(1.0, 0.0, 0.0)));
                    assert!((a.sweep() - 1.0).abs() < 1e-12);
                }
                _ => panic!("not an arc"),
            },
            _ => panic!("not a curve"),
        }
        // The refs follow the geometric order (centre, stored start, stored end): the
        // negative case's point list is (centre, computed end, given start), so the computed
        // end gets a fresh point and the given start's point becomes the arc's end point.
        let curve = match s.entity_by_id(id).unwrap() {
            SketchEntity::Curve(c) => c,
            _ => panic!(),
        };
        let refs = curve.point_refs();
        assert_eq!(refs.len(), 3);
        let point_at = |s: &Sketch, pid: EntityId| match s.entity_by_id(pid).unwrap() {
            SketchEntity::Point(p) => p.geometry(),
            _ => panic!(),
        };
        assert!(point_at(&s, refs[0]).is_equal_to(Point3::ORIGIN));
        // Stored start = computed end at angle −1 rad.
        let stored_start = point_at(&s, refs[1]);
        assert!((stored_start.x - (-1.0f64).cos()).abs() < 1e-12);
        assert!((stored_start.y - (-1.0f64).sin()).abs() < 1e-12);
        // Stored end = the given start.
        assert!(point_at(&s, refs[2]).is_equal_to(Point3::new(1.0, 0.0, 0.0)));
        assert_point_refs_resolve(&s, &[id]);
    }

    #[test]
    fn arc_center_start_end_clockwise_swaps_but_keeps_normal() {
        let mut s = sketch();
        // Start (1,0), end (0,1), normal +Z: CCW, stored as-is.
        let ccw = s
            .add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                Some(raw(0.0, 1.0)),
                None,
            )
            .unwrap();
        // Start (1,0), end (0,−1): clockwise about +Z — stored start/end swapped, normal
        // never flipped to −Z.
        let cw = s
            .add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                Some(raw(0.0, -1.0)),
                Some(Vector3::Z),
            )
            .unwrap();
        for id in [ccw, cw] {
            match s.entity_by_id(id).unwrap() {
                SketchEntity::Curve(cv) => match &cv.curve {
                    CurveGeometry::Arc(a) => {
                        assert!((a.normal() - Vector3::Z).length() < 1e-12);
                        assert!((a.sweep() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
                    }
                    _ => panic!(),
                },
                _ => panic!(),
            }
        }
        // The clockwise arc's stored start point is the input end point (swapped).
        match s.entity_by_id(cw).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Arc(a) => {
                    assert!(a.start_point().is_equal_to(Point3::new(0.0, -1.0, 0.0)));
                    assert!(a.end_point().is_equal_to(Point3::new(1.0, 0.0, 0.0)));
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
        // The refs follow the geometric order: the stored start is the input end, so they
        // are [centre, end position, given start]. The on-circle raw end gets a fresh point
        // at its own position — not at the stored end, which is already
        // the given start's position.
        let refs = point_refs_of(&s, cw);
        assert_eq!(refs.len(), 3);
        let point_at = |pid: EntityId| match s.entity_by_id(pid).unwrap() {
            SketchEntity::Point(p) => p.geometry(),
            _ => panic!(),
        };
        assert!(point_at(refs[0]).is_equal_to(Point3::ORIGIN));
        assert!(point_at(refs[1]).is_equal_to(Point3::new(0.0, -1.0, 0.0)));
        assert!(point_at(refs[2]).is_equal_to(Point3::new(1.0, 0.0, 0.0)));
        assert_point_refs_resolve(&s, &[ccw, cw]);
    }

    #[test]
    fn arc_center_start_end_off_circle_projects_end() {
        let mut s = sketch();
        // endPoint (3,4) is not on the circle of radius 1 about the origin: the arc gets a
        // new point on it (along the centre→end ray) and the input point is not
        // shared.
        let id = s
            .add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                Some(raw(3.0, 4.0)),
                None,
            )
            .unwrap();
        match s.entity_by_id(id).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Arc(a) => {
                    assert!((a.radius() - 1.0).abs() < 1e-12);
                    // The end is projected onto the circle along the centre→end ray.
                    assert!(a.end_point().is_equal_to(Point3::new(0.6, 0.8, 0.0)));
                    assert!(a.start_point().is_equal_to(Point3::new(1.0, 0.0, 0.0)));
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
        // The off-circle input point is not shared: no entity sits at (3,4,0). Instead the
        // projected end position gets a fresh point (the computed position
        // is submitted as fresh point data, never sharing the supplied point).
        assert!(!s
            .iter()
            .any(|e| matches!(e, SketchEntity::Point(p) if p.geometry().is_equal_to(Point3::new(3.0, 4.0, 0.0)))));
        let refs = point_refs_of(&s, id);
        assert_eq!(refs.len(), 3);
        match s.entity_by_id(refs[2]).unwrap() {
            SketchEntity::Point(p) => {
                assert!(p.geometry().is_equal_to(Point3::new(0.6, 0.8, 0.0)));
            }
            _ => panic!(),
        }
        assert_point_refs_resolve(&s, &[id]);
    }

    #[test]
    fn arc_center_start_end_normal_magnitude_does_not_change_the_arc() {
        let mut s = sketch();
        // (0.6, 0.8) lies on the unit circle; the custom normal's magnitude must not change
        // the arc — the normal is normalised before any angle is computed.
        let base = s
            .add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                Some(raw(0.6, 0.8)),
                Some(Vector3::Z),
            )
            .unwrap();
        let scaled = s
            .add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                Some(raw(0.6, 0.8)),
                Some(Vector3::new(0.0, 0.0, 2.5)),
            )
            .unwrap();
        let base_arc = curve_arc(&s, base);
        let scaled_arc = curve_arc(&s, scaled);
        assert!(base_arc.start_point().is_equal_to(scaled_arc.start_point()));
        assert!(base_arc.end_point().is_equal_to(scaled_arc.end_point()));
        assert!((base_arc.sweep() - scaled_arc.sweep()).abs() < 1e-12);
        assert!((base_arc.radius() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn arc_center_start_end_point_set_and_normal_validation() {
        let mut s = sketch();
        let arc = |s: &mut Sketch, start: Point3, end: Point3, normal: Option<Vector3>| {
            s.add_arc_by_center_start_end(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(PointArg::Raw(start)),
                Some(PointArg::Raw(end)),
                normal,
            )
        };
        // Pairwise coincident points.
        for (start, end) in [
            (Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
            (Point3::new(1.0, 0.0, 0.0), Point3::ORIGIN),
            (Point3::new(1.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
        ] {
            let err = arc(&mut s, start, end, None).unwrap_err();
            assert_eq!(err, SketchError::InvalidGeometry("arc_points"));
            assert_eq!(err.message(), "the points do not define an arc");
            assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        }
        // Codirectional start/end rays from the centre: the same message,
        // checked before the off-circle projection.
        let err = arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            None,
        )
        .unwrap_err();
        assert_eq!(err.message(), "the points do not define an arc");
        // A supplied zero-length normal.
        let err = arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Some(Vector3::ZERO),
        )
        .unwrap_err();
        assert_eq!(err.message(), "the normal has zero length");
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        // Collinear input rays: the normal must be perpendicular to the line through the
        // points. Anticodirectional (1,0,0) and (−2,0,0) are collinear; the
        // end is off the circle and gets projected, so the valid variant is a half turn.
        let err = arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(-2.0, 0.0, 0.0),
            Some(Vector3::new(1.0, 1.0, 0.0)),
        )
        .unwrap_err();
        assert_eq!(
            err.message(),
            "the normal must be perpendicular to the line through the points"
        );
        arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(-2.0, 0.0, 0.0),
            Some(Vector3::new(0.0, 1.0, 0.0)),
        )
        .unwrap();
        // Non-collinear input rays: the normal must be parallel to the plane's normal
        // The points lie in the X-Y plane, so a +X normal fails.
        let err = arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Some(Vector3::X),
        )
        .unwrap_err();
        assert_eq!(
            err.message(),
            "the normal must be perpendicular to the plane of the points"
        );
        // A scaled +Z normal passes the plane check and gives the quarter arc.
        let id = arc(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Some(Vector3::Z * 3.0),
        )
        .unwrap();
        assert!((curve_arc(&s, id).sweep() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        // Every failure left the sketch untouched: only the projected origin plus the
        // successful arc's entities.
        assert_point_refs_resolve(&s, &[id]);
    }

    #[test]
    fn mirror_check_order_and_atomicity() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let axis = s
            .add_line_by_two_points(Some(raw(-5.0, 0.0)), Some(raw(5.0, 0.0)))
            .unwrap();
        let count_before = s.entity_count();

        // 1. empty array.
        assert_eq!(
            s.mirror(&[], Some(MirrorLineArg::Line(axis))).unwrap_err(),
            SketchError::MirrorInput("empty_input")
        );
        // 2. null mirrorLine.
        assert_eq!(
            s.mirror(&[MirrorInput::Entity(a)], None).unwrap_err(),
            SketchError::MirrorInput("null_mirror_line")
        );
        // 3. null entry.
        assert_eq!(
            s.mirror(&[MirrorInput::Null], Some(MirrorLineArg::Line(axis)))
                .unwrap_err(),
            SketchError::MirrorInput("null_entry")
        );
        // 4. a SketchText entry is neither point nor curve.
        let text_entity_id = s.alloc();
        s.entities.push(SketchEntity::Text(SketchText {
            id: text_entity_id,
            name: None,
            kind: crate::entity::TextKind::LegacyText,
            content: "t".into(),
            matrix: Some(Matrix4::IDENTITY),
            plane: None,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        }));
        let text_id = s.entity(s.entity_count() - 1).unwrap().id();
        assert_eq!(
            s.mirror(
                &[MirrorInput::Entity(text_id)],
                Some(MirrorLineArg::Line(axis))
            )
            .unwrap_err(),
            SketchError::MirrorInput("not_point_or_curve")
        );
        // 5. an entry from another sketch.
        let other = sketch();
        assert_eq!(
            s.mirror(
                &[MirrorInput::Foreign(other.id(), 0)],
                Some(MirrorLineArg::Line(axis))
            )
            .unwrap_err(),
            SketchError::MirrorInput("foreign_entry")
        );
        // 6. a foreign SketchLine mirrorLine.
        assert_eq!(
            s.mirror(
                &[MirrorInput::Entity(a)],
                Some(MirrorLineArg::Foreign(other.id()))
            )
            .unwrap_err(),
            SketchError::MirrorInput("foreign_mirror_line")
        );
        // 7. an unsupported mirrorLine type (the axis id resolves to a point).
        let point_id = s
            .iter()
            .find_map(|e| match e {
                SketchEntity::Point(p) => Some(p.id()),
                _ => None,
            })
            .expect("origin point");
        assert_eq!(
            s.mirror(
                &[MirrorInput::Entity(a)],
                Some(MirrorLineArg::Line(point_id))
            )
            .unwrap_err(),
            SketchError::MirrorInput("unsupported_mirror_line")
        );
        // 9. mirrorLine also among the entities.
        assert_eq!(
            s.mirror(
                &[MirrorInput::Entity(a), MirrorInput::Entity(axis)],
                Some(MirrorLineArg::Line(axis))
            )
            .unwrap_err(),
            SketchError::MirrorInput("mirror_line_in_entities")
        );
        // Every failure left the sketch untouched.
        assert_eq!(s.entity_count(), count_before + 1); // only the pushed text remains added
    }

    /// §22.1: a repeated input line mirrors again but shares the first mirror's auxiliary
    /// points — two mirrored lines and ONE endpoint pair, not two pairs.
    #[test]
    fn mirror_repeated_line_shares_auxiliary_points() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let axis = s
            .add_line_by_two_points(Some(raw(-5.0, 0.0)), Some(raw(5.0, 0.0)))
            .unwrap();

        let out = s
            .mirror(
                &[MirrorInput::Entity(a), MirrorInput::Entity(a)],
                Some(MirrorLineArg::Line(axis)),
            )
            .unwrap();
        // Two mirrored lines plus the shared endpoint pair (the aux points are NOT repeated
        // per source): 2 curves + 2 points.
        assert_eq!(out.len(), 4);
        // Both mirrors reference the same two point entities.
        let refs_of = |id: EntityId| -> Vec<EntityId> {
            match s.entity_by_id(id).unwrap() {
                SketchEntity::Curve(c) => c.point_refs.clone(),
                _ => panic!("expected a curve"),
            }
        };
        let m0 = refs_of(out[0]);
        let m1 = refs_of(out[1]);
        assert_eq!(m0.len(), 2);
        assert_eq!(m0, m1);
        // The shared points are the only auxiliary points created.
        assert!(
            out[2..]
                .iter()
                .all(|id| matches!(s.entity_by_id(*id).unwrap(), SketchEntity::Point(_)))
        );
    }

    /// A projected axis normal to the sketch plane projects to a point and cannot reduce to
    /// a line; the call fails instead of reflecting through a zero normal.
    #[test]
    fn mirror_zero_axis_is_rejected() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let before = s.entity_count();

        let err = s
            .mirror(
                &[MirrorInput::Entity(a)],
                Some(MirrorLineArg::Projected {
                    point: Point3::ORIGIN,
                    direction: Vector3::Z,
                }),
            )
            .unwrap_err();
        assert_eq!(err, SketchError::MirrorInput("unreducible_mirror_line"));
        // The projection is kept: its point stays at the axis's foot on the plane. No axis
        // line, no mirror.
        assert_eq!(s.entity_count(), before + 1);
        match s.entities.last() {
            Some(SketchEntity::Point(p)) => assert_eq!(p.point, Point3::ORIGIN),
            other => panic!("not the projected point: {other:?}"),
        }
        // An axis whose foot is off the origin projects to its own foot.
        let before = s.entity_count();
        s.mirror(
            &[MirrorInput::Entity(a)],
            Some(MirrorLineArg::Projected {
                point: Point3::new(2.0, 3.0, 5.0),
                direction: Vector3::Z * -2.0,
            }),
        )
        .unwrap_err();
        assert_eq!(s.entity_count(), before + 1);
        match s.entities.last() {
            Some(SketchEntity::Point(p)) => assert_eq!(p.point, Point3::new(2.0, 3.0, 0.0)),
            other => panic!("not the projected point: {other:?}"),
        }
    }

    /// A mirror that fails after its projected axis line exists keeps that line (the
    /// projection is its own step) and nothing else of the call.
    #[test]
    fn a_late_mirror_failure_keeps_only_the_projected_axis_line() {
        let mut s = sketch();
        let a = cw_geom::Arc3D::create_proper(
            Point3::new(1.5e308, 0.0, 0.0),
            Vector3::Z,
            Vector3::X,
            1.0,
            0.0,
            1.0,
        )
        .unwrap();
        let arc = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(a), Vec::new());
        let before = s.entity_count();
        let constraints = s.constraints().len();
        let err = s
            .mirror(
                &[MirrorInput::Entity(arc)],
                Some(MirrorLineArg::Projected {
                    point: Point3::new(-1.5e308, 0.0, 0.0),
                    direction: Vector3::Y,
                }),
            )
            .unwrap_err();
        assert_eq!(err, SketchError::MirrorInput("degenerate_mirror"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before + 1);
        match s.entities.last() {
            Some(SketchEntity::Curve(c)) => {
                assert_eq!(c.kind, CurveKind::Line);
                assert!(c.point_refs.is_empty());
            }
            other => panic!("not the axis line: {other:?}"),
        }
        assert_eq!(s.constraints().len(), constraints);
    }

    /// Symmetry is not supported off the sketch plane: an off-plane point is mirrored but
    /// gets no symmetry constraint, and the call succeeds.
    #[test]
    fn off_plane_mirrors_get_no_symmetry() {
        let mut s = sketch();
        let axis = s
            .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
            .unwrap();
        let low = s.add_raw_point(Point3::new(1.0, 0.0, 0.0));
        let high = s.add_raw_point(Point3::new(2.0, 0.0, 1.0));
        let out = s
            .mirror(
                &[MirrorInput::Entity(low), MirrorInput::Entity(high)],
                Some(MirrorLineArg::Line(axis)),
            )
            .unwrap();
        assert_eq!(out.len(), 2);
        match s.entity_by_id(out[1]) {
            Some(SketchEntity::Point(p)) => assert_eq!(p.point, Point3::new(-2.0, 0.0, 1.0)),
            other => panic!("not a point: {other:?}"),
        }
        let symmetric: Vec<(EntityId, EntityId)> = s
            .constraints()
            .iter()
            .filter_map(|c| match c {
                GeometricConstraint::Symmetry { first, second, .. } => Some((*first, *second)),
                _ => None,
            })
            .collect();
        assert_eq!(symmetric, vec![(low, out[0])]);
    }

    #[test]
    fn mirror_copies_fresh_flags_and_symmetry_constraints() {
        let mut s = sketch();
        // A reference line: the mirror copy must NOT inherit reference status.
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        // Mark it as fixed reference geometry through the crate-internal path.
        let idx = s.entity_index(a).unwrap();
        if let SketchEntity::Curve(c) = &mut s.entities[idx] {
            c.is_reference = true;
            c.is_fixed = true;
        }
        let axis = s
            .add_line_by_two_points(Some(raw(-5.0, 0.0)), Some(raw(5.0, 0.0)))
            .unwrap();
        let out = s
            .mirror(&[MirrorInput::Entity(a)], Some(MirrorLineArg::Line(axis)))
            .unwrap();
        // The mirror plus its two auxiliary endpoint points.
        assert_eq!(out.len(), 3);
        match s.entity_by_id(out[0]).unwrap() {
            SketchEntity::Curve(c) => {
                assert!(!c.is_reference());
                assert!(!c.is_fixed());
                assert!(c.is_visible());
            }
            _ => panic!(),
        }
        assert!(matches!(
            s.entity_by_id(out[1]).unwrap(),
            SketchEntity::Point(_)
        ));
        assert!(matches!(
            s.entity_by_id(out[2]).unwrap(),
            SketchEntity::Point(_)
        ));
        // A line is held symmetric through its end points: one constraint per end point
        // pair about the axis, none on the curves.
        let ends = point_refs_of(&s, a);
        let symmetry: Vec<GeometricConstraint> = s
            .constraints()
            .iter()
            .filter(|c| matches!(c, GeometricConstraint::Symmetry { .. }))
            .cloned()
            .collect();
        assert_eq!(
            symmetry,
            vec![
                GeometricConstraint::Symmetry {
                    first: ends[0],
                    second: out[1],
                    line: axis
                },
                GeometricConstraint::Symmetry {
                    first: ends[1],
                    second: out[2],
                    line: axis
                },
            ]
        );
    }

    #[test]
    fn mirror_return_order_mirrors_then_auxiliary_points() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let pt = s.add_raw_point(Point3::new(2.0, 3.0, 0.0));
        let axis = s
            .add_line_by_two_points(Some(raw(-5.0, 0.0)), Some(raw(5.0, 0.0)))
            .unwrap();
        let out = s
            .mirror(
                &[MirrorInput::Entity(line), MirrorInput::Entity(pt)],
                Some(MirrorLineArg::Line(axis)),
            )
            .unwrap();
        // Direct mirrors first, in input order: line mirror, point mirror; then the
        // auxiliary points (the line's endpoints).
        assert_eq!(out.len(), 4);
        assert!(matches!(
            s.entity_by_id(out[0]).unwrap(),
            SketchEntity::Curve(_)
        ));
        assert!(matches!(
            s.entity_by_id(out[1]).unwrap(),
            SketchEntity::Point(_)
        ));
        assert!(
            out[2..]
                .iter()
                .all(|id| matches!(s.entity_by_id(*id).unwrap(), SketchEntity::Point(_)))
        );
    }

    #[test]
    fn mirror_text_entry_rejected_arc_mirrored() {
        let mut s = sketch();
        // Text is rejected (covered in the check-order test); arcs mirror through the
        // reflected frame.
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(Point3::new(0.0, 1.0, 0.0))),
                Some(raw(1.0, 1.0)),
                1.0,
            )
            .unwrap();
        let axis = s
            .add_line_by_two_points(Some(raw(-5.0, 0.0)), Some(raw(5.0, 0.0)))
            .unwrap();
        let out = s
            .mirror(&[MirrorInput::Entity(arc)], Some(MirrorLineArg::Line(axis)))
            .unwrap();
        match s.entity_by_id(out[0]).unwrap() {
            SketchEntity::Curve(cv) => match &cv.curve {
                CurveGeometry::Arc(a) => {
                    // Mirrored about the x-axis: the centre moved to z-side y = −1.
                    assert!((a.center().y + 1.0).abs() < 1e-12);
                }
                _ => panic!(),
            },
            _ => panic!(),
        }
    }

    #[test]
    fn mirror_projected_axis_line_added_but_not_returned() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let before = s.entity_count();
        let out = s
            .mirror(
                &[MirrorInput::Entity(a)],
                Some(MirrorLineArg::Projected {
                    point: Point3::ORIGIN,
                    direction: Vector3::X,
                }),
            )
            .unwrap();
        // The fresh axis line is added to the sketch but not returned: the result is the
        // mirror plus its two auxiliary endpoint points.
        assert_eq!(out.len(), 3);
        // Entities added: axis line + mirrored line + its two aux points.
        assert_eq!(s.entity_count(), before + 4);
        // The axis line is a line curve in the sketch.
        assert!(s.iter().any(|e| matches!(
            e,
            SketchEntity::Curve(c) if matches!(c.kind(), CurveKind::Line)
        )));
    }

    fn spline_with(s: &mut Sketch, control_points: Vec<Point3>) -> EntityId {
        let n = control_points.len();
        let degree = (n - 1).min(3);
        let mut knots = vec![0.0; degree + 1];
        knots.extend((1..n - degree).map(|i| i as f64));
        knots.extend(vec![(n - degree) as f64; degree + 1]);
        s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: degree as u32,
                control_points,
                knots,
            },
            Vec::new(),
        )
    }

    #[test]
    fn mirroring_a_spline_adds_its_two_end_points() {
        let mut s = sketch();
        let spline = spline_with(
            &mut s,
            vec![
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(2.0, 1.0, 0.0),
                Point3::new(3.0, 0.0, 0.0),
            ],
        );
        let axis = s
            .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
            .unwrap();
        let before = s.entity_count();
        let out = s
            .mirror(
                &[MirrorInput::Entity(spline)],
                Some(MirrorLineArg::Line(axis)),
            )
            .unwrap();
        // The spline, then its mirrored start and end.
        assert_eq!(out.len(), 3);
        assert_eq!(s.entity_count(), before + 3);
        let mirrored = curve_of(&s, out[0]);
        let CurveGeometry::ControlPointSpline { control_points, .. } = mirrored.geometry() else {
            panic!("not a control-point spline");
        };
        assert_eq!(control_points[0], Point3::new(-1.0, 0.0, 0.0));
        assert_eq!(control_points[1], Point3::new(-2.0, 1.0, 0.0));
        assert_eq!(control_points[2], Point3::new(-3.0, 0.0, 0.0));
        assert_eq!(point_at(&s, out[1]), Point3::new(-1.0, 0.0, 0.0));
        assert_eq!(point_at(&s, out[2]), Point3::new(-3.0, 0.0, 0.0));
        assert_eq!(mirrored.point_refs(), &[out[1], out[2]]);
    }

    #[test]
    fn mirroring_a_spline_with_its_frame_shown_rebuilds_the_frame() {
        let mut s = sketch();
        let spline = spline_with(
            &mut s,
            vec![
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(2.0, 1.0, 0.0),
                Point3::new(3.0, -1.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
            ],
        );
        s.set_control_frame_displayed(spline, true).unwrap();
        assert!(curve_of(&s, spline).is_control_frame_displayed());
        let axis = s
            .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
            .unwrap();
        assert_eq!(
            s.set_control_frame_displayed(axis, true).unwrap_err(),
            SketchError::InvalidArgument("sketchCurve")
        );
        let out = s
            .mirror(
                &[MirrorInput::Entity(spline)],
                Some(MirrorLineArg::Line(axis)),
            )
            .unwrap();
        // [spline', start', end', F1, E0, F2, E1, E2].
        assert_eq!(out.len(), 8);
        let (start, end, f1, f2) = (out[1], out[2], out[3], out[5]);
        assert_eq!(point_at(&s, f1), Point3::new(-2.0, 1.0, 0.0));
        assert_eq!(point_at(&s, f2), Point3::new(-3.0, -1.0, 0.0));
        for (line, (a, b)) in
            [out[4], out[6], out[7]]
                .into_iter()
                .zip([(start, f1), (f1, f2), (f2, end)])
        {
            let frame = curve_of(&s, line);
            assert_eq!(frame.kind(), CurveKind::Line);
            assert!(frame.is_construction());
            assert_eq!(frame.point_refs(), &[a, b]);
            assert_eq!(curve_line(&s, line).start(), point_at(&s, a));
            assert_eq!(curve_line(&s, line).end(), point_at(&s, b));
        }
    }

    #[test]
    fn split_line_shortens_original_and_returns_both() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let parts = s.split(line, Point3::new(2.0, 0.0, 0.0), true).unwrap();
        assert_eq!(parts.len(), 2);
        assert!(parts.contains(&line));
        // The original now ends at the split.
        let original = curve_line(&s, line);
        assert!((original.end().x - 2.0).abs() < 1e-12);
        // A line split adds no constraint (verified): the pieces are only trimmed.
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn split_at_endpoint_or_off_curve_is_no_op() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let before = s.entity_count();
        // At an end, off the curve, or at the origin (read as unset): nothing is split and
        // the result is the original alone.
        for p in [
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(2.0, 5.0, 0.0),
            Point3::new(2.0, 2e-6, 0.0),
            Point3::ORIGIN,
        ] {
            assert_eq!(s.split(line, p, true).unwrap(), vec![line]);
        }
        assert_eq!(s.entity_count(), before);
        // Within 1e-6 of the line still splits.
        assert_eq!(
            s.split(line, Point3::new(2.0, 9e-7, 0.0), true)
                .unwrap()
                .len(),
            2
        );
        // Unknown id / non-curve: rejected.
        assert!(s.split(9999, Point3::ORIGIN, true).is_err());
    }

    #[test]
    fn split_closed_curve_is_no_op() {
        let mut s = sketch();
        let circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(Point3::ORIGIN)), 1.0)
            .unwrap();
        assert!(
            s.split(circle, Point3::new(1.0, 0.0, 0.0), true)
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn arc_split_requires_positional_ownership() {
        let mut s = sketch();
        // A quarter of the unit circle: start (1,0), CCW π/2.
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                std::f64::consts::FRAC_PI_2,
            )
            .unwrap();
        let before = s.entity_count();
        let k = std::f64::consts::FRAC_1_SQRT_2;
        // Points inside the arc's angular range but off the evaluated arc split nothing.
        for p in [
            Point3::new(2.0, 2.0, 5.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(k, k, 5.0),
        ] {
            assert_eq!(s.split(arc, p, true).unwrap(), vec![arc]);
        }
        assert_eq!(s.entity_count(), before);
        assert!(s.constraints().is_empty());
        // A pick on the arc splits it at a new junction point; the tie goes to split→end,
        // which becomes the new arc with its own centre point and a concentric constraint.
        let old_refs = point_refs_of(&s, arc);
        assert_eq!(old_refs.len(), 3);
        let parts = s.split(arc, Point3::new(k, k, 0.0), true).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0], arc);
        let kept = point_refs_of(&s, parts[0]);
        let new = point_refs_of(&s, parts[1]);
        assert_eq!(kept[..2], old_refs[..2]);
        assert_eq!(kept[2], new[1]); // the shared junction
        assert_ne!(new[0], old_refs[0]); // a fresh centre point
        assert_eq!(new[2], old_refs[2]);
        assert_eq!(s.entity_count(), before + 3); // junction, centre, new arc
        let first = curve_arc(&s, parts[0]);
        let second = curve_arc(&s, parts[1]);
        assert!((first.sweep() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!((second.sweep() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!(second.start_point().is_equal_to(Point3::new(k, k, 0.0)));
        assert!(second.end_point().is_equal_to(Point3::new(0.0, 1.0, 0.0)));
        assert_eq!(
            s.constraints(),
            &[GeometricConstraint::Concentric {
                first: arc,
                second: parts[1]
            }]
        );
        assert_point_refs_resolve(&s, &parts);
    }

    #[test]
    fn a_swept_arc_wraps_its_sweep_and_always_makes_its_centre_point() {
        let mut s = sketch();
        let centre = s.add_raw_point(Point3::ORIGIN);
        let handle = PointArg::Handle(SketchPointHandle::new(s.id(), centre, Point3::ORIGIN));
        let tau = std::f64::consts::TAU;
        let arc = s
            .add_arc_by_center_start_sweep(Some(handle), Some(raw(1.0, 0.0)), tau + 0.5)
            .expect("wrapped");
        assert!((curve_arc(&s, arc).sweep() - 0.5).abs() < 1e-12);
        assert_ne!(point_refs_of(&s, arc)[0], centre);
        let back = s
            .add_arc_by_center_start_sweep(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)), -(tau + 0.5))
            .expect("reversed");
        assert!((curve_arc(&s, back).sweep() - 0.5).abs() < 1e-12);
        assert!(
            curve_arc(&s, back)
                .end_point()
                .distance_to(Point3::new(1.0, 0.0, 0.0))
                < 1e-12
        );
        // A raised start: the arc lies in the centre's plane with the full distance as its
        // radius, and the computed end keeps the start's height.
        let raised = s
            .add_arc_by_center_start_sweep(
                Some(raw(0.0, 0.0)),
                Some(PointArg::Raw(Point3::new(3.0, 0.0, 4.0))),
                std::f64::consts::FRAC_PI_2,
            )
            .expect("raised start");
        let a = curve_arc(&s, raised);
        assert!((a.radius() - 5.0).abs() < 1e-12);
        assert!(a.center().z.abs() < 1e-12);
        let end = point_refs_of(&s, raised)[2];
        assert!(point_at(&s, end).distance_to(Point3::new(0.0, 3.0, 4.0)) < 1e-12);
        // The start on the centre's axis, and a sweep that wraps to nothing: code 3.
        for (start, sweep) in [
            (Point3::new(0.0, 0.0, 2.0), 1.0),
            (Point3::new(1.0, 0.0, 0.0), 0.0),
        ] {
            let err = s
                .add_arc_by_center_start_sweep(
                    Some(raw(0.0, 0.0)),
                    Some(PointArg::Raw(start)),
                    sweep,
                )
                .unwrap_err();
            assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn centre_start_end_points_within_the_kernel_resolution_coincide() {
        let mut s = sketch();
        let err = s
            .add_arc_by_center_start_end(
                Some(raw(0.0, 0.0)),
                Some(raw(1.0, 0.0)),
                Some(raw(1.0, 5e-7)),
                None,
            )
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("arc_points"));
        // Points clear of each other build the arc.
        s.add_arc_by_center_start_end(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            Some(raw(0.0, 1.0)),
            None,
        )
        .expect("arc");
    }

    #[test]
    fn arc_split_full_turn_is_a_no_op() {
        let mut s = sketch();
        // A full-turn arc is geometrically closed (Arc3D accepts a 2π sweep).
        let full = Arc3D::create_proper(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            1.0,
            0.0,
            std::f64::consts::TAU,
        )
        .expect("full turn");
        let arc = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(full), Vec::new());
        assert!((curve_arc(&s, arc).sweep() - std::f64::consts::TAU).abs() < 1e-12);
        let before = s.entity_count();
        // A closed curve is not split (§7.2): empty collection, nothing changed.
        assert!(
            s.split(arc, Point3::new(0.0, 1.0, 0.0), true)
                .unwrap()
                .is_empty()
        );
        assert_eq!(s.entity_count(), before);
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn trim_middle_deletes_original_and_returns_two() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        // Another curve crossing the line at x = 3 and x = 7 bounds the middle segment.
        let c1 = s
            .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        let _c2 = s
            .add_line_by_two_points(Some(raw(7.0, -1.0)), Some(raw(7.0, 1.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(5.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 2);
        // Case (b): the original is deleted.
        assert!(s.entity_by_id(line).is_none());
        let c1_line = curve_line(&s, c1);
        assert!((c1_line.start().x - 3.0).abs() < 1e-12);
    }

    #[test]
    fn trim_start_portion_modifies_original() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let _cross = s
            .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0], line); // case (a): the original is modified and returned
        let kept = curve_line(&s, line);
        assert!((kept.start().x - 3.0).abs() < 1e-12);
        assert!((kept.end().x - 10.0).abs() < 1e-12);
    }

    #[test]
    fn trim_without_intersections_deletes_and_returns_empty() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(5.0, 0.0, 0.0), true).unwrap();
        assert!(out.is_empty()); // case (e)
        assert!(s.entity_by_id(line).is_none());
    }

    #[test]
    fn trim_circle_review_example_keeps_the_short_right_arc() {
        // Unit circle cut by x = 0.8: the cuts are at (0.8, ±0.6); the pick (0, 1) lies in
        // the removed interval, so the kept arc is the short right arc through (1, 0) —
        // not the full turn the same-side reuse produced.
        let mut s = sketch();
        let circle = s
            .add_circle_by_center_radius(Some(raw(0.0, 0.0)), 1.0)
            .unwrap();
        let cutter = s
            .add_line_by_two_points(Some(raw(0.8, -1.0)), Some(raw(0.8, 1.0)))
            .unwrap();
        let out = s.trim(circle, Point3::new(0.0, 1.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert!(s.entity_by_id(circle).is_none());
        let arc = curve_arc(&s, out[0]);
        // Both endpoints are the cut points on the cutter; the sweep is the short arc.
        assert!((arc.start_point().x - 0.8).abs() < 1e-9);
        assert!((arc.end_point().x - 0.8).abs() < 1e-9);
        assert!((arc.start_point().y.abs() - 0.6).abs() < 1e-9);
        assert!((arc.end_point().y.abs() - 0.6).abs() < 1e-9);
        assert!((arc.sweep() - 2.0 * 0.6435011087932844).abs() < 1e-9);
        assert!(arc.sweep() < std::f64::consts::PI);
        // Two new boundary points, the arc's ends, each tied to the cutter.
        let mut tied = points_tied_to(&s, cutter);
        tied.sort_unstable();
        let mut ends = point_refs_of(&s, out[0])[1..].to_vec();
        ends.sort_unstable();
        assert_eq!(tied, ends);
        assert_constraints_resolve(&s);
    }

    #[test]
    fn trim_circle_fixture_keeps_the_left_semicircle() {
        // §22.6: circle r = 2 cut by the y-axis line; the pick (2, 0) removes the right
        // half, keeping the left semicircle from (0, 2) CCW through (−2, 0) to (0, −2).
        let mut s = sketch();
        let circle = s
            .add_circle_by_center_radius(Some(raw(0.0, 0.0)), 2.0)
            .unwrap();
        let cutter = s
            .add_line_by_two_points(Some(raw(0.0, -4.0)), Some(raw(0.0, 4.0)))
            .unwrap();
        let out = s.trim(circle, Point3::new(2.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert!(s.entity_by_id(circle).is_none());
        let arc = curve_arc(&s, out[0]);
        assert!((arc.sweep() - std::f64::consts::PI).abs() < 1e-9);
        assert!(arc.start_point().x.abs() < 1e-9);
        assert!((arc.start_point().y - 2.0).abs() < 1e-9);
        assert!(arc.end_point().x.abs() < 1e-9);
        assert!((arc.end_point().y + 2.0).abs() < 1e-9);
        // The fixture's two coincidences, one per new end point, both with the cutter.
        assert_eq!(points_tied_to(&s, cutter).len(), 2);
        assert_constraints_resolve(&s);
        // The kept arc still uses the circle's centre point, plus its two end points.
        let refs = point_refs_of(&s, out[0]);
        assert_eq!(refs.len(), 3);
        assert!(
            matches!(s.entity_by_id(refs[0]), Some(SketchEntity::Point(p)) if p.point == Point3::ORIGIN)
        );
    }

    #[test]
    fn trim_circle_by_a_tangent_is_degenerate() {
        // A tangent line touches the circle once: fewer than two distinct boundaries —
        // a single crossing deletes the whole circle and returns empty.
        let mut s = sketch();
        let circle = s
            .add_circle_by_center_radius(Some(raw(0.0, 0.0)), 1.0)
            .unwrap();
        let _tangent = s
            .add_line_by_two_points(Some(raw(1.0, -1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let out = s.trim(circle, Point3::new(0.5, 0.5, 0.0), true).unwrap();
        assert!(out.is_empty());
        assert!(s.entity_by_id(circle).is_none());
    }

    #[test]
    fn trim_line_crossing_in_projection_at_different_z_is_not_an_intersection() {
        // The cutter crosses the target in the XY projection but 5 units above it: the
        // closest points do not coincide, so there is no intersection and no trim.
        let mut s = sketch();
        let target = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .unwrap();
        let cutter = s
            .add_line_by_two_points(
                Some(PointArg::Raw(Point3::new(1.0, -1.0, 5.0))),
                Some(PointArg::Raw(Point3::new(1.0, 1.0, 5.0))),
            )
            .unwrap();
        let out = s.trim(target, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert!(out.is_empty());
        assert!(s.entity_by_id(target).is_none());
        assert!(s.entity_by_id(cutter).is_some());
    }

    #[test]
    fn trim_circle_by_a_line_off_its_plane_is_not_a_cut() {
        // The line pierces the circle's sphere above the plane (z = 0.5): the sphere
        // roots are not circle intersections, so nothing cuts the circle.
        let mut s = sketch();
        let circle = s
            .add_circle_by_center_radius(Some(raw(0.0, 0.0)), 1.0)
            .unwrap();
        let cutter = s
            .add_line_by_two_points(
                Some(PointArg::Raw(Point3::new(-2.0, 0.0, 0.5))),
                Some(PointArg::Raw(Point3::new(2.0, 0.0, 0.5))),
            )
            .unwrap();
        let out = s.trim(circle, Point3::new(0.5, 0.5, 0.0), true).unwrap();
        assert!(out.is_empty());
        assert!(s.entity_by_id(circle).is_none());
        assert!(s.entity_by_id(cutter).is_some());
    }

    #[test]
    fn non_finite_pick_is_rejected_without_edits() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let count = s.entity_count();
        // A NaN pick would poison the parameter comparison; an infinite one drives the
        // boundary search into its fallbacks. Both are rejected before any edit.
        let err = s
            .split(line, Point3::new(f64::NAN, 0.0, 0.0), true)
            .unwrap_err();
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        let err = s
            .trim(line, Point3::new(0.0, f64::INFINITY, 0.0), true)
            .unwrap_err();
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), count);
        assert!(s.entity_by_id(line).is_some());
    }

    #[test]
    fn split_updates_point_refs_and_leaves_no_dangling_references() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let before = point_refs_of(&s, line);
        assert_eq!(before.len(), 2);
        let parts = s.split(line, Point3::new(2.0, 0.0, 0.0), true).unwrap();
        // The original keeps its start; the new piece keeps the end; both share the new
        // junction point. A line split adds no constraint.
        let kept = point_refs_of(&s, parts[0]);
        let new = point_refs_of(&s, parts[1]);
        assert_eq!(kept[0], before[0]);
        assert_eq!(new[1], before[1]);
        assert_eq!(kept[1], new[0]);
        assert!(!before.contains(&kept[1]));
        assert!(s.constraints().is_empty());
        assert_point_refs_resolve(&s, &parts);
        assert_constraints_resolve(&s);
    }

    #[test]
    fn split_line_takes_the_nearer_end_and_reuses_a_point_at_the_split() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .unwrap();
        // Nearer the start: the original keeps split→end, the new line is start→split.
        let parts = s.split(line, Point3::new(0.5, 0.0, 0.0), false).unwrap();
        assert_eq!(parts[0], line);
        let kept = curve_line(&s, line);
        let new = curve_line(&s, parts[1]);
        assert!(kept.start().is_equal_to(Point3::new(0.5, 0.0, 0.0)));
        assert!(kept.end().is_equal_to(Point3::new(2.0, 0.0, 0.0)));
        assert!(new.start().is_equal_to(Point3::new(0.0, 0.0, 0.0)));
        assert!(new.end().is_equal_to(Point3::new(0.5, 0.0, 0.0)));
        // An existing point at the split is reused, and its coincident with the line goes.
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .unwrap();
        let p = s.add_raw_point(Point3::new(1.0, 0.0, 0.0));
        s.constraints.push(GeometricConstraint::Coincident {
            first: p,
            second: line,
        });
        s.constraints.push(GeometricConstraint::Horizontal { line });
        s.set_construction_state(&[line], SketchCurveConstructionState::Construction)
            .unwrap();
        let count = s.entity_count();
        let parts = s.split(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert_eq!(s.entity_count(), count + 1); // only the new line
        assert_eq!(point_refs_of(&s, parts[0])[1], p);
        assert_eq!(point_refs_of(&s, parts[1])[0], p);
        // The new line copies the line style and carries the orientation constraint.
        assert!(curve_of(&s, parts[1]).is_construction());
        assert_eq!(
            s.constraints(),
            &[
                GeometricConstraint::Horizontal { line },
                GeometricConstraint::Horizontal { line: parts[1] },
            ]
        );
    }

    /// The line L (0,0)→(4,0) split at (3,0): L becomes (0,0)→(3,0) and the new piece N
    /// (3,0)→(4,0).
    fn split_l(s: &mut Sketch) -> EntityId {
        s.add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap()
    }

    #[test]
    fn a_split_line_hands_its_relations_to_the_new_piece() {
        use crate::dimensions::{DimensionKind, DimensionOrientations};
        let mut s = sketch();
        let l = split_l(&mut s);
        let m = s
            .add_line_by_two_points(Some(raw(0.0, 2.0)), Some(raw(4.0, 2.0)))
            .unwrap();
        let q = s.add_raw_point(Point3::new(2.0, 0.0, 0.0));
        s.constraints
            .push(GeometricConstraint::Horizontal { line: l });
        s.constraints.push(GeometricConstraint::Coincident {
            first: q,
            second: l,
        });
        s.constraints.push(GeometricConstraint::Equal {
            first: l,
            second: m,
        });
        if let Some(i) = s.entity_index(l)
            && let SketchEntity::Curve(c) = &mut s.entities[i]
        {
            c.is_fixed = true;
        }
        let ends = point_refs_of(&s, l);
        s.add_distance_dimension(
            ends[0],
            ends[1],
            DimensionOrientations::Aligned,
            Point3::new(2.0, -1.0, 0.0),
            false,
        )
        .unwrap();
        s.add_offset_dimension(l, m, Point3::new(1.0, 1.0, 0.0), true)
            .unwrap();
        s.add_angular_dimension(l, m, Point3::new(1.0, 1.0, 0.0), false)
            .unwrap();
        let parts = s.split(l, Point3::new(3.0, 0.0, 0.0), true).unwrap();
        let n = parts[1];
        assert_eq!(parts[0], l);
        assert!(
            curve_line(&s, l)
                .end()
                .is_equal_to(Point3::new(3.0, 0.0, 0.0))
        );
        assert!(
            curve_line(&s, n)
                .end()
                .is_equal_to(Point3::new(4.0, 0.0, 0.0))
        );
        // Horizontal on both, the point-on-line coincidence on both, no equal, no
        // relation between the pieces.
        let c = s.constraints();
        assert!(c.contains(&GeometricConstraint::Horizontal { line: l }));
        assert!(c.contains(&GeometricConstraint::Horizontal { line: n }));
        assert!(c.contains(&GeometricConstraint::Coincident {
            first: q,
            second: l
        }));
        assert!(c.contains(&GeometricConstraint::Coincident {
            first: q,
            second: n
        }));
        assert!(
            !c.iter()
                .any(|c| matches!(c, GeometricConstraint::Equal { .. }))
        );
        assert!(
            !c.iter()
                .any(|c| matches!(c, GeometricConstraint::Collinear { .. }))
        );
        // Fixed carries over; M did not move.
        assert!(curve_of(&s, n).is_fixed());
        assert!(
            curve_line(&s, m)
                .start()
                .is_equal_to(Point3::new(0.0, 2.0, 0.0))
        );
        // The point-to-point dimension still spans the original ends: 4.
        let linear: Vec<f64> = s
            .dimensions()
            .iter()
            .filter(|d| matches!(d.kind, DimensionKind::Linear { .. }))
            .map(|d| d.value)
            .collect();
        assert_eq!(linear, vec![4.0]);
        // The offset and angular dimensions are copied onto the new piece.
        let offsets = s
            .dimensions()
            .iter()
            .filter(|d| matches!(d.kind, DimensionKind::Offset { line, .. } if line == n))
            .count();
        let angles = s
            .dimensions()
            .iter()
            .filter(|d| matches!(d.kind, DimensionKind::Angular { line_one, .. } if line_one == n))
            .count();
        assert_eq!((offsets, angles), (1, 1));
        assert_eq!(s.dimensions().len(), 5);
    }

    #[test]
    fn a_split_line_turns_its_midpoint_into_a_point_on_line() {
        let mut s = sketch();
        let l = split_l(&mut s);
        let p = s.add_raw_point(Point3::new(2.0, 0.0, 0.0));
        s.constraints
            .push(GeometricConstraint::MidPoint { line: l, point: p });
        let parts = s.split(l, Point3::new(3.0, 0.0, 0.0), false).unwrap();
        let n = parts[1];
        let c = s.constraints();
        assert!(c.contains(&GeometricConstraint::Coincident {
            first: p,
            second: l
        }));
        assert!(!c.contains(&GeometricConstraint::MidPoint { line: l, point: p }));
        // The midpoint on the new piece holds: the point slid along the line to (3.5, 0).
        assert!(c.contains(&GeometricConstraint::MidPoint { line: n, point: p }));
        assert!(point_at(&s, p).is_equal_to(Point3::new(3.5, 0.0, 0.0)));
    }

    #[test]
    fn a_reused_junction_loses_its_relations_with_the_split_line() {
        let mut s = sketch();
        let l = split_l(&mut s);
        let r = s.add_raw_point(Point3::new(3.0, 0.0, 0.0));
        s.constraints.push(GeometricConstraint::Coincident {
            first: r,
            second: l,
        });
        let count = s.entity_count();
        let parts = s.split(l, Point3::new(3.0, 0.0, 0.0), true).unwrap();
        assert_eq!(s.entity_count(), count + 1);
        assert_eq!(point_refs_of(&s, parts[0])[1], r);
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn trim_start_portion_keeps_the_end_reference() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let before = point_refs_of(&s, line);
        let cross = s
            .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out, vec![line]);
        // The start moved to a new boundary point tied to the cutter; the end is kept.
        let refs = point_refs_of(&s, line);
        assert_eq!(refs[1], before[1]);
        assert!(!before.contains(&refs[0]));
        assert_eq!(points_tied_to(&s, cross), vec![refs[0]]);
        // Without createConstraints the point is made but not tied.
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        s.add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        s.trim(line, Point3::new(1.0, 0.0, 0.0), false).unwrap();
        assert!(s.constraints().is_empty());
        // A pick on the crossing names no segment: code 3 and nothing changes.
        let count = s.entity_count();
        s.add_line_by_two_points(Some(raw(6.0, -1.0)), Some(raw(6.0, 1.0)))
            .unwrap();
        let err = s.trim(line, Point3::new(6.0, 0.0, 0.0), true).unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("trim_not_available"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), count + 3);
        assert_point_refs_resolve(&s, &out);
        assert_constraints_resolve(&s);
    }

    #[test]
    fn trim_middle_ties_the_pieces_collinear() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let before = point_refs_of(&s, line);
        let c1 = s
            .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        let c2 = s
            .add_line_by_two_points(Some(raw(7.0, -1.0)), Some(raw(7.0, 1.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(5.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 2);
        // Each piece keeps the point for its kept end and ends on a new boundary point.
        let left = point_refs_of(&s, out[0]);
        let right = point_refs_of(&s, out[1]);
        assert_eq!(left[0], before[0]);
        assert_eq!(right[1], before[1]);
        // The middle cut ties the pieces with a collinear constraint and each new
        // boundary point to its cutter.
        assert!(s.constraints().iter().any(|c| matches!(
            c,
            GeometricConstraint::Collinear { first, second }
                if *first == out[0] && *second == out[1]
        )));
        assert_eq!(points_tied_to(&s, c1), vec![left[1]]);
        assert_eq!(points_tied_to(&s, c2), vec![right[0]]);
        assert_point_refs_resolve(&s, &out);
        assert_constraints_resolve(&s);
    }

    #[test]
    fn delete_entity_drops_constraints_and_point_refs() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
            .unwrap();
        let circle = s
            .add_circle_by_center_radius(Some(raw(5.0, 0.0)), 1.0)
            .unwrap();
        s.constraints.push(GeometricConstraint::Coincident {
            first: line,
            second: circle,
        });
        let line_refs = point_refs_of(&s, line);
        // Deleting a point strips the reference from the curves that had it.
        assert!(s.delete_entity(line_refs[0]));
        assert_eq!(point_refs_of(&s, line), vec![line_refs[1]]);
        // Deleting the line drops the constraint that referenced it; a second delete
        // finds no such entity.
        assert!(s.delete_entity(line));
        assert!(!s.delete_entity(line));
        assert!(s.constraints().is_empty());
        assert!(s.entity_by_id(circle).is_some());
    }

    #[test]
    fn curves_collection_excludes_points_and_text() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
            .unwrap();
        let _circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(Point3::ORIGIN)), 1.0)
            .unwrap();
        // Entities: origin point, the line's two fresh points, the line, the circle's centre
        // point, the circle → curves view has 2 entries at indices 0..1 while the line's
        // entity index is 3.
        assert_eq!(s.curves().count(), 2);
        let entity_index = s.entity_index(line).unwrap();
        assert_eq!(entity_index, 3);
        assert_eq!(
            s.curves().item(0).unwrap().id(),
            s.curves().entity_id(0).unwrap()
        );
        assert_eq!(s.curves().item(1).unwrap().kind(), CurveKind::Circle);
        assert!(matches!(s.curves().item(2), Err(SketchError::BadIndex)));
    }

    #[test]
    fn entity_ids_are_stable_across_deletion() {
        let mut s = sketch();
        let a = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
            .unwrap();
        let b = s
            .add_line_by_two_points(Some(raw(2.0, 0.0)), Some(raw(3.0, 0.0)))
            .unwrap();
        assert!(s.delete_entity(a));
        // b keeps its id; the collection index shifts. Entities before b after deleting a:
        // origin, a's two points, b's two points — b sits at index 5.
        assert!(s.entity_by_id(b).is_some());
        assert_eq!(s.entity_index(b).unwrap(), 5);
        assert!(!s.delete_entity(9999));
    }

    /// A fitted spline splits into two new fitted splines through the fit points on each
    /// side plus the split point; the original is removed (its id stays in the result's
    /// first slot) and the junction point is shared. A split on a fit point changes nothing.
    #[test]
    fn split_fitted_spline_replaces_it_by_two_pieces() {
        let mut s = sketch();
        let fit = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
        ];
        let args: Vec<crate::creators::SplinePointArg<'_>> = fit
            .iter()
            .map(|p| crate::creators::SplinePointArg::Raw(*p))
            .collect();
        let spline = s.add_fitted_spline(&args).unwrap();
        let before = s.entity_count();
        assert_eq!(
            s.split(spline, Point3::new(2.0, 0.0, 0.0), true).unwrap(),
            vec![spline]
        );
        assert_eq!(s.entity_count(), before);
        // A point on the interpolant between the second and third fit points.
        let curve = crate::spline_fit::fitted_curve(&fit).unwrap();
        let u = crate::spline_fit::fit_parameters(&fit).unwrap();
        let t = (u[1] + u[2]) / 2.0;
        let d = curve.eval_at(t, 0)[0];
        let split = Point3::new(d[0], d[1], d[2]);
        let out = s.split(spline, split, true).unwrap();
        assert_eq!(out.len(), 3);
        assert_eq!(out[0], spline);
        assert!(s.entity_by_id(spline).is_none());
        let fit_of = |s: &Sketch, id| match curve_geometry(s, id) {
            CurveGeometry::FittedSpline { fit_points, .. } => fit_points,
            other => panic!("expected a fitted spline, got {other:?}"),
        };
        let first = fit_of(&s, out[1]);
        let second = fit_of(&s, out[2]);
        assert_eq!(first.len(), 3);
        assert_eq!(second.len(), 3);
        assert!(first[0].is_equal_to(fit[0]) && first[1].is_equal_to(fit[1]));
        assert!(first[2].distance_to(split) < 1e-9);
        assert!(second[0].distance_to(split) < 1e-9);
        assert!(second[1].is_equal_to(fit[2]) && second[2].is_equal_to(fit[3]));
        let junction = point_refs_of(&s, out[1])[2];
        assert_eq!(point_refs_of(&s, out[2])[0], junction);
        assert_eq!(s.entity_count(), before + 2); // junction point and two pieces, less one
        assert_point_refs_resolve(&s, &out[1..]);
    }

    #[test]
    fn split_fitted_spline_pieces_are_exact_parts_with_split_point_tangents() {
        // (0,0), (2,1), (4,0) split at parameter 0.25, the point (1, 0.736093).
        let mut s = sketch();
        let fit = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        ];
        let args: Vec<crate::creators::SplinePointArg<'_>> = fit
            .iter()
            .map(|p| crate::creators::SplinePointArg::Raw(*p))
            .collect();
        let spline = s.add_fitted_spline(&args).unwrap();
        let curve = crate::spline_fit::fitted_curve(&fit).unwrap();
        let on = |c: &NurbsCurve3, t: f64| {
            let d = c.eval_at(t, 0)[0];
            Point3::new(d[0], d[1], d[2])
        };
        let split = on(&curve, 0.25);
        assert!(split.distance_to(Point3::new(1.0, 0.736_093, 0.0)) < 1e-5);
        let out = s.split(spline, split, true).unwrap();
        assert_eq!(out.len(), 3);
        let piece = |id| match curve_geometry(&s, id) {
            CurveGeometry::FittedSpline {
                fit_points,
                conditions,
                curve,
                ..
            } => (fit_points, conditions, curve.expect("stored part")),
            other => panic!("expected a fitted spline, got {other:?}"),
        };
        let (head_fit, head_conditions, head) = piece(out[1]);
        let (tail_fit, tail_conditions, tail) = piece(out[2]);
        assert_eq!(head_fit.len(), 2);
        assert_eq!(tail_fit.len(), 3);
        for i in 0..=10 {
            let t = f64::from(i) / 10.0;
            assert!(on(&head, t).distance_to(on(&curve, 0.25 * t)) < 1e-9);
            assert!(on(&tail, t).distance_to(on(&curve, 0.25 + 0.75 * t)) < 1e-9);
        }
        // One tangent condition each, at the split point: the handles a piece would show
        // (half-lengths (0.099371, 0.051132) and (0.302209, 0.155504) at handle scales
        // 0.124171 and 0.316228).
        assert_eq!(head_conditions.len(), 1);
        assert_eq!(head_conditions[0].index, 1);
        let h = head_conditions[0].tangent * 0.124_171;
        assert!(
            (h - Vector3::new(0.099_371, 0.051_132, 0.0)).length() < 1e-5,
            "{h:?}"
        );
        assert_eq!(tail_conditions.len(), 1);
        assert_eq!(tail_conditions[0].index, 0);
        let h = tail_conditions[0].tangent * 0.316_228;
        assert!(
            (h - Vector3::new(0.302_209, 0.155_504, 0.0)).length() < 1e-5,
            "{h:?}"
        );
    }

    use cw_geom::{Ellipse3D, EllipticalArc3D};

    fn push_ellipse(s: &mut Sketch, centre: Point3) -> EntityId {
        let el = Ellipse3D::create_proper(centre, Vector3::Z, Vector3::X, 3.0, 2.0)
            .expect("valid ellipse");
        s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(el), Vec::new())
    }

    fn push_elliptical_arc(s: &mut Sketch, centre: Point3) -> EntityId {
        let ea = EllipticalArc3D::create_proper(
            centre,
            Vector3::Z,
            Vector3::X,
            3.0,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("valid elliptical arc");
        s.push_curve(
            CurveKind::EllipticalArc,
            CurveGeometry::EllipticalArc(ea),
            Vec::new(),
        )
    }

    /// The §22.1 conic: start A=(1,1), apex T=(2,3), end B=(5,1), ρ = 0.5.
    fn push_conic(s: &mut Sketch) -> EntityId {
        let pts = [
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 3.0, 0.0),
            Point3::new(5.0, 1.0, 0.0),
        ];
        s.push_curve(
            CurveKind::Conic,
            CurveGeometry::Conic {
                nurbs: Some(conic_nurbs(pts[0], pts[1], pts[2], 0.5).expect("valid conic")),
                rho: 0.5,
                control_points: pts.to_vec(),
            },
            Vec::new(),
        )
    }

    fn curve_of(s: &Sketch, id: EntityId) -> &SketchCurve {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => c,
            _ => panic!("not a curve"),
        }
    }

    fn y_axis() -> MirrorLineArg {
        MirrorLineArg::Projected {
            point: Point3::ORIGIN,
            direction: Vector3::Y,
        }
    }

    #[test]
    fn split_ellipse_is_a_no_op_and_elliptical_arc_splits_in_place() {
        let mut s = sketch();
        let ellipse = push_ellipse(&mut s, Point3::ORIGIN);
        let arc = push_elliptical_arc(&mut s, Point3::new(10.0, 0.0, 0.0));
        let before = s.entity_count();
        // A closed ellipse is not split.
        assert_eq!(
            s.split(ellipse, Point3::new(3.0, 0.0, 0.0), true).unwrap(),
            Vec::<EntityId>::new()
        );
        assert_eq!(s.entity_count(), before);
        // The quarter elliptical arc from (13, 0) to (10, 2), split at 45° of eccentric
        // angle: the tie-free nearer end decides which piece is new.
        let a = std::f64::consts::FRAC_PI_4;
        let on = Point3::new(10.0 + 3.0 * a.cos(), 2.0 * a.sin(), 0.0);
        let out = s.split(arc, on, true).unwrap();
        assert_eq!(out.len(), 2);
        assert_eq!(out[0], arc);
        let sweep = |id| match curve_geometry(&s, id) {
            CurveGeometry::EllipticalArc(e) => e.sweep(),
            other => panic!("expected an elliptical arc, got {other:?}"),
        };
        assert!((sweep(out[0]) + sweep(out[1]) - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        // The new piece has its own centre point at the same place; the pieces share the
        // junction, and createConstraints adds exactly one concentric constraint.
        let (old_refs, new_refs) = (point_refs_of(&s, out[0]), point_refs_of(&s, out[1]));
        assert_ne!(old_refs[0], new_refs[0]);
        assert!(point_at(&s, new_refs[0]).is_equal_to(Point3::new(10.0, 0.0, 0.0)));
        assert!(old_refs.iter().any(|r| new_refs.contains(r)));
        assert_eq!(
            s.constraints(),
            &[GeometricConstraint::Concentric {
                first: out[0],
                second: out[1]
            }]
        );
        let other = push_elliptical_arc(&mut s, Point3::new(30.0, 0.0, 0.0));
        let on = Point3::new(30.0 + 3.0 * a.cos(), 2.0 * a.sin(), 0.0);
        s.split(other, on, false).unwrap();
        assert_eq!(s.constraints().len(), 1);
    }

    #[test]
    fn a_split_conic_is_rebuilt_from_its_kept_end_through_the_same_apex() {
        let mut s = sketch();
        let conic = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                0.5,
            )
            .unwrap();
        let end_point = *point_refs_of(&s, conic).last().unwrap();
        let curves = s.curves().count();
        // Nearer the end: the end moves to (3, 0.75).
        let out = s.split(conic, Point3::new(3.0, 0.75, 0.0), true).unwrap();
        assert_eq!(out, vec![conic]);
        assert_eq!(s.curves().count(), curves);
        assert!(s.constraints().is_empty());
        let CurveGeometry::Conic {
            control_points,
            rho,
            nurbs: Some(nurbs),
        } = curve_geometry(&s, conic)
        else {
            panic!("built conic");
        };
        assert_eq!(rho, 0.5);
        assert_eq!(control_points[0], Point3::new(0.0, 0.0, 0.0));
        assert_eq!(control_points[1], Point3::new(2.0, 2.0, 0.0));
        assert!(control_points[2].is_equal_to(Point3::new(3.0, 0.75, 0.0)));
        // A different conic: its middle passes (1.75, 1.1875), off the old curve.
        let half = *nurbs.knots().last().unwrap() * 0.5;
        let mid = nurbs.eval_at(half, 0)[0];
        assert!(Point3::new(mid[0], mid[1], mid[2]).is_equal_to(Point3::new(1.75, 1.1875, 0.0)));
        // The old end point was used by nothing else and is gone.
        assert!(s.entity_by_id(end_point).is_none());
        let junction = *point_refs_of(&s, conic).last().unwrap();
        assert!(point_at(&s, junction).is_equal_to(Point3::new(3.0, 0.75, 0.0)));
        // Nearer the start: the start moves.
        let mut s = sketch();
        let conic = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                0.5,
            )
            .unwrap();
        s.split(conic, Point3::new(1.0, 0.75, 0.0), false).unwrap();
        let CurveGeometry::Conic { control_points, .. } = curve_geometry(&s, conic) else {
            panic!("conic");
        };
        assert!(control_points[0].is_equal_to(Point3::new(1.0, 0.75, 0.0)));
        assert_eq!(control_points[2], Point3::new(4.0, 0.0, 0.0));
    }

    fn curve_geometry(s: &Sketch, id: EntityId) -> CurveGeometry {
        curve_of(s, id).geometry().clone()
    }

    /// The upper semicircle of radius 1 about the origin, from (1, 0) to (−1, 0).
    fn upper_semicircle(s: &mut Sketch) -> EntityId {
        s.add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            std::f64::consts::PI,
        )
        .unwrap()
    }

    #[test]
    fn trim_arc_end_portion_keeps_the_rest_in_place() {
        // A vertical cutter through the apex: picking the start side removes the quarter
        // from (1, 0) to (0, 1); the arc itself keeps the other quarter.
        let mut s = sketch();
        let arc = upper_semicircle(&mut s);
        let cutter = s
            .add_line_by_two_points(Some(raw(0.0, -2.0)), Some(raw(0.0, 2.0)))
            .unwrap();
        let before = s.entity_count();
        let old_refs = point_refs_of(&s, arc);
        let out = s.trim(arc, Point3::new(0.7, 0.7, 0.0), true).unwrap();
        assert_eq!(out, vec![arc]);
        // One new boundary point at the cut.
        assert_eq!(s.entity_count(), before + 1);
        let kept = curve_arc(&s, arc);
        assert!((kept.sweep() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!(kept.start_point().distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-12);
        assert!(kept.end_point().distance_to(Point3::new(-1.0, 0.0, 0.0)) < 1e-12);
        // The centre and the kept end are still referenced; the start is the new point,
        // tied to the cutter.
        let refs = point_refs_of(&s, arc);
        assert_eq!(refs[0], old_refs[0]);
        assert_eq!(refs[2], old_refs[2]);
        assert_eq!(points_tied_to(&s, cutter), vec![refs[1]]);
        assert_constraints_resolve(&s);

        // The other side: the end quarter goes.
        let mut s = sketch();
        let arc = upper_semicircle(&mut s);
        s.add_line_by_two_points(Some(raw(0.0, -2.0)), Some(raw(0.0, 2.0)))
            .unwrap();
        let out = s.trim(arc, Point3::new(-0.7, 0.7, 0.0), true).unwrap();
        assert_eq!(out, vec![arc]);
        let kept = curve_arc(&s, arc);
        assert!(kept.start_point().distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
        assert!(kept.end_point().distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-12);
    }

    #[test]
    fn trim_arc_middle_returns_two_concentric_arcs() {
        let mut s = sketch();
        let arc = upper_semicircle(&mut s);
        let x = 0.5_f64;
        for cx in [-x, x] {
            s.add_line_by_two_points(Some(raw(cx, -2.0)), Some(raw(cx, 2.0)))
                .unwrap();
        }
        let out = s.trim(arc, Point3::new(0.0, 1.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 2);
        assert!(s.entity_by_id(arc).is_none());
        let y = (1.0 - x * x).sqrt();
        let (right, left) = (curve_arc(&s, out[0]), curve_arc(&s, out[1]));
        assert!(right.start_point().distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
        assert!(right.end_point().distance_to(Point3::new(x, y, 0.0)) < 1e-12);
        assert!(left.start_point().distance_to(Point3::new(-x, y, 0.0)) < 1e-12);
        assert!(left.end_point().distance_to(Point3::new(-1.0, 0.0, 0.0)) < 1e-12);
        assert!(s.constraints().iter().any(|c| matches!(
            c,
            GeometricConstraint::Concentric { first, second }
                if *first == out[0] && *second == out[1]
        )));
        // The first piece keeps the original centre point; the second gets a new one at
        // the same place. Each new boundary point is tied to its cutter.
        let centre = point_refs_of(&s, out[0])[0];
        let second_centre = point_refs_of(&s, out[1])[0];
        assert_ne!(centre, second_centre);
        assert!(
            matches!(s.entity_by_id(second_centre), Some(SketchEntity::Point(p)) if p.point == Point3::ORIGIN)
        );
        assert_eq!(
            s.constraints()
                .iter()
                .filter(|c| matches!(c, GeometricConstraint::Coincident { .. }))
                .count(),
            2
        );
        assert_constraints_resolve(&s);
    }

    #[test]
    fn trim_ellipse_leaves_an_elliptical_arc() {
        // Ellipse radii 3, 2 cut by the y axis: picking (3, 0) removes the right half.
        let mut s = sketch();
        let ellipse = push_ellipse(&mut s, Point3::ORIGIN);
        let cutter = s
            .add_line_by_two_points(Some(raw(0.0, -4.0)), Some(raw(0.0, 4.0)))
            .unwrap();
        let out = s.trim(ellipse, Point3::new(3.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert!(s.entity_by_id(ellipse).is_none());
        assert_eq!(curve_of(&s, out[0]).kind(), CurveKind::EllipticalArc);
        let CurveGeometry::EllipticalArc(e) = curve_geometry(&s, out[0]) else {
            panic!("elliptical arc")
        };
        assert!((e.sweep() - std::f64::consts::PI).abs() < 1e-12);
        assert!((e.start_angle() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(points_tied_to(&s, cutter).len(), 2);
    }

    #[test]
    fn trim_elliptical_arc_end_portion_keeps_the_rest_in_place() {
        // The quarter from (3, 0) to (0, 2), cut by x = 1.5: picking near (3, 0) keeps
        // the part from the cut to (0, 2).
        let mut s = sketch();
        let earc = push_elliptical_arc(&mut s, Point3::ORIGIN);
        s.add_line_by_two_points(Some(raw(1.5, -4.0)), Some(raw(1.5, 4.0)))
            .unwrap();
        let out = s.trim(earc, Point3::new(2.9, 0.3, 0.0), true).unwrap();
        assert_eq!(out, vec![earc]);
        let CurveGeometry::EllipticalArc(e) = curve_geometry(&s, earc) else {
            panic!("elliptical arc")
        };
        // x = 3·cos θ = 1.5 at θ = π/3.
        assert!((e.start_angle() - std::f64::consts::FRAC_PI_3).abs() < 1e-12);
        assert!((e.sweep() - std::f64::consts::FRAC_PI_6).abs() < 1e-12);
    }

    #[test]
    fn trim_conic_returns_a_conic_piece_on_the_original_curve() {
        // The §22.1 conic A→B with apex T, cut by x = 3: picking near B removes the end part
        // and the start part comes back as a new conic (case d).
        let mut s = sketch();
        let conic = push_conic(&mut s);
        let CurveGeometry::Conic {
            nurbs: Some(original),
            ..
        } = curve_geometry(&s, conic)
        else {
            panic!("built conic")
        };
        s.add_line_by_two_points(Some(raw(3.0, -4.0)), Some(raw(3.0, 4.0)))
            .unwrap();
        let out = s.trim(conic, Point3::new(4.8, 1.2, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert!(s.entity_by_id(conic).is_none());
        assert_eq!(curve_of(&s, out[0]).kind(), CurveKind::Conic);
        let CurveGeometry::Conic {
            nurbs: Some(nurbs),
            rho,
            control_points,
        } = curve_geometry(&s, out[0])
        else {
            panic!("built conic")
        };
        assert!(rho > 0.0 && rho < 1.0);
        assert_eq!(control_points[0], Point3::new(1.0, 1.0, 0.0));
        assert!((control_points[2].x - 3.0).abs() < 1e-10);
        // Every point of the piece lies on the original conic.
        for i in 0..=8 {
            let t = i as f64 / 8.0;
            let d = nurbs.eval_at(t, 0)[0];
            let p = Point3::new(d[0], d[1], d[2]);
            let u = original.closest_parameter(p);
            let q = original.eval_at(u, 0)[0];
            assert!(p.distance_to(Point3::new(q[0], q[1], q[2])) < 1e-9);
        }
    }

    fn push_cubic(s: &mut Sketch) -> EntityId {
        s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 3,
                control_points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 2.0, 0.0),
                    Point3::new(3.0, -2.0, 0.0),
                    Point3::new(4.0, 0.0, 0.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            },
            Vec::new(),
        )
    }

    #[test]
    fn trim_spline_middle_returns_two_splines() {
        // The cubic crosses y = 0 at x = 2 (by symmetry); two vertical cutters at x = 1 and
        // x = 3 bound the middle segment, which the pick at (2, 0) removes.
        let mut s = sketch();
        let spline = push_cubic(&mut s);
        for x in [1.0, 3.0] {
            s.add_line_by_two_points(Some(raw(x, -4.0)), Some(raw(x, 4.0)))
                .unwrap();
        }
        let out = s.trim(spline, Point3::new(2.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out.len(), 2);
        assert!(s.entity_by_id(spline).is_none());
        let ends = |id| match curve_geometry(&s, id) {
            CurveGeometry::ControlPointSpline { control_points, .. } => {
                (control_points[0], *control_points.last().expect("points"))
            }
            other => panic!("{other:?}"),
        };
        let (a0, a1) = ends(out[0]);
        let (b0, b1) = ends(out[1]);
        assert_eq!(a0, Point3::new(0.0, 0.0, 0.0));
        assert!((a1.x - 1.0).abs() < 1e-10);
        assert!((b0.x - 3.0).abs() < 1e-10);
        assert!(b1.distance_to(Point3::new(4.0, 0.0, 0.0)) < 1e-12);
    }

    #[test]
    fn a_spline_cuts_a_line() {
        // The cubic crosses the x axis at x = 2: the line along the axis is cut there.
        let mut s = sketch();
        push_cubic(&mut s);
        let line = s
            .add_line_by_two_points(Some(raw(1.5, 0.0)), Some(raw(2.5, 0.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(1.6, 0.0, 0.0), true).unwrap();
        assert_eq!(out, vec![line]);
        match curve_geometry(&s, line) {
            CurveGeometry::Line(l) => {
                assert!(l.start().distance_to(Point3::new(2.0, 0.0, 0.0)) < 1e-12);
                assert_eq!(l.end(), Point3::new(2.5, 0.0, 0.0));
            }
            other => panic!("{other:?}"),
        }
    }

    /// Fitted splines take part as targets and cutters through their interpolant: a line
    /// crossed by a fitted spline is trimmed at the crossing, and the spline itself trims
    /// to new fitted splines through its remaining fit points.
    #[test]
    fn fitted_splines_trim_and_cut() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .unwrap();
        let fit = [
            Point3::new(1.0, -1.0, 0.0),
            Point3::new(1.2, 0.5, 0.0),
            Point3::new(1.0, 2.0, 0.0),
        ];
        let args: Vec<crate::creators::SplinePointArg<'_>> = fit
            .iter()
            .map(|p| crate::creators::SplinePointArg::Raw(*p))
            .collect();
        let fitted = s.add_fitted_spline(&args).unwrap();
        // The line's end part beyond the spline goes.
        let out = s.trim(line, Point3::new(1.9, 0.0, 0.0), true).unwrap();
        assert_eq!(out, vec![line]);
        let kept = curve_line(&s, line);
        assert!(kept.start().is_equal_to(Point3::ORIGIN));
        let crossing = kept.end();
        assert!(crossing.y.abs() < 1e-9 && crossing.x > 1.0 && crossing.x < 1.3);
        // The spline's part below the line goes: a new fitted spline from the crossing
        // through the remaining fit points.
        let out = s.trim(fitted, Point3::new(1.05, -0.8, 0.0), true).unwrap();
        assert_eq!(out.len(), 1);
        assert!(s.entity_by_id(fitted).is_none());
        let CurveGeometry::FittedSpline { fit_points, .. } = curve_geometry(&s, out[0]) else {
            panic!("fitted spline")
        };
        assert_eq!(fit_points.len(), 3);
        assert!(fit_points[0].distance_to(crossing) < 1e-6);
        assert!(fit_points[1].is_equal_to(fit[1]) && fit_points[2].is_equal_to(fit[2]));
        // The line's end point at the crossing is reused as the spline's new start.
        assert_eq!(point_refs_of(&s, out[0])[0], point_refs_of(&s, line)[1]);
    }

    #[test]
    fn mirror_ellipse_and_elliptical_arc_reflect_the_geometry() {
        let mut s = sketch();
        let el = push_ellipse(&mut s, Point3::new(1.0, 0.0, 0.0));
        let ea = push_elliptical_arc(&mut s, Point3::new(1.0, 2.0, 0.0));
        let out = s
            .mirror(
                &[MirrorInput::Entity(el), MirrorInput::Entity(ea)],
                Some(y_axis()),
            )
            .unwrap();
        // Two direct mirrors, then the created points in creation order: the ellipse's
        // centre, then the elliptical arc's centre, end and start.
        assert_eq!(out.len(), 6);
        match &curve_of(&s, out[0]).curve {
            CurveGeometry::Ellipse(e) => {
                assert_eq!(e.center(), Point3::new(-1.0, 0.0, 0.0));
                assert!((e.major_radius() - 3.0).abs() < 1e-12);
                assert!((e.minor_radius() - 2.0).abs() < 1e-12);
                // The reflection flips the normal; the mirror is turned back to +Z.
                assert!((e.normal() - Vector3::Z).length() < 1e-12);
            }
            other => panic!("expected an ellipse, got {other:?}"),
        }
        let ends = match &curve_of(&s, out[1]).curve {
            CurveGeometry::EllipticalArc(ea2) => {
                assert_eq!(ea2.center(), Point3::new(-1.0, 2.0, 0.0));
                assert!((ea2.major_radius() - 3.0).abs() < 1e-12);
                assert!((ea2.normal() - Vector3::Z).length() < 1e-12);
                let f = crate::solve::features(&CurveGeometry::EllipticalArc(*ea2));
                (f[1], f[2])
            }
            other => panic!("expected an elliptical arc, got {other:?}"),
        };
        // The source arc runs from (4, 2) to (1, 4); its mirror runs counter-clockwise from
        // the mirror of the end to the mirror of the start.
        assert!(ends.0.distance_to(Point3::new(-1.0, 4.0, 0.0)) < 1e-12);
        assert!(ends.1.distance_to(Point3::new(-4.0, 2.0, 0.0)) < 1e-12);
        let expected = [
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(-1.0, 2.0, 0.0),
            Point3::new(-1.0, 4.0, 0.0),
            Point3::new(-4.0, 2.0, 0.0),
        ];
        for (id, expected) in out[2..].iter().zip(expected) {
            match s.entity_by_id(*id).expect("auxiliary") {
                SketchEntity::Point(p) => assert!(p.point.distance_to(expected) < 1e-12),
                _ => panic!("auxiliary must be a point"),
            }
        }
        assert_eq!(point_refs_of(&s, out[1]), out[3..6].to_vec());
        // One curve-level symmetry constraint per source, about the added axis line.
        let axis = s
            .iter()
            .find_map(|e| match e {
                SketchEntity::Curve(c) if c.kind() == CurveKind::Line => Some(c.id),
                _ => None,
            })
            .expect("axis line");
        assert_eq!(
            s.constraints(),
            &[
                GeometricConstraint::Symmetry {
                    first: el,
                    second: out[0],
                    line: axis
                },
                GeometricConstraint::Symmetry {
                    first: ea,
                    second: out[1],
                    line: axis
                },
            ]
        );
    }

    #[test]
    fn mirror_conic_rebuilds_from_reflected_defining_points() {
        let mut s = sketch();
        let conic_id = push_conic(&mut s);
        let out = s
            .mirror(&[MirrorInput::Entity(conic_id)], Some(y_axis()))
            .unwrap();
        // The mirror plus its created points: start, end, then apex.
        assert_eq!(out.len(), 4);
        match &curve_of(&s, out[0]).curve {
            CurveGeometry::Conic {
                nurbs: Some(nurbs),
                rho,
                control_points,
            } => {
                assert_eq!(*rho, 0.5);
                assert_eq!(
                    control_points,
                    &vec![
                        Point3::new(-1.0, 1.0, 0.0),
                        Point3::new(-2.0, 3.0, 0.0),
                        Point3::new(-5.0, 1.0, 0.0),
                    ]
                );
                // The rational quadratic form is preserved: ρ = 0.5 gives the weight
                // ρ/(1−ρ) = 1 and the clamped knots repeat each end three times over
                // [0, L]: the shoulder is (−2.5, 2), so L = √3.25 + √7.25.
                assert_eq!(nurbs.degree(), 2);
                assert_eq!(nurbs.weights(), Some(vec![1.0, 1.0, 1.0]));
                let l = 3.25_f64.sqrt() + 7.25_f64.sqrt();
                let knots = nurbs.knots();
                assert_eq!(&knots[..3], &[0.0, 0.0, 0.0]);
                for k in &knots[3..] {
                    assert!((k - l).abs() < 1e-12);
                }
            }
            other => panic!("expected a conic, got {other:?}"),
        }
        for (i, expected) in [
            Point3::new(-1.0, 1.0, 0.0),
            Point3::new(-5.0, 1.0, 0.0),
            Point3::new(-2.0, 3.0, 0.0),
        ]
        .into_iter()
        .enumerate()
        {
            match s.entity_by_id(out[1 + i]).expect("auxiliary") {
                SketchEntity::Point(p) => assert_eq!(p.point, expected),
                _ => panic!("auxiliary must be a point"),
            }
        }
        // The conic references its start, apex and end.
        assert_eq!(point_refs_of(&s, out[0]), vec![out[1], out[3], out[2]]);
        assert_eq!(s.constraints().len(), 1);
        assert!(matches!(
            s.constraints()[0],
            GeometricConstraint::Symmetry { first, second, .. }
                if first == conic_id && second == out[0]
        ));
    }

    // ------------------------------------------------------------------
    // §6.5 editing methods (move/copy/scale + bulk state setters) and
    // findConnectedCurves (§6.5 read-only list)
    // ------------------------------------------------------------------

    fn translation(x: f64, y: f64) -> Matrix4 {
        Matrix4::from_translation(Vector3::new(x, y, 0.0))
    }

    /// A +90° rotation about the sketch Z axis: x ↦ −y, y ↦ x.
    fn rotation_z_90() -> Matrix4 {
        Matrix4 {
            m: [
                [0.0, -1.0, 0.0, 0.0],
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    fn line_at(s: &mut Sketch, x0: f64, y0: f64, x1: f64, y1: f64) -> EntityId {
        s.add_line_by_two_points(Some(raw(x0, y0)), Some(raw(x1, y1)))
            .expect("valid line")
    }

    fn is_construction_of(s: &Sketch, id: EntityId) -> bool {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.is_construction,
            _ => panic!("not a curve"),
        }
    }

    #[test]
    fn move_entities_translates_points_and_curves() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        s.move_entities(&[SketchEntityArg::Entity(id)], &translation(10.0, 20.0))
            .unwrap();
        let line = curve_line(&s, id);
        assert!((line.start().x - 10.0).abs() < 1e-12);
        assert!((line.start().y - 20.0).abs() < 1e-12);
        assert!((line.end().x - 11.0).abs() < 1e-12);
        assert!((line.end().y - 20.0).abs() < 1e-12);
    }

    #[test]
    fn move_entities_rotates_curves() {
        let mut s = sketch();
        let id = line_at(&mut s, 1.0, 0.0, 2.0, 0.0);
        s.move_entities(&[SketchEntityArg::Entity(id)], &rotation_z_90())
            .unwrap();
        let line = curve_line(&s, id);
        // (1, 0) ↦ (0, 1) and (2, 0) ↦ (0, 2).
        assert!(line.start().x.abs() < 1e-12);
        assert!((line.start().y - 1.0).abs() < 1e-12);
        assert!(line.end().x.abs() < 1e-12);
        assert!((line.end().y - 2.0).abs() < 1e-12);
    }

    #[test]
    fn move_entities_rejects_empty_collection_and_non_similarity() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        assert_eq!(
            s.move_entities(&[], &Matrix4::IDENTITY).unwrap_err(),
            SketchError::EditInput("nothing_left")
        );
        // A shear: the linear columns are not orthogonal.
        let shear = Matrix4 {
            m: [
                [1.0, 0.5, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        };
        assert_eq!(
            s.move_entities(&[SketchEntityArg::Entity(id)], &shear)
                .unwrap_err(),
            SketchError::EditInput("non_similarity_transform")
        );
        // A non-uniform scale: the column lengths differ.
        let mut nonuniform = Matrix4::IDENTITY;
        nonuniform.m[1][1] = 3.0;
        nonuniform.m[2][2] = 3.0;
        assert_eq!(
            s.move_entities(&[SketchEntityArg::Entity(id)], &nonuniform)
                .unwrap_err(),
            SketchError::EditInput("non_similarity_transform")
        );
        // The failed calls left the line untouched.
        let line = curve_line(&s, id);
        assert!(line.start().x.abs() < 1e-12);
    }

    #[test]
    fn move_entities_filters_unusable_entries_and_moves_text() {
        let mut s = sketch();
        let other = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        // A legacy text entity: move is the supported way to move and rotate text (§6.5).
        let tid = s.alloc();
        let text_matrix = Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0));
        s.entities.push(SketchEntity::Text(SketchText {
            id: tid,
            name: None,
            kind: crate::entity::TextKind::LegacyText,
            content: "hi".into(),
            matrix: Some(text_matrix),
            plane: None,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        }));
        // Null and foreign entries are filtered; the usable entries move.
        s.move_entities(
            &[
                SketchEntityArg::Null,
                SketchEntityArg::Foreign(other.id(), 1),
                SketchEntityArg::Entity(id),
                SketchEntityArg::Entity(tid),
            ],
            &translation(10.0, 0.0),
        )
        .unwrap();
        let line = curve_line(&s, id);
        assert!((line.start().x - 10.0).abs() < 1e-12);
        // The text placement composes with the transform in front: translation(10) ·
        // translation(1) = translation(11).
        match s.entity_by_id(tid) {
            Some(SketchEntity::Text(t)) => {
                let m = t.matrix.expect("legacy text placement");
                assert!((m.m[0][3] - 11.0).abs() < 1e-12);
            }
            _ => panic!("text entity"),
        }
    }

    #[test]
    fn move_entities_fails_when_nothing_usable_remains() {
        let mut s = sketch();
        let other = sketch();
        assert_eq!(
            s.move_entities(
                &[
                    SketchEntityArg::Null,
                    SketchEntityArg::Foreign(other.id(), 1)
                ],
                &Matrix4::IDENTITY,
            )
            .unwrap_err(),
            SketchError::EditInput("nothing_left")
        );
    }

    #[test]
    fn copy_entities_duplicates_with_transform_and_remaps_constraints() {
        let mut s = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let b = line_at(&mut s, 0.0, 0.0, 0.0, 1.0);
        // A constraint between the two copied entities.
        s.constraints.push(GeometricConstraint::Coincident {
            first: a,
            second: b,
        });
        let out = s
            .copy_entities(
                &[SketchEntityArg::Entity(a), SketchEntityArg::Entity(b)],
                &translation(5.0, 0.0),
                None,
            )
            .unwrap();
        assert_eq!(out.len(), 2);
        assert_ne!(out[0], a);
        assert_ne!(out[1], b);
        // The copies carry the transform.
        let ca = curve_line(&s, out[0]);
        assert!((ca.start().x - 5.0).abs() < 1e-12);
        // The originals are untouched.
        let oa = curve_line(&s, a);
        assert!(oa.start().x.abs() < 1e-12);
        // The constraint among the copied entities was remapped onto the copies.
        assert!(s.constraints.iter().any(
            |c| matches!(c, GeometricConstraint::Coincident { first, second }
                if *first == out[0] && *second == out[1])
        ));
        // The original constraint stays with the originals.
        assert!(s.constraints.iter().any(
            |c| matches!(c, GeometricConstraint::Coincident { first, second }
                if *first == a && *second == b)
        ));
    }

    #[test]
    fn copy_entities_rejects_null_foreign_and_non_similarity() {
        let mut s = sketch();
        let other = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let before = s.entity_count();
        assert_eq!(
            s.copy_entities(&[], &Matrix4::IDENTITY, None).unwrap_err(),
            SketchError::EditInput("empty_entities")
        );
        assert_eq!(
            s.copy_entities(&[SketchEntityArg::Null], &Matrix4::IDENTITY, None)
                .unwrap_err(),
            SketchError::EditInput("null_entry")
        );
        assert_eq!(
            s.copy_entities(
                &[SketchEntityArg::Foreign(other.id(), 1)],
                &Matrix4::IDENTITY,
                None
            )
            .unwrap_err(),
            SketchError::EditInput("foreign_entry")
        );
        let shear = Matrix4 {
            m: [
                [1.0, 0.5, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        };
        assert_eq!(
            s.copy_entities(&[SketchEntityArg::Entity(a)], &shear, None)
                .unwrap_err(),
            SketchError::EditInput("non_similarity_transform")
        );
        // Nothing was copied by the failed calls.
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn copy_entities_into_target_sketch_leaves_source_untouched() {
        let mut s = sketch();
        let mut other = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let before = other.entity_count();
        let out = s
            .copy_entities(
                &[SketchEntityArg::Entity(a)],
                &translation(3.0, 0.0),
                Some(&mut other),
            )
            .unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(other.entity_count(), before + 1);
        match other.entity_by_id(out[0]) {
            Some(SketchEntity::Curve(c)) => match &c.curve {
                CurveGeometry::Line(l) => {
                    assert!((l.start().x - 3.0).abs() < 1e-12);
                }
                _ => panic!("line"),
            },
            _ => panic!("curve"),
        }
        // The source still holds its original at its original place.
        let oa = curve_line(&s, a);
        assert!(oa.start().x.abs() < 1e-12);
    }

    #[test]
    fn scale_entities_scales_about_reference_point() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        // Scale 2 about (2, 0): (0, 0) ↦ (2, 0) + 2·(−2, 0) = (−2, 0); (2, 0) stays.
        s.scale_entities(&[id], Some(Point3::new(2.0, 0.0, 0.0)), 2.0)
            .unwrap();
        let line = curve_line(&s, id);
        assert!((line.start().x + 2.0).abs() < 1e-12);
        assert!(line.start().y.abs() < 1e-12);
        assert!((line.end().x - 2.0).abs() < 1e-12);
        assert!(line.end().y.abs() < 1e-12);
    }

    #[test]
    fn scale_entities_rejects_bad_inputs_in_order() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let zero = Point3::new(0.0, 0.0, 0.0);
        // An empty array reaches the final check: nothing to scale.
        assert_eq!(
            s.scale_entities(&[], Some(zero), 2.0).unwrap_err(),
            SketchError::EditInput("nothing_left")
        );
        assert_eq!(
            SketchError::EditInput("nothing_left").message(),
            "no entities available in sketchEntities"
        );
        // Null reference point.
        assert_eq!(
            s.scale_entities(&[id], None, 2.0).unwrap_err(),
            SketchError::EditInput("null_reference_point")
        );
        // Non-positive scale factor.
        assert_eq!(
            s.scale_entities(&[id], Some(zero), 0.0).unwrap_err(),
            SketchError::EditInput("nonpositive_scale_factor")
        );
        assert_eq!(
            s.scale_entities(&[id], Some(zero), -1.0).unwrap_err(),
            SketchError::EditInput("nonpositive_scale_factor")
        );
        // An entry that does not resolve in this sketch (a foreign entry).
        assert_eq!(
            s.scale_entities(&[9999], Some(zero), 2.0).unwrap_err(),
            SketchError::EditInput("foreign_entry")
        );
    }

    #[test]
    fn scale_entities_rejects_text_and_fixed_entries() {
        let mut s = sketch();
        // A SketchText entry is rejected.
        let tid = s.alloc();
        s.entities.push(SketchEntity::Text(SketchText {
            id: tid,
            name: None,
            kind: crate::entity::TextKind::LegacyText,
            content: "hi".into(),
            matrix: Some(Matrix4::IDENTITY),
            plane: None,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        }));
        let zero = Point3::new(0.0, 0.0, 0.0);
        assert_eq!(
            s.scale_entities(&[tid], Some(zero), 2.0).unwrap_err(),
            SketchError::EditInput("text_entry")
        );
        // A fixed entry is rejected.
        let pid = s.add_raw_point(Point3::new(5.0, 0.0, 0.0));
        if let Some(index) = s.entity_index(pid)
            && let SketchEntity::Point(p) = &mut s.entities[index]
        {
            p.set_is_fixed(true);
        }
        assert_eq!(
            s.scale_entities(&[pid], Some(zero), 2.0).unwrap_err(),
            SketchError::EditInput("fixed_entry")
        );
    }

    #[test]
    fn set_construction_state_toggles_and_sets() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        assert!(!is_construction_of(&s, id));
        for (state, expected) in [
            (SketchCurveConstructionState::Toggle, true),
            (SketchCurveConstructionState::Toggle, false),
            (SketchCurveConstructionState::Construction, true),
            (SketchCurveConstructionState::Normal, false),
        ] {
            s.set_construction_state(&[id], state).unwrap();
            assert_eq!(is_construction_of(&s, id), expected);
        }
        // An unknown id is not a curve of this sketch: code 2.
        assert_eq!(
            s.set_construction_state(&[9999], SketchCurveConstructionState::Construction),
            Err(SketchError::InternalValidation("state_entry"))
        );
    }

    #[test]
    fn set_centerline_state_sets_flag_only() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        // The centerline state keeps the construction flag unchanged.
        s.set_construction_state(&[id], SketchCurveConstructionState::Construction)
            .unwrap();
        s.set_centerline_state(&[id], SketchLineCenterlineState::Centerline)
            .unwrap();
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => {
                assert!(c.is_centerline);
                assert!(c.is_construction);
            }
            _ => panic!("curve"),
        }
        s.set_centerline_state(&[id], SketchLineCenterlineState::Toggle)
            .unwrap();
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => assert!(!c.is_centerline),
            _ => panic!("curve"),
        }
        s.set_centerline_state(&[id], SketchLineCenterlineState::Normal)
            .unwrap();
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => assert!(!c.is_centerline),
            _ => panic!("curve"),
        }
    }

    /// A line from `from` to `to`: each end either the point `point_refs[i]` of an existing
    /// curve, given as `(curve, i)`, or a new point at the coordinates.
    fn joined_line(
        s: &mut Sketch,
        from: Option<(EntityId, usize)>,
        a: (f64, f64),
        to: Option<(EntityId, usize)>,
        b: (f64, f64),
    ) -> EntityId {
        let arg = |s: &Sketch, end: Option<(EntityId, usize)>, (x, y): (f64, f64)| match end {
            Some((curve, i)) => {
                let id = point_refs_of(s, curve)[i];
                PointArg::Handle(SketchPointHandle::new(s.id(), id, point_at(s, id)))
            }
            None => raw(x, y),
        };
        let (pa, pb) = (arg(s, from, a), arg(s, to, b));
        s.add_line_by_two_points(Some(pa), Some(pb))
            .expect("valid line")
    }

    #[test]
    fn find_connected_curves_runs_from_one_free_end_to_the_other() {
        let mut s = sketch();
        let a = joined_line(&mut s, None, (0.0, 0.0), None, (1.0, 0.0));
        let b = joined_line(&mut s, Some((a, 1)), (1.0, 0.0), None, (2.0, 0.0));
        let c = joined_line(&mut s, Some((b, 1)), (2.0, 0.0), None, (3.0, 0.0));
        for seed in [a, b, c] {
            assert_eq!(s.find_connected_curves(seed), vec![a, b, c]);
        }
        // Curves that only touch, without a shared point, are not connected.
        let mut apart = sketch();
        let l1 = line_at(&mut apart, 0.0, 0.0, 1.0, 0.0);
        let l2 = line_at(&mut apart, 1.0, 0.0, 2.0, 0.0);
        assert_eq!(apart.find_connected_curves(l1), vec![l1]);
        assert_eq!(apart.find_connected_curves(l2), vec![l2]);
    }

    #[test]
    fn find_connected_curves_of_a_loop_ends_with_the_input() {
        let mut s = sketch();
        let l1 = joined_line(&mut s, None, (0.0, 0.0), None, (1.0, 0.0));
        let l2 = joined_line(&mut s, Some((l1, 1)), (1.0, 0.0), None, (1.0, 1.0));
        let l3 = joined_line(&mut s, Some((l2, 1)), (1.0, 1.0), None, (0.0, 1.0));
        let l4 = joined_line(&mut s, Some((l3, 1)), (0.0, 1.0), Some((l1, 0)), (0.0, 0.0));
        assert_eq!(s.find_connected_curves(l1), vec![l2, l3, l4, l1]);
        assert_eq!(s.find_connected_curves(l3), vec![l4, l1, l2, l3]);
        // A closed curve returns only itself.
        let circle = s
            .add_circle_by_center_radius(Some(raw(5.0, 5.0)), 1.0)
            .expect("circle");
        assert_eq!(s.find_connected_curves(circle), vec![circle]);
    }

    #[test]
    fn find_connected_curves_follows_arcs_and_splines_through_their_end_points() {
        let mut s = sketch();
        let line = joined_line(&mut s, None, (-1.0, 0.0), None, (0.0, 0.0));
        let end = point_refs_of(&s, line)[1];
        let handle = SketchPointHandle::new(s.id(), end, point_at(&s, end));
        let spline = s
            .add_fitted_spline(&[
                crate::creators::SplinePointArg::Handle(&handle),
                crate::creators::SplinePointArg::Raw(Point3::new(1.0, 1.0, 0.0)),
                crate::creators::SplinePointArg::Raw(Point3::new(2.0, 0.0, 0.0)),
            ])
            .expect("spline");
        assert_eq!(s.find_connected_curves(line), vec![line, spline]);
        assert_eq!(s.find_connected_curves(spline), vec![line, spline]);
    }

    #[test]
    fn find_connected_curves_stops_at_three_way_junction() {
        // At a point B shared by AB, BD and BT each seed returns only itself.
        let mut s = sketch();
        let ab = joined_line(&mut s, None, (0.0, 0.0), None, (1.0, 0.0));
        let bd = joined_line(&mut s, Some((ab, 1)), (1.0, 0.0), None, (2.0, 1.0));
        let bt = joined_line(&mut s, Some((ab, 1)), (1.0, 0.0), None, (1.0, 1.0));
        assert_eq!(s.find_connected_curves(ab), vec![ab]);
        assert_eq!(s.find_connected_curves(bd), vec![bd]);
        assert_eq!(s.find_connected_curves(bt), vec![bt]);
    }

    #[test]
    fn a_moved_text_takes_the_transform_in_front_of_its_placement() {
        // Legacy text at the identity, moved by M = R·T (translate (2, 3), then a quarter
        // turn): its placement becomes M, not T·R.
        let mut s = sketch();
        let input =
            crate::text::SketchTextInput::create_input("t", 1.0, Point3::ORIGIN).expect("input");
        let text = s.add_text(input).expect("text");
        let Some(SketchEntity::Text(t)) = s.entity_by_id(text) else {
            panic!("text")
        };
        let before = t.matrix.expect("legacy placement");
        let m = rotation_z_90() * translation_by(2.0, 3.0);
        s.move_entities(&[SketchEntityArg::Entity(text)], &m)
            .expect("move");
        let Some(SketchEntity::Text(t)) = s.entity_by_id(text) else {
            panic!("text")
        };
        let after = t.matrix.expect("legacy placement");
        let expected = m * before;
        for (row, want) in after.m.iter().zip(expected.m.iter()) {
            for (a, b) in row.iter().zip(want) {
                assert!((a - b).abs() < 1e-12, "{after:?} != {expected:?}");
            }
        }
        assert!(
            after
                .transform_point(Point3::ORIGIN)
                .distance_to(Point3::new(-3.0, 2.0, 0.0))
                < 1e-12
        );
    }

    #[test]
    fn a_scale_leaves_multi_line_text_and_grows_legacy_text() {
        let mut s = sketch();
        let mut input = crate::text::SketchTextInput::create_input2("t", 0.5).expect("input");
        input
            .set_as_multi_line(
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(3.0, 1.0, 0.0),
                crate::text::HorizontalAlignments::Left,
                crate::text::VerticalAlignments::Top,
                0.0,
            )
            .expect("box");
        let text = s.add_text(input).expect("text");
        s.move_entities(
            &[SketchEntityArg::Entity(text)],
            &scale_about_point(Point3::ORIGIN, 2.0),
        )
        .expect("scale");
        let Some(SketchEntity::Text(t)) = s.entity_by_id(text) else {
            panic!("text")
        };
        // Multi-line text alone is not touched by a scale (only its frame would carry it).
        let plane = t.plane.expect("plane");
        assert!(plane.origin().distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
        assert!((plane.normal() - Vector3::Z).length() < 1e-12);
        assert_eq!(t.format.height, crate::patterns::ValueInput::Real(0.5));
        // A legacy text takes the transform and keeps unit axes.
        let input =
            crate::text::SketchTextInput::create_input("t", 1.0, Point3::ORIGIN).expect("input");
        let legacy = s.add_text(input).expect("text");
        s.move_entities(
            &[SketchEntityArg::Entity(legacy)],
            &scale_about_point(Point3::ORIGIN, 3.0),
        )
        .expect("scale");
        let Some(SketchEntity::Text(t)) = s.entity_by_id(legacy) else {
            panic!("text")
        };
        let m = t.matrix.expect("legacy placement");
        assert!((m.transform_vector(Vector3::X).length() - 1.0).abs() < 1e-12);
        assert_eq!(t.format.height, crate::patterns::ValueInput::Real(3.0));
    }

    #[test]
    fn a_non_finite_scale_passes_the_checks_and_fails_as_a_degenerate_scale() {
        let mut s = sketch();
        let line = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        for (reference, factor) in [
            (Point3::ORIGIN, f64::NAN),
            (Point3::ORIGIN, f64::INFINITY),
            (Point3::new(f64::INFINITY, 0.0, 0.0), 2.0),
        ] {
            let err = s
                .scale_entities(&[line], Some(reference), factor)
                .expect_err("not finite");
            assert_eq!(err, SketchError::EditInput("degenerate_transform"));
            assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
            assert_eq!(curve_line(&s, line).end(), Point3::new(2.0, 0.0, 0.0));
        }
    }

    #[test]
    fn scale_lets_the_first_bad_entry_decide() {
        let mut s = sketch();
        let input =
            crate::text::SketchTextInput::create_input("t", 1.0, Point3::ORIGIN).expect("input");
        let text = s.add_text(input).expect("text");
        let line = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let fixed = s.add_raw_point(Point3::new(5.0, 0.0, 0.0));
        if let Some(i) = s.entity_index(fixed)
            && let SketchEntity::Point(p) = &mut s.entities[i]
        {
            p.set_is_fixed(true);
        }
        let foreign = 999;
        let zero = Some(Point3::ORIGIN);
        let err = s.scale_entities(&[foreign, text], zero, 2.0).unwrap_err();
        assert_eq!(err, SketchError::EditInput("foreign_entry"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        let err = s.scale_entities(&[text, foreign], zero, 2.0).unwrap_err();
        assert_eq!(err, SketchError::EditInput("text_entry"));
        assert_eq!(err.message(), "sketchEntities cannot contain a SketchText");
        let err = s.scale_entities(&[fixed, text], zero, 2.0).unwrap_err();
        assert_eq!(err, SketchError::EditInput("fixed_entry"));
        let err = s.scale_entities(&[], zero, 2.0).unwrap_err();
        assert_eq!(err.message(), "no entities available in sketchEntities");
        let err = s.scale_entities(&[line], zero, 0.0).unwrap_err();
        assert_eq!(err.message(), "scale factor cannot be zero or negative");
        assert_eq!(point_at(&s, fixed), Point3::new(5.0, 0.0, 0.0));
    }

    #[test]
    fn a_moved_rational_spline_keeps_its_weights_and_knots() {
        let mut s = sketch();
        let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let id = s.push_curve(
            CurveKind::FixedSpline,
            CurveGeometry::FixedSpline {
                degree: 2,
                control_points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(2.0, 0.0, 0.0),
                ],
                knots: knots.clone(),
                weights: Some(weights.clone()),
                fit_points: Vec::new(),
            },
            Vec::new(),
        );
        s.move_entities(&[SketchEntityArg::Entity(id)], &rotation_z_90())
            .expect("move");
        match curve_of(&s, id).geometry() {
            CurveGeometry::FixedSpline {
                control_points,
                weights: stored,
                knots: stored_knots,
                ..
            } => {
                let expected = [
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(-1.0, 1.0, 0.0),
                    Point3::new(0.0, 2.0, 0.0),
                ];
                for (p, q) in control_points.iter().zip(expected) {
                    assert!(p.distance_to(q) < 1e-12);
                }
                assert_eq!(stored.as_ref(), Some(&weights));
                assert_eq!(stored_knots, &knots);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_copy_drops_horizontal_and_vertical_unless_it_only_translates() {
        let copied_constraints = |s: &Sketch, copies: &[EntityId]| -> Vec<GeometricConstraint> {
            s.constraints()
                .iter()
                .filter(|c| c.entities().iter().all(|e| copies.contains(e)))
                .cloned()
                .collect()
        };
        let mut s = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        let b = line_at(&mut s, 0.0, 1.0, 2.0, 1.0);
        s.add_parallel(Some(a), Some(b)).expect("parallel");
        s.add_horizontal(Some(a)).expect("horizontal");
        let entries = [SketchEntityArg::Entity(a), SketchEntityArg::Entity(b)];
        // A translation keeps both.
        let copies = s
            .copy_entities(&entries, &translation_by(0.0, 3.0), None)
            .expect("copy");
        let kept = copied_constraints(&s, &copies);
        assert_eq!(kept.len(), 2);
        assert!(
            kept.iter()
                .any(|c| matches!(c, GeometricConstraint::Horizontal { .. }))
        );
        // A rotation drops the horizontal constraint; the original keeps its own.
        let turn = Matrix4::rotation_about_axis(30f64.to_radians(), Vector3::Z);
        let copies = s.copy_entities(&entries, &turn, None).expect("copy");
        let kept = copied_constraints(&s, &copies);
        assert_eq!(kept.len(), 1);
        assert!(matches!(kept[0], GeometricConstraint::Parallel { .. }));
        assert!(
            s.constraints()
                .iter()
                .any(|c| matches!(c, GeometricConstraint::Horizontal { .. })
                    && c.entities().contains(&a))
        );
        // So does a scale.
        let copies = s
            .copy_entities(&entries, &scale_about_point(Point3::ORIGIN, 2.0), None)
            .expect("copy");
        assert_eq!(copied_constraints(&s, &copies).len(), 1);
    }

    #[test]
    fn a_copy_carries_the_dimensions_among_its_entities() {
        let mut s = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        let refs = point_refs_of(&s, a);
        s.add_distance_dimension(
            refs[0],
            refs[1],
            crate::dimensions::DimensionOrientations::Aligned,
            Point3::new(1.0, -1.0, 0.0),
            true,
        )
        .expect("aligned");
        s.add_distance_dimension(
            refs[0],
            refs[1],
            crate::dimensions::DimensionOrientations::Horizontal,
            Point3::new(1.0, -2.0, 0.0),
            false,
        )
        .expect("horizontal");
        let entries: Vec<SketchEntityArg> = [a, refs[0], refs[1]]
            .into_iter()
            .map(SketchEntityArg::Entity)
            .collect();
        let before = s.dimensions().len();
        s.copy_entities(&entries, &translation_by(0.0, 3.0), None)
            .expect("copy");
        assert_eq!(s.dimensions().len(), before + 2);
        // A scaled copy: the aligned dimension measures the copy, the horizontal one is
        // dropped.
        s.copy_entities(&entries, &scale_about_point(Point3::ORIGIN, 2.0), None)
            .expect("copy");
        assert_eq!(s.dimensions().len(), before + 3);
        let last = s.dimensions().last().expect("dimension");
        assert!((last.value() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn bulk_state_setters_reject_empty_and_stop_at_a_non_curve_entry() {
        let mut s = sketch();
        let l1 = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let p = s.add_raw_point(Point3::new(1.0, 1.0, 0.0));
        let l2 = line_at(&mut s, 0.0, 2.0, 1.0, 2.0);
        let err = s
            .set_construction_state(&[], SketchCurveConstructionState::Construction)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidParameter("sketchCurves"));
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        let err = s
            .set_centerline_state(&[], SketchLineCenterlineState::Centerline)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidParameter("sketchLines"));
        // Applied entry by entry: the entry before the point stays changed.
        let err = s
            .set_construction_state(&[l1, p, l2], SketchCurveConstructionState::Construction)
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::SketchErrorCode::InternalValidationError
        );
        assert!(curve_of(&s, l1).is_construction());
        assert!(!curve_of(&s, l2).is_construction());
        let err = s
            .set_centerline_state(&[l2, p, l1], SketchLineCenterlineState::Centerline)
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::SketchErrorCode::InternalValidationError
        );
        assert!(curve_of(&s, l2).is_centerline());
        assert!(!curve_of(&s, l1).is_centerline());
        // Toggle flips each curve's own flag.
        s.set_construction_state(&[l1, l2], SketchCurveConstructionState::Toggle)
            .unwrap();
        assert!(!curve_of(&s, l1).is_construction());
        assert!(curve_of(&s, l2).is_construction());
    }

    fn point_at(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Point(p) => p.point,
            _ => panic!("not a point"),
        }
    }

    fn translation_by(x: f64, y: f64) -> Matrix4 {
        Matrix4::from_translation(Vector3::new(x, y, 0.0))
    }

    /// Moving a standalone line by its curve id moves the SketchPoints at its ends too.
    #[test]
    fn moving_a_line_moves_its_endpoint_points() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .expect("line");
        let refs = point_refs_of(&s, line);
        s.move_entities(&[SketchEntityArg::Entity(line)], &translation_by(1.0, 3.0))
            .expect("move");
        let l = curve_line(&s, line);
        assert_eq!(l.start(), Point3::new(1.0, 3.0, 0.0));
        assert_eq!(l.end(), Point3::new(3.0, 3.0, 0.0));
        assert_eq!(point_at(&s, refs[0]), l.start());
        assert_eq!(point_at(&s, refs[1]), l.end());
        // Scaling about the origin keeps them attached as well.
        s.scale_entities(&[line], Some(Point3::ORIGIN), 2.0)
            .expect("scale");
        let l = curve_line(&s, line);
        assert_eq!(l.start(), Point3::new(2.0, 6.0, 0.0));
        assert_eq!(point_at(&s, refs[0]), l.start());
        assert_eq!(point_at(&s, refs[1]), l.end());
    }

    /// Two lines sharing an endpoint: moving one stretches the other so the shared point,
    /// both lines and the second line's far end stay consistent.
    #[test]
    fn moving_a_line_stretches_a_line_sharing_its_endpoint() {
        let mut s = sketch();
        let ab = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .expect("AB");
        let b = point_refs_of(&s, ab)[1];
        let b_handle = PointArg::Handle(SketchPointHandle::new(s.id(), b, point_at(&s, b)));
        let bc = s
            .add_line_by_two_points(Some(b_handle), Some(raw(2.0, 2.0)))
            .expect("BC");
        assert_eq!(point_refs_of(&s, bc)[0], b);
        s.move_entities(&[SketchEntityArg::Entity(ab)], &translation_by(0.0, -1.0))
            .expect("move AB");
        let moved_b = Point3::new(2.0, -1.0, 0.0);
        assert_eq!(point_at(&s, b), moved_b);
        assert_eq!(curve_line(&s, ab).end(), moved_b);
        assert_eq!(curve_line(&s, bc).start(), moved_b);
        assert_eq!(curve_line(&s, bc).end(), Point3::new(2.0, 2.0, 0.0));
    }

    /// A move that would drag a fixed curve sharing the point is refused atomically.
    /// AB from (0, 0) to (2, 0) and BC from AB's end B to (2, 2).
    fn ab_bc(s: &mut Sketch) -> (EntityId, EntityId, EntityId) {
        let ab = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .expect("AB");
        let b = point_refs_of(s, ab)[1];
        let b_handle = PointArg::Handle(SketchPointHandle::new(s.id(), b, point_at(s, b)));
        let bc = s
            .add_line_by_two_points(Some(b_handle), Some(raw(2.0, 2.0)))
            .expect("BC");
        (ab, bc, b)
    }

    fn fix_curve(s: &mut Sketch, id: EntityId) {
        for e in &mut s.entities {
            if let SketchEntity::Curve(c) = e
                && c.id == id
            {
                c.is_fixed = true;
            }
        }
    }

    #[test]
    fn a_drag_moves_only_as_far_as_fixed_geometry_allows() {
        // AB fixed: dragging BC by (1, 0) moves its free end; B stays.
        let mut s = sketch();
        let (ab, bc, b) = ab_bc(&mut s);
        fix_curve(&mut s, ab);
        s.move_entities(&[SketchEntityArg::Entity(bc)], &translation_by(1.0, 0.0))
            .expect("drag");
        assert_eq!(point_at(&s, b), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(curve_line(&s, bc).start(), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(curve_line(&s, bc).end(), Point3::new(3.0, 2.0, 0.0));
        assert_eq!(curve_line(&s, ab).end(), Point3::new(2.0, 0.0, 0.0));
        // BC fixed: dragging AB down stretches it from B.
        let mut s = sketch();
        let (ab, bc, b) = ab_bc(&mut s);
        fix_curve(&mut s, bc);
        s.move_entities(&[SketchEntityArg::Entity(ab)], &translation_by(0.0, -1.0))
            .expect("drag");
        assert_eq!(curve_line(&s, ab).start(), Point3::new(0.0, -1.0, 0.0));
        assert_eq!(point_at(&s, b), Point3::new(2.0, 0.0, 0.0));
    }

    #[test]
    fn geometry_tied_by_constraints_follows_a_drag() {
        let mut s = sketch();
        let line = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        let p = s.add_raw_point(Point3::new(1.0, 0.0, 0.0));
        s.add_coincident(Some(p), Some(line)).expect("coincident");
        s.move_entities(&[SketchEntityArg::Entity(line)], &translation_by(0.0, 1.0))
            .expect("drag");
        assert_eq!(point_at(&s, p), Point3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn a_drag_held_back_by_a_constraint_moves_nothing_and_succeeds() {
        // A horizontal line with a fixed start cannot be dragged upwards: the stretched line
        // would no longer be horizontal, so nothing moves and the call still succeeds.
        let mut s = sketch();
        let line = line_at(&mut s, 0.0, 0.0, 2.0, 0.0);
        s.add_horizontal(Some(line)).expect("horizontal");
        let a = point_refs_of(&s, line)[0];
        if let Some(i) = s.entity_index(a)
            && let SketchEntity::Point(p) = &mut s.entities[i]
        {
            p.set_is_fixed(true);
        }
        s.move_entities(&[SketchEntityArg::Entity(line)], &translation_by(0.0, 1.0))
            .expect("blocked drag");
        assert_eq!(curve_line(&s, line).start(), Point3::ORIGIN);
        assert_eq!(curve_line(&s, line).end(), Point3::new(2.0, 0.0, 0.0));
        // An unselected arc on the dragged line's end follows it: the line moves, the arc
        // keeps its centre, takes the moved end's distance as its radius and moves its other
        // end out along its own radius line.
        let mut t = sketch();
        let ab = t
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .expect("AB");
        let b = point_refs_of(&t, ab)[1];
        let b_handle = PointArg::Handle(SketchPointHandle::new(t.id(), b, point_at(&t, b)));
        let arc = t
            .add_arc_by_center_start_sweep(
                Some(raw(3.0, 0.0)),
                Some(b_handle),
                std::f64::consts::FRAC_PI_2,
            )
            .expect("arc");
        let arc_end = point_refs_of(&t, arc)[2];
        t.move_entities(&[SketchEntityArg::Entity(ab)], &translation_by(0.0, 1.0))
            .expect("drag");
        assert_eq!(curve_line(&t, ab).start(), Point3::new(0.0, 1.0, 0.0));
        assert_eq!(curve_line(&t, ab).end(), Point3::new(2.0, 1.0, 0.0));
        assert_eq!(point_at(&t, b), Point3::new(2.0, 1.0, 0.0));
        assert!(point_refs_of(&t, arc).contains(&b));
        match curve_geometry(&t, arc) {
            CurveGeometry::Arc(a) => {
                assert!(a.center().distance_to(Point3::new(3.0, 0.0, 0.0)) <= 1e-12);
                assert!((a.radius() - std::f64::consts::SQRT_2).abs() <= 1e-12);
                assert!(a.start_point().distance_to(Point3::new(2.0, 1.0, 0.0)) <= 1e-12);
                let far = Point3::new(3.0, -std::f64::consts::SQRT_2, 0.0);
                assert!(a.end_point().distance_to(far) <= 1e-12);
                assert!(point_at(&t, arc_end).distance_to(far) <= 1e-12);
            }
            other => panic!("not an arc: {other:?}"),
        }
        // Along the line it can stretch.
        s.move_entities(&[SketchEntityArg::Entity(line)], &translation_by(1.0, 0.0))
            .expect("drag");
        assert_eq!(curve_line(&s, line).end(), Point3::new(3.0, 0.0, 0.0));
    }

    #[test]
    fn a_rotation_removes_the_axis_relations_of_the_moved_geometry() {
        let mut s = sketch();
        let (ab, bc, _) = ab_bc(&mut s);
        s.add_vertical(Some(bc)).expect("vertical");
        s.add_horizontal(Some(ab)).expect("horizontal");
        let refs = point_refs_of(&s, bc);
        s.add_distance_dimension(
            refs[0],
            refs[1],
            crate::dimensions::DimensionOrientations::Vertical,
            Point3::new(3.0, 1.0, 0.0),
            true,
        )
        .expect("vertical dimension");
        let turn = Matrix4::rotation(
            std::f64::consts::FRAC_PI_2,
            Vector3::Z,
            Point3::new(2.0, 0.0, 0.0),
        );
        s.move_entities(&[SketchEntityArg::Entity(bc)], &turn)
            .expect("rotate");
        assert!(
            !s.constraints()
                .iter()
                .any(|c| matches!(c, GeometricConstraint::Vertical { .. }))
        );
        assert!(s.dimensions().is_empty());
        // AB's own horizontal constraint stays.
        assert!(
            s.constraints()
                .iter()
                .any(|c| matches!(c, GeometricConstraint::Horizontal { line } if *line == ab))
        );
        let end = curve_line(&s, bc).end();
        assert!(end.distance_to(Point3::new(0.0, 0.0, 0.0)) < 1e-12);
    }

    /// A conic whose rho is inside (0, 1) but whose NURBS weight the kernel refuses is
    /// reported, not a panic; so is a transform that sends a conic out of range.
    #[test]
    fn conic_with_an_extreme_rho_or_collinear_points_is_created_unbuilt() {
        let mut s = sketch();
        let unbuilt = |s: &Sketch, id| {
            matches!(
                curve_geometry(s, id),
                CurveGeometry::Conic { nurbs: None, .. }
            )
        };
        for rho in [1e-310, 1e-12, 1.0 - 1e-12] {
            let id = s
                .add_conic(
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(4.0, 0.0, 0.0),
                    Point3::new(2.0, 2.0, 0.0),
                    rho,
                )
                .expect("created");
            assert!(unbuilt(&s, id), "rho {rho}");
        }
        let id = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
                0.5,
            )
            .expect("created");
        assert!(unbuilt(&s, id));
        // Just inside the kernel's range the curve is built.
        let id = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                1e-10,
            )
            .expect("created");
        assert!(!unbuilt(&s, id));
    }

    #[test]
    fn a_conic_with_a_point_that_is_not_finite_is_not_built() {
        let a = Point3::new(0.0, 0.0, 0.0);
        let b = Point3::new(4.0, 0.0, 0.0);
        let far = Point3::new(f64::INFINITY, 2.0, 0.0);
        assert!(conic_nurbs(a, far, b, 0.5).is_none());
        assert!(conic_nurbs(far, Point3::new(2.0, 2.0, 0.0), b, 0.5).is_none());
        assert!(conic_nurbs(a, Point3::new(2.0, f64::NAN, 0.0), b, 0.5).is_none());
    }

    #[test]
    fn a_conic_span_moving_at_uneven_speeds_gets_a_knot() {
        // Start (0,0), apex (0.1,0.3), end (4,0), ρ = 0.5: the apex is under a tenth as far
        // from the start as from the end, so one knot goes in, nearer the faster end.
        let (a, t, b) = (
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.1, 0.3, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        );
        let n = conic_nurbs(a, t, b, 0.5).expect("conic");
        let l = 4.014_471_269_328_208;
        let knots = n.knots();
        assert_eq!(knots.len(), 7);
        for (k, want) in knots
            .iter()
            .zip([0.0, 0.0, 0.0, 3.125_724_812_146_979_4, l, l, l])
        {
            assert!((k - want).abs() < 1e-12, "{knots:?}");
        }
        let want = [
            a,
            Point3::new(0.077_861_431_865_971_39, 0.233_584_295_597_914_16, 0.0),
            Point3::new(3.136_595_842_772_884, 0.066_415_704_402_085_84, 0.0),
            b,
        ];
        for (p, w) in n.control_points().iter().zip(want) {
            assert!(p.distance_to(w) < 1e-12, "{p:?} vs {w:?}");
        }
        assert!(
            n.weights()
                .is_none_or(|w| w.iter().all(|x| (x - 1.0).abs() < 1e-12))
        );
        // The shape is the unsplit conic's (a parabola here).
        let plain = NurbsCurve3::create_rational(
            &[a, t, b],
            2,
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[1.0, 1.0, 1.0],
            false,
        )
        .expect("plain");
        for i in 0..=16 {
            let u = l * f64::from(i) / 16.0;
            let d = n.eval_at(u, 0)[0];
            let p = Point3::new(d[0], d[1], d[2]);
            let q = plain.eval_at(plain.closest_parameter(p), 0)[0];
            assert!(p.distance_to(Point3::new(q[0], q[1], q[2])) < 1e-9);
        }
        // An even conic gets none, and a ρ within 1e-10 of ½ is ½.
        let even = conic_nurbs(a, Point3::new(2.0, 2.0, 0.0), b, 0.5 + 5e-11).expect("conic");
        assert_eq!(even.knots().len(), 6);
        assert_eq!(even.weights(), Some(vec![1.0, 1.0, 1.0]));
    }

    #[test]
    fn scaling_a_conic_past_the_float_range_fails() {
        let mut s = sketch();
        let conic = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                0.5,
            )
            .expect("conic");
        let err = s
            .scale_entities(&[conic], Some(Point3::new(-1.0, 0.0, 0.0)), f64::MAX)
            .expect_err("overflow");
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        let refs = point_refs_of(&s, conic);
        assert_eq!(point_at(&s, refs[0]), Point3::new(0.0, 0.0, 0.0));
    }
}

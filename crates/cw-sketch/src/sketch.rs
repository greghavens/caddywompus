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
    SketchPoint, SketchText, TextPlane,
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
/// live geometry at use time, as Fusion does (checked 2026-12-21: a handle reads the point's
/// current coordinates).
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

/// A point-like input in a mirror call (§6.6). Fusion does not skip bad entries; every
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
    /// is not returned.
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
    fn remove_entity_at(&mut self, index: usize) {
        let id = self.entities[index].id();
        self.entities.remove(index);
        self.constraints.retain(|c| !c.entities().contains(&id));
        // Dimensions dimensioning the deleted entity go with it (§10; the dangling-
        // reference invariant extends to the dimensions store — item 66).
        self.dimensions.retain(|d| !d.kind.references(id));
        for entity in &mut self.entities {
            if let SketchEntity::Curve(c) = entity {
                c.point_refs.retain(|r| *r != id);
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
    /// (recomputed on each call); enumeration order is the engine's (§22.4/§22.5,
    /// item 67).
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
    /// A MidPoint constraint is created between a point and the new line. Checked
    /// (2026-12-21): for a raw Point3D input Fusion makes a sketch point at the line's middle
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
        // the midpoint's location otherwise (DT — UNCERTAIN register).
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
        // a NaN radius here; Fusion's `radius <= 0` test lets NaN through and the failure
        // surfaces later (not individually checked).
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
        let circle = Circle3D::create_by_center(center, Vector3::Z, radius)
            .map_err(|_| SketchError::InvalidGeometry("circle"))?;
        let center_id = self.point_for(center_shared, center);
        Ok(self.push_curve(
            CurveKind::Circle,
            CurveGeometry::Circle(circle),
            vec![center_id],
        ))
    }

    /// `SketchArcs::addByCenterStartSweep(centerPoint, startPoint, sweepAngle)` — matches the
    /// reference behaviour: radius = |start − centre|; `sweepAngle` in radians, positive =
    /// CCW; the arc is parallel to the sketch X-Y (stored normal +Z). Validation order: either
    /// required null → code 3 `InvalidArgument("")` (the rejection names no single argument);
    /// a foreign SketchPoint handle then fails with code 2
    /// `InternalValidation("center_point_foreign")` / `"start_point_foreign"`. A negative
    /// sweep still gives a CCW arc, from the computed end back to the given start — the stored
    /// start/end are swapped relative to the inputs, so a SketchPoint passed as "start"
    /// becomes the arc's endSketchPoint. The point refs are stored in geometric order
    /// [centre, stored start, stored end]: the point list is (centre, given start, computed
    /// end) for a non-negative sweep and (centre, computed end, given start) for a negative
    /// one, so the computed end carries no SketchPoint — a fresh point at its position — and
    /// the given start's SketchPoint becomes the arc's end point in the negative case. A zero
    /// sweep is not rejected up front; Fusion's outcome is DT (registered), the crate reports
    /// a geometry error.
    pub fn add_arc_by_center_start_sweep(
        &mut self,
        center_point: Option<PointArg>,
        start_point: Option<PointArg>,
        sweep_angle: f64,
    ) -> Result<EntityId, SketchError> {
        // Nulls first (both the generic argument rejection), then the ownership checks.
        let center_arg = center_point.ok_or(SketchError::InvalidArgument(""))?;
        let start_arg = start_point.ok_or(SketchError::InvalidArgument(""))?;
        let (center, center_shared) = self.resolve_owned(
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
        let radius = start.distance_to(center);
        if radius <= 0.0 {
            // start == centre: no radius. Not individually verified — registered.
            return Err(SketchError::InvalidArgument("radius"));
        }
        // Reference direction: centre → start. Perpendicular to +Z only when the start lies
        // in the sketch plane through the centre; a non-perpendicular input fails the frame
        // check (registered).
        let reference = (start - center).normalized();
        let (start_angle, end_angle) = if sweep_angle >= 0.0 {
            (0.0, sweep_angle)
        } else {
            // Negative sweep: the arc runs CCW from the computed end (angle = sweep) back to
            // the given start (angle 0).
            (sweep_angle, 0.0)
        };
        let arc = Arc3D::create_by_center(
            center,
            Vector3::Z,
            reference,
            radius,
            start_angle,
            end_angle,
        )
        .map_err(|_| SketchError::InvalidGeometry("arc"))?;
        let center_id = self.point_for(center_shared, center);
        // Point sharing (§2.3 / §8.3): the refs follow the point list in geometric order —
        // (centre, given start, computed end) for a non-negative sweep, so the computed end
        // carries a fresh point; (centre, computed end, given start) for a negative sweep, so
        // the computed end still carries the fresh point and the given start's SketchPoint
        // becomes the arc's end point. Fresh points are created in the point list's order.
        let point_refs = if sweep_angle >= 0.0 {
            let given_start_id = self.point_for(start_shared, start);
            let end_point = arc.end_point();
            vec![center_id, given_start_id, self.add_raw_point(end_point)]
        } else {
            let computed_end_id = self.add_raw_point(arc.start_point());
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
    /// If endPoint is not on the circle, Fusion builds the circle from (centre, normal,
    /// |start − centre|), takes its closest point to the given end — the radial projection
    /// along the centre→end ray — and shares the caller's SketchPoint only when the computed
    /// point equals the given one within the tolerance; otherwise the passed point is not
    /// shared and a fresh point is created at the projected position (checked 2026-12-21).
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
        let tol = Tolerance::GLOBAL;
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
        // A supplied zero-length normal (Fusion's zero-length threshold for this check is
        // not known — modelled with the global tolerance). The normal is normalised before
        // any angle is computed, so its magnitude cannot change the arc.
        let normal = normal.unwrap_or(Vector3::Z);
        if normal.is_zero_length_with(tol) {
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
        let end_on_circle = (end.distance_to(center) - radius).abs() <= tol.equal_point;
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
        let arc =
            Arc3D::create_by_center(center, normal, reference, radius, start_angle, end_angle)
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

    /// `Sketch::mirror(sketchEntities, mirrorLine)` — spec §6.6. Every input check fails the
    /// whole call with code 3 and an empty result (the crate returns `Err`; the API-level
    /// empty array is §2.4), checked in this order:
    ///
    /// 1. empty array; 2. null mirrorLine; 3. a null entry; 4. an entry that is neither a
    ///    SketchPoint nor a SketchCurve (a SketchText is rejected); 5. an entry from another
    ///    sketch — Fusion validates the entries in input order before it
    ///    resolves the axis; 6. a mirrorLine of an unsupported type; 7. a mirrorLine that
    ///    cannot be projected or does not reduce to a line in the sketch plane; 8. a
    ///    SketchLine mirrorLine from another sketch; 9. a mirrorLine that also appears in
    ///    `sketchEntities`.
    ///
    /// Copies get fresh flags (not the source's flags — the exact values are DT, registered).
    /// A SymmetryConstraint is added between each original and its mirror (for lines the
    /// constraints attach to the endpoint SketchPoints — registered). The return is the
    /// direct mirrors in input order, then every auxiliary SketchPoint the operation created
    /// (line endpoints, arc/circle centres); the order of the auxiliary points among
    /// themselves is U-88. For a non-SketchLine mirrorLine, every call adds a fresh axis line
    /// to the sketch; the axis line is not returned.
    pub fn mirror(
        &mut self,
        entities: &[MirrorInput],
        mirror_line: Option<MirrorLineArg>,
    ) -> Result<Vec<EntityId>, SketchError> {
        // --- Check order (§6.6); every failure leaves the sketch untouched. ---
        if entities.is_empty() {
            return Err(SketchError::MirrorInput("empty_input"));
        }
        let mirror_line = mirror_line.ok_or(SketchError::MirrorInput("null_mirror_line"))?;

        // Entries first: Fusion validates every entry in input order before it resolves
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
                    // curve) both fail here, in Fusion's order.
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

        // Build every mirror before any mutation: a reflection the geometry kernel refuses
        // (a conic whose rebuilt NURBS is invalid, a frame that overflows) fails the call
        // with the sketch untouched.
        let mut mirrors = Vec::with_capacity(sources.len());
        for src in &sources {
            mirrors.push(mirror_entity(src, axis_point, axis_dir)?);
        }

        // --- All checks passed: mutate. ---
        let mut out = Vec::with_capacity(entities.len());
        let mut auxiliary = Vec::new();
        // Side effect: a non-SketchLine source adds a fresh axis line to the sketch on every
        // call; it is not returned (§6.6).
        if let MirrorLineArg::Projected { point, direction } = mirror_line {
            let end = point + direction;
            self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(point, end)),
                Vec::new(),
            );
        }
        // A repeated input entity mirrors again but shares the first mirror's auxiliary
        // points (§22.1: repeating a line returns two mirrored lines and just one pair of
        // endpoints).
        let mut aux_by_source: Vec<(EntityId, Vec<EntityId>)> = Vec::new();
        for (src, (mirror, aux_positions)) in sources.iter().zip(mirrors) {
            // The mirrored curve references fresh mirrored points (§6.6 auxiliary points:
            // line endpoints, arc/circle centres); each position becomes a fresh SketchPoint.
            // The order of the auxiliary points among themselves is U-88; this crate groups
            // them per source, in input order.
            let point_refs = match aux_by_source.iter().find(|(id, _)| *id == src.id()) {
                Some((_, ids)) => ids.clone(),
                None => {
                    let mut ids = Vec::with_capacity(aux_positions.len());
                    for p in aux_positions {
                        let pid = self.add_raw_point(p);
                        ids.push(pid);
                        auxiliary.push(pid);
                    }
                    aux_by_source.push((src.id(), ids.clone()));
                    ids
                }
            };
            let mut mirror = mirror;
            let id = self.alloc();
            mirror.set_id(id);
            if let SketchEntity::Curve(c) = &mut mirror {
                c.point_refs = point_refs;
            }
            out.push(id);
            self.entities.push(mirror);
            self.constraints.push(GeometricConstraint::Symmetry {
                first: src.id(),
                second: id,
            });
        }
        out.extend(auxiliary);
        Ok(out)
    }

    // ------------------------------------------------------------------
    // §6.5 editing methods (move/copy/scale + the bulk state setters)
    // ------------------------------------------------------------------

    /// `Sketch::move(sketchEntities, transform)` — §6.5. Applies a rigid-plus-uniform-scale
    /// transform to the entities in place; the supported way to move and rotate text.
    /// Validation (§6.5): an empty collection or a transform that is not
    /// rigid-plus-uniform-scale (non-uniform scale or shear) fails with code 3; the
    /// unusable entries (null, foreign, an id that does not resolve) are filtered — the
    /// call fails only when nothing usable remains. In Fusion the solver still enforces the
    /// existing constraints, so a move a constraint forbids fails or is limited (U-24:
    /// partial motion with a fixed line measured); this crate records the geometry edit
    /// without solving — the record-without-moving divergence of the constraint creators
    /// (the solver is absent from the crate's scope).
    pub fn move_entities(
        &mut self,
        entities: &[SketchEntityArg],
        transform: &Matrix4,
    ) -> Result<(), SketchError> {
        if entities.is_empty() {
            return Err(SketchError::EditInput("empty_entities"));
        }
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
        // with them and the curves sharing those points stay attached; a degenerate result
        // or an attachment that cannot follow fails the whole call atomically.
        let plan = self.plan_transform(&edits, transform)?;
        self.commit_plan(plan);
        Ok(())
    }

    /// `Sketch::copy(sketchEntities, transform, targetSketch)` — §6.5. Duplicates the
    /// entities with the transform applied, into this sketch (`targetSketch` = null) or
    /// into `targetSketch`; the entities must all belong to this sketch. Validation
    /// (§6.5): an empty collection or a non-similarity transform fails with code 3;
    /// every entry must be a usable sketch entity of this sketch (null or foreign fails).
    /// The copies keep the originals' flags (UNCERTAIN item 43). Constraints whose
    /// entities are all copied are remapped onto the copies — every geometric-constraint
    /// kind the crate carries is similarity-invariant, so Fusion's copied-when-they-
    /// remain-valid-under-the-transform rule drops nothing here; its worked example is a
    /// horizontal dimension under a rotation, and dimensions are §10 (not represented
    /// yet). Constraints touching entities outside the copied set stay with the originals.
    /// Point references remap to copied points; a reference to a point that was not copied
    /// is dropped (no dangling references). The returned ids are the copies', in input
    /// order.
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
        // Constraints between copied entities: remapped onto the copies (item 43), when they
        // stay valid under the transform (§6.5): a horizontal or vertical constraint is
        // dropped when the transform turns the sketch axes.
        let keeps_axes = {
            let x = transform.transform_vector(Vector3::X);
            x.cross(Vector3::X).length() <= 1e-12 * x.length()
        };
        let remap = remap_pairs(&sources, &ids);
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
        Ok(out)
    }

    /// `Sketch::scale(sketchEntities, referencePoint, scaleFactor)` — §6.5. Uniform scale
    /// of points and curves about the reference point. Validation (§6.5), checked in
    /// this order, each failing with code 3: an empty/null entity array; a null
    /// referencePoint; `scaleFactor <= 0`; an entry from another sketch; a `SketchText`
    /// entry; a fixed entry (`isFixed`); and finally nothing left to scale.
    pub fn scale_entities(
        &mut self,
        entities: &[EntityId],
        reference_point: Option<Point3>,
        scale_factor: f64,
    ) -> Result<(), SketchError> {
        if entities.is_empty() {
            return Err(SketchError::EditInput("empty_entities"));
        }
        let reference = reference_point.ok_or(SketchError::EditInput("null_reference_point"))?;
        if !reference.x.is_finite() || !reference.y.is_finite() || !reference.z.is_finite() {
            return Err(SketchError::EditInput("nonfinite_reference_point"));
        }
        if !scale_factor.is_finite() || scale_factor <= 0.0 {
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
    /// construction toggle/set over the collection. Entries that are not curves of this
    /// sketch are skipped — Fusion's typed collection cannot pass them and the crate's
    /// id-based collection cannot distinguish them (UNCERTAIN item 46); an empty
    /// collection is a no-op.
    pub fn set_construction_state(
        &mut self,
        curves: &[EntityId],
        state: SketchCurveConstructionState,
    ) {
        for id in curves {
            if let Some(SketchEntity::Curve(c)) = self.entities.iter_mut().find(|e| e.id() == *id) {
                c.is_construction = match state {
                    SketchCurveConstructionState::Toggle => !c.is_construction,
                    SketchCurveConstructionState::Construction => true,
                    SketchCurveConstructionState::Normal => false,
                };
            }
        }
    }

    /// `Sketch::setCenterlineState(sketchLines, centerlineState)` — §6.5. Bulk centerline
    /// toggle/set over the collection; the state is the §6.5 centerline flag (U-35: it
    /// leaves the construction flag and the profile participation unchanged). Entries
    /// that are not curves are skipped (item 46); an empty collection is a no-op.
    pub fn set_centerline_state(&mut self, lines: &[EntityId], state: SketchLineCenterlineState) {
        for id in lines {
            if let Some(SketchEntity::Curve(c)) = self.entities.iter_mut().find(|e| e.id() == *id) {
                c.is_centerline = match state {
                    SketchLineCenterlineState::Toggle => !c.is_centerline,
                    SketchLineCenterlineState::Centerline => true,
                    SketchLineCenterlineState::Normal => false,
                };
            }
        }
    }

    /// `SketchCurve::split(splitPoint, createConstraints)` — spec §7.2. For lines and arcs
    /// (open, non-spline curves) the result is 2 curves: the original, now ending at the
    /// split, and one newly created curve; both are returned (order is U-32). A closed curve
    /// (circle, or an arc geometrically closed as a full turn) is not split: the collection is
    /// empty. Splines: neither returned curve is the
    /// original — the original is removed and two new splines replace it; the crate builds no
    /// splines, so spline splits are a registered divergence (empty result).
    ///
    /// `createConstraints` adds the verified boundary constraints: splitting an arc adds a
    /// Concentric constraint between the original and the new piece; splitting
    /// a line adds none (the reference only transfers existing constraints). A split at an
    /// endpoint, off the curve, or at an unknown id is a registered DT: endpoints and
    /// off-curve points are no-ops (empty result) — an arc pick must lie on
    /// the evaluated arc, not merely inside its angular range — unknown ids are errors.
    pub fn split(
        &mut self,
        curve_id: EntityId,
        split_point: Point3,
        create_constraints: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        let index = match self.entity_index(curve_id) {
            Some(i) => i,
            None => return Err(SketchError::InvalidArgument("curve")),
        };
        if !matches!(self.entities[index], SketchEntity::Curve(_)) {
            return Err(SketchError::InvalidArgument("curve"));
        }
        // A non-finite pick is rejected before any edit: it would poison the parameter
        // comparison below (every NaN comparison is false) and commit NaN geometry.
        if !all_finite(split_point) {
            return Err(SketchError::InvalidArgument("splitPoint"));
        }
        let tol = Tolerance::GLOBAL.equal_point;
        // Clone the target geometry, split it, then commit.
        let kind = match &self.entities[index] {
            SketchEntity::Curve(c) => c.kind,
            _ => unreachable!(),
        };
        let geometry = match &self.entities[index] {
            SketchEntity::Curve(c) => c.curve.clone(),
            _ => unreachable!(),
        };
        let split = match geometry {
            CurveGeometry::Line(line) => {
                let (start, end) = (line.start(), line.end());
                let dir = end - start;
                let dd = dir.dot(dir);
                if dd <= 0.0 {
                    return Ok(vec![]); // zero-length: nothing to split
                }
                let t = (split_point - start).dot(dir) / dd;
                if t <= 0.0 || t >= 1.0 {
                    return Ok(vec![]); // endpoint or beyond: no-op (DT registered)
                }
                let p = start + dir * t;
                // Distance to the segment: the point must lie on the line.
                if p.distance_to(split_point) > tol {
                    return Ok(vec![]);
                }
                Some((
                    CurveGeometry::Line(SketchLine::new(start, p)),
                    CurveGeometry::Line(SketchLine::new(p, end)),
                ))
            }
            CurveGeometry::Arc(arc) => {
                // A geometrically closed arc (full turn) is a closed curve: nothing is split
                // (§7.2 closed-curve rule). Arc3D accepts a full turn — and the sweep creator
                // can produce one with a 2π angle — so reject it before the angle arithmetic
                // would split it as an open arc. Within the global tolerance of a whole turn
                // the arc is indistinguishable from closed.
                let tau = std::f64::consts::TAU;
                if arc.sweep() >= tau - tol {
                    return Ok(vec![]);
                }
                // The split point must lie on the evaluated arc; split at its angle.
                let normal = arc.normal();
                let reference = arc.reference_vector();
                let b = normal.cross(reference);
                let offset = split_point - arc.center();
                let t = offset.dot(b).atan2(offset.dot(reference));
                let sweep = arc.sweep();
                let from_start = cw_geom::conventions::arc_sweep(arc.start_angle(), t);
                if from_start > sweep + tol {
                    return Ok(vec![]); // not on the arc (registered)
                }
                // The angle test alone accepts points off the circle or off the arc's plane —
                // (2,2,5) has an inside angle for a quarter unit arc — so also require the
                // positional distance to the arc to be within the global point tolerance.
                // Arc3D stores a unit, perpendicular frame, so the circle point at the pick's
                // angle is centre + r(cos t · reference + sin t · normal × reference); the
                // pick's out-of-plane component drops out of both dot products above.
                let on_circle = arc.center()
                    + reference * (arc.radius() * t.cos())
                    + b * (arc.radius() * t.sin());
                if on_circle.distance_to(split_point) > tol {
                    return Ok(vec![]);
                }
                if from_start <= tol || sweep - from_start <= tol {
                    return Ok(vec![]); // endpoint: degenerate piece (DT registered)
                }
                let original = Arc3D::create_by_center(
                    arc.center(),
                    normal,
                    reference,
                    arc.radius(),
                    arc.start_angle(),
                    t,
                )
                .map_err(|_| SketchError::InvalidGeometry("arc"))?;
                let new_arc = Arc3D::create_by_center(
                    arc.center(),
                    normal,
                    reference,
                    arc.radius(),
                    t,
                    arc.end_angle(),
                )
                .map_err(|_| SketchError::InvalidGeometry("arc"))?;
                Some((CurveGeometry::Arc(original), CurveGeometry::Arc(new_arc)))
            }
            // Closed curves: nothing is split (§7.2). Ellipses, elliptical arcs, conics and
            // splines: registered divergences (the crate does not split these kinds).
            CurveGeometry::Circle(_)
            | CurveGeometry::Ellipse(_)
            | CurveGeometry::EllipticalArc(_)
            | CurveGeometry::Conic { .. }
            | CurveGeometry::ControlPointSpline { .. }
            | CurveGeometry::FittedSpline { .. }
            | CurveGeometry::FixedSpline { .. } => return Ok(vec![]),
        };
        let Some((original_geometry, new_geometry)) = split else {
            return Ok(vec![]);
        };
        // Commit: the original keeps its id and now ends at the split; the new curve is
        // appended. Point references follow the geometry: each piece keeps the reference
        // for its kept end. A line's refs are [start, end]: the original keeps its start
        // reference and drops its stale end reference (the end moved to the split); the
        // new piece, which ends where the original ended, inherits that end reference.
        // An arc's refs are [centre, stored start, stored end] in geometric order (§8.3):
        // the original keeps centre and stored start (its end moved to the split), and
        // the new piece inherits the stored end reference. Whether Fusion also associates
        // the centre SketchPoint with the new piece is unverified; the crate gives it to
        // the original only.
        let old_refs = match &self.entities[index] {
            SketchEntity::Curve(c) => c.point_refs.clone(),
            _ => unreachable!(),
        };
        let (original_refs, new_refs) = if kind == CurveKind::Line {
            (
                old_refs.first().copied().into_iter().collect(),
                old_refs.get(1).copied().into_iter().collect(),
            )
        } else {
            (
                old_refs.iter().take(2).copied().collect(),
                old_refs.get(2).copied().into_iter().collect(),
            )
        };
        if let SketchEntity::Curve(c) = &mut self.entities[index] {
            c.curve = original_geometry;
            c.point_refs = original_refs;
        }
        let new_id = self.push_curve(kind, new_geometry, new_refs);
        if create_constraints && kind == CurveKind::Arc {
            // Splitting an arc ties the two pieces with a Concentric constraint (checked
            // 2026-12-21: matches the reference behaviour for arcs); a line split adds
            // no constraint — the reference only transfers the original's constraints.
            self.constraints.push(GeometricConstraint::Concentric {
                first: curve_id,
                second: new_id,
            });
        }
        Ok(vec![curve_id, new_id])
    }

    /// `SketchCurve::trim(segmentPoint, createConstraints)` — spec §7.2. Removes the segment,
    /// bounded by intersections with other curves, that is nearest the point:
    ///
    /// - (a) trimming the start or end portion of a line modifies the original and returns it;
    /// - (b) trimming the middle of such a curve deletes the original and returns two new
    ///   curves;
    /// - (c) trimming any portion of a closed curve deletes it and returns one new curve;
    /// - (d) any spline, ellipse, elliptical arc or conic trim deletes the original and
    ///   returns new curve(s) — registered divergence (empty result; the crate does not
    ///   rebuild these kinds);
    /// - (e) a curve with no intersections is deleted, and an empty collection is returned.
    ///
    /// Boundaries are finite 3D intersections, each paired with the cutter curve that
    /// produced it; they are sorted and deduplicated on the target's parameter domain and,
    /// for a circle target, the cyclic neighbours are selected. The constraint kinds are
    /// verified: an end cut adds a Coincident constraint at the cut junction (the reference
    /// ties a point at the cut to the kept curve; the crate ties the kept curve to its
    /// cutter — it creates no point entity), a middle line cut adds a Collinear constraint
    /// between the two pieces, and a circle trim adds one Coincident per arc
    /// endpoint. The replacement geometry is built before the original is deleted. A
    /// non-finite pick is rejected before any edit. Boundary computation covers line targets
    /// bounded by line and circle curves, and circle targets bounded by line and circle
    /// curves; arc targets and arc/spline cutters are registered divergences (arcs are
    /// ignored as cutters). The returned order is U-32.
    pub fn trim(
        &mut self,
        curve_id: EntityId,
        segment_point: Point3,
        create_constraints: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        // A non-finite pick is rejected before any edit: a NaN parameter makes every
        // comparison false and would drive the boundary search into its fallbacks.
        if !all_finite(segment_point) {
            return Err(SketchError::InvalidArgument("segmentPoint"));
        }
        let index = match self.entity_index(curve_id) {
            Some(i) => i,
            None => return Err(SketchError::InvalidArgument("curve")),
        };
        let kind = match &self.entities[index] {
            SketchEntity::Curve(c) => c.kind,
            _ => return Err(SketchError::InvalidArgument("curve")),
        };
        // Intersections of the target with every other curve, each paired with its cutter
        // (splines and arc boundaries ignored — registered).
        let boundaries = self.boundaries_for(curve_id);
        if boundaries.is_empty() {
            // Case (e): no intersections — deleted, empty collection.
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        match kind {
            CurveKind::Line => {
                let line = match &self.entities[index] {
                    SketchEntity::Curve(c) => match &c.curve {
                        CurveGeometry::Line(l) => *l,
                        _ => return Ok(vec![]),
                    },
                    _ => return Ok(vec![]),
                };
                let old_refs = match &self.entities[index] {
                    SketchEntity::Curve(c) => c.point_refs.clone(),
                    _ => return Ok(vec![]),
                };
                let (start, end) = (line.start(), line.end());
                let dir = end - start;
                let dd = dir.dot(dir);
                if dd <= 0.0 {
                    self.remove_entity_at(index);
                    return Ok(vec![]);
                }
                // Parameter of the nearest point to segmentPoint along the line.
                let ts = (segment_point - start).dot(dir) / dd;
                // Boundaries on the target's parameter domain, sorted and deduplicated.
                let mut sorted: Vec<(f64, EntityId)> = boundaries;
                sorted.retain(|(t, _)| (0.0..=1.0).contains(t));
                sorted.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
                let bounds = dedupe_boundaries(sorted);
                if bounds.is_empty() {
                    self.remove_entity_at(index);
                    return Ok(vec![]);
                }
                // The two intersections bounding the segment nearest ts.
                let first = bounds[0];
                let last = *bounds.last().expect("non-empty");
                if ts <= first.0 {
                    // Case (a): start portion removed — the original keeps [first, end].
                    let p = start + dir * first.0;
                    if let SketchEntity::Curve(c) = &mut self.entities[index] {
                        c.curve = CurveGeometry::Line(SketchLine::new(p, end));
                        // The start reference is stale (the start moved to the cut); the
                        // end reference still describes the kept end.
                        c.point_refs = old_refs.get(1).copied().into_iter().collect();
                    }
                    if create_constraints {
                        // The cut junction: the new end lies on its cutter.
                        self.constraints.push(GeometricConstraint::Coincident {
                            first: curve_id,
                            second: first.1,
                        });
                    }
                    return Ok(vec![curve_id]);
                }
                if ts >= last.0 {
                    // Case (a): end portion removed — the original keeps [start, last].
                    let p = start + dir * last.0;
                    if let SketchEntity::Curve(c) = &mut self.entities[index] {
                        c.curve = CurveGeometry::Line(SketchLine::new(start, p));
                        // The end reference is stale; the start reference still describes
                        // the kept end.
                        c.point_refs = old_refs.first().copied().into_iter().collect();
                    }
                    if create_constraints {
                        self.constraints.push(GeometricConstraint::Coincident {
                            first: curve_id,
                            second: last.1,
                        });
                    }
                    return Ok(vec![curve_id]);
                }
                // The bounding pair: the intersections just below and just above ts. ts is
                // strictly between first and last here, so both searches succeed; the
                // fallback keeps the search total without an unchecked assumption.
                let below = bounds
                    .iter()
                    .rev()
                    .find(|(t, _)| *t <= ts)
                    .copied()
                    .unwrap_or(first);
                let above = bounds.iter().find(|(t, _)| *t >= ts).copied();
                let (lo, c_lo) = below;
                let hi = above.map_or(1.0, |(t, _)| t);
                let p_lo = start + dir * lo;
                let p_hi = start + dir * hi;
                // Case (b): middle removed — build the pieces first, then delete the
                // original. Each piece keeps the point reference for its kept end.
                let mut left = None;
                let mut right = None;
                if lo > 0.0 {
                    left = Some(self.push_curve(
                        CurveKind::Line,
                        CurveGeometry::Line(SketchLine::new(start, p_lo)),
                        old_refs.first().copied().into_iter().collect(),
                    ));
                }
                if hi < 1.0 {
                    right = Some(self.push_curve(
                        CurveKind::Line,
                        CurveGeometry::Line(SketchLine::new(p_hi, end)),
                        old_refs.get(1).copied().into_iter().collect(),
                    ));
                }
                self.remove_entity_at(index);
                if create_constraints {
                    // The middle cut ties the two pieces to each other with a collinear
                    // constraint (checked): the reference accepts the removed
                    // gap between them. A cut that reached the curve's end leaves a single
                    // piece, which keeps the per-piece coincident stand-in — collinear needs
                    // two curves.
                    if let (Some(l), Some(r)) = (left, right) {
                        self.constraints.push(GeometricConstraint::Collinear {
                            first: l,
                            second: r,
                        });
                    } else {
                        if let Some(l) = left {
                            self.constraints.push(GeometricConstraint::Coincident {
                                first: l,
                                second: c_lo,
                            });
                        }
                        if let (Some(r), Some((_, c_hi))) = (right, above) {
                            self.constraints.push(GeometricConstraint::Coincident {
                                first: r,
                                second: c_hi,
                            });
                        }
                    }
                }
                let mut out = Vec::new();
                out.extend(left);
                out.extend(right);
                Ok(out)
            }
            CurveKind::Circle => {
                // Case (c): any portion of a closed curve — delete it, return one new curve.
                // The boundary angles are normalised to [0, tau), sorted and deduplicated;
                // the cyclic interval containing the pick's angle is removed and the kept
                // arc runs CCW from the interval's end boundary to its start (the full
                // circle minus the removed portion). A pick exactly on a boundary belongs
                // to the interval starting there.
                let circle = match &self.entities[index] {
                    SketchEntity::Curve(c) => match &c.curve {
                        CurveGeometry::Circle(cir) => *cir,
                        _ => return Ok(vec![]),
                    },
                    _ => return Ok(vec![]),
                };
                let tau = std::f64::consts::TAU;
                let mut cuts: Vec<(f64, EntityId)> = boundaries
                    .iter()
                    .map(|(angle, cutter)| (angle.rem_euclid(tau), *cutter))
                    .collect();
                cuts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
                let mut bounds = dedupe_boundaries(cuts);
                // A last boundary coinciding with the first across the 0/tau seam is the
                // same cut seen from both sides.
                if bounds.len() >= 2 {
                    let (first, _) = bounds[0];
                    let (last, _) = *bounds.last().expect("non-empty");
                    if (tau - (last - first)).abs() <= Tolerance::GLOBAL.equal_point {
                        bounds.pop();
                    }
                }
                if bounds.len() < 2 {
                    // Fewer than two distinct boundaries: a tangent cut or a single cut —
                    // the degenerate choice (registered): delete, empty collection.
                    self.remove_entity_at(index);
                    return Ok(vec![]);
                }
                let n = bounds.len();
                let pick = angle_on_circle(&circle, segment_point).rem_euclid(tau);
                // The cyclic interval [b_i, b_{i+1}) containing the pick; the wrap interval
                // covers [b_{n-1}, tau) ∪ [0, b_0).
                let cut_index = (0..n)
                    .find(|&i| {
                        let lo = bounds[i].0;
                        if i + 1 < n {
                            pick >= lo && pick < bounds[i + 1].0
                        } else {
                            pick >= lo || pick < bounds[0].0
                        }
                    })
                    .unwrap_or(n - 1);
                let (a0, c0) = bounds[cut_index];
                let (a1, c1) = bounds[(cut_index + 1) % n];
                // Build the replacement arc BEFORE deleting the original; on failure the
                // sketch is untouched. The kept arc runs CCW from a1 to a0 (a0 + tau when
                // a0 falls before a1).
                let end_angle = if a0 >= a1 { a0 } else { a0 + tau };
                let arc = Arc3D::create_by_center(
                    circle.center(),
                    circle.normal(),
                    circle.reference_vector(),
                    circle.radius(),
                    a1,
                    end_angle,
                );
                match arc {
                    Ok(arc_geom) => {
                        self.remove_entity_at(index);
                        let new_id = self.push_curve(
                            CurveKind::Arc,
                            CurveGeometry::Arc(arc_geom),
                            Vec::new(),
                        );
                        if create_constraints {
                            // Each endpoint of the kept arc lies on the cutter that cut it
                            // there (the circle fixture's two coincidences: one per
                            // endpoint; the same cutter twice is acceptable).
                            self.constraints.push(GeometricConstraint::Coincident {
                                first: new_id,
                                second: c1,
                            });
                            self.constraints.push(GeometricConstraint::Coincident {
                                first: new_id,
                                second: c0,
                            });
                        }
                        Ok(vec![new_id])
                    }
                    Err(_) => Ok(vec![]),
                }
            }
            // Splines (case d), ellipses, elliptical arcs, conics and arcs: registered
            // divergences — the original is deleted per the spec but the crate cannot build
            // the replacement curves here; arcs are registered separately.
            CurveKind::Arc
            | CurveKind::Ellipse
            | CurveKind::EllipticalArc
            | CurveKind::Conic
            | CurveKind::ControlPointSpline
            | CurveKind::FittedSpline
            | CurveKind::FixedSpline => {
                self.remove_entity_at(index);
                Ok(vec![])
            }
        }
    }

    /// The intersection markers of the target curve with every other curve, each paired
    /// with the cutter's id: parameters on the target (0..1 for a line target, angles for a
    /// circle target). Splines and arc boundaries are registered divergences (ignored).
    fn boundaries_for(&self, target_id: EntityId) -> Vec<(f64, EntityId)> {
        let mut out = Vec::new();
        let target = match self.entity_by_id(target_id) {
            Some(SketchEntity::Curve(c)) => c,
            _ => return out,
        };
        for other in self.iter() {
            let other_curve = match other {
                SketchEntity::Curve(c) if c.id() != target_id => c,
                _ => continue,
            };
            match (&target.curve, &other_curve.curve) {
                (CurveGeometry::Line(l1), CurveGeometry::Line(l2)) => {
                    if let Some(t) = line_line_param(l1, l2) {
                        out.push((t, other_curve.id()));
                    }
                }
                (CurveGeometry::Line(l1), CurveGeometry::Circle(c2)) => {
                    for t in line_circle_params(l1, c2) {
                        out.push((t, other_curve.id()));
                    }
                }
                (CurveGeometry::Circle(c1), CurveGeometry::Line(l2)) => {
                    for p in circle_line_intersections(l2, c1) {
                        out.push((angle_on_circle(c1, p), other_curve.id()));
                    }
                }
                (CurveGeometry::Circle(c1), CurveGeometry::Circle(c2)) => {
                    for p in circle_circle_intersections(c1, c2) {
                        out.push((angle_on_circle(c1, p), other_curve.id()));
                    }
                }
                // Arc boundaries and spline boundaries: registered divergences.
                _ => {}
            }
        }
        out
    }
}

/// Mirror one entity about the line (axis_point, axis_dir) in the sketch plane: reflection
/// through the vertical plane containing the line (in-plane components reflect; z is kept —
/// the treatment of off-plane entities is DT, registered). Returns the mirrored entity (fresh
/// flags, id 0 — the caller assigns) and the positions of the auxiliary SketchPoints the
/// mirror creates (§6.6: line endpoints, arc/circle centres, spline fit points).
fn mirror_entity(
    e: &SketchEntity,
    axis_point: Point3,
    axis_dir: Vector3,
) -> Result<(SketchEntity, Vec<Point3>), SketchError> {
    // The mirror plane's normal: perpendicular to the axis within the sketch plane.
    let n = axis_dir.cross(Vector3::Z).normalized();
    let reflect = |p: Point3| -> Point3 {
        let v = p - axis_point;
        let d = v.dot(n);
        Point3::new(p.x - 2.0 * d * n.x, p.y - 2.0 * d * n.y, p.z)
    };
    let degenerate = SketchError::MirrorInput("degenerate_mirror");
    let mirrored = match e {
        SketchEntity::Point(p) => (
            SketchEntity::Point(SketchPoint {
                id: 0,
                name: None,
                point: reflect(p.point),
                is_fixed: false,
                is_reference: false,
                is_visible: true,
                is_projected: false,
            }),
            Vec::new(), // a point mirror is itself; no auxiliary points
        ),
        SketchEntity::Curve(c) => {
            let (geometry, aux) = match &c.curve {
                CurveGeometry::Line(l) => {
                    // Sketch lines mirror to sketch lines (zero-length stays valid).
                    let s = reflect(l.start());
                    let e2 = reflect(l.end());
                    (
                        CurveGeometry::Line(SketchLine::new(s, e2)),
                        vec![s, e2], // line endpoints
                    )
                }
                CurveGeometry::Arc(a) => {
                    // The reflected frame: transform_by preserves the reflected point set.
                    let m = reflection_matrix(axis_point, n);
                    let mut a2 = *a;
                    a2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    (CurveGeometry::Arc(a2), vec![a2.center()])
                }
                CurveGeometry::Circle(cir) => {
                    let m = reflection_matrix(axis_point, n);
                    let mut cir2 = *cir;
                    cir2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    (CurveGeometry::Circle(cir2), vec![cir2.center()])
                }
                CurveGeometry::Ellipse(el) => {
                    let m = reflection_matrix(axis_point, n);
                    let mut el2 = *el;
                    el2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    (CurveGeometry::Ellipse(el2), vec![el2.center()])
                }
                CurveGeometry::EllipticalArc(ea) => {
                    let m = reflection_matrix(axis_point, n);
                    let mut ea2 = *ea;
                    ea2.transform_by(&m).map_err(|_| degenerate.clone())?;
                    (CurveGeometry::EllipticalArc(ea2), vec![ea2.center()])
                }
                CurveGeometry::Conic {
                    rho,
                    control_points,
                    ..
                } => {
                    // Rebuild the rational NURBS from the reflected defining points with the
                    // same rho (§22.5 form). The auxiliary points are the three reflected
                    // defining points (UNCERTAIN — registered).
                    let reflected: Vec<Point3> =
                        control_points.iter().map(|p| reflect(*p)).collect();
                    (
                        CurveGeometry::Conic {
                            nurbs: conic_nurbs(reflected[0], reflected[1], reflected[2], *rho)
                                .map_err(|_| degenerate.clone())?,
                            rho: *rho,
                            control_points: reflected.clone(),
                        },
                        reflected,
                    )
                }
                CurveGeometry::ControlPointSpline {
                    degree,
                    control_points,
                    knots,
                } => (
                    CurveGeometry::ControlPointSpline {
                        degree: *degree,
                        control_points: control_points.iter().map(|p| reflect(*p)).collect(),
                        knots: knots.clone(),
                    },
                    Vec::new(), // registered: spline mirror auxiliary points (U-88)
                ),
                CurveGeometry::FittedSpline { degree, fit_points } => {
                    let reflected: Vec<Point3> = fit_points.iter().map(|p| reflect(*p)).collect();
                    (
                        CurveGeometry::FittedSpline {
                            degree: *degree,
                            fit_points: reflected.clone(),
                        },
                        reflected, // spline fit points
                    )
                }
                CurveGeometry::FixedSpline {
                    degree,
                    control_points,
                    knots,
                    weights,
                    fit_points,
                } => (
                    CurveGeometry::FixedSpline {
                        degree: *degree,
                        control_points: control_points.iter().map(|p| reflect(*p)).collect(),
                        knots: knots.clone(),
                        // Weights are scalars per control point; mirroring moves the points,
                        // the weights themselves are unchanged.
                        weights: weights.clone(),
                        fit_points: fit_points.iter().map(|p| reflect(*p)).collect(),
                    },
                    Vec::new(),
                ),
            };
            (
                SketchEntity::Curve({
                    let mut m = SketchCurve::fresh(0, c.kind, geometry, Vec::new());
                    // The geometry is the source's, so its ellipse labelling carries over.
                    m.ellipse_axes_swapped = c.ellipse_axes_swapped;
                    m
                }),
                aux,
            )
        }
        // Text cannot be a mirror input (§6.6 check 4); the variant is mirrored for
        // completeness with fresh flags.
        SketchEntity::Text(t) => (
            SketchEntity::Text(SketchText {
                id: 0,
                name: None,
                kind: t.kind,
                content: t.content.clone(),
                matrix: t.matrix,
                plane: t.plane,
                is_fixed: false,
                is_reference: false,
                is_visible: true,
            }),
            Vec::new(),
        ),
    };
    let finite = match &mirrored.0 {
        SketchEntity::Point(p) => all_finite(p.point),
        SketchEntity::Curve(c) => geometry_is_finite(&c.curve),
        SketchEntity::Text(_) => true,
    };
    if !finite {
        return Err(degenerate);
    }
    Ok(mirrored)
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
/// vector repeats each endpoint three times (`[0,0,0,1,1,1]`). This is the single-segment
/// rational Bézier form; the mirrored conic is rebuilt with the same rho and knots so the
/// geometry is preserved.
///
/// Fails when the kernel refuses the parts: a ρ inside (0, 1) can still give a weight ratio
/// beyond the kernel's limit (ρ = 1e-310 makes the middle weight about 1e-310), and a
/// transformed defining point can overflow to infinity. Callers build the curve before
/// they change the sketch, so the failure leaves it untouched.
pub(crate) fn conic_nurbs(
    start: Point3,
    apex: Point3,
    end: Point3,
    rho: f64,
) -> Result<NurbsCurve3, cw_geom::NurbsError> {
    let w_mid = rho / (1.0 - rho);
    NurbsCurve3::create_rational(
        &[start, apex, end],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[1.0, w_mid, 1.0],
        false,
    )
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
fn dedupe_boundaries(sorted: Vec<(f64, EntityId)>) -> Vec<(f64, EntityId)> {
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
fn line_line_param(l1: &SketchLine, l2: &SketchLine) -> Option<f64> {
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
fn line_circle_params(l: &SketchLine, c: &Circle3D) -> Vec<f64> {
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

/// The intersection points of the finite segment `l` with the circle `c`.
fn circle_line_intersections(l: &SketchLine, c: &Circle3D) -> Vec<Point3> {
    line_circle_params(l, c)
        .iter()
        .map(|&t| l.start() + l.direction() * t)
        .collect()
}

/// The angle on the circle `c` of the point `p` (p must lie on the circle), measured in the
/// circle's own frame from its reference direction.
fn angle_on_circle(c: &Circle3D, p: Point3) -> f64 {
    let offset = p - c.center();
    let b = c.normal().cross(c.reference_vector());
    offset.dot(b).atan2(offset.dot(c.reference_vector()))
}

/// The intersection points of the two circles. Circles whose planes do not coincide share
/// no isolated intersection point.
fn circle_circle_intersections(c1: &Circle3D, c2: &Circle3D) -> Vec<Point3> {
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
/// matrix, and a placement plane's origin moves as a point and its normal as a vector
/// (UNCERTAIN item 40 — Fusion's composition order is not recorded).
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
            match (&mut t2.matrix, &mut t2.plane) {
                (Some(matrix), _) => {
                    *matrix = *m * *matrix;
                }
                (_, Some(plane)) => {
                    let origin = m.transform_point(plane.origin());
                    let normal = m.transform_vector(plane.normal());
                    *plane = TextPlane::new(origin, normal);
                }
                _ => {}
            }
            Ok(SketchEntity::Text(t2))
        }
    }
}

/// The curve geometry transform of [`transform_entity`]. `transform_by` fails only on a
/// degenerate result (overflow or a non-finite/invalid radius); the failure fails the whole
/// §6.5 call atomically (`degenerate_transform`).
pub(crate) fn transform_curve(g: &CurveGeometry, m: &Matrix4) -> Result<CurveGeometry, SketchError> {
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
            let nurbs = conic_nurbs(moved[0], moved[1], moved[2], *rho)
                .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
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
        CurveGeometry::FittedSpline { degree, fit_points } => {
            let moved: Vec<Point3> = fit_points.iter().map(|p| m.transform_point(*p)).collect();
            Ok(CurveGeometry::FittedSpline {
                degree: *degree,
                fit_points: moved,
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
            // weights unchanged (UNCERTAIN item 42 — Fusion's treatment of a rational
            // spline's weights under a move is not recorded).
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
    let r = |e: EntityId| remap_of(remap, e).expect("all references copied");
    match c {
        GeometricConstraint::MidPoint { line, point } => GeometricConstraint::MidPoint {
            line: r(*line),
            point: r(*point),
        },
        GeometricConstraint::Symmetry { first, second }
        | GeometricConstraint::Coincident { first, second }
        | GeometricConstraint::Concentric { first, second }
        | GeometricConstraint::Collinear { first, second }
        | GeometricConstraint::Tangent { first, second }
        | GeometricConstraint::Smooth { first, second }
        | GeometricConstraint::Parallel { first, second }
        | GeometricConstraint::Perpendicular { first, second }
        | GeometricConstraint::Equal { first, second } => {
            let (f, s) = (r(*first), r(*second));
            match c {
                GeometricConstraint::Symmetry { .. } => GeometricConstraint::Symmetry {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Coincident { .. } => GeometricConstraint::Coincident {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Concentric { .. } => GeometricConstraint::Concentric {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Collinear { .. } => GeometricConstraint::Collinear {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Tangent { .. } => GeometricConstraint::Tangent {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Smooth { .. } => GeometricConstraint::Smooth {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Parallel { .. } => GeometricConstraint::Parallel {
                    first: f,
                    second: s,
                },
                GeometricConstraint::Perpendicular { .. } => GeometricConstraint::Perpendicular {
                    first: f,
                    second: s,
                },
                _ => GeometricConstraint::Equal {
                    first: f,
                    second: s,
                },
            }
        }
        GeometricConstraint::PointOn { point, curve } => GeometricConstraint::PointOn {
            point: r(*point),
            curve: r(*curve),
        },
        GeometricConstraint::OnSurface { point } => {
            GeometricConstraint::OnSurface { point: r(*point) }
        }
        GeometricConstraint::Axis { entity } => GeometricConstraint::Axis { entity: r(*entity) },
        GeometricConstraint::Lock { entity } => GeometricConstraint::Lock { entity: r(*entity) },
        GeometricConstraint::Horizontal { line } => GeometricConstraint::Horizontal { line: r(*line) },
        GeometricConstraint::Vertical { line } => GeometricConstraint::Vertical { line: r(*line) },
        GeometricConstraint::Polygon { vertices, center } => GeometricConstraint::Polygon {
            vertices: vertices.iter().map(|&v| r(v)).collect(),
            center: r(*center),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sketch() -> Sketch {
        Sketch::new("Draft", Matrix4::IDENTITY)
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

    /// The number of Coincident constraints between `first` and `second`.
    fn coincidences_between(s: &Sketch, first: EntityId, second: EntityId) -> usize {
        s.constraints()
            .iter()
            .filter(|c| match c {
                GeometricConstraint::Coincident {
                    first: f,
                    second: e,
                } => *f == first && *e == second,
                _ => false,
            })
            .count()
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
        // A MidPoint constraint was created (U-39).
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

    /// Paired-invalid-input precedence: Fusion checks all required nulls first, so a null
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
        // Live resolution (as in Fusion, a handle reads the point's current coordinates): the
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
        // new point on it (U-41 model: along the centre→end ray) and the input point is not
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
        // The sketch is untouched: no axis line, no mirror, no auxiliary points.
        assert_eq!(s.entity_count(), before);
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
        // One SymmetryConstraint per original/mirror pair.
        assert!(s.constraints().iter().any(|c| matches!(
            c,
            GeometricConstraint::Symmetry { first, second } if *first == a && *second == out[0]
        )));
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

    /// Registered: spline mirror auxiliary points (U-88). The crate mirrors a control-point
    /// spline without creating auxiliary points — it carries no fit points, so the mirror is
    /// the reflected curve alone (§6.6 lists spline fit points among the auxiliary points; a
    /// fitted spline's mirror returns the reflected fit points instead). Confirm whether
    /// Fusion's mirror of a control-point spline creates no auxiliary points.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn mirror_spline_no_auxiliary() {
        let mut s = sketch();
        let spline = s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 3,
                control_points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(2.0, 0.0, 0.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            },
            Vec::new(),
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
        // The mirror alone: no auxiliary SketchPoints, so the result is one entity and the
        // sketch grows by exactly the mirrored curve.
        assert_eq!(out.len(), 1);
        assert_eq!(s.entity_count(), before + 1);
        // The mirror is the reflected control polygon about the y axis.
        match s.entity_by_id(out[0]).unwrap() {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::ControlPointSpline { control_points, .. } => {
                    assert_eq!(control_points[0], Point3::new(0.0, 0.0, 0.0));
                    assert_eq!(control_points[1], Point3::new(-1.0, 1.0, 0.0));
                    assert_eq!(control_points[2], Point3::new(-2.0, 0.0, 0.0));
                }
                _ => panic!("not a control-point spline"),
            },
            _ => panic!("not a curve"),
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
        // At the endpoint: degenerate piece — no split (DT, registered).
        assert!(
            s.split(line, Point3::new(4.0, 0.0, 0.0), true)
                .unwrap()
                .is_empty()
        );
        // Off the curve: no split (registered).
        assert!(
            s.split(line, Point3::new(2.0, 5.0, 0.0), true)
                .unwrap()
                .is_empty()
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
        // (2,2,5) lies inside the arc's angular range but not on the evaluated arc.
        assert!(
            s.split(arc, Point3::new(2.0, 2.0, 5.0), true)
                .unwrap()
                .is_empty()
        );
        // In-plane but off the circle: (2,2,0) has the same angle at radius 2√2.
        assert!(
            s.split(arc, Point3::new(2.0, 2.0, 0.0), true)
                .unwrap()
                .is_empty()
        );
        // On the circle's angle but off the arc's plane: 5 cm above (cos π/4, sin π/4, 0).
        let k = std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            s.split(arc, Point3::new(k, k, 5.0), true)
                .unwrap()
                .is_empty()
        );
        // The rejected splits changed nothing.
        assert_eq!(s.entity_count(), before);
        assert!(s.constraints().is_empty());
        // A pick on the evaluated arc still splits: two quarter arcs, each keeping the
        // reference for its kept end — the original keeps centre and stored start, the new
        // piece inherits the arc's end reference.
        let old_refs = point_refs_of(&s, arc);
        assert_eq!(old_refs.len(), 3);
        let parts = s.split(arc, Point3::new(k, k, 0.0), true).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(point_refs_of(&s, parts[0]), old_refs[..2].to_vec());
        assert_eq!(point_refs_of(&s, parts[1]), vec![old_refs[2]]);
        let first = curve_arc(&s, parts[0]);
        let second = curve_arc(&s, parts[1]);
        assert!((first.sweep() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!((second.sweep() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!(second.start_point().is_equal_to(Point3::new(k, k, 0.0)));
        assert!(second.end_point().is_equal_to(Point3::new(0.0, 1.0, 0.0)));
        assert_point_refs_resolve(&s, &parts);
    }

    #[test]
    fn arc_split_full_turn_is_a_no_op() {
        let mut s = sketch();
        // A 2π sweep produces a geometrically closed arc: Arc3D accepts a full turn.
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(Point3::ORIGIN)),
                Some(raw(1.0, 0.0)),
                std::f64::consts::TAU,
            )
            .unwrap();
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
        // Two coincidences: one per arc endpoint, both with the cutter.
        assert_eq!(coincidences_between(&s, out[0], cutter), 2);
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
        // The fixture's two coincidences, one per endpoint, both with the cutter.
        assert_eq!(coincidences_between(&s, out[0], cutter), 2);
        assert_constraints_resolve(&s);
        assert!(point_refs_of(&s, out[0]).is_empty());
    }

    #[test]
    fn trim_circle_by_a_tangent_is_degenerate() {
        // A tangent line touches the circle once: fewer than two distinct boundaries —
        // the registered degenerate choice deletes the circle and returns empty.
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
        // The original keeps its start reference; the new piece inherits the end
        // reference (it ends where the original ended).
        assert_eq!(point_refs_of(&s, parts[0]), vec![before[0]]);
        assert_eq!(point_refs_of(&s, parts[1]), vec![before[1]]);
        assert_point_refs_resolve(&s, &parts);
        assert_constraints_resolve(&s);
    }

    #[test]
    fn trim_start_portion_keeps_the_end_reference() {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(10.0, 0.0)))
            .unwrap();
        let before = point_refs_of(&s, line);
        let _cross = s
            .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
            .unwrap();
        let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert_eq!(out, vec![line]);
        // The start moved to the cut (its reference is stale); the end is kept.
        assert_eq!(point_refs_of(&s, line), vec![before[1]]);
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
        // Each piece keeps the point reference for its kept end.
        assert_eq!(point_refs_of(&s, out[0]), vec![before[0]]);
        assert_eq!(point_refs_of(&s, out[1]), vec![before[1]]);
        // The middle cut ties the two pieces to each other with a collinear constraint
        // (checked — the reference accepts the removed gap between them),
        // not a per-piece coincident to the cutters.
        assert!(s.constraints().iter().any(|c| matches!(
            c,
            GeometricConstraint::Collinear { first, second }
                if *first == out[0] && *second == out[1]
        )));
        assert_eq!(coincidences_between(&s, out[0], c1), 0);
        assert_eq!(coincidences_between(&s, out[1], c2), 0);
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

    /// Compare: Fusion's split result for a fitted spline (UNCERTAIN register item 7). The
    /// crate builds no splines: the split returns an empty collection and leaves the original
    /// spline untouched (Fusion removes it and returns two replacement splines).
    #[test]
    #[ignore = "needs differential confirmation"]
    fn spline_split_is_divergence() {
        let mut s = sketch();
        let spline = s.push_curve(
            CurveKind::FittedSpline,
            CurveGeometry::FittedSpline {
                degree: 3,
                fit_points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(2.0, 0.0, 0.0),
                ],
            },
            Vec::new(),
        );
        let out = s.split(spline, Point3::new(1.0, 0.5, 0.0), true).unwrap();
        assert!(out.is_empty());
        // The original spline is untouched: no replacement, no removal, no constraints.
        assert!(matches!(
            s.entity_by_id(spline).unwrap(),
            SketchEntity::Curve(_)
        ));
        assert!(s.constraints().is_empty());
    }

    use cw_geom::{Ellipse3D, EllipticalArc3D};

    fn push_ellipse(s: &mut Sketch, centre: Point3) -> EntityId {
        let el =
            Ellipse3D::create(centre, Vector3::Z, Vector3::X, 3.0, 2.0).expect("valid ellipse");
        s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(el), Vec::new())
    }

    fn push_elliptical_arc(s: &mut Sketch, centre: Point3) -> EntityId {
        let ea = EllipticalArc3D::create(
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
                nurbs: conic_nurbs(pts[0], pts[1], pts[2], 0.5).expect("valid conic"),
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
    fn split_new_kinds_is_a_no_op() {
        // Ellipses, elliptical arcs and conics grow the closed/divergence arm of split: an
        // empty collection, no new entities and no constraints (§7.2 closed-curve rule).
        let mut s = sketch();
        let ids = [
            push_ellipse(&mut s, Point3::ORIGIN),
            push_elliptical_arc(&mut s, Point3::new(1.0, 0.0, 0.0)),
            push_conic(&mut s),
        ];
        let before = s.entity_count();
        for id in ids {
            assert_eq!(
                s.split(id, Point3::new(1.0, 1.0, 0.0), true).unwrap(),
                Vec::<EntityId>::new()
            );
        }
        assert_eq!(s.entity_count(), before);
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn trim_new_kinds_deletes_original_and_returns_empty() {
        // Registered divergence (trim case d): the original is deleted per the spec and the
        // crate returns no replacement curves.
        let mut s = sketch();
        let ids = [
            push_ellipse(&mut s, Point3::ORIGIN),
            push_elliptical_arc(&mut s, Point3::new(1.0, 0.0, 0.0)),
            push_conic(&mut s),
        ];
        for id in ids {
            assert_eq!(
                s.trim(id, Point3::new(1.0, 1.0, 0.0), true).unwrap(),
                Vec::<EntityId>::new()
            );
            assert!(s.entity_by_id(id).is_none());
        }
    }

    /// Registered divergence (trim, splines — UNCERTAIN register item 13): the boundary
    /// computation ignores splines, both as targets (a spline never finds a boundary, so it
    /// falls into the no-intersections case) and as cutters. Fusion computes spline boundaries
    /// and rebuilds the trimmed spline. The public API has no spline creator, so this is
    /// pinned inside the crate.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn spline_trim_is_divergence() {
        // A spline target with a crossing line: deleted, empty result.
        let mut s = sketch();
        let spline = s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 3,
                control_points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(2.0, 0.0, 0.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            },
            Vec::new(),
        );
        s.add_line_by_two_points(Some(raw(1.0, -1.0)), Some(raw(1.0, 2.0)))
            .unwrap();
        let out = s.trim(spline, Point3::new(1.0, 0.5, 0.0), true).unwrap();
        assert!(out.is_empty());
        assert!(s.entity_by_id(spline).is_none());

        // A spline as cutter: ignored by the boundary computation, so a line bounded only by
        // the spline has no intersections and is deleted (empty result).
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .unwrap();
        s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 3,
                control_points: vec![
                    Point3::new(1.0, -1.0, 0.0),
                    Point3::new(1.0, 0.5, 0.0),
                    Point3::new(1.0, 2.0, 0.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            },
            Vec::new(),
        );
        let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
        assert!(out.is_empty());
        assert!(s.entity_by_id(line).is_none());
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
        // Two direct mirrors, then one auxiliary point each (the mirrored centres).
        assert_eq!(out.len(), 4);
        match &curve_of(&s, out[0]).curve {
            CurveGeometry::Ellipse(e) => {
                assert_eq!(e.center(), Point3::new(-1.0, 0.0, 0.0));
                assert!((e.major_radius() - 3.0).abs() < 1e-12);
                assert!((e.minor_radius() - 2.0).abs() < 1e-12);
                // The reflected normal stays ±Z (the mirror flips its sign, not its plane).
                assert!(e.normal().x.abs() < 1e-12 && e.normal().y.abs() < 1e-12);
            }
            other => panic!("expected an ellipse, got {other:?}"),
        }
        match &curve_of(&s, out[1]).curve {
            CurveGeometry::EllipticalArc(ea2) => {
                assert_eq!(ea2.center(), Point3::new(-1.0, 2.0, 0.0));
                assert!((ea2.major_radius() - 3.0).abs() < 1e-12);
            }
            other => panic!("expected an elliptical arc, got {other:?}"),
        }
        // Auxiliary points: the mirrored centres, grouped per source in input order (U-88).
        let expected_aux = [Point3::new(-1.0, 0.0, 0.0), Point3::new(-1.0, 2.0, 0.0)];
        for (i, expected) in expected_aux.into_iter().enumerate() {
            match s.entity_by_id(out[2 + i]).expect("auxiliary") {
                SketchEntity::Point(p) => assert_eq!(p.point, expected),
                _ => panic!("auxiliary must be a point"),
            }
        }
        // One Symmetry constraint per source, original → mirror.
        assert_eq!(s.constraints().len(), 2);
        assert!(matches!(
            s.constraints()[0],
            GeometricConstraint::Symmetry { first, second }
                if first == el && second == out[0]
        ));
        assert!(matches!(
            s.constraints()[1],
            GeometricConstraint::Symmetry { first, second }
                if first == ea && second == out[1]
        ));
    }

    #[test]
    fn mirror_conic_rebuilds_from_reflected_defining_points() {
        let mut s = sketch();
        let conic_id = push_conic(&mut s);
        let out = s
            .mirror(&[MirrorInput::Entity(conic_id)], Some(y_axis()))
            .unwrap();
        // The mirror plus three auxiliary points — the reflected defining points.
        assert_eq!(out.len(), 4);
        match &curve_of(&s, out[0]).curve {
            CurveGeometry::Conic {
                nurbs,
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
                // The §22.5 rational quadratic form is preserved: ρ = 0.5 gives the weight
                // ρ/(1−ρ) = 1 and the clamped knots repeat each endpoint three times.
                assert_eq!(nurbs.degree(), 2);
                assert_eq!(nurbs.weights(), Some([1.0, 1.0, 1.0].as_slice()));
                assert_eq!(nurbs.knots(), &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
            }
            other => panic!("expected a conic, got {other:?}"),
        }
        for (i, expected) in [
            Point3::new(-1.0, 1.0, 0.0),
            Point3::new(-2.0, 3.0, 0.0),
            Point3::new(-5.0, 1.0, 0.0),
        ]
        .into_iter()
        .enumerate()
        {
            match s.entity_by_id(out[1 + i]).expect("auxiliary") {
                SketchEntity::Point(p) => assert_eq!(p.point, expected),
                _ => panic!("auxiliary must be a point"),
            }
        }
        assert_eq!(s.constraints().len(), 1);
        assert!(matches!(
            s.constraints()[0],
            GeometricConstraint::Symmetry { first, second }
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
    fn move_raw_translates_points_and_curves() {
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
    fn move_raw_rotates_curves() {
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
    fn move_raw_rejects_empty_collection_and_non_similarity() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        assert_eq!(
            s.move_entities(&[], &Matrix4::IDENTITY).unwrap_err(),
            SketchError::EditInput("empty_entities")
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
    fn move_raw_filters_unusable_entries_and_moves_text() {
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
        // The text placement composes: translation(10) · translation(1) = translation(11)
        // (the composition order is UNCERTAIN item 40).
        match s.entity_by_id(tid) {
            Some(SketchEntity::Text(t)) => {
                let m = t.matrix.expect("legacy text placement");
                assert!((m.m[0][3] - 11.0).abs() < 1e-12);
            }
            _ => panic!("text entity"),
        }
    }

    #[test]
    fn move_raw_fails_when_nothing_usable_remains() {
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
    fn copy_raw_duplicates_with_transform_and_remaps_constraints() {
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
    fn copy_raw_rejects_null_foreign_and_non_similarity() {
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
    fn copy_raw_into_target_sketch_leaves_source_untouched() {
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
    fn scale_raw_scales_about_reference_point() {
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
    fn scale_raw_rejects_bad_inputs_in_order() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let zero = Point3::new(0.0, 0.0, 0.0);
        // Empty array first.
        assert_eq!(
            s.scale_entities(&[], Some(zero), 2.0).unwrap_err(),
            SketchError::EditInput("empty_entities")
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
    fn scale_raw_rejects_text_and_fixed_entries() {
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
        s.set_construction_state(&[id], SketchCurveConstructionState::Toggle);
        assert!(is_construction_of(&s, id));
        s.set_construction_state(&[id], SketchCurveConstructionState::Toggle);
        assert!(!is_construction_of(&s, id));
        s.set_construction_state(&[id], SketchCurveConstructionState::Construction);
        assert!(is_construction_of(&s, id));
        s.set_construction_state(&[id], SketchCurveConstructionState::Normal);
        assert!(!is_construction_of(&s, id));
        // An empty collection is a no-op; unknown and non-curve ids are skipped.
        s.set_construction_state(&[], SketchCurveConstructionState::Construction);
        s.set_construction_state(&[9999], SketchCurveConstructionState::Construction);
        let point_id = s
            .entities
            .iter()
            .position(|e| matches!(e, SketchEntity::Point(_)))
            .map(|i| s.entities[i].id());
        if let Some(pid) = point_id {
            s.set_construction_state(&[pid], SketchCurveConstructionState::Construction);
        }
    }

    #[test]
    fn set_centerline_state_sets_flag_only() {
        let mut s = sketch();
        let id = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        // U-35: the centerline state keeps the construction flag unchanged.
        s.set_construction_state(&[id], SketchCurveConstructionState::Construction);
        s.set_centerline_state(&[id], SketchLineCenterlineState::Centerline);
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => {
                assert!(c.is_centerline);
                assert!(c.is_construction);
            }
            _ => panic!("curve"),
        }
        s.set_centerline_state(&[id], SketchLineCenterlineState::Toggle);
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => assert!(!c.is_centerline),
            _ => panic!("curve"),
        }
        s.set_centerline_state(&[id], SketchLineCenterlineState::Normal);
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => assert!(!c.is_centerline),
            _ => panic!("curve"),
        }
    }

    #[test]
    fn find_connected_curves_returns_the_chain_in_connection_order() {
        let mut s = sketch();
        let a = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let b = line_at(&mut s, 1.0, 0.0, 2.0, 0.0);
        let c = line_at(&mut s, 2.0, 0.0, 3.0, 0.0);
        // From the end of the chain: input first, then the connection order.
        assert_eq!(s.find_connected_curves(a), vec![a, b, c]);
        // From the middle: the start endpoint's direction comes first ([b, a], then c).
        assert_eq!(s.find_connected_curves(b), vec![b, a, c]);
        // An isolated curve returns only itself.
        let mut solo = sketch();
        let l = line_at(&mut solo, 0.0, 0.0, 1.0, 0.0);
        assert_eq!(solo.find_connected_curves(l), vec![l]);
    }

    #[test]
    fn find_connected_curves_stops_at_three_way_junction() {
        // §22.1: at a shared B with branches AB, BD, BT each seed returns only itself.
        let mut s = sketch();
        let ab = line_at(&mut s, 0.0, 0.0, 1.0, 0.0);
        let bd = line_at(&mut s, 1.0, 0.0, 2.0, 1.0);
        let bt = line_at(&mut s, 1.0, 0.0, 1.0, 1.0);
        assert_eq!(s.find_connected_curves(ab), vec![ab]);
        assert_eq!(s.find_connected_curves(bd), vec![bd]);
        assert_eq!(s.find_connected_curves(bt), vec![bt]);
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn move_partial_motion_under_constraints_unconfirmed() {
        // U-24 (item 45): §22.3 measured a successful partial motion with a fixed line —
        // Fusion's solver enforces the constraints during the move. The crate records
        // the geometry edit without solving (the constraint creators' record-without-
        // moving divergence): every usable entry moves in full.
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn text_placement_composition_unconfirmed() {
        // Item 40: the crate composes the transform in front of the stored placement
        // (new = transform · placement) and moves a placement plane's origin as a point
        // and its normal as a vector. Fusion's composition order is not recorded.
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn scale_check_order_and_strings_unconfirmed() {
        // Item 41: the §6.5-specific rejections use the crate's own messages;
        // the recorded check order is by check kind, while the crate checks per entry
        // within one pass (a mixed bad collection reports the first entry's failure).
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn fixed_spline_weights_unchanged_unconfirmed() {
        // Item 42: a move/copy transforms a fixed spline's control and fit points but
        // keeps the stored weights unchanged; Fusion's treatment of a rational
        // spline's weights under a move is not recorded.
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn copy_constraint_validity_under_transform_unconfirmed() {
        // Item 43: §6.5 copies constraints among the copied entities "when they remain
        // valid under the transform" (a horizontal dimension is dropped if the transform
        // rotates). Every geometric-constraint kind the crate carries is
        // similarity-invariant, so none is dropped here; dimensions are §10 and not
        // represented yet. Copies keep the originals' flags.
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn find_connected_curves_chain_order_unconfirmed() {
        // Item 44: the result follows the connection order (recorded); the crate's order
        // for a chain with two continuations at the input (input first, then the start
        // endpoint's direction, then the end endpoint's) is not separately recorded.
    }

    #[ignore = "needs differential confirmation"]
    #[test]
    fn set_state_non_curve_entries_skipped_unconfirmed() {
        // Item 46: Fusion's typed collection passes only the matching entity family, so
        // non-curve entries cannot reach setConstructionState/setCenterlineState; the
        // crate's id-based collection skips them instead of failing.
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
    #[test]
    fn a_move_blocked_by_a_fixed_attached_curve_changes_nothing() {
        let mut s = sketch();
        let ab = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
            .expect("AB");
        let b = point_refs_of(&s, ab)[1];
        let b_handle = PointArg::Handle(SketchPointHandle::new(s.id(), b, point_at(&s, b)));
        let bc = s
            .add_line_by_two_points(Some(b_handle), Some(raw(2.0, 2.0)))
            .expect("BC");
        for e in &mut s.entities {
            if let SketchEntity::Curve(c) = e
                && c.id == bc
            {
                c.is_fixed = true;
            }
        }
        let err = s
            .move_entities(&[SketchEntityArg::Entity(ab)], &translation_by(0.0, -1.0))
            .expect_err("blocked");
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(curve_line(&s, ab).end(), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(point_at(&s, b), Point3::new(2.0, 0.0, 0.0));
    }

    /// A conic whose rho is inside (0, 1) but whose NURBS weight the kernel refuses is
    /// reported, not a panic; so is a transform that sends a conic out of range.
    #[test]
    fn conic_construction_failures_are_errors() {
        let mut s = sketch();
        let before = s.entity_count();
        let err = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                1e-310,
            )
            .expect_err("tiny rho");
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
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

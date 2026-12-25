//! §12 rectangular pattern constraints: the input, the constraint record, the placement
//! rules and the creation call.
//!
//! Two-phase flow: `createRectangularPatternInput(entities, distanceType)` builds a
//! `RectangularPatternConstraintInput` (§11.2), its setters validate each assignment
//! (§12.1), then `Sketch::add_rectangular_pattern` applies the input (§11.2).
//!
//! Values: a quantity is evaluated by its setter as a unitless number and rounded to the
//! nearest integer, halves away from zero (2.5 → 3, 0.5 → 1); fewer than one instance fails.
//! A distance is only stored by its setter and evaluated as a length when the pattern is
//! applied. Expressions are evaluated against the sketch's parameter table.
//!
//! Placement:
//! - no direction entity: direction one is the sketch +X and direction two +Y; only
//!   direction one set: direction two is its counter-clockwise perpendicular; both set: each
//!   direction points away from the other line, and parallel directions take the
//!   counter-clockwise perpendicular of direction one as direction two.
//! - an unset quantity is 3 and an unset distance 0; a distance below 1e-6 in magnitude
//!   collapses its axis to one instance.
//! - spacing mode steps by the distance; extent mode spreads the distance over the run:
//!   `d/(n−1)`, or with symmetry `2d/(n−1)` for odd `n` and `2d/n` for even `n`.
//! - axis offsets are `(k − o)·step` for `k = 0 … n−1`, with `o = floor((n−1)/2)` when the
//!   axis is symmetric and 0 otherwise; the original is the `(0, 0)` cell.
//! - cells are created in a row-major scan (axis two outer, axis one inner) skipping the
//!   original's cell; the suppression mask has one entry per scanned cell, and a suppressed
//!   cell is not created at all.

use cw_expr::{CompileOptions, Expected, Expression, ParameterTable};
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::UnitContext;

use crate::entity::{EntityId, SketchCurve, SketchEntity, SketchLine, SketchPoint};
use crate::error::SketchError;
use crate::sketch::{Sketch, geometry_is_finite, transform_curve};

/// §12.1: how the pattern's spacing is given.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PatternDistanceType {
    /// The distance is the pitch between neighbouring instances.
    #[default]
    Spacing,
    /// The distance is the total span of the instances.
    Extent,
}

/// The value shape of the pattern's quantity/distance properties (§12.1: `ValueInput`): a
/// number in internal units or an expression evaluated against the design's parameters.
#[derive(Clone, Debug, PartialEq)]
pub enum ValueInput {
    /// A numeric value, in internal units (cm for lengths).
    Real(f64),
    /// An expression string.
    Expression(String),
}

impl ValueInput {
    /// The numeric value of a real input; `None` for an expression.
    #[must_use]
    pub fn as_real(&self) -> Option<f64> {
        match self {
            Self::Real(v) => Some(*v),
            Self::Expression(_) => None,
        }
    }

    /// The value in internal units: a real as-is, an expression evaluated against
    /// `parameters` as a unitless number (`length == false`) or a length in the
    /// parameters' default distance unit. An expression that does not evaluate, or
    /// evaluates to the wrong kind of value, is [`SketchError::InvalidExpression`].
    pub(crate) fn evaluate(
        &self,
        parameters: &ParameterTable,
        length: bool,
    ) -> Result<f64, SketchError> {
        self.evaluate_in(parameters, if length { "DefaultDistance" } else { "" })
    }

    /// The value in internal units, an expression's bare numbers read in `units` (for
    /// example `"deg"` for an angle, `"DefaultDistance"` for a length).
    pub(crate) fn evaluate_in(
        &self,
        parameters: &ParameterTable,
        units: &str,
    ) -> Result<f64, SketchError> {
        match self {
            Self::Real(v) => Ok(*v),
            Self::Expression(text) => {
                let expected = cw_expr::expected_from_units(units, parameters.context())
                    .map_err(|_| SketchError::InvalidExpression)?;
                let opts = CompileOptions {
                    context: parameters.context().clone(),
                    expected: expected.clone(),
                    ..CompileOptions::default()
                };
                let e = Expression::compile(text, &opts, parameters)
                    .map_err(|_| SketchError::InvalidExpression)?;
                if matches!(expected, Expected::Text) {
                    return Err(SketchError::InvalidExpression);
                }
                let v = e
                    .evaluate(parameters)
                    .map_err(|_| SketchError::InvalidExpression)?;
                if v.is_finite() {
                    Ok(v)
                } else {
                    Err(SketchError::InvalidExpression)
                }
            }
        }
    }
}

/// The parameters of an input created outside a sketch: none, in centimetres.
fn empty_parameters() -> ParameterTable {
    ParameterTable::new(UnitContext::default())
}

/// §12.1: the rectangular-pattern input, created by
/// `createRectangularPatternInput(entities, distanceType)` (§11.2).
#[derive(Clone, Debug)]
pub struct RectangularPatternConstraintInput {
    /// The patterned entities (§12.1: sketch points and curves). Each entry is identified by
    /// its entity id: applying the input resolves every id against the receiving sketch and
    /// uses the entity's live geometry.
    entities: Vec<SketchEntity>,
    /// §12.1: unset = sketch +X.
    direction_one: Option<SketchLine>,
    /// §12.1: unset = the perpendicular of direction one; it can only be set after
    /// direction one.
    direction_two: Option<SketchLine>,
    /// The quantities as given and their evaluated instance counts.
    quantity_one: Option<(ValueInput, usize)>,
    quantity_two: Option<(ValueInput, usize)>,
    /// §12.1: meaning depends on `distanceType` (extent or spacing); evaluated on apply.
    distance_one: Option<ValueInput>,
    distance_two: Option<ValueInput>,
    symmetric_one: bool,
    symmetric_two: bool,
    distance_type: PatternDistanceType,
    /// The mask the caller assigned, if any.
    suppressed: Option<Vec<bool>>,
    /// The parameters quantity expressions are evaluated against.
    parameters: ParameterTable,
}

/// The largest instance count one pattern axis holds: a quantity is a 32-bit whole number.
pub const MAX_PATTERN_AXIS_COUNT: usize = i32::MAX as usize;

/// The default instance count of an unset quantity.
const DEFAULT_QUANTITY: usize = 3;

/// A distance below this magnitude (cm) collapses its axis to one instance.
const COLLAPSE_DISTANCE: f64 = 1e-6;

/// The number of mask entries of a `q1 × q2` grid (`q1 × q2 − 1`), or `None` when that
/// count overflows.
fn mask_len(q1: usize, q2: usize) -> Option<usize> {
    q1.checked_mul(q2)?.checked_sub(1)
}

/// An all-false mask of `n` entries, or `None` when it cannot be stored.
fn false_mask(n: usize) -> Option<Vec<bool>> {
    let mut mask = Vec::new();
    mask.try_reserve_exact(n).ok()?;
    mask.resize(n, false);
    Some(mask)
}

impl RectangularPatternConstraintInput {
    /// `createRectangularPatternInput(entities, distanceType)` outside any sketch: the
    /// quantity expressions see no parameters. An empty entity list fails with code 3.
    /// §22.3: a fresh input starts with all four quantities/distances unset, both symmetry
    /// flags false and no suppression mask.
    pub fn new(
        entities: Vec<SketchEntity>,
        distance_type: PatternDistanceType,
    ) -> Result<Self, SketchError> {
        Self::with_parameters(entities, distance_type, empty_parameters())
    }

    fn with_parameters(
        entities: Vec<SketchEntity>,
        distance_type: PatternDistanceType,
        parameters: ParameterTable,
    ) -> Result<Self, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidArgument("value"));
        }
        Ok(Self {
            entities,
            direction_one: None,
            direction_two: None,
            quantity_one: None,
            quantity_two: None,
            distance_one: None,
            distance_two: None,
            symmetric_one: false,
            symmetric_two: false,
            distance_type,
            suppressed: None,
            parameters,
        })
    }

    /// `entities` getter (§12.1).
    #[must_use]
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }

    /// `directionOneEntity` setter (§12.1). A null value fails with code 3: a direction
    /// cannot be cleared once set.
    pub fn set_direction_one(&mut self, line: Option<SketchLine>) -> Result<(), SketchError> {
        self.direction_one = Some(line.ok_or(SketchError::InvalidArgument("value"))?);
        Ok(())
    }

    /// `directionOneEntity` getter (§12.1).
    #[must_use]
    pub fn direction_one(&self) -> Option<&SketchLine> {
        self.direction_one.as_ref()
    }

    /// `directionTwoEntity` setter (§12.1): null fails with code 3, and so does setting it
    /// before direction one.
    pub fn set_direction_two(&mut self, line: Option<SketchLine>) -> Result<(), SketchError> {
        let line = line.ok_or(SketchError::InvalidArgument("value"))?;
        if self.direction_one.is_none() {
            return Err(SketchError::PatternInput("direction_one_not_set"));
        }
        self.direction_two = Some(line);
        Ok(())
    }

    /// `directionTwoEntity` getter (§12.1).
    #[must_use]
    pub fn direction_two(&self) -> Option<&SketchLine> {
        self.direction_two.as_ref()
    }

    /// `setDirectionOne(line, quantityOne, distanceOne)` — the compound setter (§12.1).
    /// Every null argument fails with code 3; the quantity is evaluated as by its setter.
    pub fn set_direction_one_compound(
        &mut self,
        line: Option<SketchLine>,
        quantity: Option<ValueInput>,
        distance: Option<ValueInput>,
    ) -> Result<bool, SketchError> {
        let line = line.ok_or(SketchError::InvalidArgument("value"))?;
        let quantity = quantity.ok_or(SketchError::InvalidArgument("value"))?;
        let distance = distance.ok_or(SketchError::InvalidArgument("value"))?;
        let count = self.count_of(&quantity)?;
        self.direction_one = Some(line);
        self.quantity_one = Some((quantity, count));
        self.distance_one = Some(distance);
        Ok(true)
    }

    /// `setDirectionTwo(line, quantityTwo, distanceTwo)` — the compound setter (§12.1),
    /// same rules as `set_direction_one_compound` plus the direction-one-first rule.
    pub fn set_direction_two_compound(
        &mut self,
        line: Option<SketchLine>,
        quantity: Option<ValueInput>,
        distance: Option<ValueInput>,
    ) -> Result<bool, SketchError> {
        let line = line.ok_or(SketchError::InvalidArgument("value"))?;
        let quantity = quantity.ok_or(SketchError::InvalidArgument("value"))?;
        let distance = distance.ok_or(SketchError::InvalidArgument("value"))?;
        if self.direction_one.is_none() {
            return Err(SketchError::PatternInput("direction_one_not_set"));
        }
        let count = self.count_of(&quantity)?;
        self.direction_two = Some(line);
        self.quantity_two = Some((quantity, count));
        self.distance_two = Some(distance);
        Ok(true)
    }

    /// The instance count of a quantity value: evaluated as a unitless number and rounded
    /// to the nearest integer, halves away from zero. Below one instance (or beyond
    /// [`MAX_PATTERN_AXIS_COUNT`], the 32-bit range a quantity is held in) fails with code 3; an unevaluable expression fails with
    /// [`SketchError::InvalidExpression`].
    fn count_of(&self, value: &ValueInput) -> Result<usize, SketchError> {
        let v = value.evaluate(&self.parameters, false)?;
        instance_count(v).ok_or(SketchError::InvalidArgument("quantity"))
    }

    /// `quantityOne` setter (§12.1): evaluated immediately (see [`Self::count_of`]); on
    /// failure the previous value is kept.
    pub fn set_quantity_one(&mut self, value: ValueInput) -> Result<(), SketchError> {
        let count = self.count_of(&value)?;
        self.quantity_one = Some((value, count));
        Ok(())
    }

    /// `quantityOne` getter (§12.1): the value as given.
    #[must_use]
    pub fn quantity_one(&self) -> Option<&ValueInput> {
        self.quantity_one.as_ref().map(|(v, _)| v)
    }

    /// `quantityTwo` setter (§12.1), as [`Self::set_quantity_one`].
    pub fn set_quantity_two(&mut self, value: ValueInput) -> Result<(), SketchError> {
        let count = self.count_of(&value)?;
        self.quantity_two = Some((value, count));
        Ok(())
    }

    /// `quantityTwo` getter (§12.1).
    #[must_use]
    pub fn quantity_two(&self) -> Option<&ValueInput> {
        self.quantity_two.as_ref().map(|(v, _)| v)
    }

    /// `distanceOne` setter (§12.1): stored as given and evaluated when the pattern is
    /// applied.
    pub fn set_distance_one(&mut self, value: ValueInput) {
        self.distance_one = Some(value);
    }

    /// `distanceOne` getter (§12.1).
    #[must_use]
    pub fn distance_one(&self) -> Option<&ValueInput> {
        self.distance_one.as_ref()
    }

    /// `distanceTwo` setter (§12.1).
    pub fn set_distance_two(&mut self, value: ValueInput) {
        self.distance_two = Some(value);
    }

    /// `distanceTwo` getter (§12.1).
    #[must_use]
    pub fn distance_two(&self) -> Option<&ValueInput> {
        self.distance_two.as_ref()
    }

    /// `isSymmetricInDirectionOne` setter (§12.1).
    pub fn set_symmetric_one(&mut self, b: bool) {
        self.symmetric_one = b;
    }

    /// `isSymmetricInDirectionOne` getter (§12.1).
    #[must_use]
    pub fn symmetric_one(&self) -> bool {
        self.symmetric_one
    }

    /// `isSymmetricInDirectionTwo` setter (§12.1).
    pub fn set_symmetric_two(&mut self, b: bool) {
        self.symmetric_two = b;
    }

    /// `isSymmetricInDirectionTwo` getter (§12.1).
    #[must_use]
    pub fn symmetric_two(&self) -> bool {
        self.symmetric_two
    }

    /// `distanceType` setter (§12.1).
    pub fn set_distance_type(&mut self, t: PatternDistanceType) {
        self.distance_type = t;
    }

    /// `distanceType` getter (§12.1).
    #[must_use]
    pub fn distance_type(&self) -> PatternDistanceType {
        self.distance_type
    }

    /// `isSuppressed` setter (§12.1). All code 3, checked in order: an empty mask; quantity
    /// one not set; quantity two not set (both must be set explicitly, even when direction
    /// two is unused); a length other than `quantityOne × quantityTwo − 1`. On failure the
    /// previous mask is kept.
    pub fn set_suppressed(&mut self, flags: Vec<bool>) -> Result<(), SketchError> {
        if flags.is_empty() {
            return Err(SketchError::InvalidArgument("value"));
        }
        let q1 = self
            .quantity_one
            .as_ref()
            .ok_or(SketchError::PatternInput("quantity_one_not_set"))?
            .1;
        let q2 = self
            .quantity_two
            .as_ref()
            .ok_or(SketchError::PatternInput("quantity_two_not_set"))?
            .1;
        if mask_len(q1, q2) != Some(flags.len()) {
            return Err(SketchError::PatternInput("suppression_length"));
        }
        self.suppressed = Some(flags);
        Ok(())
    }

    /// `isSuppressed` getter (§12.1): the assigned mask, or — when none was assigned — the
    /// all-false mask of the current quantities (an unset quantity counting 3).
    #[must_use]
    pub fn suppressed(&self) -> Vec<bool> {
        if let Some(flags) = &self.suppressed {
            return flags.clone();
        }
        mask_len(self.count_one(), self.count_two())
            .and_then(false_mask)
            .unwrap_or_default()
    }

    fn count_one(&self) -> usize {
        self.quantity_one.as_ref().map_or(DEFAULT_QUANTITY, |q| q.1)
    }

    fn count_two(&self) -> usize {
        self.quantity_two.as_ref().map_or(DEFAULT_QUANTITY, |q| q.1)
    }
}

/// §12.2: the rectangular-pattern constraint created by `addRectangularPattern`. The
/// reference's quantity/distance getters return `ModelParameter`s; the record stores the
/// evaluated values and the effective counts.
#[derive(Clone, Debug)]
pub struct RectangularPatternConstraint {
    /// The patterned source entities' ids (live references into the owning sketch).
    entities: Vec<EntityId>,
    /// The instance copies only (not the originals, §12.2), in the row-major grid-scan
    /// order skipping the (0, 0) cell; suppressed instances do not exist. Deleting a copy
    /// removes its id here.
    created_entities: Vec<EntityId>,
    direction_one: Option<SketchLine>,
    direction_two: Option<SketchLine>,
    /// The effective counts (after the small-distance collapse).
    quantity_one: usize,
    quantity_two: usize,
    distance_one: ValueInput,
    distance_two: ValueInput,
    symmetric_one: bool,
    symmetric_two: bool,
    distance_type: PatternDistanceType,
    suppressed: Vec<bool>,
}

impl RectangularPatternConstraint {
    /// `entities` getter (§12.2): the source entities' ids; resolve each through
    /// [`Sketch::entity_by_id`] for its current geometry.
    #[must_use]
    pub fn entities(&self) -> &[EntityId] {
        &self.entities
    }

    /// Drop a deleted entity from the source and copy lists. Returns true when no source
    /// is left, so the pattern no longer patterns anything and must be retired.
    pub(crate) fn forget(&mut self, id: EntityId) -> bool {
        self.entities.retain(|e| *e != id);
        self.created_entities.retain(|e| *e != id);
        self.entities.is_empty()
    }

    /// Hand the pattern's references to `from` over to `to` (a split line's new piece).
    pub(crate) fn hand_over(&mut self, from: EntityId, to: EntityId) {
        for id in self
            .entities
            .iter_mut()
            .chain(self.created_entities.iter_mut())
        {
            if *id == from {
                *id = to;
            }
        }
    }

    /// `createdEntities` getter (§12.2): the instance copies only.
    #[must_use]
    pub fn created_entities(&self) -> &[EntityId] {
        &self.created_entities
    }

    /// `directionOneEntity` getter (§12.2).
    #[must_use]
    pub fn direction_one(&self) -> Option<&SketchLine> {
        self.direction_one.as_ref()
    }

    /// `directionTwoEntity` getter (§12.2).
    #[must_use]
    pub fn direction_two(&self) -> Option<&SketchLine> {
        self.direction_two.as_ref()
    }

    /// `quantityOne` (the effective count).
    #[must_use]
    pub fn quantity_one(&self) -> usize {
        self.quantity_one
    }

    /// `quantityTwo` (the effective count).
    #[must_use]
    pub fn quantity_two(&self) -> usize {
        self.quantity_two
    }

    /// `distanceOne` (the evaluated distance, cm).
    #[must_use]
    pub fn distance_one(&self) -> &ValueInput {
        &self.distance_one
    }

    /// `distanceTwo` (the evaluated distance, cm).
    #[must_use]
    pub fn distance_two(&self) -> &ValueInput {
        &self.distance_two
    }

    /// `isSymmetricInDirectionOne` getter (§12.2).
    #[must_use]
    pub fn symmetric_one(&self) -> bool {
        self.symmetric_one
    }

    /// `isSymmetricInDirectionTwo` getter (§12.2).
    #[must_use]
    pub fn symmetric_two(&self) -> bool {
        self.symmetric_two
    }

    /// `distanceType` getter (§12.2).
    #[must_use]
    pub fn distance_type(&self) -> PatternDistanceType {
        self.distance_type
    }

    /// `isSuppressed` getter (§12.2: same indexing as the input).
    #[must_use]
    pub fn suppressed(&self) -> &[bool] {
        &self.suppressed
    }
}

/// The instance count of an evaluated quantity: rounded to the nearest integer, halves
/// away from zero; `None` below one instance, for a non-finite value or beyond
/// [`MAX_PATTERN_AXIS_COUNT`]. The bound is checked on the float before the conversion.
fn instance_count(v: f64) -> Option<usize> {
    let n = v.round();
    if v.is_finite() && n >= 1.0 && n <= MAX_PATTERN_AXIS_COUNT as f64 {
        Some(n as usize)
    } else {
        None
    }
}

/// The step multipliers of one pattern axis: `k − o` for `k = 0 … n−1`, with
/// `o = floor((n−1)/2)` when symmetric and 0 otherwise. Every set contains 0, the
/// original's position.
fn axis_multipliers(count: usize, symmetric: bool) -> Vec<i64> {
    let count = i64::try_from(count).unwrap_or(i64::MAX);
    let start = if symmetric {
        -(count.saturating_sub(1) / 2)
    } else {
        0
    };
    (0..count).map(|k| start + k).collect()
}

/// The offsets of one pattern axis: the multipliers of [`axis_multipliers`] times `step`.
#[cfg(test)]
fn axis_offsets(count: usize, step: f64, symmetric: bool) -> Vec<f64> {
    axis_multipliers(count, symmetric)
        .into_iter()
        .map(|k| k as f64 * step)
        .collect()
}

/// The step of one axis from its evaluated distance and instance count.
fn axis_step(distance: f64, count: usize, symmetric: bool, kind: PatternDistanceType) -> f64 {
    let n = count as f64;
    match kind {
        PatternDistanceType::Spacing => distance,
        PatternDistanceType::Extent if count <= 1 => 0.0,
        PatternDistanceType::Extent if !symmetric => distance / (n - 1.0),
        PatternDistanceType::Extent if count % 2 == 1 => 2.0 * distance / (n - 1.0),
        PatternDistanceType::Extent => 2.0 * distance / n,
    }
}

/// The grid cells in creation/suppression order: a row-major scan (outer = axis two,
/// inner = axis one) skipping the original's cell. Returns `(multiplier_one,
/// multiplier_two)` pairs. Callers bound the grid with [`mask_len`] first.
fn grid_cells(q1: usize, q2: usize, symmetric1: bool, symmetric2: bool) -> Vec<(i64, i64)> {
    let m1 = axis_multipliers(q1, symmetric1);
    let m2 = axis_multipliers(q2, symmetric2);
    let mut cells = Vec::with_capacity(q1.saturating_mul(q2).saturating_sub(1));
    for &k2 in &m2 {
        for &k1 in &m1 {
            if k1 == 0 && k2 == 0 {
                continue;
            }
            cells.push((k1, k2));
        }
    }
    cells
}

/// The grid cells as `(offset_one, offset_two)` pairs for the given steps.
#[cfg(test)]
fn pattern_cells(
    q1: usize,
    q2: usize,
    step1: f64,
    step2: f64,
    symmetric1: bool,
    symmetric2: bool,
) -> Vec<(f64, f64)> {
    grid_cells(q1, q2, symmetric1, symmetric2)
        .into_iter()
        .map(|(k1, k2)| (k1 as f64 * step1, k2 as f64 * step2))
        .collect()
}

/// The counter-clockwise perpendicular of a direction: `(−dy, dx, 0)`, or `(dz, 0, −dx)`
/// when the direction has almost no in-plane part.
fn perpendicular(d: Vector3) -> Vector3 {
    const SMALL: f64 = 1.0 / 64.0;
    if d.x.abs() < SMALL && d.y.abs() < SMALL {
        Vector3::new(d.z, 0.0, -d.x)
    } else {
        Vector3::new(-d.y, d.x, 0.0)
    }
}

/// The distance from `p` to the infinite line through `line`.
fn distance_to_line(p: Point3, line: &SketchLine) -> f64 {
    let d = line.direction();
    let v = p - line.start();
    v.cross(d).length() / d.length()
}

/// The two unit pattern directions (§12.1, see the module rules). A zero-length direction
/// line fails with code 3.
fn pattern_axes(
    one: Option<&SketchLine>,
    two: Option<&SketchLine>,
) -> Result<(Vector3, Vector3), SketchError> {
    let cannot = || SketchError::PatternInput("cannot_deduce_axes");
    let usable = |l: &SketchLine| {
        let d = l.direction();
        d.length() > 0.0 && d.x.is_finite() && d.y.is_finite() && d.z.is_finite()
    };
    let (d1, d2) = match (one, two) {
        (None, _) => (Vector3::X, Vector3::Y),
        (Some(l1), None) => {
            if !usable(l1) {
                return Err(cannot());
            }
            (l1.direction(), perpendicular(l1.direction()))
        }
        (Some(l1), Some(l2)) => {
            if !usable(l1) || !usable(l2) {
                return Err(cannot());
            }
            let mut d1 = l1.direction();
            if distance_to_line(l1.end(), l2) < distance_to_line(l1.start(), l2) {
                d1 = -d1;
            }
            let mut d2 = l2.direction();
            if distance_to_line(l2.end(), l1) < distance_to_line(l2.start(), l1) {
                d2 = -d2;
            }
            if d1.normalized().cross(d2.normalized()).length() <= 1e-12 {
                d2 = perpendicular(d1);
            }
            (d1, d2)
        }
    };
    let (d1, d2) = (d1.normalized(), d2.normalized());
    if d2.length() == 0.0 {
        return Err(cannot());
    }
    Ok((d1, d2))
}

/// A translated copy of one source entity with the copy flags: a curve keeps the source's
/// construction and centerline flags, everything else is fresh (not fixed, visible, not
/// reference or projected). The point references are left empty for the caller. The
/// geometry goes through the sketch's own transform (conics are rebuilt from their moved
/// defining points); a copy whose geometry leaves the finite range fails, so the caller can
/// reject the pattern before any entity is created.
fn translate_entity(e: &SketchEntity, delta: Vector3) -> Result<SketchEntity, SketchError> {
    let out_of_range = SketchError::InvalidGeometry("pattern_out_of_range");
    let m = Matrix4::from_translation(delta);
    match e {
        SketchEntity::Point(p) => translated_point(p.point, delta).map(SketchEntity::Point),
        SketchEntity::Curve(c) => {
            let geometry = transform_curve(&c.curve, &m).map_err(|_| out_of_range.clone())?;
            if !geometry_is_finite(&geometry) {
                return Err(out_of_range);
            }
            let mut copy = SketchCurve::fresh(0, c.kind, geometry, Vec::new());
            copy.ellipse_axes_swapped = c.ellipse_axes_swapped;
            copy.is_construction = c.is_construction;
            copy.is_centerline = c.is_centerline;
            Ok(SketchEntity::Curve(copy))
        }
        // Text is not a §12.1 pattern input (points and curves only).
        SketchEntity::Text(_) => Err(SketchError::InvalidArgument("entities")),
    }
}

/// A fresh point at `p + delta`.
fn translated_point(p: Point3, delta: Vector3) -> Result<SketchPoint, SketchError> {
    let point = p + delta;
    if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
        return Err(SketchError::InvalidGeometry("pattern_out_of_range"));
    }
    Ok(SketchPoint {
        id: 0,
        name: None,
        point,
        is_fixed: false,
        is_reference: false,
        is_visible: true,
        is_projected: false,
    })
}

/// One planned instance: its direct copies (one per source, with the indices of their point
/// references into `points`) and the copied points the curves use.
struct Instance {
    copies: Vec<(SketchEntity, Vec<usize>)>,
    /// `(source point id, copied point)`; the source points that are themselves sources
    /// come out as direct copies instead.
    points: Vec<(EntityId, SketchPoint)>,
}

impl Sketch {
    /// `createRectangularPatternInput(entities, distanceType)` on this sketch: quantity
    /// expressions are evaluated against the sketch's parameters. An empty entity list
    /// fails with code 3.
    pub fn create_rectangular_pattern_input(
        &self,
        entities: Vec<SketchEntity>,
        distance_type: PatternDistanceType,
    ) -> Result<RectangularPatternConstraintInput, SketchError> {
        RectangularPatternConstraintInput::with_parameters(
            entities,
            distance_type,
            self.parameters.clone(),
        )
    }

    /// `addRectangularPattern(input)` (§11.2): apply a rectangular-pattern input,
    /// creating the instance copies and the constraint record. Every check runs and every
    /// copy is built before any mutation: a failure leaves the sketch untouched.
    ///
    /// Checks (all code 3): every input entity must name a point or curve of this sketch
    /// (an id this sketch does not hold is an entity of another sketch); the axes must be
    /// deducible (a zero-length direction line fails); the distances must evaluate as
    /// lengths (an unset distance is 0); the grid and the copy count must stay within the
    /// crate's limits; every copy must stay finite.
    ///
    /// Each instance copies the whole selection with its connectivity: a curve copy gets
    /// copies of its points, one per source point, so curves sharing a point share its
    /// copy. Suppressed cells are not created. The recorded mask always has one entry per
    /// instance of the effective grid.
    pub fn add_rectangular_pattern(
        &mut self,
        input: &RectangularPatternConstraintInput,
    ) -> Result<RectangularPatternConstraint, SketchError> {
        // --- Live sources. ---
        let mut sources: Vec<SketchEntity> = Vec::with_capacity(input.entities.len());
        for entry in &input.entities {
            match self.entity_by_id(entry.id()) {
                Some(live) if same_kind(live, entry) => sources.push(live.clone()),
                Some(_) => return Err(SketchError::PatternInput("invalid_entity")),
                None => return Err(SketchError::PatternInput("entity_not_in_sketch")),
            }
        }

        // --- Axes, counts and distances. ---
        let (axis_one, axis_two) =
            pattern_axes(input.direction_one.as_ref(), input.direction_two.as_ref())?;
        let quantity_one = input.count_one();
        let quantity_two = input.count_two();
        let distance = |v: Option<&ValueInput>| -> Result<f64, SketchError> {
            match v {
                None => Ok(0.0),
                Some(v) => {
                    let d = v.evaluate(&self.parameters, true)?;
                    if d.is_finite() {
                        Ok(d)
                    } else {
                        Err(SketchError::InvalidArgument("value"))
                    }
                }
            }
        };
        let distance_one = distance(input.distance_one.as_ref())?;
        let distance_two = distance(input.distance_two.as_ref())?;

        // --- The input grid and its mask. ---
        // There is no upper limit on the copies; a grid whose cells or copies cannot be
        // stored fails as an internal failure before anything is created.
        let out_of_memory = SketchError::InternalValidation("pattern_out_of_memory");
        let input_cells = mask_len(quantity_one, quantity_two).ok_or(out_of_memory.clone())?;
        let copies = input_cells
            .checked_mul(sources.len())
            .ok_or(out_of_memory.clone())?;
        let mut room: Vec<(i64, i64)> = Vec::new();
        room.try_reserve_exact(input_cells)
            .map_err(|_| out_of_memory.clone())?;
        drop(room);
        self.entities
            .try_reserve(copies)
            .map_err(|_| out_of_memory.clone())?;
        let input_mask = match &input.suppressed {
            Some(flags) if flags.len() != input_cells => {
                return Err(SketchError::PatternInput("suppression_length"));
            }
            Some(flags) => flags.clone(),
            None => false_mask(input_cells).ok_or(out_of_memory)?,
        };

        // --- A distance below 1e-6 collapses its axis to one instance; the mask keeps the
        // entries of the surviving cells, in scan order. ---
        let effective_one = if distance_one.abs() < COLLAPSE_DISTANCE {
            1
        } else {
            quantity_one
        };
        let effective_two = if distance_two.abs() < COLLAPSE_DISTANCE {
            1
        } else {
            quantity_two
        };
        let step1 = axis_step(
            distance_one,
            effective_one,
            input.symmetric_one,
            input.distance_type,
        );
        let step2 = axis_step(
            distance_two,
            effective_two,
            input.symmetric_two,
            input.distance_type,
        );
        let input_grid = grid_cells(
            quantity_one,
            quantity_two,
            input.symmetric_one,
            input.symmetric_two,
        );
        let cells = grid_cells(
            effective_one,
            effective_two,
            input.symmetric_one,
            input.symmetric_two,
        );
        let input_index: std::collections::HashMap<(i64, i64), usize> = input_grid
            .iter()
            .enumerate()
            .map(|(i, c)| (*c, i))
            .collect();
        let mask: Vec<bool> = cells
            .iter()
            .map(|cell| {
                input_index
                    .get(cell)
                    .and_then(|i| input_mask.get(*i).copied())
                    .unwrap_or(false)
            })
            .collect();

        // --- Build every live instance before any mutation. ---
        let source_points: Vec<EntityId> = sources
            .iter()
            .filter(|e| matches!(e, SketchEntity::Point(_)))
            .map(SketchEntity::id)
            .collect();
        let mut instances: Vec<Instance> = Vec::new();
        for (index, (k1, k2)) in cells.iter().enumerate() {
            if mask[index] {
                continue;
            }
            let delta = axis_one * (*k1 as f64 * step1) + axis_two * (*k2 as f64 * step2);
            if !(delta.x.is_finite() && delta.y.is_finite() && delta.z.is_finite()) {
                return Err(SketchError::InvalidGeometry("pattern_out_of_range"));
            }
            let mut instance = Instance {
                copies: Vec::with_capacity(sources.len()),
                points: Vec::new(),
            };
            for source in &sources {
                let copy = translate_entity(source, delta)?;
                let mut refs = Vec::new();
                if let SketchEntity::Curve(c) = source {
                    for r in &c.point_refs {
                        if let Some(i) = instance.points.iter().position(|(s, _)| s == r) {
                            refs.push(i);
                        } else if let Some(SketchEntity::Point(p)) = self.entity_by_id(*r) {
                            instance
                                .points
                                .push((*r, translated_point(p.point, delta)?));
                            refs.push(instance.points.len() - 1);
                        }
                    }
                }
                instance.copies.push((copy, refs));
            }
            instances.push(instance);
        }

        // --- Commit: per instance, each source in order — a point's copy, or a curve's
        // points (each once per instance) and then the curve. ---
        let mut created_entities: Vec<EntityId> = Vec::new();
        for instance in instances {
            let mut point_ids: Vec<Option<EntityId>> = vec![None; instance.points.len()];
            // A source point that a source curve also uses: the curve shares the point's
            // direct copy.
            let mut direct_points: Vec<(EntityId, EntityId)> = Vec::new();
            for ((mut copy, refs), source) in instance.copies.into_iter().zip(&sources) {
                if let SketchEntity::Curve(c) = &mut copy {
                    let mut ids = Vec::with_capacity(refs.len());
                    for i in refs {
                        let source_point = instance.points[i].0;
                        let id = match (
                            point_ids[i],
                            direct_points.iter().find(|(s, _)| *s == source_point),
                        ) {
                            (Some(id), _) => id,
                            (None, Some((_, id))) => *id,
                            (None, None) => {
                                let id = self.alloc();
                                let mut p = instance.points[i].1.clone();
                                p.id = id;
                                self.entities.push(SketchEntity::Point(p));
                                id
                            }
                        };
                        point_ids[i] = Some(id);
                        ids.push(id);
                    }
                    c.point_refs = ids;
                } else if source_points.contains(&source.id())
                    && let Some(i) = instance.points.iter().position(|(s, _)| *s == source.id())
                    && let Some(id) = point_ids[i]
                {
                    // Already created for an earlier curve: the copy is that point.
                    created_entities.push(id);
                    direct_points.push((source.id(), id));
                    continue;
                }
                let id = self.alloc();
                copy.set_id(id);
                if let SketchEntity::Point(_) = copy {
                    direct_points.push((source.id(), id));
                }
                self.entities.push(copy);
                created_entities.push(id);
            }
        }

        let constraint = RectangularPatternConstraint {
            entities: sources.iter().map(SketchEntity::id).collect(),
            created_entities,
            direction_one: input.direction_one,
            direction_two: input.direction_two,
            quantity_one: effective_one,
            quantity_two: effective_two,
            distance_one: ValueInput::Real(distance_one),
            distance_two: ValueInput::Real(distance_two),
            symmetric_one: input.symmetric_one,
            symmetric_two: input.symmetric_two,
            distance_type: input.distance_type,
            suppressed: mask,
        };
        self.patterns.push(constraint.clone());
        Ok(constraint)
    }
}

/// True when the live entity and the input entry are the same kind of entity (a point
/// entry must still name a point, a curve entry a curve).
fn same_kind(live: &SketchEntity, entry: &SketchEntity) -> bool {
    matches!(
        (live, entry),
        (SketchEntity::Point(_), SketchEntity::Point(_))
            | (SketchEntity::Curve(_), SketchEntity::Curve(_))
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchCurve};
    use crate::error::SketchErrorCode;
    use crate::sketch::{PointArg, Sketch, SketchCurveConstructionState, SketchPointHandle};
    use cw_math::Matrix4;
    use cw_math::Point3;

    fn sketch() -> Sketch {
        Sketch::new("Patterns", Matrix4::IDENTITY)
    }

    /// The seed: line AB from (1, 1, 0) to (5, 1, 0), pushed directly (no points).
    fn push_ab(s: &mut Sketch) -> EntityId {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![])
    }

    /// The direction line O→(1, 0).
    fn direction_x() -> SketchLine {
        SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
    }

    fn input_of(
        s: &Sketch,
        ids: &[EntityId],
        kind: PatternDistanceType,
    ) -> RectangularPatternConstraintInput {
        let entities = ids
            .iter()
            .map(|id| s.entity_by_id(*id).expect("seed").clone())
            .collect();
        s.create_rectangular_pattern_input(entities, kind)
            .expect("input")
    }

    fn input_with(q1: f64, d1: f64) -> RectangularPatternConstraintInput {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(q1)).unwrap();
        input.set_distance_one(ValueInput::Real(d1));
        input
    }

    /// The start point of the line with the given id.
    fn line_start(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(SketchCurve {
                curve: CurveGeometry::Line(l),
                ..
            })) => l.start(),
            other => panic!("not a line: {other:?}"),
        }
    }

    fn assert_near(a: Point3, b: Point3) {
        assert!(a.distance_to(b) < 1e-12, "{a:?} != {b:?}");
    }

    fn starts(s: &Sketch, c: &RectangularPatternConstraint) -> Vec<Point3> {
        c.created_entities()
            .iter()
            .map(|id| line_start(s, *id))
            .collect()
    }

    /// A 3×2 spacing pattern of AB (steps 0.7 and 0.2) built in `s`.
    fn grid_input(s: &mut Sketch) -> (EntityId, RectangularPatternConstraintInput) {
        let ab = push_ab(s);
        let mut input = input_of(s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(3.0)).unwrap();
        input.set_quantity_two(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(0.7));
        input.set_distance_two(ValueInput::Real(0.2));
        (ab, input)
    }

    #[test]
    fn fresh_input_defaults() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        assert!(input.quantity_one().is_none());
        assert!(input.quantity_two().is_none());
        assert!(input.distance_one().is_none());
        assert!(input.distance_two().is_none());
        assert!(!input.symmetric_one());
        assert!(!input.symmetric_two());
        // Unset quantities count 3: the default mask has 3 × 3 − 1 entries.
        assert_eq!(input.suppressed(), vec![false; 8]);
        assert!(input.direction_one().is_none());
        assert!(input.direction_two().is_none());
        // An empty entity list is refused.
        assert_eq!(
            RectangularPatternConstraintInput::new(Vec::new(), PatternDistanceType::Spacing)
                .unwrap_err(),
            SketchError::InvalidArgument("value")
        );
    }

    #[test]
    fn quantities_round_half_away_from_zero_in_their_setters() {
        assert_eq!(instance_count(3.0), Some(3));
        assert_eq!(instance_count(2.5), Some(3));
        assert_eq!(instance_count(2.4), Some(2));
        assert_eq!(instance_count(1.5), Some(2));
        assert_eq!(instance_count(0.5), Some(1));
        assert_eq!(instance_count(0.4), None);
        assert_eq!(instance_count(-0.5), None);
        assert_eq!(instance_count(f64::NAN), None);
        assert_eq!(
            instance_count(MAX_PATTERN_AXIS_COUNT as f64),
            Some(MAX_PATTERN_AXIS_COUNT)
        );
        assert_eq!(instance_count(MAX_PATTERN_AXIS_COUNT as f64 + 0.5), None);
        assert_eq!(instance_count(f64::MAX), None);
        assert_eq!(instance_count(f64::INFINITY), None);
        let mut input = input_with(3.0, 0.7);
        for (v, n) in [(2.5, 3), (2.4, 2), (0.5, 1)] {
            input.set_quantity_one(ValueInput::Real(v)).unwrap();
            assert_eq!(input.count_one(), n);
        }
        for v in [0.4, -1.0, 0.0] {
            let err = input.set_quantity_one(ValueInput::Real(v)).unwrap_err();
            assert_eq!(err, SketchError::InvalidArgument("quantity"));
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        // The failed sets kept the last good value.
        assert_eq!(input.quantity_one(), Some(&ValueInput::Real(0.5)));
    }

    #[test]
    fn rounded_quantities_place_the_copies() {
        for (q, copies) in [(2.5, 2), (2.4, 1), (0.5, 0)] {
            let mut s = sketch();
            let ab = push_ab(&mut s);
            let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
            input.set_quantity_one(ValueInput::Real(q)).unwrap();
            input.set_distance_one(ValueInput::Real(0.7));
            let c = s.add_rectangular_pattern(&input).unwrap();
            assert_eq!(c.created_entities().len(), copies, "quantity {q}");
        }
    }

    #[test]
    fn expressions_evaluate_against_the_sketch_parameters() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        // Unknown parameter, a length where a count is expected, bad syntax.
        for text in ["d1 + 1", "2 mm", "2 +"] {
            let err = input
                .set_quantity_one(ValueInput::Expression(text.into()))
                .unwrap_err();
            assert_eq!(err, SketchError::InvalidExpression);
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        input
            .set_quantity_one(ValueInput::Expression("1 + 1".into()))
            .unwrap();
        assert_eq!(input.count_one(), 2);
        // A distance is only evaluated when the pattern is applied.
        input.set_distance_one(ValueInput::Expression("nope".into()));
        let before = s.entity_count();
        assert_eq!(
            s.add_rectangular_pattern(&input).unwrap_err(),
            SketchError::InvalidExpression
        );
        assert_eq!(s.entity_count(), before);
        // A length expression in the default distance unit (cm here).
        input.set_distance_one(ValueInput::Expression("7 mm".into()));
        let c = s.add_rectangular_pattern(&input).unwrap();
        assert_near(
            line_start(&s, c.created_entities()[0]),
            Point3::new(1.7, 1.0, 0.0),
        );
        // Parameters of the sketch's table take part.
        let mut table = cw_expr::ParameterTable::new(cw_units::UnitContext::default());
        table.add("d1", "2", "", "").expect("parameter");
        s.set_parameters(table);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input
            .set_quantity_one(ValueInput::Expression("d1 + 1".into()))
            .unwrap();
        assert_eq!(input.count_one(), 3);
    }

    #[test]
    fn axis_offsets_and_steps() {
        assert_eq!(axis_offsets(3, 0.7, false), vec![0.0, 0.7, 1.4]);
        assert_eq!(axis_offsets(3, 0.7, true), vec![-0.7, 0.0, 0.7]);
        assert_eq!(axis_offsets(4, 0.7, true), vec![-0.7, 0.0, 0.7, 1.4]);
        assert_eq!(axis_offsets(3, -2.0, false), vec![0.0, -2.0, -4.0]);
        // Small symmetric counts: n = 1 → {0}; n = 2 → {0, +1}.
        assert_eq!(axis_offsets(1, 0.7, true), vec![0.0]);
        assert_eq!(axis_offsets(2, 0.7, true), vec![0.0, 0.7]);
        let extent = PatternDistanceType::Extent;
        assert_eq!(axis_step(1.4, 3, false, extent), 0.7);
        assert_eq!(axis_step(1.4, 3, true, extent), 1.4);
        assert_eq!(axis_step(1.4, 4, true, extent), 0.7);
        assert_eq!(axis_step(1.4, 1, false, extent), 0.0);
        assert_eq!(axis_step(1.4, 3, true, PatternDistanceType::Spacing), 1.4);
    }

    #[test]
    fn pattern_cells_follow_the_row_major_scan() {
        let cells = pattern_cells(3, 2, 0.7, 0.2, false, false);
        assert_eq!(
            cells,
            vec![(0.7, 0.0), (1.4, 0.0), (0.0, 0.2), (0.7, 0.2), (1.4, 0.2),]
        );
        let cells = pattern_cells(3, 2, 0.7, 0.2, true, false);
        assert_eq!(
            cells,
            vec![(-0.7, 0.0), (0.7, 0.0), (-0.7, 0.2), (0.0, 0.2), (0.7, 0.2),]
        );
        let cells = pattern_cells(4, 4, 0.7, 0.2, false, false);
        assert_eq!(cells.len(), 15);
        assert_eq!(cells[3], (0.0, 0.2));
    }

    #[test]
    fn suppression_needs_both_quantities_and_the_right_length() {
        let mut input = input_with(3.0, 0.7);
        // Quantity two is not set yet.
        assert_eq!(
            input.set_suppressed(vec![false; 8]).unwrap_err(),
            SketchError::PatternInput("quantity_two_not_set")
        );
        input.set_quantity_two(ValueInput::Real(2.0)).unwrap();
        assert_eq!(input.suppressed(), vec![false; 5]);
        assert_eq!(
            input.set_suppressed(vec![]).unwrap_err(),
            SketchError::InvalidArgument("value")
        );
        assert_eq!(
            input.set_suppressed(vec![false]).unwrap_err(),
            SketchError::PatternInput("suppression_length")
        );
        input
            .set_suppressed(vec![false, true, false, false, false])
            .expect("correct length");
        let err = input.set_suppressed(vec![true; 4]).expect_err("4 entries");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(input.suppressed(), vec![false, true, false, false, false]);
        // Quantity one is checked first.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut fresh = input_of(&s, &[ab], PatternDistanceType::Spacing);
        fresh.set_quantity_two(ValueInput::Real(2.0)).unwrap();
        assert_eq!(
            fresh.set_suppressed(vec![false; 5]).unwrap_err(),
            SketchError::PatternInput("quantity_one_not_set")
        );
    }

    #[test]
    fn direction_setters_reject_null_and_direction_two_first() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        assert_eq!(
            input.set_direction_one(None).unwrap_err(),
            SketchError::InvalidArgument("value")
        );
        assert_eq!(
            input.set_direction_two(Some(direction_x())).unwrap_err(),
            SketchError::PatternInput("direction_one_not_set")
        );
        input.set_direction_one(Some(direction_x())).unwrap();
        assert_eq!(
            input.set_direction_two(None).unwrap_err(),
            SketchError::InvalidArgument("value")
        );
        input
            .set_direction_two(Some(SketchLine::new(
                Point3::ORIGIN,
                Point3::new(0.0, 1.0, 0.0),
            )))
            .unwrap();
        assert!(input.direction_two().is_some());
        // The compound setters reject every null argument.
        let err = input
            .set_direction_one_compound(
                None,
                Some(ValueInput::Real(3.0)),
                Some(ValueInput::Real(0.7)),
            )
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("value"));
        let err = input
            .set_direction_one_compound(Some(direction_x()), None, Some(ValueInput::Real(0.7)))
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("value"));
        let err = input
            .set_direction_one_compound(
                Some(direction_x()),
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(0.7)),
            )
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("quantity"));
    }

    #[test]
    fn add_places_copies_in_row_major_order() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(3.0)).unwrap();
        input.set_distance_one(ValueInput::Real(0.7));
        let before = s.entity_count();
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("3×1 spacing pattern");
        assert_eq!(constraint.created_entities().len(), 2);
        assert_eq!(s.entity_count(), before + 2);
        let first = starts(&s, &constraint);
        assert_eq!(first[0], Point3::new(1.7, 1.0, 0.0));
        assert_eq!(first[1], Point3::new(2.4, 1.0, 0.0));
        // Direction two unused: its default quantity 3 collapses on the zero distance.
        assert_eq!(constraint.quantity_two(), 1);
        assert_eq!(constraint.distance_two(), &ValueInput::Real(0.0));
        assert_eq!(constraint.quantity_one(), 3);
    }

    #[test]
    fn unset_quantity_defaults_to_three_and_unset_distance_to_zero() {
        // Only distance one: three instances along direction one.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_distance_one(ValueInput::Real(0.7));
        let c = s.add_rectangular_pattern(&input).unwrap();
        let p = starts(&s, &c);
        assert_eq!(p.len(), 2);
        assert_near(p[0], Point3::new(1.7, 1.0, 0.0));
        assert_near(p[1], Point3::new(2.4, 1.0, 0.0));
        // Only a quantity: no distance, no copies.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_quantity_one(ValueInput::Real(4.0)).unwrap();
        let c = s.add_rectangular_pattern(&input).unwrap();
        assert!(c.created_entities().is_empty());
        assert_eq!(c.quantity_one(), 1);
        // Direction two's distance with its quantity unset: three instances along it.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_quantity_one(ValueInput::Real(1.0)).unwrap();
        input.set_distance_two(ValueInput::Real(0.2));
        let c = s.add_rectangular_pattern(&input).unwrap();
        let p = starts(&s, &c);
        assert_eq!(p.len(), 2);
        assert_near(p[0], Point3::new(1.0, 1.2, 0.0));
        assert_near(p[1], Point3::new(1.0, 1.4, 0.0));
    }

    #[test]
    fn default_perpendicular_is_counter_clockwise() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(1.0)).unwrap();
        input.set_quantity_two(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(0.0));
        input.set_distance_two(ValueInput::Real(0.2));
        let c = s.add_rectangular_pattern(&input).unwrap();
        assert_eq!(starts(&s, &c), vec![Point3::new(1.0, 1.2, 0.0)]);
        assert_eq!(
            perpendicular(Vector3::new(0.0, 1.0, 0.0)),
            Vector3::new(-1.0, 0.0, 0.0)
        );
    }

    #[test]
    fn both_directions_point_away_from_each_other() {
        // Direction one (5,0)→(0,0) ends on direction two's line, so it is reversed to +X;
        // direction two (0,0)→(0,3) starts on direction one's line and stays +Y.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input
            .set_direction_one(Some(SketchLine::new(
                Point3::new(5.0, 0.0, 0.0),
                Point3::ORIGIN,
            )))
            .unwrap();
        input
            .set_direction_two(Some(SketchLine::new(
                Point3::ORIGIN,
                Point3::new(0.0, 3.0, 0.0),
            )))
            .unwrap();
        input.set_quantity_one(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(1.0));
        let c = s.add_rectangular_pattern(&input).unwrap();
        assert_eq!(starts(&s, &c), vec![Point3::new(2.0, 1.0, 0.0)]);
        // Parallel directions: direction two becomes the perpendicular of direction one.
        let (d1, d2) = pattern_axes(
            Some(&direction_x()),
            Some(&SketchLine::new(
                Point3::new(0.0, 2.0, 0.0),
                Point3::new(3.0, 2.0, 0.0),
            )),
        )
        .unwrap();
        assert_eq!(d1, Vector3::X);
        assert!((d2 - Vector3::Y).length() < 1e-12);
        // A zero-length direction line cannot give an axis.
        assert_eq!(
            pattern_axes(Some(&SketchLine::new(Point3::ORIGIN, Point3::ORIGIN)), None).unwrap_err(),
            SketchError::PatternInput("cannot_deduce_axes")
        );
    }

    #[test]
    fn extent_mode_spreads_the_distance() {
        let run = |n: f64, symmetric: bool| {
            let mut s = sketch();
            let ab = push_ab(&mut s);
            let mut input = input_of(&s, &[ab], PatternDistanceType::Extent);
            input.set_direction_one(Some(direction_x())).unwrap();
            input.set_quantity_one(ValueInput::Real(n)).unwrap();
            input.set_distance_one(ValueInput::Real(1.4));
            input.set_symmetric_one(symmetric);
            let c = s.add_rectangular_pattern(&input).unwrap();
            starts(&s, &c)
        };
        let p = run(3.0, false);
        assert_near(p[0], Point3::new(1.7, 1.0, 0.0));
        assert_near(p[1], Point3::new(2.4, 1.0, 0.0));
        // Symmetric, odd count: step 2·1.4/2 = 1.4, copies at −1.4 and +1.4.
        let p = run(3.0, true);
        assert_near(p[0], Point3::new(-0.4, 1.0, 0.0));
        assert_near(p[1], Point3::new(2.4, 1.0, 0.0));
        // Symmetric, even count: step 2·1.4/4 = 0.7, offsets −0.7, +0.7, +1.4.
        let p = run(4.0, true);
        assert_near(p[0], Point3::new(0.3, 1.0, 0.0));
        assert_near(p[1], Point3::new(1.7, 1.0, 0.0));
        assert_near(p[2], Point3::new(2.4, 1.0, 0.0));
    }

    #[test]
    fn small_distances_collapse_their_axis() {
        let run = |q: f64, d: f64| {
            let mut s = sketch();
            let ab = push_ab(&mut s);
            let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
            input.set_quantity_one(ValueInput::Real(q)).unwrap();
            input.set_distance_one(ValueInput::Real(d));
            let c = s.add_rectangular_pattern(&input).unwrap();
            (c.quantity_one(), starts(&s, &c))
        };
        assert_eq!(run(3.0, 0.0), (1, vec![]));
        assert_eq!(run(3.0, 5e-7), (1, vec![]));
        let (q, p) = run(2.0, 1e-6);
        assert_eq!(q, 2);
        assert_near(p[0], Point3::new(1.0 + 1e-6, 1.0, 0.0));
        // Direction two collapses the same way.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(1.0)).unwrap();
        input.set_quantity_two(ValueInput::Real(3.0)).unwrap();
        input.set_distance_one(ValueInput::Real(0.0));
        input.set_distance_two(ValueInput::Real(0.0));
        let c = s.add_rectangular_pattern(&input).unwrap();
        assert_eq!(c.quantity_two(), 1);
        assert!(c.created_entities().is_empty());
    }

    #[test]
    fn suppressed_cells_are_not_created() {
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        input
            .set_suppressed(vec![false, true, false, false, true])
            .expect("5 entries for 3×2");
        let before = s.entity_count();
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("suppressed pattern");
        assert_eq!(
            constraint.suppressed(),
            vec![false, true, false, false, true]
        );
        let visible = starts(&s, &constraint);
        assert_eq!(visible.len(), 3);
        assert_near(visible[0], Point3::new(1.7, 1.0, 0.0));
        assert_near(visible[1], Point3::new(1.0, 1.2, 0.0));
        assert_near(visible[2], Point3::new(1.7, 1.2, 0.0));
        // Only the three live copies exist.
        assert_eq!(s.entity_count(), before + 3);
    }

    #[test]
    fn unassigned_mask_is_materialized_on_the_constraint() {
        let mut s = sketch();
        let (_, input) = grid_input(&mut s);
        let constraint = s.add_rectangular_pattern(&input).expect("pattern");
        assert_eq!(constraint.suppressed(), vec![false; 5]);
        assert_eq!(constraint.created_entities().len(), 5);
    }

    #[test]
    fn collapsed_axis_keeps_the_mask_entries_of_the_surviving_instances() {
        // A zero distance on direction one collapses the 3×2 grid to 1×2; the one surviving
        // cell is input entry 2, so its flag is carried over.
        let mut s = sketch();
        let (ab, mut input) = grid_input(&mut s);
        input.set_distance_one(ValueInput::Real(0.0));
        input
            .set_suppressed(vec![false, false, true, false, false])
            .expect("5 entries");
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("collapsed pattern");
        assert_eq!(constraint.quantity_one(), 1);
        assert_eq!(constraint.suppressed(), vec![true]);
        assert!(constraint.created_entities().is_empty());
        assert!(
            !s.iter()
                .any(|e| matches!(e, SketchEntity::Curve(c) if c.id() != ab))
        );
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        input.set_distance_one(ValueInput::Real(0.0));
        input
            .set_suppressed(vec![true, false, false, false, false])
            .expect("5 entries");
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("collapsed pattern");
        assert_eq!(constraint.suppressed(), vec![false]);
        assert_eq!(starts(&s, &constraint), vec![Point3::new(1.0, 1.2, 0.0)]);
    }

    #[test]
    fn mask_assigned_for_other_quantities_is_rejected_untouched() {
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        input.set_suppressed(vec![false; 5]).expect("5 entries");
        input.set_quantity_one(ValueInput::Real(4.0)).unwrap();
        let before = s.entity_count();
        let err = s.add_rectangular_pattern(&input).expect_err("stale mask");
        assert_eq!(err, SketchError::PatternInput("suppression_length"));
        assert_eq!(s.entity_count(), before);
        assert!(s.pattern_constraints().is_empty());
    }

    #[test]
    fn a_large_pattern_makes_every_copy() {
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        input.set_quantity_one(ValueInput::Real(10_000.0)).unwrap();
        input.set_quantity_two(ValueInput::Real(1.0)).unwrap();
        let before = s.curves().count();
        s.add_rectangular_pattern(&input).expect("large pattern");
        assert_eq!(s.curves().count(), before + 9_999);
    }

    #[test]
    fn huge_and_nonfinite_inputs_are_rejected_before_any_copy() {
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        let before = s.entity_count();
        let assert_untouched = |s: &Sketch, err: SketchError| {
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
            assert_eq!(s.entity_count(), before);
            assert!(s.pattern_constraints().is_empty());
        };
        assert!(input.set_quantity_one(ValueInput::Real(f64::MAX)).is_err());
        input
            .set_quantity_one(ValueInput::Real(MAX_PATTERN_AXIS_COUNT as f64))
            .unwrap();
        input
            .set_quantity_two(ValueInput::Real(MAX_PATTERN_AXIS_COUNT as f64))
            .unwrap();
        // No upper limit, but a grid that cannot be stored fails as an internal failure.
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("grid too large to store");
        assert_eq!(
            err,
            SketchError::InternalValidation("pattern_out_of_memory")
        );
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(s.entity_count(), before);
        assert!(s.pattern_constraints().is_empty());
        assert!(
            input
                .set_quantity_one(ValueInput::Real(MAX_PATTERN_AXIS_COUNT as f64 + 1.0))
                .is_err()
        );
        assert!(input.set_suppressed(vec![false]).is_err());
        input.set_quantity_one(ValueInput::Real(3.0)).unwrap();
        input.set_quantity_two(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(f64::NAN));
        let err = s.add_rectangular_pattern(&input).expect_err("NaN distance");
        assert_untouched(&s, err);
        input.set_distance_one(ValueInput::Real(0.7));
        input.set_distance_two(ValueInput::Real(f64::INFINITY));
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("infinite distance");
        assert_untouched(&s, err);
        input.set_distance_two(ValueInput::Real(f64::MAX));
        input.set_quantity_two(ValueInput::Real(3.0)).unwrap();
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("overflowing copies");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("pattern_out_of_range")
        ));
        assert_untouched(&s, err);
    }

    #[test]
    fn a_deleted_source_is_rejected_and_copies_follow_live_geometry() {
        let mut s = sketch();
        let (ab, input) = grid_input(&mut s);
        s.move_entities(
            &[crate::sketch::SketchEntityArg::Entity(ab)],
            &Matrix4::from_translation(Vector3::new(0.0, 3.0, 0.0)),
        )
        .expect("move AB");
        let constraint = s.add_rectangular_pattern(&input).expect("pattern");
        assert_near(
            line_start(&s, constraint.created_entities()[0]),
            Point3::new(1.7, 4.0, 0.0),
        );
        assert_eq!(constraint.entities(), &[ab]);
        let first_copy = constraint.created_entities()[0];
        assert!(s.delete_entity(first_copy));
        assert_eq!(s.pattern_constraints()[0].created_entities().len(), 4);
        assert!(s.delete_entity(ab));
        assert!(s.pattern_constraints().is_empty());
        // The source no longer exists in this sketch.
        let before = s.entity_count();
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("deleted source");
        assert_eq!(err, SketchError::PatternInput("entity_not_in_sketch"));
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn a_conic_whose_copy_overflows_is_rejected_untouched() {
        let mut s = sketch();
        let conic = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                0.5,
            )
            .expect("conic");
        let mut input = input_of(&s, &[conic], PatternDistanceType::Spacing);
        input.set_quantity_one(ValueInput::Real(3.0)).unwrap();
        input.set_distance_one(ValueInput::Real(f64::MAX));
        let before = s.entity_count();
        let err = s.add_rectangular_pattern(&input).expect_err("overflow");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn signed_steps_place_copies() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_direction_one(Some(direction_x())).unwrap();
        input.set_quantity_one(ValueInput::Real(3.0)).unwrap();
        input.set_distance_one(ValueInput::Real(-0.2));
        let constraint = s.add_rectangular_pattern(&input).expect("negative step");
        let p = starts(&s, &constraint);
        assert_near(p[0], Point3::new(0.8, 1.0, 0.0));
        assert_near(p[1], Point3::new(0.6, 1.0, 0.0));
    }

    #[test]
    fn copies_take_the_line_style_and_share_copied_points() {
        // Lines AB and BC share B; a construction source gives construction copies, a
        // fixed source an unfixed copy.
        let mut s = sketch();
        let raw = |x: f64, y: f64| PointArg::Raw(Point3::new(x, y, 0.0));
        let first = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
            .unwrap();
        let b = match s.entity_by_id(first) {
            Some(SketchEntity::Curve(c)) => c.point_refs[1],
            _ => panic!("line"),
        };
        let second = s
            .add_line_by_two_points(
                Some(PointArg::Handle(SketchPointHandle::new(
                    s.id(),
                    b,
                    Point3::new(1.0, 0.0, 0.0),
                ))),
                Some(raw(1.0, 1.0)),
            )
            .unwrap();
        s.set_construction_state(&[first], SketchCurveConstructionState::Construction)
            .unwrap();
        for e in &mut s.entities {
            if let SketchEntity::Curve(c) = e
                && c.id() == second
            {
                c.is_fixed = true;
            }
        }
        let mut input = input_of(&s, &[first, second], PatternDistanceType::Spacing);
        input.set_quantity_one(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(1.0));
        let before = s.entity_count();
        let c = s.add_rectangular_pattern(&input).unwrap();
        // Two curves and three points (A', B', C').
        assert_eq!(s.entity_count(), before + 5);
        assert_eq!(c.created_entities().len(), 2);
        let curve = |id: EntityId| match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.clone(),
            _ => panic!("curve"),
        };
        let (c1, c2) = (
            curve(c.created_entities()[0]),
            curve(c.created_entities()[1]),
        );
        assert!(c1.is_construction());
        assert!(!c2.is_construction());
        assert!(!c2.is_fixed());
        assert!(c2.is_visible());
        assert_eq!(c1.point_refs[1], c2.point_refs[0]);
        match s.entity_by_id(c1.point_refs[1]) {
            Some(SketchEntity::Point(p)) => assert_near(p.point, Point3::new(2.0, 0.0, 0.0)),
            _ => panic!("point"),
        }
    }

    #[test]
    fn pattern_rejections_report_code_3_and_leave_the_sketch_untouched() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let before = s.entity_count();
        let mut input = input_of(&s, &[ab], PatternDistanceType::Spacing);
        input.set_quantity_one(ValueInput::Real(2.0)).unwrap();
        input.set_distance_one(ValueInput::Real(0.7));
        input
            .set_direction_one(Some(SketchLine::new(Point3::ORIGIN, Point3::ORIGIN)))
            .unwrap();
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("zero-length direction");
        assert_eq!(err, SketchError::PatternInput("cannot_deduce_axes"));
        // An entry naming a point where a curve was given.
        let mut wrong = input_of(&s, &[ab], PatternDistanceType::Spacing);
        wrong.entities[0] = SketchEntity::Point(SketchPoint {
            id: ab,
            name: None,
            point: Point3::ORIGIN,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            is_projected: false,
        });
        assert_eq!(
            s.add_rectangular_pattern(&wrong).unwrap_err(),
            SketchError::PatternInput("invalid_entity")
        );
        assert_eq!(s.entity_count(), before);
        assert!(s.pattern_constraints().is_empty());
    }
}

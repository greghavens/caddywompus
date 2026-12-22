//! §12 rectangular pattern constraints: the input, the constraint record, the verified
//! placement rules and the creation call.
//!
//! Two-phase flow follows the reference: `createRectangularPatternInput(entities,
//! distanceType)` builds a `RectangularPatternConstraintInput` (§11.2), its setters
//! validate each assignment (§12.1), then `Sketch::add_rectangular_pattern` applies the
//! input (§11.2). Passing no input to `addRectangularPattern` is a code-3 failure in the
//! reference; a Rust reference cannot be absent, so that case cannot arise here (noted in
//! `UNCERTAIN.md` item 22).
//!
//! Placement rules checked against the spec's evidence:
//! - direction one is the line entity's geometry; `null` is the sketch X axis (§12.1).
//! - direction two (used only when set): `null` is perpendicular to direction one (§12.1;
//!   the perpendicular's sign is unverified — item 24).
//! - non-symmetric axis offsets are `{0 .. n−1} · step`; symmetric offsets are
//!   `−floor((n−1)/2)` consecutive steps (n = 3 → {−1, 0, +1}, §22.6; n = 4 →
//!   {−1, 0, +1, +2}, §22.4: displacements −0.7/+0.7/+1.4 cm at step 0.7).
//! - the original entity is offset (0, 0) on both axes and is always part of the grid;
//!   the suppression array has `q1 × q2 − 1` entries because the original is excluded
//!   (§12.1).
//! - creation order and suppression order are the same: a row-major grid scan (outer =
//!   axis-two offsets, inner = axis-one offsets) skipping the (0, 0) cell (§22.6: the
//!   3×2 five-entry list and the "entry 3 of a 4×4 list is the first entry of the second
//!   row" rule both follow the scan; the original is not necessarily created first).
//! - quantities: a real quantity `v ≥ 1.0` gives `ceil(v)` instances (§22.4: 2.5 → 3);
//!   `v < 1.0` fails with code 3 (§22.4: 0, −1 and the 2 mm input all fail).
//! - an unused direction two gets quantity 1 and distance 0 parameters (§22.4).
//! - a real step of 0 collapses the recorded quantity to 1 and creates no copies on that
//!   axis (§22.5; verified for direction one only — item 27).

use cw_math::{Matrix4, Vector3};

use crate::entity::{EntityId, SketchCurve, SketchEntity, SketchLine, SketchPoint, SketchText};
use crate::error::SketchError;
use crate::sketch::{Sketch, geometry_is_finite, transform_curve};

/// §12.1: how the pattern's spacing is given. The reference stores one of the two per
/// pattern (ExtentPatternDistanceType = 0, SpacingPatternDistanceType = 1); the crate
/// stores the enum and the distance-type setter keeps the last write (§12.1 records the
/// setter, not the storage).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PatternDistanceType {
    /// The distance is the pitch between neighbouring instances.
    #[default]
    Spacing,
    /// The distance is the total span from first to last instance.
    Extent,
}

/// The value shape of the pattern's quantity/distance properties (§12.1: `ValueInput`).
/// The reference accepts a numeric quantity or an expression; this crate has no parameter
/// table, so an unevaluable expression is a code-3 failure at apply time (item 22). The
/// reference's "2 mm" unit rejection is unrepresentable in a unitless `f64` (item 22).
#[derive(Clone, Debug, PartialEq)]
pub enum ValueInput {
    /// A numeric quantity, in model units (cm for lengths).
    Real(f64),
    /// An unevaluated expression string.
    Expression(String),
}

impl ValueInput {
    /// The numeric value, or `None` when the input is an unevaluable expression.
    #[must_use]
    pub fn as_real(&self) -> Option<f64> {
        match self {
            Self::Real(v) => Some(*v),
            Self::Expression(_) => None,
        }
    }
}

/// §12.1: the rectangular-pattern input, created by
/// `createRectangularPatternInput(entities, distanceType)` (§11.2).
#[derive(Clone, Debug)]
pub struct RectangularPatternConstraintInput {
    /// The patterned entities (§12.1: sketch points and curves). Each entry is identified by
    /// its entity id: applying the input resolves every id against the receiving sketch and
    /// uses the entity's live geometry, and an entry that does not name a point or curve of
    /// that sketch fails with code 3 (Fusion's rejection of an entity from another sketch).
    entities: Vec<SketchEntity>,
    /// §12.1: `null` = sketch X axis. Setting null also clears direction two.
    direction_one: Option<SketchLine>,
    /// §12.1: `null` = perpendicular to direction one; direction one must already be set
    /// before this is set to non-null, otherwise code 3.
    direction_two: Option<SketchLine>,
    /// §12.1: counts include the original. Stored unevaluated; the range check runs at
    /// apply time (§12.1: the quantity is evaluated on the constraint and must be at
    /// least 1).
    quantity_one: Option<ValueInput>,
    quantity_two: Option<ValueInput>,
    /// §12.1: meaning depends on `distanceType` (extent or spacing).
    distance_one: Option<ValueInput>,
    distance_two: Option<ValueInput>,
    /// §12.1: initially both symmetry flags are false (§22.3).
    symmetric_one: bool,
    symmetric_two: bool,
    distance_type: PatternDistanceType,
    /// §12.1: the mask the caller assigned, if any; the setter validates the length against
    /// the evaluated quantities (`q1 × q2 − 1`, U-67). Without an assignment the getter
    /// reports the default all-false mask for the current quantities (§22.4).
    suppressed: Option<Vec<bool>>,
}

/// The largest instance count one pattern axis accepts. The reference records no upper
/// bound; the crate refuses larger counts (code 3) so a huge finite quantity cannot exhaust
/// memory before any geometry is created.
pub const MAX_PATTERN_AXIS_COUNT: usize = 10_000;

/// The largest number of entities one pattern may create (instances × patterned entities,
/// hidden instances included). Same rationale as [`MAX_PATTERN_AXIS_COUNT`].
pub const MAX_PATTERN_COPIES: usize = 100_000;

/// The number of mask entries of a `q1 × q2` grid (`q1 × q2 − 1`), or `None` when the grid
/// exceeds the crate's resource limits.
fn mask_len(q1: usize, q2: usize) -> Option<usize> {
    let cells = q1.checked_mul(q2)?;
    if q1 > MAX_PATTERN_AXIS_COUNT || q2 > MAX_PATTERN_AXIS_COUNT || cells > MAX_PATTERN_COPIES {
        return None;
    }
    cells.checked_sub(1)
}

impl RectangularPatternConstraintInput {
    /// `createRectangularPatternInput(entities, distanceType)` — the verified constructor
    /// (§11.2). §22.3: a fresh input starts with all four quantities/distances unset,
    /// both symmetry flags false and the suppression array empty.
    #[must_use]
    pub fn new(entities: Vec<SketchEntity>, distance_type: PatternDistanceType) -> Self {
        Self {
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
        }
    }

    /// `entities` getter (§12.1).
    #[must_use]
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }

    /// `directionOneEntity` setter (§12.1): null denotes the implicit sketch X axis and
    /// **also clears direction two**.
    pub fn set_direction_one(&mut self, line: Option<SketchLine>) {
        self.direction_one = line;
        if line.is_none() {
            self.direction_two = None;
        }
    }

    /// `directionOneEntity` getter (§12.1).
    #[must_use]
    pub fn direction_one(&self) -> Option<&SketchLine> {
        self.direction_one.as_ref()
    }

    /// `directionTwoEntity` setter (§12.1): direction one must already be set before this
    /// is set to non-null, otherwise code 3; a line from another sketch also fails code 3
    /// (unrepresentable in Rust — noted).
    pub fn set_direction_two(&mut self, line: Option<SketchLine>) -> Result<(), SketchError> {
        if line.is_some() && self.direction_one.is_none() {
            return Err(SketchError::InvalidParameter("directionTwoEntity"));
        }
        self.direction_two = line;
        Ok(())
    }

    /// `directionTwoEntity` getter (§12.1).
    #[must_use]
    pub fn direction_two(&self) -> Option<&SketchLine> {
        self.direction_two.as_ref()
    }

    /// `setDirectionOne(line, quantityOne, distanceOne)` — the compound setter (§12.1)
    /// setting all three. The null direction property denotes the implicit axis on the
    /// individual setter, but the combined setter rejects a missing line with code 3 (§22.3);
    /// a null quantity or distance
    /// also fails code 3. A line from another sketch fails code 3 (unrepresentable).
    pub fn set_direction_one_compound(
        &mut self,
        line: Option<SketchLine>,
        quantity: Option<ValueInput>,
        distance: Option<ValueInput>,
    ) -> Result<bool, SketchError> {
        let line = line.ok_or(SketchError::InvalidParameter("directionOneEntity"))?;
        let quantity = quantity.ok_or(SketchError::InvalidParameter("quantityOne"))?;
        let distance = distance.ok_or(SketchError::InvalidParameter("distanceOne"))?;
        self.set_direction_one(Some(line));
        self.quantity_one = Some(quantity);
        self.distance_one = Some(distance);
        Ok(true)
    }

    /// `setDirectionTwo(line, quantityTwo, distanceTwo)` — the compound setter
    /// (§12.1), same rules as `set_direction_one_compound`.
    pub fn set_direction_two_compound(
        &mut self,
        line: Option<SketchLine>,
        quantity: Option<ValueInput>,
        distance: Option<ValueInput>,
    ) -> Result<bool, SketchError> {
        let line = line.ok_or(SketchError::InvalidParameter("directionTwoEntity"))?;
        let quantity = quantity.ok_or(SketchError::InvalidParameter("quantityTwo"))?;
        let distance = distance.ok_or(SketchError::InvalidParameter("distanceTwo"))?;
        self.set_direction_two(Some(line))?;
        self.quantity_two = Some(quantity);
        self.distance_two = Some(distance);
        Ok(true)
    }

    /// `quantityOne` setter (§12.1): stores the `ValueInput` unevaluated; the reference
    /// rejects a null with code 3 (unrepresentable in Rust — noted).
    pub fn set_quantity_one(&mut self, value: ValueInput) {
        self.quantity_one = Some(value);
    }

    /// `quantityOne` getter (§12.1).
    #[must_use]
    pub fn quantity_one(&self) -> Option<&ValueInput> {
        self.quantity_one.as_ref()
    }

    /// `quantityTwo` setter (§12.1).
    pub fn set_quantity_two(&mut self, value: ValueInput) {
        self.quantity_two = Some(value);
    }

    /// `quantityTwo` getter (§12.1).
    #[must_use]
    pub fn quantity_two(&self) -> Option<&ValueInput> {
        self.quantity_two.as_ref()
    }

    /// `distanceOne` setter (§12.1).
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

    /// `isSymmetricInDirectionOne` setter (§12.1; no rejection recorded).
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

    /// `isSuppressed` setter (§12.1): quantityOne or quantityTwo not yet set → code 3;
    /// length ≠ quantityOne × quantityTwo − 1 → code 3 **and the old array is kept**
    /// (U-67). The quantities are evaluated with the apply-time count rule (`ceil`, §22.4);
    /// an unevaluable expression fails code 3 (item 22). A null array is unrepresentable in
    /// Rust (noted). A grid beyond the crate's resource limits fails code 3 on the quantity
    /// that exceeds them.
    pub fn set_suppressed(&mut self, flags: Vec<bool>) -> Result<(), SketchError> {
        let q1 = self.evaluated_count("quantityOne")?;
        let q2 = self.evaluated_count("quantityTwo")?;
        let expected = mask_len(q1, q2).ok_or(SketchError::InvalidArgument("quantityTwo"))?;
        if flags.len() != expected {
            return Err(SketchError::InvalidArgument("isSuppressed"));
        }
        self.suppressed = Some(flags);
        Ok(())
    }

    /// `isSuppressed` getter (§12.1): the assigned mask, or — when none was assigned — the
    /// default all-false mask of the current quantities (§22.4: a 3×2 input starts with five
    /// false flags). Empty while either quantity is unset or unevaluable (§22.3).
    #[must_use]
    pub fn suppressed(&self) -> Vec<bool> {
        if let Some(flags) = &self.suppressed {
            return flags.clone();
        }
        match (
            self.evaluated_count("quantityOne"),
            self.evaluated_count("quantityTwo"),
        ) {
            (Ok(q1), Ok(q2)) => mask_len(q1, q2).map_or_else(Vec::new, |n| vec![false; n]),
            _ => Vec::new(),
        }
    }

    /// Evaluate a stored quantity to its instance count with the apply-time rule
    /// ([`instance_count`]); unset fails code 3 `InvalidParameter`, a value below 1, an
    /// unevaluable expression or a count above [`MAX_PATTERN_AXIS_COUNT`] fails code 3
    /// `InvalidArgument`.
    fn evaluated_count(&self, name: &'static str) -> Result<usize, SketchError> {
        let stored = if name == "quantityOne" {
            self.quantity_one.as_ref()
        } else {
            self.quantity_two.as_ref()
        };
        let stored = stored.ok_or(SketchError::InvalidParameter(name))?;
        stored
            .as_real()
            .and_then(instance_count)
            .ok_or(SketchError::InvalidArgument(name))
    }
}

/// §12.2: the rectangular-pattern constraint created by `addRectangularPattern`. The
/// reference's quantity/distance getters return `ModelParameter`s (edit through the
/// parameter); this crate has no `ModelParameter` type, so the record stores the raw
/// values and the effective counts — a divergence noted in the report.
#[derive(Clone, Debug)]
pub struct RectangularPatternConstraint {
    /// The patterned source entities' ids (live references into the owning sketch).
    entities: Vec<EntityId>,
    /// The instance copies only (not the originals, §12.2), in the row-major grid-scan
    /// order skipping the (0, 0) cell, with suppressed instances omitted (§22.6:
    /// `createdEntities` omits exactly the suppressed entry without reordering). Deleting
    /// a copy removes its id here.
    created_entities: Vec<EntityId>,
    direction_one: Option<SketchLine>,
    direction_two: Option<SketchLine>,
    /// The effective counts (after the §22.5 zero-step collapse); §22.5: the recorded
    /// quantity becomes 1 when the step is 0.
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

    /// `quantityOne` (§12.2: a `ModelParameter` in the reference; the effective count here).
    #[must_use]
    pub fn quantity_one(&self) -> usize {
        self.quantity_one
    }

    /// `quantityTwo` (§12.2: a `ModelParameter` in the reference; the effective count here).
    #[must_use]
    pub fn quantity_two(&self) -> usize {
        self.quantity_two
    }

    /// `distanceOne` (§12.2: a `ModelParameter` in the reference; the stored value here).
    #[must_use]
    pub fn distance_one(&self) -> &ValueInput {
        &self.distance_one
    }

    /// `distanceTwo` (§12.2: a `ModelParameter` in the reference; the stored value here).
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

/// The instance count of a real quantity (§22.4): `v ≥ 1.0` gives `ceil(v)` (2.5 → 3);
/// below 1, non-finite, an unevaluable expression or a count above
/// [`MAX_PATTERN_AXIS_COUNT`] all fail (the callers map to code 3). The bound is checked on
/// the float before the conversion, so a huge finite quantity never saturates to
/// `usize::MAX`.
fn instance_count(v: f64) -> Option<usize> {
    if v.is_finite() && v >= 1.0 && v.ceil() <= MAX_PATTERN_AXIS_COUNT as f64 {
        Some(v.ceil() as usize)
    } else {
        None
    }
}

/// The step multipliers of one pattern axis (§22.6/§22.4): non-symmetric `0 .. n−1`;
/// symmetric `−floor((n−1)/2)` and the following consecutive integers (n = 3 →
/// {−1, 0, +1}; n = 4 → {−1, 0, +1, +2}). Every set contains 0, the original's position.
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

/// The grid cells in creation/suppression order: a row-major scan (outer = axis two,
/// inner = axis one) skipping the original's cell (§12.1 suppression rule, §22.6). Returns
/// `(multiplier_one, multiplier_two)` pairs. Callers bound the grid with [`mask_len`]
/// first.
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

/// Translate one entity by `delta` with fresh flags (the mirror precedent: copies get
/// fresh flags — item 25) and no point references (§12.2: instance copies only — item 25).
/// The geometry goes through the sketch's own transform (conics are rebuilt from their moved
/// defining points); a copy whose geometry leaves the finite range fails, so the caller can
/// reject the pattern before any entity is created.
fn translate_entity(e: &SketchEntity, delta: Vector3) -> Result<SketchEntity, SketchError> {
    let out_of_range = SketchError::InvalidGeometry("pattern_out_of_range");
    let m = Matrix4::from_translation(delta);
    match e {
        SketchEntity::Point(p) => {
            let point = p.point + delta;
            if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
                return Err(out_of_range);
            }
            Ok(SketchEntity::Point(SketchPoint {
                id: 0,
                name: None,
                point,
                is_fixed: false,
                is_reference: false,
                is_visible: true,
                is_projected: false,
            }))
        }
        SketchEntity::Curve(c) => {
            let geometry = transform_curve(&c.curve, &m).map_err(|_| out_of_range.clone())?;
            if !geometry_is_finite(&geometry) {
                return Err(out_of_range);
            }
            let mut copy = SketchCurve::fresh(0, c.kind, geometry, Vec::new());
            // The geometry is the source's, so its ellipse labelling carries over.
            copy.ellipse_axes_swapped = c.ellipse_axes_swapped;
            Ok(SketchEntity::Curve(copy))
        }
        // Text is not a §12.1 pattern input (points and curves only); the variant is copied
        // unchanged for exhaustiveness, as in `mirror_entity`.
        SketchEntity::Text(t) => Ok(SketchEntity::Text(SketchText {
            id: 0,
            name: None,
            kind: t.kind,
            content: t.content.clone(),
            matrix: t.matrix,
            plane: t.plane,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: t.format.clone(),
        })),
    }
}

impl Sketch {
    /// `addRectangularPattern(input)` (§11.2): apply a rectangular-pattern input,
    /// creating the instance copies and the constraint record. Every check runs and every
    /// copy is built before any mutation (the mirror precedent): a failure leaves the
    /// sketch untouched.
    ///
    /// Check order (all code 3):
    /// 1. every input entity must name an entity of the same kind in this sketch
    ///    (`entities`); the copies are made from the entities' current geometry.
    /// 2. direction one must have a deducible axis — a zero-length direction line fails
    ///    (`zero_length`); an unset direction one falls back to the sketch X axis (§12.1);
    ///    direction two (set) resolves the same way, unset falls back to the perpendicular
    ///    of direction one (§12.1; the sign is item 24).
    /// 3. quantityOne/distanceOne must be set and evaluate (§12.1: the quantity is
    ///    evaluated and must be ≥ 1; an unset or unevaluable input fails — the unset case
    ///    is extrapolated from §22.4's unused-direction-two rule, item 24); a quantity above
    ///    [`MAX_PATTERN_AXIS_COUNT`] and a non-finite distance fail too.
    /// 4. direction two unset → quantity 1 and distance 0 parameters (§22.4: an unused
    ///    second direction is still given those two parameters).
    /// 5. an assigned mask must still match the input's grid (`isSuppressed`); a grid or a
    ///    copy count beyond the crate's limits fails (`pattern_too_large`).
    /// 6. a real step of 0 collapses the recorded quantity to 1 with no copies on that
    ///    axis (§22.5; verified for direction one only — item 27); the mask is carried over
    ///    to the collapsed grid entry by entry.
    /// 7. every copy must stay finite (`pattern_out_of_range`).
    ///
    /// Suppressed instances are created hidden (`is_visible = false`, §12.1: a set flag
    /// hides its instance) and omitted from `createdEntities` (§22.6); whether Fusion keeps
    /// the hidden geometry in the sketch at all is item 25. The recorded mask always has
    /// one entry per instance of the effective grid (all false when none was assigned).
    pub fn add_rectangular_pattern(
        &mut self,
        input: &RectangularPatternConstraintInput,
    ) -> Result<RectangularPatternConstraint, SketchError> {
        // --- 1. Live sources. ---
        let mut sources: Vec<SketchEntity> = Vec::with_capacity(input.entities.len());
        for entry in &input.entities {
            match self.entity_by_id(entry.id()) {
                Some(live) if same_kind(live, entry) => {
                    sources.push(live.clone());
                }
                _ => return Err(SketchError::InvalidArgument("entities")),
            }
        }

        // --- 2. Directions. ---
        let axis_one = match input.direction_one.as_ref() {
            Some(line) if !line.is_zero_length() => line.direction().normalized(),
            Some(_) => return Err(SketchError::InvalidGeometry("zero_length")),
            None => Vector3::X,
        };
        let axis_two = match input.direction_two.as_ref() {
            Some(line) if !line.is_zero_length() => line.direction().normalized(),
            Some(_) => return Err(SketchError::InvalidGeometry("zero_length")),
            // §12.1: perpendicular to direction one. The reference's perpendicular sign is
            // unverified (item 24); the crate uses the in-plane CCW perpendicular.
            None => Vector3::Z.cross(axis_one).normalized(),
        };

        // --- 3. Quantity/distance evaluation (§12.1: the quantity is evaluated and must be
        // ≥ 1; an unset input fails, an unevaluable expression fails — item 22). ---
        let quantity_one = match input.quantity_one.as_ref() {
            None => return Err(SketchError::InvalidParameter("quantityOne")),
            Some(v) => v
                .as_real()
                .and_then(instance_count)
                .ok_or(SketchError::InvalidArgument("quantityOne"))?,
        };
        let distance_one_value = match input.distance_one.as_ref() {
            None => return Err(SketchError::InvalidParameter("distanceOne")),
            Some(v) => match v.as_real() {
                Some(x) if x.is_finite() => x,
                _ => return Err(SketchError::InvalidArgument("distanceOne")),
            },
        };

        // --- 4. Direction two: unset → quantity 1 and distance 0 (§22.4: an unused second
        // direction is still given those two parameters). ---
        let (quantity_two, distance_two_value) =
            match (input.quantity_two.as_ref(), input.distance_two.as_ref()) {
                (Some(q), Some(d)) => {
                    let q = q
                        .as_real()
                        .and_then(instance_count)
                        .ok_or(SketchError::InvalidArgument("quantityTwo"))?;
                    let d = match d.as_real() {
                        Some(v) if v.is_finite() => v,
                        _ => return Err(SketchError::InvalidArgument("distanceTwo")),
                    };
                    (q, d)
                }
                _ => (1, 0.0),
            };

        // --- 5. The input grid and its mask. ---
        let input_cells = mask_len(quantity_one, quantity_two)
            .ok_or(SketchError::InvalidGeometry("pattern_too_large"))?;
        let input_mask = match &input.suppressed {
            Some(flags) if flags.len() != input_cells => {
                return Err(SketchError::InvalidArgument("isSuppressed"));
            }
            Some(flags) => flags.clone(),
            None => vec![false; input_cells],
        };

        // --- Steps: spacing is the pitch; in extent mode the distance covers the whole run
        // from the first instance to the last (§12.1). The extent step extent/(n−1) is the
        // crate's inference (item 23). ---
        let (step1, step2) = match input.distance_type {
            PatternDistanceType::Spacing => (distance_one_value, distance_two_value),
            PatternDistanceType::Extent => (
                if quantity_one > 1 {
                    distance_one_value / (quantity_one as f64 - 1.0)
                } else {
                    0.0
                },
                if quantity_two > 1 {
                    distance_two_value / (quantity_two as f64 - 1.0)
                } else {
                    0.0
                },
            ),
        };

        // --- 6. Zero-step collapse (§22.5): a real step of 0 makes every instance on that
        // axis coincide with the original, so the recorded quantity becomes 1 and no copies
        // are created on that axis. Verified for direction one only (item 27). The mask
        // keeps the entries of the instances that survive (those in the original's row or
        // column of the collapsed axis), in scan order. ---
        let effective_one = if step1 == 0.0 { 1 } else { quantity_one };
        let effective_two = if step2 == 0.0 { 1 } else { quantity_two };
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
        let mask: Vec<bool> = cells
            .iter()
            .map(|cell| {
                input_grid
                    .iter()
                    .position(|c| c == cell)
                    .and_then(|i| input_mask.get(i).copied())
                    .unwrap_or(false)
            })
            .collect();
        let copy_count = cells
            .len()
            .checked_mul(sources.len())
            .filter(|n| *n <= MAX_PATTERN_COPIES)
            .ok_or(SketchError::InvalidGeometry("pattern_too_large"))?;

        // --- 7. Build every copy before any mutation: row-major scan order (§22.6),
        // suppressed instances hidden. ---
        let mut copies: Vec<(SketchEntity, bool)> = Vec::with_capacity(copy_count);
        for (index, (k1, k2)) in cells.iter().enumerate() {
            let delta = axis_one * (*k1 as f64 * step1) + axis_two * (*k2 as f64 * step2);
            if !(delta.x.is_finite() && delta.y.is_finite() && delta.z.is_finite()) {
                return Err(SketchError::InvalidGeometry("pattern_out_of_range"));
            }
            let hidden = mask[index];
            for source in &sources {
                let mut copy = translate_entity(source, delta)?;
                if hidden {
                    match &mut copy {
                        SketchEntity::Curve(c) => c.is_visible = false,
                        SketchEntity::Point(p) => p.is_visible = false,
                        SketchEntity::Text(_) => {}
                    }
                }
                copies.push((copy, hidden));
            }
        }

        // --- Commit. ---
        let mut created_entities: Vec<EntityId> = Vec::with_capacity(copies.len());
        for (mut copy, hidden) in copies {
            let id = self.alloc();
            copy.set_id(id);
            if !hidden {
                created_entities.push(id);
            }
            self.entities.push(copy);
        }

        let constraint = RectangularPatternConstraint {
            entities: sources.iter().map(SketchEntity::id).collect(),
            created_entities,
            direction_one: input.direction_one,
            direction_two: input.direction_two,
            quantity_one: effective_one,
            quantity_two: effective_two,
            distance_one: ValueInput::Real(distance_one_value),
            distance_two: ValueInput::Real(distance_two_value),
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
            | (SketchEntity::Text(_), SketchEntity::Text(_))
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchCurve};
    use crate::error::SketchErrorCode;
    use crate::sketch::Sketch;
    use cw_math::Matrix4;
    use cw_math::Point3;

    fn sketch() -> Sketch {
        Sketch::new("Patterns", Matrix4::IDENTITY)
    }

    /// The §22.6 seed: line AB from (1, 1, 0) to (5, 1, 0), pushed directly.
    fn push_ab(s: &mut Sketch) -> EntityId {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![])
    }

    /// The §22.6 direction line O→(1, 0).
    fn direction_x() -> SketchLine {
        SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
    }

    fn input_with(q1: f64, d1: f64) -> RectangularPatternConstraintInput {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(q1));
        input.set_distance_one(ValueInput::Real(d1));
        input
    }

    #[test]
    fn fresh_input_defaults_match_22_3() {
        let input =
            RectangularPatternConstraintInput::new(Vec::new(), PatternDistanceType::Spacing);
        assert!(input.quantity_one().is_none());
        assert!(input.quantity_two().is_none());
        assert!(input.distance_one().is_none());
        assert!(input.distance_two().is_none());
        assert!(!input.symmetric_one());
        assert!(!input.symmetric_two());
        assert!(input.suppressed().is_empty());
        assert!(input.direction_one().is_none());
        assert!(input.direction_two().is_none());
    }

    #[test]
    fn instance_count_matches_22_4() {
        assert_eq!(instance_count(3.0), Some(3));
        assert_eq!(instance_count(2.5), Some(3)); // §22.4: 2.5 gives three instances
        assert_eq!(instance_count(1.0), Some(1));
        assert_eq!(instance_count(0.5), None); // §22.4: 0 and −1 fail code 3
        assert_eq!(instance_count(0.0), None);
        assert_eq!(instance_count(-1.0), None);
        assert_eq!(instance_count(f64::NAN), None);
        // The crate's resource bound: checked before the float is converted, so a huge
        // finite quantity is refused instead of saturating to usize::MAX.
        assert_eq!(
            instance_count(MAX_PATTERN_AXIS_COUNT as f64),
            Some(MAX_PATTERN_AXIS_COUNT)
        );
        assert_eq!(instance_count(MAX_PATTERN_AXIS_COUNT as f64 + 0.5), None);
        assert_eq!(instance_count(f64::MAX), None);
        assert_eq!(instance_count(f64::INFINITY), None);
    }

    #[test]
    fn axis_offsets_match_22_6_and_22_4() {
        // Non-symmetric: {0 .. n−1} · step (§22.6: 3 at step 0.7 → 0, 0.7, 1.4).
        assert_eq!(axis_offsets(3, 0.7, false), vec![0.0, 0.7, 1.4]);
        // Symmetric n = 3 (§22.6: displacements −0.7, 0, +0.7).
        assert_eq!(axis_offsets(3, 0.7, true), vec![-0.7, 0.0, 0.7]);
        // Symmetric n = 4 (§22.4: displacements −0.7, +0.7, +1.4 → offsets −1, 0, +1, +2).
        assert_eq!(axis_offsets(4, 0.7, true), vec![-0.7, 0.0, 0.7, 1.4]);
        // Negative steps keep the sign (§22.5: step −2 gives copies at −2, −4).
        assert_eq!(axis_offsets(3, -2.0, false), vec![0.0, -2.0, -4.0]);
    }

    #[test]
    fn pattern_cells_match_22_6_tables() {
        // §22.6 non-symmetric row: AB at (1, 1), steps 0.7/0.2, q = 3×2.
        let cells = pattern_cells(3, 2, 0.7, 0.2, false, false);
        assert_eq!(
            cells,
            vec![(0.7, 0.0), (1.4, 0.0), (0.0, 0.2), (0.7, 0.2), (1.4, 0.2),]
        );
        // §22.6 symmetric-direction-one row.
        let cells = pattern_cells(3, 2, 0.7, 0.2, true, false);
        assert_eq!(
            cells,
            vec![(-0.7, 0.0), (0.7, 0.0), (-0.7, 0.2), (0.0, 0.2), (0.7, 0.2),]
        );
        // A 4×4 pattern has 15 entries and entry 3 is the first of the second row
        // (§12.1): indices 0…2 are the rest of the first row along direction one, the
        // next q1 entries are the second row.
        let cells = pattern_cells(4, 4, 0.7, 0.2, false, false);
        assert_eq!(cells.len(), 15);
        assert_eq!(cells[3], (0.0, 0.2)); // first entry of the second row: original column,
        // first copy row (axis-2 offset = one step).
    }

    #[test]
    fn suppression_length_rule_matches_12_1() {
        let mut input = input_with(3.0, 0.7);
        input.set_quantity_two(ValueInput::Real(2.0));
        // Without an assignment the getter reports the default mask of the current grid:
        // five false entries for 3×2 (§22.4).
        assert_eq!(input.suppressed(), vec![false; 5]);
        // 3×2 → 5 entries required (§22.4: a 3×2 pattern refuses a one-entry mask).
        assert!(input.set_suppressed(vec![false]).is_err());
        assert_eq!(input.suppressed(), vec![false; 5]);
        input
            .set_suppressed(vec![false, true, false, false, false])
            .expect("correct length");
        // A wrong length keeps the previously assigned array (U-67).
        let err = input.set_suppressed(vec![true; 4]).expect_err("4 entries");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(input.suppressed(), vec![false, true, false, false, false]);
        // Before quantity two is set → code 3 (§22.4: a mask cannot be assigned until
        // the second quantity exists).
        let mut fresh = input_with(3.0, 0.7);
        assert!(fresh.set_suppressed(vec![false; 5]).is_err());
    }

    #[test]
    fn compound_setters_reject_nulls_22_3() {
        let mut input = input_with(3.0, 0.7);
        // §22.3: setDirectionOne with a null first direction fails code 3.
        let err = input
            .set_direction_one_compound(
                None,
                Some(ValueInput::Real(3.0)),
                Some(ValueInput::Real(0.7)),
            )
            .expect_err("null direction");
        assert!(matches!(
            err,
            SketchError::InvalidParameter("directionOneEntity")
        ));
        // A null quantity fails code 3 (§12.1).
        let err = input
            .set_direction_one_compound(Some(direction_x()), None, Some(ValueInput::Real(0.7)))
            .expect_err("null quantity");
        assert!(matches!(err, SketchError::InvalidParameter("quantityOne")));
        // Direction two before direction one → code 3 (§12.1).
        let mut fresh = input_with(3.0, 0.7);
        fresh.set_direction_one(None);
        let err = fresh
            .set_direction_two(Some(direction_x()))
            .expect_err("direction two first");
        assert!(matches!(
            err,
            SketchError::InvalidParameter("directionTwoEntity")
        ));
    }

    #[test]
    fn direction_one_null_clears_direction_two() {
        let mut input = input_with(3.0, 0.7);
        input
            .set_direction_two(Some(SketchLine::new(
                Point3::ORIGIN,
                Point3::new(0.0, 1.0, 0.0),
            )))
            .expect("direction two after direction one");
        assert!(input.direction_two().is_some());
        // §12.1: clearing direction one also clears directionTwoEntity.
        input.set_direction_one(None);
        assert!(input.direction_one().is_none());
        assert!(input.direction_two().is_none());
    }

    #[test]
    fn add_places_copies_in_row_major_order() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(0.7));
        // Direction two unset → quantity 1 and distance 0 (§22.4).
        let before = s.entity_count();
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("3×1 spacing pattern");
        assert_eq!(constraint.created_entities().len(), 2);
        assert_eq!(s.entity_count(), before + 2);
        // §22.6: copies at (1.7, 1) and (2.4, 1) — AB translated by +0.7 and +1.4.
        let first = s
            .entity_by_id(constraint.created_entities()[0])
            .expect("copy");
        let SketchEntity::Curve(c) = first else {
            panic!("not a curve")
        };
        let CurveGeometry::Line(l) = &c.curve else {
            panic!("not a line")
        };
        assert_eq!(l.start(), Point3::new(1.7, 1.0, 0.0));
        assert_eq!(l.end(), Point3::new(5.7, 1.0, 0.0));
        // The unused direction two gets quantity 1 and distance 0 (§22.4).
        assert_eq!(constraint.quantity_two(), 1);
        assert_eq!(constraint.distance_two(), &ValueInput::Real(0.0));
        assert_eq!(constraint.quantity_one(), 3);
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

    /// A 3×2 spacing pattern of AB (steps 0.7 and 0.2) built in `s`.
    fn grid_input(s: &mut Sketch) -> (EntityId, RectangularPatternConstraintInput) {
        let ab = push_ab(s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_quantity_two(ValueInput::Real(2.0));
        input.set_distance_one(ValueInput::Real(0.7));
        input.set_distance_two(ValueInput::Real(0.2));
        (ab, input)
    }

    #[test]
    fn suppression_omits_entries_from_created_entities() {
        let mut s = sketch();
        let (ab, mut input) = grid_input(&mut s);
        // §22.6: set just bit i of the five-element mask; createdEntities omits exactly
        // entry i without reordering.
        input
            .set_suppressed(vec![false, true, false, false, true])
            .expect("5 entries for 3×2");
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("suppressed pattern");
        assert_eq!(
            constraint.suppressed(),
            vec![false, true, false, false, true]
        );
        // Scan order (row-major, original skipped): (+0.7, 0), (+1.4, 0), (0, +0.2),
        // (+0.7, +0.2), (+1.4, +0.2). Entries 1 and 4 are suppressed, so the visible copies
        // are entries 0, 2 and 3, in that order.
        let visible: Vec<Point3> = constraint
            .created_entities()
            .iter()
            .map(|id| line_start(&s, *id))
            .collect();
        assert_eq!(visible.len(), 3);
        assert_near(visible[0], Point3::new(1.7, 1.0, 0.0));
        assert_near(visible[1], Point3::new(1.0, 1.2, 0.0));
        assert_near(visible[2], Point3::new(1.7, 1.2, 0.0));
        for id in constraint.created_entities() {
            let Some(SketchEntity::Curve(c)) = s.entity_by_id(*id) else {
                panic!("copy")
            };
            assert!(c.is_visible);
        }
        // The suppressed instances exist hidden at entries 1 and 4 (§12.1: a true entry
        // hides its instance; item 25 pins whether Fusion keeps them at all).
        let mut hidden: Vec<Point3> = s
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Curve(c) if c.id() != ab && !c.is_visible => match &c.curve {
                    CurveGeometry::Line(l) => Some(l.start()),
                    _ => None,
                },
                _ => None,
            })
            .collect();
        hidden.sort_by(|a, b| a.y.total_cmp(&b.y));
        assert_eq!(hidden.len(), 2);
        assert_near(hidden[0], Point3::new(2.4, 1.0, 0.0));
        assert_near(hidden[1], Point3::new(2.4, 1.2, 0.0));
    }

    #[test]
    fn unassigned_mask_is_materialized_on_the_constraint() {
        // §22.4: a 3×2 pattern without an assigned mask records five false flags.
        let mut s = sketch();
        let (_, input) = grid_input(&mut s);
        let constraint = s.add_rectangular_pattern(&input).expect("pattern");
        assert_eq!(constraint.suppressed(), vec![false; 5]);
        assert_eq!(constraint.created_entities().len(), 5);
    }

    #[test]
    fn collapsed_axis_keeps_the_mask_entries_of_the_surviving_instances() {
        // A zero step on direction one collapses the 3×2 grid to 1×2; the one surviving
        // copy is input entry 2 (the original column of the second row), so its flag is
        // carried over and every other flag is dropped.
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
        let hidden: Vec<&SketchCurve> = s
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Curve(c) if c.id() != ab => Some(c),
                _ => None,
            })
            .collect();
        assert_eq!(hidden.len(), 1);
        assert!(!hidden[0].is_visible);
        // With entry 0 set instead, the surviving copy stays visible.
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
        assert_eq!(constraint.created_entities().len(), 1);
        assert_near(
            line_start(&s, constraint.created_entities()[0]),
            Point3::new(1.0, 1.2, 0.0),
        );
    }

    #[test]
    fn mask_assigned_for_other_quantities_is_rejected_untouched() {
        // The mask matched a 3×2 grid; the quantity then changed to 4, so the mask no
        // longer fits the grid and the pattern is refused with the sketch untouched.
        let mut s = sketch();
        let (_, mut input) = grid_input(&mut s);
        input.set_suppressed(vec![false; 5]).expect("5 entries");
        input.set_quantity_one(ValueInput::Real(4.0));
        let before = s.entity_count();
        let err = s.add_rectangular_pattern(&input).expect_err("stale mask");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.pattern_constraints().is_empty());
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
        // A finite but huge quantity: refused instead of saturating the count.
        input.set_quantity_one(ValueInput::Real(f64::MAX));
        let err = s.add_rectangular_pattern(&input).expect_err("f64::MAX");
        assert_untouched(&s, err);
        // Each axis within its bound, the grid beyond the copy limit.
        input.set_quantity_one(ValueInput::Real(MAX_PATTERN_AXIS_COUNT as f64));
        input.set_quantity_two(ValueInput::Real(MAX_PATTERN_AXIS_COUNT as f64));
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("grid too large");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("pattern_too_large")
        ));
        assert_untouched(&s, err);
        assert!(input.set_suppressed(vec![]).is_err());
        // Non-finite distances on either axis.
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_quantity_two(ValueInput::Real(2.0));
        input.set_distance_one(ValueInput::Real(f64::NAN));
        let err = s.add_rectangular_pattern(&input).expect_err("NaN distance");
        assert_untouched(&s, err);
        input.set_distance_one(ValueInput::Real(0.7));
        input.set_distance_two(ValueInput::Real(f64::INFINITY));
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("infinite distance");
        assert_untouched(&s, err);
        // A finite step whose copies leave the finite range.
        input.set_distance_two(ValueInput::Real(f64::MAX));
        input.set_quantity_two(ValueInput::Real(3.0));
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
        // Move AB after the input was built: the copies follow the live position.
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
        // Deleting a copy drops it from createdEntities; deleting the source retires the
        // pattern.
        let first_copy = constraint.created_entities()[0];
        assert!(s.delete_entity(first_copy));
        assert_eq!(s.pattern_constraints()[0].created_entities().len(), 4);
        assert!(
            !s.pattern_constraints()[0]
                .created_entities()
                .contains(&first_copy)
        );
        assert!(s.delete_entity(ab));
        assert!(s.pattern_constraints().is_empty());
        // Applying the input again: its source no longer exists → code 3, untouched.
        let before = s.entity_count();
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("deleted source");
        assert!(matches!(err, SketchError::InvalidArgument("entities")));
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn a_conic_whose_copy_overflows_is_rejected_untouched() {
        // A conic patterned by a finite but huge step: the rebuilt copy would leave the
        // finite range, which is reported instead of a panic.
        let mut s = sketch();
        let conic = s
            .add_conic(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                0.5,
            )
            .expect("conic");
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(conic).expect("conic").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(f64::MAX));
        let before = s.entity_count();
        let err = s.add_rectangular_pattern(&input).expect_err("overflow");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn quantity_rejections_match_22_4() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        // §22.4: quantities 0 and −1 raise code 3.
        input.set_quantity_one(ValueInput::Real(0.0));
        input.set_distance_one(ValueInput::Real(0.7));
        let err = s.add_rectangular_pattern(&input).expect_err("quantity 0");
        assert!(matches!(err, SketchError::InvalidArgument("quantityOne")));
        input.set_quantity_one(ValueInput::Real(-1.0));
        assert!(s.add_rectangular_pattern(&input).is_err());
        // The sketch is untouched by the failures.
        assert_eq!(s.entity_count(), 2); // origin + AB
    }

    #[test]
    fn zero_step_collapses_quantity_22_5() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(0.0));
        let before = s.entity_count();
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("zero-step pattern");
        // §22.5: the recorded quantity becomes 1 and no copies are made.
        assert_eq!(constraint.quantity_one(), 1);
        assert!(constraint.created_entities().is_empty());
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn signed_steps_place_copies_22_5() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(-0.2));
        let constraint = s.add_rectangular_pattern(&input).expect("negative step");
        // §22.5: step −2 (mm design) gives two copies at one and two signed steps.
        let first = s
            .entity_by_id(constraint.created_entities()[0])
            .expect("copy");
        let SketchEntity::Curve(c) = first else {
            panic!("not a curve")
        };
        let CurveGeometry::Line(l) = &c.curve else {
            panic!("not a line")
        };
        assert_eq!(l.start(), Point3::new(0.8, 1.0, 0.0)); // 1 − 0.2
        assert_eq!(l.end(), Point3::new(4.8, 1.0, 0.0));
    }

    // --- Pins (UNCERTAIN items 22-27). ---

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pattern_expression_quantities_are_unconfirmed() {
        // Item 22: an unevaluable expression fails code 3 at apply time in this crate
        // (no parameter table). Whether Fusion's expression quantities evaluate through
        // the parameter table (and what a non-evaluable expression does) is unconfirmed;
        // §22.3's record that a quantity of 2.5 is kept as given is ambiguous whether 2.5 is
        // stored as an expression or a value.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Expression("d1 + 1".into()));
        input.set_distance_one(ValueInput::Real(0.7));
        assert!(s.add_rectangular_pattern(&input).is_err());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pattern_extent_step_is_inferred() {
        // Item 23: extent-mode step = extent/(n−1) is the crate's inference (§12.1 only
        // says the distance covers the whole run). A 3-instance extent of 1.4
        // is assumed to give step 0.7 → copies at 0.7 and 1.4.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Extent,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(1.4));
        let constraint = s.add_rectangular_pattern(&input).expect("extent pattern");
        assert_eq!(constraint.created_entities().len(), 2);
        let first = s
            .entity_by_id(constraint.created_entities()[0])
            .expect("copy");
        let SketchEntity::Curve(c) = first else {
            panic!("not a curve")
        };
        let CurveGeometry::Line(l) = &c.curve else {
            panic!("not a line")
        };
        assert_eq!(l.start(), Point3::new(1.7, 1.0, 0.0));
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pattern_default_perp_and_small_symmetric_are_unconfirmed() {
        // Item 24: direction two unset with quantity two ≥ 2 uses the in-plane CCW
        // perpendicular (Z × axis one) — the sign is unverified. Symmetric offsets for
        // n ≤ 2 follow the −floor((n−1)/2) rule extrapolated from n = 3/4 evidence.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(1.0));
        input.set_quantity_two(ValueInput::Real(2.0));
        input.set_distance_one(ValueInput::Real(0.0));
        input.set_distance_two(ValueInput::Real(0.2));
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("default-perp pattern");
        // One copy at +Y (the CCW perpendicular of +X); the CW convention would give −Y.
        let copy = s
            .entity_by_id(constraint.created_entities()[0])
            .expect("copy");
        let SketchEntity::Curve(c) = copy else {
            panic!("not a curve")
        };
        let CurveGeometry::Line(l) = &c.curve else {
            panic!("not a line")
        };
        assert_eq!(l.start(), Point3::new(1.0, 1.2, 0.0));
        // Symmetric n = 2 extrapolation: offsets {0, +1} (the rule gives start = 0).
        assert_eq!(axis_offsets(2, 0.7, true), vec![0.0, 0.7]);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pattern_copy_flags_and_hidden_instances_are_unconfirmed() {
        // Item 25: copies get fresh flags (the mirror precedent) and no point references;
        // suppressed instances are created hidden and omitted from createdEntities
        // (§22.6 pins the omission; whether Fusion keeps the hidden geometry in the
        // sketch, and whether copies inherit the source's flags, is unconfirmed).
        let mut s = sketch();
        // A fixed source curve. If copies inherited flags, the copy would be fixed too.
        let ab = push_ab(&mut s);
        for e in &mut s.entities {
            if let SketchEntity::Curve(c) = e
                && c.id() == ab
            {
                c.is_fixed = true;
            }
        }
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(2.0));
        input.set_distance_one(ValueInput::Real(0.7));
        let constraint = s.add_rectangular_pattern(&input).expect("pattern");
        let copy = s
            .entity_by_id(constraint.created_entities()[0])
            .expect("copy");
        let SketchEntity::Curve(c) = copy else {
            panic!("not a curve")
        };
        assert!(!c.is_fixed); // fresh flags, not inherited
        assert!(c.point_refs.is_empty()); // instance copies only
    }

    #[test]
    fn pattern_rejections_report_code_3_and_leave_the_sketch_untouched() {
        // Item 26: every §12 rejection is a code-3 failure that changes nothing. Which
        // member Fusion names in each rejection is unconfirmed, so only the code and the
        // unchanged state are asserted here.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let before = s.entity_count();
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        // Quantity one unset.
        input.set_direction_one(Some(direction_x()));
        input.set_distance_one(ValueInput::Real(0.7));
        let err = s.add_rectangular_pattern(&input).expect_err("no quantity");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // Distance one unset.
        let mut no_distance = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        no_distance.set_quantity_one(ValueInput::Real(2.0));
        let err = s
            .add_rectangular_pattern(&no_distance)
            .expect_err("no distance");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // An unevaluable quantity.
        input.set_quantity_one(ValueInput::Expression("q + 1".into()));
        let err = s.add_rectangular_pattern(&input).expect_err("expression");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A zero-length direction line.
        input.set_quantity_one(ValueInput::Real(2.0));
        input.set_direction_one(Some(SketchLine::new(Point3::ORIGIN, Point3::ORIGIN)));
        let err = s
            .add_rectangular_pattern(&input)
            .expect_err("zero-length direction");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A mask of the wrong length on the input setter keeps the old mask.
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_two(ValueInput::Real(2.0));
        let err = input.set_suppressed(vec![true]).expect_err("short mask");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(input.suppressed(), vec![false; 3]);
        assert_eq!(s.entity_count(), before);
        assert!(s.pattern_constraints().is_empty());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pattern_step_zero_direction_two_collapse_is_extrapolated() {
        // Item 27: the zero-step collapse is verified for direction one only (§22.5);
        // applying it to direction two is an extrapolation.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut input = RectangularPatternConstraintInput::new(
            vec![s.entity_by_id(ab).expect("seed").clone()],
            PatternDistanceType::Spacing,
        );
        input.set_direction_one(Some(direction_x()));
        input.set_quantity_one(ValueInput::Real(1.0));
        input.set_quantity_two(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(0.0));
        input.set_distance_two(ValueInput::Real(0.0));
        let constraint = s
            .add_rectangular_pattern(&input)
            .expect("zero-step direction two");
        assert_eq!(constraint.quantity_two(), 1);
        assert!(constraint.created_entities().is_empty());
    }
}

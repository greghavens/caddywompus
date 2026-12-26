//! §17 auto-constrain — the input data model, its setter gates, the §17.3 input
//! validator, and the result type.
//!
//! `Sketch.createAutoConstrainInput()` (§17.1) cannot fail for a valid sketch: every option
//! field starts at 0 and `datumPoint` at null; validation (entity count, entitlement or
//! licensing, already fully constrained, 3D vs 2D, …) is deferred to `autoConstrain`
//! (§17.3).
//!
//! # The validator and what the crate models
//!
//! [`AutoConstrainInput::validate`] runs the input checks in order, each failing code 3:
//! the parent sketch (always present with a typed reference), not a 3D sketch (one of whose
//! entities is off the sketch plane, [`Sketch::is_3d`]), not empty (no points and fewer than two curves), not already fully
//! constrained (every point and curve fully constrained or fixed, see [`crate::dof`]; a
//! sketch whose status cannot be worked out passes), no more than [`DEFAULT_ENTITIES_ALLOWED`] points and
//! curves, a datum point that is still a point of the parent sketch, and the four strategy
//! members left at their defaults unless the result option is Option2.
//!
//! # Not modelled: the run
//!
//! `Sketch.autoConstrain` itself needs the online service before anything local runs:
//! without it every option fails with code 3 (the feature is unavailable offline), so the
//! crate exposes no entry point. If one is ever exposed it must fail that way rather than
//! return an empty result. [`AutoConstrainResult`] is the shape a run returns.

use crate::constraints::GeometricConstraint;
use crate::dimensions::SketchDimension;
use crate::entity::{SketchEntity, SketchPoint};
use crate::error::SketchError;
use crate::sketch::{Sketch, SketchPointHandle};

/// The entity-limit preference `NumberOfEntitiesAllowedToRunCommand` (§17.3 admission):
/// the default limit L, so a run with C sketch curves and P sketch points is refused
/// when C + P > L (the compiled-in boundary test: with L = 100, 60 curves + 41 points
/// is refused, 60 + 40 is accepted).
pub const DEFAULT_ENTITIES_ALLOWED: usize = 250;

/// §17.2's `resultOption` values (`AutoConstrainResultTypes`): Option1 (0) heuristic,
/// Option2 (1) ML, Option3 (2) sketch-fixer. The setter accepts only
/// these three; the driver's internal fallback for unknown values is unreachable from
/// the API.
pub const RESULT_OPTION1: u32 = 0;
/// See [`RESULT_OPTION1`].
pub const RESULT_OPTION2: u32 = 1;
/// See [`RESULT_OPTION1`].
pub const RESULT_OPTION3: u32 = 2;

/// The four hidden strategy setters' upper bounds (§17.2): each setter fails code 3 for
/// a value above the last enum value of its type.
pub const MAX_DIMENSION_STRATEGY: u32 = 7;
/// See [`MAX_DIMENSION_STRATEGY`].
pub const MAX_INTER_LOOP_DIMENSION_STRATEGY: u32 = 2;
/// See [`MAX_DIMENSION_STRATEGY`].
pub const MAX_SYMMETRIC_DIMENSION_STRATEGY: u32 = 4;
/// See [`MAX_DIMENSION_STRATEGY`].
pub const MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE: u32 = 2;

/// [`Sketch.createAutoConstrainInput`](§17.1)'s input: the datum point, the four hidden
/// strategy members and the result option. The setter gates are §17.2's; the §17.3
/// validator is [`Self::validate`].
///
/// The four strategy setters gate on the auto-constrain option `useExperimentalAPIs`
/// (§17.2). The crate has no global API-option store, so the option rides on the input
/// ([`Self::use_experimental_apis`], default off) instead of being read when a setter
/// runs.
#[derive(Clone, Debug)]
pub struct AutoConstrainInput<'a> {
    /// §17.2's `parentSketch`: the input's creator sketch (read-only).
    parent: &'a Sketch,
    /// §17.2's `datumPoint`: null = the engine chooses a datum.
    datum_point: Option<SketchPointHandle>,
    /// §17.2's `dimensionStrategy` (hidden; may be ignored).
    dimension_strategy: u32,
    /// §17.2's `interLoopDimensionStrategy` (hidden; only for sketches with multiple
    /// loops).
    inter_loop_dimension_strategy: u32,
    /// §17.2's `symmetricDimensionStrategy` (hidden).
    symmetric_dimension_strategy: u32,
    /// §17.2's `linearDiameterDimensionPreference` (hidden).
    linear_diameter_dimension_preference: u32,
    /// §17.2's `resultOption` (default Option1).
    result_option: u32,
    /// Stands in for the auto-constrain API option `useExperimentalAPIs` (§17.2): the
    /// reference reads the option at call time; the crate has no global option
    /// store, so the input carries it.
    use_experimental_apis: bool,
}

impl<'a> AutoConstrainInput<'a> {
    /// §17.1's constructor: every option field starts at 0 and `datumPoint` at null.
    pub(crate) fn new(parent: &'a Sketch) -> Self {
        Self {
            parent,
            datum_point: None,
            dimension_strategy: 0,
            inter_loop_dimension_strategy: 0,
            symmetric_dimension_strategy: 0,
            linear_diameter_dimension_preference: 0,
            result_option: RESULT_OPTION1,
            use_experimental_apis: false,
        }
    }

    /// `parentSketch` (§17.2, get): the creator sketch.
    #[must_use]
    pub fn parent_sketch(&self) -> &'a Sketch {
        self.parent
    }

    /// `datumPoint` (§17.2, get): null = the engine chooses a datum. The value is the
    /// handle that was set; [`Self::datum_point_geometry`] resolves it to the live point.
    #[must_use]
    pub fn datum_point(&self) -> Option<SketchPointHandle> {
        self.datum_point
    }

    /// The datum point's current geometry in the parent sketch, or `None` when no datum is
    /// set or the handle no longer resolves to a SketchPoint of the parent sketch.
    #[must_use]
    pub fn datum_point_geometry(&self) -> Option<&'a SketchPoint> {
        self.datum_point.and_then(|h| resolve_datum(self.parent, h))
    }

    /// `datumPoint` setter (§17.2): null is accepted (clears it); a non-null value must
    /// be a SketchPoint of the input's parent sketch, else code 3. A rejected value
    /// leaves the input unchanged.
    ///
    /// The value is an owner-bearing handle: the handle's sketch must be the parent sketch
    /// and its id must resolve there to a SketchPoint, so a point of another sketch whose
    /// id happens to match a local point is refused.
    ///
    /// # Errors
    /// Code 3 (`AutoConstrainInput("datum_point")`, the validator's datum failure too)
    /// when the value is not a SketchPoint of the parent sketch.
    pub fn set_datum_point(&mut self, point: Option<SketchPointHandle>) -> Result<(), SketchError> {
        if let Some(handle) = point
            && resolve_datum(self.parent, handle).is_none()
        {
            return Err(SketchError::AutoConstrainInput("datum_point"));
        }
        self.datum_point = point;
        Ok(())
    }

    /// `dimensionStrategy` (§17.2, get; hidden, may be ignored).
    #[must_use]
    pub fn dimension_strategy(&self) -> u32 {
        self.dimension_strategy
    }

    /// `dimensionStrategy` setter (§17.2): fails code 3 unless `useExperimentalAPIs` is
    /// on and the value is not above 7 (the last enum value). A non-default value is
    /// accepted by the engine only with Option2 ([`Self::validate`]). A rejected
    /// value leaves the input unchanged.
    ///
    /// # Errors
    /// Code 3: `AutoConstrainInput("api_unavailable")` while `useExperimentalAPIs` is
    /// off (every value, the default included), else `AutoConstrainInput("dimensionStrategy")` above
    /// the last enum value.
    pub fn set_dimension_strategy(&mut self, value: u32) -> Result<(), SketchError> {
        if !self.use_experimental_apis {
            return Err(SketchError::AutoConstrainInput("api_unavailable"));
        }
        if value > MAX_DIMENSION_STRATEGY {
            return Err(SketchError::AutoConstrainInput("dimensionStrategy"));
        }
        self.dimension_strategy = value;
        Ok(())
    }

    /// `interLoopDimensionStrategy` (§17.2, get; hidden; only for sketches with multiple
    /// loops).
    #[must_use]
    pub fn inter_loop_dimension_strategy(&self) -> u32 {
        self.inter_loop_dimension_strategy
    }

    /// `interLoopDimensionStrategy` setter (§17.2): fails code 3 unless
    /// `useExperimentalAPIs` is on and the value is not above 2 (the last enum value);
    /// non-default only with Option2 at the engine. A rejected value leaves the input
    /// unchanged.
    ///
    /// # Errors
    /// Code 3: `AutoConstrainInput("api_unavailable")` while `useExperimentalAPIs` is
    /// off (every value, the default included), else `AutoConstrainInput("interLoopDimensionStrategy")` above
    /// the last enum value.
    pub fn set_inter_loop_dimension_strategy(&mut self, value: u32) -> Result<(), SketchError> {
        if !self.use_experimental_apis {
            return Err(SketchError::AutoConstrainInput("api_unavailable"));
        }
        if value > MAX_INTER_LOOP_DIMENSION_STRATEGY {
            return Err(SketchError::AutoConstrainInput(
                "interLoopDimensionStrategy",
            ));
        }
        self.inter_loop_dimension_strategy = value;
        Ok(())
    }

    /// `symmetricDimensionStrategy` (§17.2, get; hidden).
    #[must_use]
    pub fn symmetric_dimension_strategy(&self) -> u32 {
        self.symmetric_dimension_strategy
    }

    /// `symmetricDimensionStrategy` setter (§17.2): fails code 3 unless
    /// `useExperimentalAPIs` is on and the value is not above 4 (the last enum value);
    /// non-default only with Option2 at the engine. A rejected value leaves the input
    /// unchanged.
    ///
    /// # Errors
    /// Code 3: `AutoConstrainInput("api_unavailable")` while `useExperimentalAPIs` is
    /// off (every value, the default included), else `AutoConstrainInput("symmetricDimensionStrategy")` above
    /// the last enum value.
    pub fn set_symmetric_dimension_strategy(&mut self, value: u32) -> Result<(), SketchError> {
        if !self.use_experimental_apis {
            return Err(SketchError::AutoConstrainInput("api_unavailable"));
        }
        if value > MAX_SYMMETRIC_DIMENSION_STRATEGY {
            return Err(SketchError::AutoConstrainInput(
                "symmetricDimensionStrategy",
            ));
        }
        self.symmetric_dimension_strategy = value;
        Ok(())
    }

    /// `linearDiameterDimensionPreference` (§17.2, get; hidden).
    #[must_use]
    pub fn linear_diameter_dimension_preference(&self) -> u32 {
        self.linear_diameter_dimension_preference
    }

    /// `linearDiameterDimensionPreference` setter (§17.2): fails code 3 unless
    /// `useExperimentalAPIs` is on and the value is not above 2 (the last enum value);
    /// non-default only with Option2 at the engine. A rejected value leaves the input
    /// unchanged.
    ///
    /// # Errors
    /// Code 3: `AutoConstrainInput("api_unavailable")` while `useExperimentalAPIs` is
    /// off (every value, the default included), else `AutoConstrainInput("linearDiameterDimensionPreference")` above
    /// the last enum value.
    pub fn set_linear_diameter_dimension_preference(
        &mut self,
        value: u32,
    ) -> Result<(), SketchError> {
        if !self.use_experimental_apis {
            return Err(SketchError::AutoConstrainInput("api_unavailable"));
        }
        if value > MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE {
            return Err(SketchError::AutoConstrainInput(
                "linearDiameterDimensionPreference",
            ));
        }
        self.linear_diameter_dimension_preference = value;
        Ok(())
    }

    /// `resultOption` (§17.2, get; default Option1).
    #[must_use]
    pub fn result_option(&self) -> u32 {
        self.result_option
    }

    /// `resultOption` setter (§17.2): values other than 0, 1, 2 fail code 3.
    /// A rejected value leaves the input unchanged.
    ///
    /// # Errors
    /// Code 3 (`AutoConstrainInput("resultOption")`).
    pub fn set_result_option(&mut self, value: u32) -> Result<(), SketchError> {
        if value > RESULT_OPTION3 {
            return Err(SketchError::AutoConstrainInput("resultOption"));
        }
        self.result_option = value;
        Ok(())
    }

    /// The `useExperimentalAPIs` option state (§17.2): default off. The original's setters
    /// read the auto-constrain option group at call time; the crate carries it on the
    /// input (see the struct docs).
    #[must_use]
    pub fn use_experimental_apis(&self) -> bool {
        self.use_experimental_apis
    }

    /// Sets the `useExperimentalAPIs` option state (§17.2): stands in for the API-option
    /// read; no gate.
    pub fn set_use_experimental_apis(&mut self, value: bool) {
        self.use_experimental_apis = value;
    }

    /// The input validator (§17.3): every failure returns null and records code 3. In
    /// order, after the parent check (settled by the types):
    ///
    /// - **3D sketch**: some entity of the sketch is off its plane ([`Sketch::is_3d`]);
    /// - **empty sketch**: no points and fewer than two curves;
    /// - **entity limit**: C + P > L (L = [`DEFAULT_ENTITIES_ALLOWED`], 250 default);
    /// - **invalid datum point**: the datum value no longer resolves to a SketchPoint of
    ///   the parent sketch (the setter gates it at set time; the validator re-checks);
    /// - **strategy members**: any of the four non-default while `resultOption` ≠
    ///   Option2 (they are recipe preferences for the cloud ML path; for the in-scope
    ///   options they must stay at Default).
    ///
    /// The **already fully constrained** check runs between the empty-sketch check and the
    /// entity limit: it fails when the sketch has a point or curve and every point and
    /// curve is fully constrained or fixed (see [`crate::dof`]). A sketch whose status
    /// cannot be worked out passes it.
    pub fn validate(&self) -> Result<(), SketchError> {
        let points = self
            .parent
            .iter()
            .filter(|entity| matches!(entity, SketchEntity::Point(_)))
            .count();
        let curves = self
            .parent
            .iter()
            .filter(|entity| matches!(entity, SketchEntity::Curve(_)))
            .count();
        if self.parent.is_3d() {
            return Err(SketchError::AutoConstrainInput("sketch_3d"));
        }
        if points == 0 && curves < 2 {
            return Err(SketchError::AutoConstrainInput("empty_sketch"));
        }
        if self.parent.every_entity_fully_constrained() == Some(true) {
            return Err(SketchError::AutoConstrainInput("fully_constrained"));
        }
        if points + curves > DEFAULT_ENTITIES_ALLOWED {
            return Err(SketchError::AutoConstrainInput("entity_limit"));
        }
        if let Some(handle) = self.datum_point
            && resolve_datum(self.parent, handle).is_none()
        {
            return Err(SketchError::AutoConstrainInput("datum_point"));
        }
        let strategies_off_default = self.dimension_strategy != 0
            || self.inter_loop_dimension_strategy != 0
            || self.symmetric_dimension_strategy != 0
            || self.linear_diameter_dimension_preference != 0;
        if strategies_off_default && self.result_option != RESULT_OPTION2 {
            return Err(SketchError::AutoConstrainInput("recipe_requires_option2"));
        }
        Ok(())
    }
}

/// The live SketchPoint a datum handle names: the handle must belong to `parent` and its id
/// must resolve there to a point.
fn resolve_datum(parent: &Sketch, handle: SketchPointHandle) -> Option<&SketchPoint> {
    if handle.sketch() != parent.id() {
        return None;
    }
    match parent.entity_by_id(handle.id()) {
        Some(SketchEntity::Point(p)) => Some(p),
        _ => None,
    }
}

/// [`Sketch.autoConstrain`](§17.3)'s result (§17.4). The crate models the members, not
/// the generation.
#[derive(Clone, Debug)]
pub struct AutoConstrainResult {
    /// §17.4: `vector<SketchDimension>` — the dimensions the run added; empty if none.
    added_dimensions: Vec<SketchDimension>,
    /// §17.4: `vector<GeometricConstraint>` — the geometric constraints the run added;
    /// empty if none.
    added_constraints: Vec<GeometricConstraint>,
    /// §17.4: whether the sketch ended up fully constrained. A false value has two
    /// documented causes: the run did not finish the job, or the chosen options cannot
    /// reach full constraint.
    is_fully_constrained: bool,
    /// §17.4: `vector<SketchEntity>` — the geometry the run moved; non-empty only with
    /// Option3 (the sketch-fixer pass).
    moved_geometry: Vec<SketchEntity>,
}

impl AutoConstrainResult {
    /// A result with these members.
    #[must_use]
    pub fn new(
        added_dimensions: Vec<SketchDimension>,
        added_constraints: Vec<GeometricConstraint>,
        is_fully_constrained: bool,
        moved_geometry: Vec<SketchEntity>,
    ) -> Self {
        Self {
            added_dimensions,
            added_constraints,
            is_fully_constrained,
            moved_geometry,
        }
    }

    /// §17.4's `addedDimensions`.
    #[must_use]
    pub fn added_dimensions(&self) -> &[SketchDimension] {
        &self.added_dimensions
    }

    /// §17.4's `addedConstraints`.
    #[must_use]
    pub fn added_constraints(&self) -> &[GeometricConstraint] {
        &self.added_constraints
    }

    /// §17.4's `isFullyConstrained`.
    #[must_use]
    pub fn is_fully_constrained(&self) -> bool {
        self.is_fully_constrained
    }

    /// §17.4's `movedGeometry`.
    #[must_use]
    pub fn moved_geometry(&self) -> &[SketchEntity] {
        &self.moved_geometry
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveGeometry, CurveKind, SketchLine};
    use crate::error::SketchError;
    use crate::error::SketchErrorCode;
    use cw_math::Matrix4;

    fn sketch() -> Sketch {
        Sketch::new("AutoConstrain", Matrix4::IDENTITY)
    }

    /// §17.1: the constructor cannot fail; every option field starts at 0 and
    /// `datumPoint` at null.
    #[test]
    fn defaults_match_the_table() {
        let s = sketch();
        let input = s.create_auto_constrain_input();
        assert_eq!(input.parent_sketch().id(), s.id());
        assert!(input.datum_point().is_none());
        assert_eq!(input.dimension_strategy(), 0);
        assert_eq!(input.inter_loop_dimension_strategy(), 0);
        assert_eq!(input.symmetric_dimension_strategy(), 0);
        assert_eq!(input.linear_diameter_dimension_preference(), 0);
        assert_eq!(input.result_option(), RESULT_OPTION1);
        assert!(!input.use_experimental_apis());
    }

    /// A handle to the point `id` of `s`.
    fn handle(s: &Sketch, id: crate::entity::EntityId) -> SketchPointHandle {
        let position = match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.point,
            _ => cw_math::Point3::ORIGIN,
        };
        SketchPointHandle::new(s.id(), id, position)
    }

    /// §17.2's datumPoint setter: a SketchPoint of the parent sketch is accepted, null
    /// clears it, and anything else fails code 3 leaving the input unchanged.
    #[test]
    fn datum_point_setter() {
        let mut s = sketch();
        let point_id = s.add_raw_point(cw_math::Point3::new(1.0, 2.0, 0.0));
        let curve_id = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 0.0, 0.0),
            )),
            vec![],
        );
        let point = handle(&s, point_id);
        let mut input = s.create_auto_constrain_input();
        input.set_datum_point(Some(point)).unwrap();
        assert_eq!(input.datum_point(), Some(point));
        assert_eq!(
            input.datum_point_geometry().unwrap().point,
            cw_math::Point3::new(1.0, 2.0, 0.0)
        );
        // Null clears it.
        input.set_datum_point(None).unwrap();
        assert!(input.datum_point().is_none());
        // A non-point entity id fails.
        let as_point = SketchPointHandle::new(s.id(), curve_id, cw_math::Point3::ORIGIN);
        assert_eq!(
            input.set_datum_point(Some(as_point)).unwrap_err().code(),
            SketchErrorCode::BadApiCallError
        );
        assert!(input.datum_point().is_none());
    }

    /// A point of another sketch is refused even when its id names a point of the parent
    /// sketch: the handle carries its owner, and the owner must be the parent sketch. The
    /// validator applies the same rule.
    #[test]
    fn datum_point_from_another_sketch_with_a_colliding_id_is_refused() {
        let mut s = sketch();
        let local = s.add_raw_point(cw_math::Point3::new(1.0, 2.0, 0.0));
        let mut other = Sketch::new("Other", Matrix4::IDENTITY);
        let foreign = other.add_raw_point(cw_math::Point3::new(8.0, 8.0, 0.0));
        // Both sketches seed the origin first, so the two new points share an id.
        assert_eq!(local, foreign);
        assert_ne!(s.id(), other.id());
        let foreign_handle = handle(&other, foreign);
        let mut input = s.create_auto_constrain_input();
        let err = input
            .set_datum_point(Some(foreign_handle))
            .expect_err("foreign point");
        assert!(matches!(
            err,
            SketchError::AutoConstrainInput("datum_point")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(input.datum_point().is_none());
        // The validator refuses the same handle (injected past the setter).
        input.datum_point = Some(foreign_handle);
        let err = input.validate().expect_err("foreign datum");
        assert!(matches!(
            err,
            SketchError::AutoConstrainInput("datum_point")
        ));
        // The local handle with the same id passes both.
        input.set_datum_point(Some(handle(&s, local))).unwrap();
        assert!(input.validate().is_ok());
    }

    /// §17.2's four strategy setters: the option must be on (the option-off rejection
    /// covers every value including Default) and the value must not be above the last
    /// enum value; a rejected value leaves the input unchanged.
    #[test]
    fn strategy_setter_gates() {
        let s = sketch();
        let mut input = s.create_auto_constrain_input();
        // Option off: every value fails, including 0.
        assert!(input.set_dimension_strategy(0).is_err());
        assert!(input.set_dimension_strategy(7).is_err());
        assert!(input.set_inter_loop_dimension_strategy(2).is_err());
        assert!(input.set_symmetric_dimension_strategy(4).is_err());
        assert!(input.set_linear_diameter_dimension_preference(2).is_err());
        assert_eq!(input.dimension_strategy(), 0);
        // Option on: the bound itself passes, above it fails.
        input.set_use_experimental_apis(true);
        input
            .set_dimension_strategy(MAX_DIMENSION_STRATEGY)
            .unwrap();
        assert_eq!(input.dimension_strategy(), 7);
        assert!(
            input
                .set_dimension_strategy(MAX_DIMENSION_STRATEGY + 1)
                .is_err()
        );
        assert_eq!(input.dimension_strategy(), 7);
        input
            .set_inter_loop_dimension_strategy(MAX_INTER_LOOP_DIMENSION_STRATEGY)
            .unwrap();
        assert!(
            input
                .set_inter_loop_dimension_strategy(MAX_INTER_LOOP_DIMENSION_STRATEGY + 1)
                .is_err()
        );
        input
            .set_symmetric_dimension_strategy(MAX_SYMMETRIC_DIMENSION_STRATEGY)
            .unwrap();
        assert!(
            input
                .set_symmetric_dimension_strategy(MAX_SYMMETRIC_DIMENSION_STRATEGY + 1)
                .is_err()
        );
        input
            .set_linear_diameter_dimension_preference(MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE)
            .unwrap();
        assert!(
            input
                .set_linear_diameter_dimension_preference(
                    MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE + 1
                )
                .is_err()
        );
        assert_eq!(input.linear_diameter_dimension_preference(), 2);
    }

    /// §17.2's resultOption setter: only 0, 1, 2 pass (the driver's fallback for unknown
    /// values is unreachable from the API); a rejected value leaves the input unchanged.
    #[test]
    fn result_option_setter() {
        let s = sketch();
        let mut input = s.create_auto_constrain_input();
        input.set_result_option(RESULT_OPTION2).unwrap();
        assert_eq!(input.result_option(), RESULT_OPTION2);
        input.set_result_option(RESULT_OPTION3).unwrap();
        assert_eq!(input.result_option(), RESULT_OPTION3);
        input.set_result_option(RESULT_OPTION1).unwrap();
        assert_eq!(input.result_option(), RESULT_OPTION1);
        assert!(input.set_result_option(3).is_err());
        assert_eq!(input.result_option(), RESULT_OPTION1);
    }

    /// The validator's empty-sketch check: no points and fewer than two curves. Two curves
    /// with no points pass the empty gate; the origin point (seeded by the constructor)
    /// makes a fresh sketch non-empty, but it is fixed, so the fresh sketch is fully
    /// constrained and refused by the next check; a free point clears that.
    #[test]
    fn validate_empty_sketch() {
        let mut s = sketch();
        assert_eq!(
            s.create_auto_constrain_input().validate(),
            Err(SketchError::AutoConstrainInput("fully_constrained"))
        );
        let free = s
            .add_point(Some(cw_math::Point3::new(1.0, 1.0, 0.0)))
            .unwrap();
        assert!(s.create_auto_constrain_input().validate().is_ok());
        // Drop both points: now no points and no curves.
        assert!(s.delete_entity(free));
        assert!(s.delete_entity(0));
        let input = s.create_auto_constrain_input();
        assert_eq!(
            input.validate().unwrap_err().code(),
            SketchErrorCode::BadApiCallError
        );
        // One curve is still "fewer than two curves".
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 0.0, 0.0),
            )),
            vec![],
        );
        assert!(s.create_auto_constrain_input().validate().is_err());
        // A second curve clears the empty gate.
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(1.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 1.0, 0.0),
            )),
            vec![],
        );
        assert!(s.create_auto_constrain_input().validate().is_ok());
    }

    /// §17.3's entity limit: C + P ≤ L (L = 250 default). The boundary: 249 curves + the
    /// seeded origin point is exactly 250 (accepted); one more curve is refused.
    #[test]
    fn validate_entity_limit() {
        let mut s = sketch();
        for i in 0..DEFAULT_ENTITIES_ALLOWED - 1 {
            let a = cw_math::Point3::new(f64::from(i as u32), 0.0, 0.0);
            let b = cw_math::Point3::new(f64::from(i as u32), 1.0, 0.0);
            s.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(a, b)),
                vec![],
            );
        }
        // 249 curves + 1 point = 250 = L: accepted.
        assert!(s.create_auto_constrain_input().validate().is_ok());
        let a = cw_math::Point3::new(0.0, 2.0, 0.0);
        let b = cw_math::Point3::new(1.0, 2.0, 0.0);
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(a, b)),
            vec![],
        );
        // 250 curves + 1 point = 251 > L: refused.
        assert!(s.create_auto_constrain_input().validate().is_err());
    }

    /// The validator: the four strategy members are accepted only with Option2; with
    /// Option1 or Option3 any non-default member refuses the run.
    #[test]
    fn validate_strategy_requires_option2() {
        let mut s = sketch();
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 0.0, 0.0),
            )),
            vec![],
        );
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(1.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 1.0, 0.0),
            )),
            vec![],
        );
        let mut input = s.create_auto_constrain_input();
        input.set_use_experimental_apis(true);
        // Option1 + a non-default member: refused.
        input.set_dimension_strategy(1).unwrap();
        assert_eq!(input.result_option(), RESULT_OPTION1);
        assert!(input.validate().is_err());
        // Option2 + the same member: accepted.
        input.set_result_option(RESULT_OPTION2).unwrap();
        assert!(input.validate().is_ok());
        // The other three members gate the same way.
        input.set_inter_loop_dimension_strategy(1).unwrap();
        input.set_result_option(RESULT_OPTION3).unwrap();
        assert!(input.validate().is_err());
        input.set_result_option(RESULT_OPTION2).unwrap();
        input.set_symmetric_dimension_strategy(1).unwrap();
        input.set_result_option(RESULT_OPTION1).unwrap();
        assert!(input.validate().is_err());
        input.set_result_option(RESULT_OPTION2).unwrap();
        input.set_linear_diameter_dimension_preference(1).unwrap();
        input.set_result_option(RESULT_OPTION1).unwrap();
        assert!(input.validate().is_err());
        // All-default strategies pass with any option.
        let mut input2 = s.create_auto_constrain_input();
        input2.set_result_option(RESULT_OPTION1).unwrap();
        assert!(input2.validate().is_ok());
    }

    /// The validator's datum re-check: a datum whose point no longer resolves to a
    /// SketchPoint of the parent sketch fails the validator, and the live geometry is what
    /// the input reports. The original's input is constructed before the deletion and re-checked
    /// at validation; the crate's borrowing input cannot be mutated across the deletion,
    /// so the stale value is injected through the field (module-internal) to reproduce
    /// that state.
    #[test]
    fn validate_datum_point() {
        let mut s = sketch();
        let point_id = s.add_raw_point(cw_math::Point3::new(1.0, 2.0, 0.0));
        let point = handle(&s, point_id);
        // A live datum passes the validator.
        let mut input = s.create_auto_constrain_input();
        input.set_datum_point(Some(point)).unwrap();
        assert!(input.validate().is_ok());
        // Delete the datum's point, then reproduce the stale-input state.
        assert!(s.delete_entity(point_id));
        let mut input = s.create_auto_constrain_input();
        input.datum_point = Some(point);
        assert!(input.datum_point_geometry().is_none());
        assert!(input.validate().is_err());
    }

    /// §17.4's members: the result carries the added dimensions/constraints, the
    /// fully-constrained flag and the moved geometry (empty vectors when none).
    #[test]
    fn result_members() {
        let result = AutoConstrainResult::new(
            Vec::new(),
            vec![GeometricConstraint::Coincident {
                first: 1,
                second: 2,
            }],
            true,
            Vec::new(),
        );
        assert!(result.added_dimensions().is_empty());
        assert_eq!(result.added_constraints().len(), 1);
        assert!(result.is_fully_constrained());
        assert!(result.moved_geometry().is_empty());
    }

    /// Every setter rejection and every validator gate is a code-3 failure that leaves
    /// the input as it was, with its own message: one shared message while the option is
    /// off, a per-member range message, the result-option message, and the validator's
    /// empty-sketch, entity-limit, datum (the setter's message) and recipe messages.
    #[test]
    fn auto_constrain_rejections_carry_their_messages() {
        let mut s = sketch();
        // A free point keeps the sketch from being fully constrained.
        let free = s
            .add_point(Some(cw_math::Point3::new(1.0, 1.0, 0.0)))
            .unwrap();
        let mut input = s.create_auto_constrain_input();
        let off = [
            input.set_dimension_strategy(0),
            input.set_inter_loop_dimension_strategy(0),
            input.set_symmetric_dimension_strategy(0),
            input.set_linear_diameter_dimension_preference(0),
        ];
        for result in off {
            let err = result.expect_err("option off");
            assert_eq!(err, SketchError::AutoConstrainInput("api_unavailable"));
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        input.set_use_experimental_apis(true);
        input.set_dimension_strategy(3).unwrap();
        input.set_result_option(RESULT_OPTION2).unwrap();
        let rejections = [
            input.set_dimension_strategy(MAX_DIMENSION_STRATEGY + 1),
            input.set_inter_loop_dimension_strategy(MAX_INTER_LOOP_DIMENSION_STRATEGY + 1),
            input.set_symmetric_dimension_strategy(MAX_SYMMETRIC_DIMENSION_STRATEGY + 1),
            input.set_linear_diameter_dimension_preference(
                MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE + 1,
            ),
            input.set_result_option(3),
        ];
        let members = [
            "dimensionStrategy",
            "interLoopDimensionStrategy",
            "symmetricDimensionStrategy",
            "linearDiameterDimensionPreference",
            "resultOption",
        ];
        let mut messages = vec![SketchError::AutoConstrainInput("api_unavailable").message()];
        for (result, member) in rejections.into_iter().zip(members) {
            let err = result.expect_err("rejected");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
            assert!(matches!(err, SketchError::AutoConstrainInput(m) if m == member));
            messages.push(err.message());
        }
        let mut distinct = messages.clone();
        distinct.sort_unstable();
        distinct.dedup();
        assert_eq!(distinct.len(), messages.len(), "{messages:?}");
        assert_eq!(input.dimension_strategy(), 3);
        assert_eq!(input.inter_loop_dimension_strategy(), 0);
        assert_eq!(input.symmetric_dimension_strategy(), 0);
        assert_eq!(input.linear_diameter_dimension_preference(), 0);
        assert_eq!(input.result_option(), RESULT_OPTION2);
        // The validator gates: strategies without Option2, then an empty sketch.
        input.set_result_option(RESULT_OPTION3).unwrap();
        let err = input.validate().expect_err("strategy without Option2");
        assert_eq!(
            err,
            SketchError::AutoConstrainInput("recipe_requires_option2")
        );
        for name in [
            "dimensionStrategy",
            "interLoopDimensionStrategy",
            "symmetricDimensionStrategy",
            "linearDiameterDimensionPreference",
            "Option2",
        ] {
            assert!(err.message().contains(name), "{}", err.message());
        }
        input.set_result_option(RESULT_OPTION2).unwrap();
        assert!(input.validate().is_ok());
        assert!(s.delete_entity(free));
        assert!(s.delete_entity(0));
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 0.0, 0.0),
            )),
            vec![],
        );
        let input = s.create_auto_constrain_input();
        let err = input.validate().expect_err("empty sketch");
        assert_eq!(err, SketchError::AutoConstrainInput("empty_sketch"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // The setter and the validator report a bad datum point the same way.
        let mut s = sketch();
        let point = s.add_raw_point(cw_math::Point3::new(1.0, 2.0, 0.0));
        let stale = handle(&s, point);
        assert!(s.delete_entity(point));
        s.add_raw_point(cw_math::Point3::new(3.0, 2.0, 0.0));
        let mut input = s.create_auto_constrain_input();
        let setter = input.set_datum_point(Some(stale)).unwrap_err();
        input.datum_point = Some(stale);
        let validator = input.validate().unwrap_err();
        assert_eq!(setter, validator);
        assert_eq!(setter.message(), validator.message());
        // The entity limit and the fully-constrained check have their own messages.
        assert_ne!(
            SketchError::AutoConstrainInput("entity_limit").message(),
            SketchError::AutoConstrainInput("empty_sketch").message()
        );
        assert_ne!(
            SketchError::AutoConstrainInput("fully_constrained").message(),
            SketchError::AutoConstrainInput("empty_sketch").message()
        );
    }
}

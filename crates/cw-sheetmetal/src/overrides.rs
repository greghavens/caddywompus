//! §5 Sheet-metal rule overrides: the four override objects (bend radius, bend relief,
//! two-bend corner, three-bend corner) with the §1.6 dual-accessor rule and the §5.3–5.5
//! shape gating, plus the U-23 corner-closure gate.
//!
//! An override is **never null** when the owning type supports it (§5); `isOverridden` says
//! whether it is active. The `temporary` flag is `isTemporary` (§1.6): true on the input
//! object before `add`, false on the created feature.
//!
//! Dual accessors (§1.6): `xxxValue` (ValueInput) is valid only in the input context and the
//! feature-side `xxx` only in the feature context — on the wrong side the getter reads null
//! and the `xxxValue` setter fails with BadApiCallError (U-5; one message per setter, below).
//! Override values add two conditions (§1.6, §5.3–5.5): the
//! getters read null unless `isOverridden` is true **and** the current shape is one that uses
//! the value.
//!
//! Feature-side getters return the stored [`ValueInput`]; Fusion wraps it in a read-only
//! `ModelParameter`, whose constructor is crate-private in cw-features, so the flange layer
//! (which owns a parameter registry) does the wrapping.
//!
//! §5.6 support matrix (Y/NS/null/—) is wired by the owning layers (flanges, hems, folds,
//! join, corner closure). The not-supported (NS) cases fail with code 3:
//! - base flange: no rule overrides at all;
//! - hem bend radius on Rolled/Rope/Teardrop: those hems define their curl with their own
//!   radius parameter;
//! - hem corner reliefs: corner relief does not apply to hem geometry.

use cw_features::{FeatureErrorCode, ValueInput};

use crate::enums::{
    BendReliefShapes, CornerClosureTypes, ThreeBendReliefShapes, TwoBendCornerOverridePlacements,
    TwoBendReliefShapes,
};
use crate::error::SheetMetalError;
use crate::value::api;

/// The U-5 failure messages of the six `*Value` setters on a feature's override
/// (BadApiCallError, code 3).
const BEND_RADIUS_VALUE_MSG: &str =
    "bendRadiusValue is set on an input's override only, not on a created feature's";
const WIDTH_VALUE_MSG: &str =
    "widthValue is set on an input's override only, not on a created feature's";
const DEPTH_VALUE_MSG: &str =
    "depthValue is set on an input's override only, not on a created feature's";
const REMNANT_VALUE_MSG: &str =
    "remnantValue is set on an input's override only, not on a created feature's";
const SIZE_VALUE_MSG: &str =
    "sizeValue is set on an input's override only, not on a created feature's";
const RADIUS_VALUE_MSG: &str =
    "radiusValue is set on an input's override only, not on a created feature's";

/// The U-23 failure message of the corner-closure override getters when `closureType` is
/// Undefined (0): code 3, exact literal not captured (UNCERTAIN.md).
const CORNER_UNDEFINED_MSG: &str =
    "corner relief override is not available when the corner closure type is undefined";

/// §5.2 BendRadiusOverride: one length value, no shape.
#[derive(Clone, Debug)]
pub struct BendRadiusOverride {
    temporary: bool,
    overridden: bool,
    radius: Option<ValueInput>,
}

impl BendRadiusOverride {
    /// An override attached to an input object (`isTemporary` true, §1.6).
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            radius: None,
        }
    }

    /// An override attached to a created feature (`isTemporary` false, §1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            overridden: false,
            radius: None,
        }
    }

    /// The created feature's copy of this override (§1.6): the same state with
    /// `isTemporary` false, so the feature-side accessors answer and the `*Value` setters
    /// are refused.
    #[must_use]
    pub(crate) fn materialized(&self) -> Self {
        Self {
            temporary: false,
            ..self.clone()
        }
    }

    /// `isTemporary` (§5.1).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `isOverridden` (§5.1): true when the override is active; when false the feature uses
    /// the rule value.
    #[must_use]
    pub const fn is_overridden(&self) -> bool {
        self.overridden
    }

    /// `setOverride(radius)` (§5.2): turns the override on with this radius, replacing one
    /// that is already on. A null radius gives false (the Rust signature carries null as
    /// `None`); an unusable (unevaluable) expression is stored as given and fails at compute
    /// time — the activation itself does not evaluate.
    pub fn set_override(&mut self, radius: Option<ValueInput>) -> bool {
        let Some(radius) = radius else {
            return false;
        };
        self.radius = Some(radius);
        self.overridden = true;
        true
    }

    /// `clearOverride` (§5.1): turns the override off; true whether it cleared or was
    /// already inactive. The stored radius survives.
    pub fn clear_override(&mut self) -> bool {
        self.overridden = false;
        true
    }

    /// `bendRadiusValue` getter (§5.2, §1.6): input context only, while the override is
    /// active; null otherwise.
    #[must_use]
    pub fn bend_radius_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden)
            .then_some(())
            .and(self.radius.as_ref())
    }

    /// `bendRadiusValue` setter (§1.6, U-5): input context only; on a feature it throws
    /// BadApiCallError ([`BEND_RADIUS_VALUE_MSG`]). Setting stores the value; whether it also
    /// activates the override is unsettled (UNCERTAIN.md) — modelled as storing without
    /// activating.
    pub fn set_bend_radius_value(&mut self, radius: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(BEND_RADIUS_VALUE_MSG));
            }
            self.radius = Some(radius);
            Ok(true)
        })
    }

    /// The feature-side counterpart (§1.6, §5.2): feature context only, while active.
    /// Fusion returns a read-only `ModelParameter` here; this returns the stored value.
    #[must_use]
    pub fn bend_radius(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden)
            .then_some(())
            .and(self.radius.as_ref())
    }
}

/// §5.3 BendReliefOverride: shape plus width, depth and remnant. Straight and Round use all
/// three values; Tear uses none, so they may be null.
#[derive(Clone, Debug)]
pub struct BendReliefOverride {
    temporary: bool,
    overridden: bool,
    shape: BendReliefShapes,
    width: Option<ValueInput>,
    depth: Option<ValueInput>,
    remnant: Option<ValueInput>,
}

impl BendReliefOverride {
    /// An override attached to an input object (§1.6).
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            // The never-activated state is a placeholder: the first enum value (§3), pinned
            // in UNCERTAIN.md.
            shape: BendReliefShapes::Straight,
            width: None,
            depth: None,
            remnant: None,
        }
    }

    /// An override attached to a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// The created feature's copy of this override (§1.6): the same state with
    /// `isTemporary` false, so the feature-side accessors answer and the `*Value` setters
    /// are refused.
    #[must_use]
    pub(crate) fn materialized(&self) -> Self {
        Self {
            temporary: false,
            ..self.clone()
        }
    }

    /// `isTemporary` (§5.1).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `isOverridden` (§5.1).
    #[must_use]
    pub const fn is_overridden(&self) -> bool {
        self.overridden
    }

    /// `setOverride(shape, width, depth, remnant)` (§5.3): turns the override on, replacing
    /// one that is already on. Straight and Round need all three values; Tear may carry
    /// nulls. A null the chosen shape needs gives false. Whatever is given is stored —
    /// including values handed in for Tear, which reappear when the shape switches back
    /// (the U-21 reading this model takes; UNCERTAIN.md).
    pub fn set_override(
        &mut self,
        shape: BendReliefShapes,
        width: Option<ValueInput>,
        depth: Option<ValueInput>,
        remnant: Option<ValueInput>,
    ) -> bool {
        if matches!(shape, BendReliefShapes::Straight | BendReliefShapes::Round)
            && (width.is_none() || depth.is_none() || remnant.is_none())
        {
            return false;
        }
        self.shape = shape;
        self.width = width;
        self.depth = depth;
        self.remnant = remnant;
        self.overridden = true;
        true
    }

    /// `clearOverride` (§5.1).
    pub fn clear_override(&mut self) -> bool {
        self.overridden = false;
        true
    }

    /// `shape` getter (§5.3): the current shape; the value applicability is a function of it.
    #[must_use]
    pub const fn shape(&self) -> BendReliefShapes {
        self.shape
    }

    /// `shape` setter (§5.3, U-20): while the override is off, a feature's setter does
    /// nothing and returns true; an input's stores the shape anyway and returns true. While
    /// on, both store (the feature's edit goes through the API layer's roll-back, §1.10).
    pub fn set_shape(&mut self, shape: BendReliefShapes) -> bool {
        if !self.overridden && !self.temporary {
            return true;
        }
        self.shape = shape;
        true
    }

    /// The three values apply while the shape is Straight or Round (§5.3).
    fn shape_uses(&self) -> bool {
        matches!(
            self.shape,
            BendReliefShapes::Straight | BendReliefShapes::Round
        )
    }

    /// `widthValue` getter (§5.3, §1.6): non-null only when the shape is Straight or Round,
    /// in the input context, while active.
    #[must_use]
    pub fn width_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.width.as_ref())
    }

    /// `widthValue` setter (§1.6, U-5): input context only.
    pub fn set_width_value(&mut self, width: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(WIDTH_VALUE_MSG));
            }
            self.width = Some(width);
            Ok(true)
        })
    }

    /// `width` (feature-side counterpart, §5.3).
    #[must_use]
    pub fn width(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.width.as_ref())
    }

    /// `depthValue` getter (§5.3).
    #[must_use]
    pub fn depth_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.depth.as_ref())
    }

    /// `depthValue` setter (§1.6, U-5).
    pub fn set_depth_value(&mut self, depth: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(DEPTH_VALUE_MSG));
            }
            self.depth = Some(depth);
            Ok(true)
        })
    }

    /// `depth` (feature-side counterpart, §5.3).
    #[must_use]
    pub fn depth(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.depth.as_ref())
    }

    /// `remnantValue` getter (§5.3).
    #[must_use]
    pub fn remnant_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.remnant.as_ref())
    }

    /// `remnantValue` setter (§1.6, U-5).
    pub fn set_remnant_value(&mut self, remnant: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(REMNANT_VALUE_MSG));
            }
            self.remnant = Some(remnant);
            Ok(true)
        })
    }

    /// `remnant` (feature-side counterpart, §5.3).
    #[must_use]
    pub fn remnant(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.remnant.as_ref())
    }
}

/// §5.4 TwoBendCornerOverride: shape, size and placement. Round and Square use size and
/// placement; the other five shapes use neither.
#[derive(Clone, Debug)]
pub struct TwoBendCornerOverride {
    temporary: bool,
    overridden: bool,
    shape: TwoBendReliefShapes,
    size: Option<ValueInput>,
    placement: TwoBendCornerOverridePlacements,
}

impl TwoBendCornerOverride {
    /// An override attached to an input object (§1.6). The never-activated shape and
    /// placement are placeholders (the first enum values, §3), pinned in UNCERTAIN.md.
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            shape: TwoBendReliefShapes::Round,
            size: None,
            placement: TwoBendCornerOverridePlacements::Tangent,
        }
    }

    /// An override attached to a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// The created feature's copy of this override (§1.6): the same state with
    /// `isTemporary` false, so the feature-side accessors answer and the `*Value` setters
    /// are refused.
    #[must_use]
    pub(crate) fn materialized(&self) -> Self {
        Self {
            temporary: false,
            ..self.clone()
        }
    }

    /// `isTemporary` (§5.1).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `isOverridden` (§5.1).
    #[must_use]
    pub const fn is_overridden(&self) -> bool {
        self.overridden
    }

    /// `setOverride(shape, size, placement)` (§5.4): turns the override on, replacing one
    /// that is already on. Round and Square need the size; the other shapes may carry null.
    /// The placement parameter is an enum and cannot be null, so the "needs placement" half
    /// of the rule cannot fail here.
    pub fn set_override(
        &mut self,
        shape: TwoBendReliefShapes,
        size: Option<ValueInput>,
        placement: TwoBendCornerOverridePlacements,
    ) -> bool {
        if matches!(
            shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        ) && size.is_none()
        {
            return false;
        }
        self.shape = shape;
        self.size = size;
        self.placement = placement;
        self.overridden = true;
        true
    }

    /// `clearOverride` (§5.1).
    pub fn clear_override(&mut self) -> bool {
        self.overridden = false;
        true
    }

    /// `shape` getter (§5.4, §5.3 rules).
    #[must_use]
    pub const fn shape(&self) -> TwoBendReliefShapes {
        self.shape
    }

    /// `shape` setter (§5.3 rules, U-20; §5.4: "Same rules as 5.3" — the two-bend setter was
    /// not traced individually, the pattern is expected to hold and is tested here).
    pub fn set_shape(&mut self, shape: TwoBendReliefShapes) -> bool {
        if !self.overridden && !self.temporary {
            return true;
        }
        self.shape = shape;
        true
    }

    /// `placement` getter (§5.4): always returns the stored value, even when the shape does
    /// not use it. Not a dual accessor — no context or active gating.
    #[must_use]
    pub const fn placement(&self) -> TwoBendCornerOverridePlacements {
        self.placement
    }

    /// `placement` setter (§5.4): the setter has an effect only while the override is active
    /// and the shape is Round or Square; otherwise it does nothing (the U-20 return-true
    /// pattern; the exact return for the ineffective case is pinned in UNCERTAIN.md).
    pub fn set_placement(&mut self, placement: TwoBendCornerOverridePlacements) -> bool {
        if self.overridden
            && matches!(
                self.shape,
                TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
            )
        {
            self.placement = placement;
        }
        true
    }

    /// Round and Square use the size (§5.4).
    fn shape_uses(&self) -> bool {
        matches!(
            self.shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        )
    }

    /// `sizeValue` getter (§5.4, §1.6): non-null only for Round or Square, input context,
    /// while active.
    #[must_use]
    pub fn size_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.size.as_ref())
    }

    /// `sizeValue` setter (§1.6, U-5).
    pub fn set_size_value(&mut self, size: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(SIZE_VALUE_MSG));
            }
            self.size = Some(size);
            Ok(true)
        })
    }

    /// `size` (feature-side counterpart, §5.4).
    #[must_use]
    pub fn size(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.size.as_ref())
    }
}

/// §5.5 ThreeBendCornerOverride: shape and radius. Only RoundWithRadius uses the radius.
#[derive(Clone, Debug)]
pub struct ThreeBendCornerOverride {
    temporary: bool,
    overridden: bool,
    shape: ThreeBendReliefShapes,
    radius: Option<ValueInput>,
}

impl ThreeBendCornerOverride {
    /// An override attached to an input object (§1.6). The never-activated shape is a
    /// placeholder (the first enum value, §3), pinned in UNCERTAIN.md.
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            shape: ThreeBendReliefShapes::NoReplacement,
            radius: None,
        }
    }

    /// An override attached to a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// The created feature's copy of this override (§1.6): the same state with
    /// `isTemporary` false, so the feature-side accessors answer and the `*Value` setters
    /// are refused.
    #[must_use]
    pub(crate) fn materialized(&self) -> Self {
        Self {
            temporary: false,
            ..self.clone()
        }
    }

    /// `isTemporary` (§5.1).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `isOverridden` (§5.1).
    #[must_use]
    pub const fn is_overridden(&self) -> bool {
        self.overridden
    }

    /// `setOverride(shape, radius)` (§5.5): turns the override on, replacing one that is
    /// already on. Only RoundWithRadius needs the radius; NoReplacement, Intersection and
    /// FullRound may carry null.
    pub fn set_override(
        &mut self,
        shape: ThreeBendReliefShapes,
        radius: Option<ValueInput>,
    ) -> bool {
        if shape == ThreeBendReliefShapes::RoundWithRadius && radius.is_none() {
            return false;
        }
        self.shape = shape;
        self.radius = radius;
        self.overridden = true;
        true
    }

    /// `clearOverride` (§5.1).
    pub fn clear_override(&mut self) -> bool {
        self.overridden = false;
        true
    }

    /// `shape` getter (§5.5).
    #[must_use]
    pub const fn shape(&self) -> ThreeBendReliefShapes {
        self.shape
    }

    /// `shape` setter (§5.3 rules, U-20; §5.5: "Same rules as 5.3").
    pub fn set_shape(&mut self, shape: ThreeBendReliefShapes) -> bool {
        if !self.overridden && !self.temporary {
            return true;
        }
        self.shape = shape;
        true
    }

    /// Only RoundWithRadius uses the radius (§5.5).
    fn shape_uses(&self) -> bool {
        self.shape == ThreeBendReliefShapes::RoundWithRadius
    }

    /// `radiusValue` getter (§5.5, §1.6): non-null only for RoundWithRadius, input context,
    /// while active.
    #[must_use]
    pub fn radius_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.radius.as_ref())
    }

    /// `radiusValue` setter (§1.6, U-5).
    pub fn set_radius_value(&mut self, radius: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(RADIUS_VALUE_MSG));
            }
            self.radius = Some(radius);
            Ok(true)
        })
    }

    /// `radius` (feature-side counterpart, §5.5).
    #[must_use]
    pub fn radius(&self) -> Option<&ValueInput> {
        (!self.temporary && self.overridden && self.shape_uses())
            .then_some(())
            .and(self.radius.as_ref())
    }
}

/// The U-23 / §5.6 corner-closure gate of `CornerClosureFeature(Input)`'s corner-relief
/// override accessors: the two-bend accessor is non-null only when `closureType` is
/// `TwoBend`, the three-bend accessor only when it is `ThreeBend`; the getters of the
/// Undefined (0) type fail with code 3 **before** retrieving any override (the getters
/// compare the kind to 1 and 2 first). Missing corner data is a separate internal failure
/// (code 2) this signature cannot reach.
///
/// # Errors
/// [`SheetMetalError::BadApi`] with [`CORNER_UNDEFINED_MSG`] (message text unconfirmed,
/// UNCERTAIN.md) when `closure_type` is Undefined.
pub fn corner_override_access(
    closure_type: CornerClosureTypes,
    three_bend: bool,
) -> Result<bool, SheetMetalError> {
    match closure_type {
        CornerClosureTypes::Undefined => api(|| Err(SheetMetalError::BadApi(CORNER_UNDEFINED_MSG))),
        CornerClosureTypes::TwoBend => Ok(!three_bend),
        CornerClosureTypes::ThreeBend => Ok(three_bend),
    }
}

/// The corner-closure type a `CornerClosureFeature(Input)` reports for the gate above.
/// Kept next to the gate so the later corner-closure layer wires the two together.
#[must_use]
pub const fn corner_gate_kind(closure_type: CornerClosureTypes) -> i32 {
    closure_type as i32
}

/// The error code the U-23 Undefined failure carries (3).
#[must_use]
pub const fn corner_undefined_code() -> FeatureErrorCode {
    FeatureErrorCode::BadApiCallError
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bend_radius_override_lifecycle() {
        let mut input = BendRadiusOverride::input();
        assert!(input.is_temporary());
        assert!(!input.is_overridden());
        // Null radius gives false and leaves the override off.
        assert!(!input.set_override(None));
        assert!(!input.is_overridden());
        assert!(input.set_override(Some(ValueInput::Real(0.5))));
        assert!(input.is_overridden());
        assert_eq!(input.bend_radius_value(), Some(&ValueInput::Real(0.5)));
        // The feature-side getter is null on an input object (§1.6).
        assert!(input.bend_radius().is_none());
        // Clearing turns it off; the stored radius survives; clearing again is still true.
        assert!(input.clear_override());
        assert!(!input.is_overridden());
        assert!(input.bend_radius_value().is_none());
        assert!(input.clear_override());
        // Re-activation replaces the radius.
        input.set_override(Some(ValueInput::Real(0.25)));
        assert_eq!(input.bend_radius_value(), Some(&ValueInput::Real(0.25)));
    }

    #[test]
    fn bend_radius_feature_context() {
        let mut feature = BendRadiusOverride::feature();
        assert!(!feature.is_temporary());
        feature.set_override(Some(ValueInput::Real(0.5)));
        // The feature-side getter reads the value; the input-side getter is null.
        assert_eq!(feature.bend_radius(), Some(&ValueInput::Real(0.5)));
        assert!(feature.bend_radius_value().is_none());
        // The *Value setter fails with its message (code 3).
        let err = feature
            .set_bend_radius_value(ValueInput::Real(0.1))
            .expect_err("feature context");
        assert_eq!(err.message(), BEND_RADIUS_VALUE_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let record = cw_features::get_last_error();
        assert_eq!(record.message(), BEND_RADIUS_VALUE_MSG);
        assert_eq!(record.code(), FeatureErrorCode::BadApiCallError);
        // The failed set changed nothing.
        assert_eq!(feature.bend_radius(), Some(&ValueInput::Real(0.5)));
    }

    #[test]
    fn relief_override_shape_gating() {
        let mut input = BendReliefOverride::input();
        // Straight needs all three values; a null gives false.
        assert!(!input.set_override(
            BendReliefShapes::Straight,
            Some(ValueInput::Real(0.1)),
            None,
            Some(ValueInput::Real(0.2))
        ));
        assert!(!input.is_overridden());
        // Tear needs none.
        assert!(input.set_override(BendReliefShapes::Tear, None, None, None));
        assert!(input.is_overridden());
        // The value accessors read null while the shape is Tear (§5.3).
        assert!(input.width_value().is_none());
        assert!(input.depth_value().is_none());
        assert!(input.remnant_value().is_none());
        // Straight → Tear → Straight with values given at each set: the stored values
        // reappear (the U-21 reading this model takes).
        assert!(input.set_override(
            BendReliefShapes::Straight,
            Some(ValueInput::Real(0.1)),
            Some(ValueInput::Real(0.05)),
            Some(ValueInput::Real(0.2))
        ));
        assert_eq!(input.width_value(), Some(&ValueInput::Real(0.1)));
        assert!(input.set_shape(BendReliefShapes::Tear));
        assert!(input.width_value().is_none());
        assert!(input.set_shape(BendReliefShapes::Straight));
        assert_eq!(input.width_value(), Some(&ValueInput::Real(0.1)));
        // U-20: while off, a feature's shape setter does nothing; an input's stores.
        let mut feature = BendReliefOverride::feature();
        assert_eq!(feature.shape(), BendReliefShapes::Straight);
        assert!(feature.set_shape(BendReliefShapes::Round));
        assert_eq!(feature.shape(), BendReliefShapes::Straight);
        let mut fresh = BendReliefOverride::input();
        assert!(fresh.set_shape(BendReliefShapes::Round));
        assert_eq!(fresh.shape(), BendReliefShapes::Round);
        // Round needs all three values too.
        let mut round = BendReliefOverride::input();
        assert!(!round.set_override(
            BendReliefShapes::Round,
            Some(ValueInput::Real(0.1)),
            Some(ValueInput::Real(0.05)),
            None
        ));
        // The *Value setters on a feature fail with their messages.
        let mut feat2 = BendReliefOverride::feature();
        feat2.set_override(
            BendReliefShapes::Straight,
            Some(ValueInput::Real(0.1)),
            Some(ValueInput::Real(0.05)),
            Some(ValueInput::Real(0.2)),
        );
        assert_eq!(feat2.width(), Some(&ValueInput::Real(0.1)));
        assert!(feat2.width_value().is_none());
        assert_eq!(
            feat2
                .set_width_value(ValueInput::Real(0.3))
                .expect_err("feature")
                .message(),
            WIDTH_VALUE_MSG
        );
        assert_eq!(
            feat2
                .set_depth_value(ValueInput::Real(0.3))
                .expect_err("feature")
                .message(),
            DEPTH_VALUE_MSG
        );
        assert_eq!(
            feat2
                .set_remnant_value(ValueInput::Real(0.3))
                .expect_err("feature")
                .message(),
            REMNANT_VALUE_MSG
        );
    }

    #[test]
    fn two_bend_corner_override_rules() {
        let mut input = TwoBendCornerOverride::input();
        // Never-activated placeholders (§3 first values), pinned.
        assert_eq!(input.shape(), TwoBendReliefShapes::Round);
        assert_eq!(input.placement(), TwoBendCornerOverridePlacements::Tangent);
        // Round needs the size; Tear does not.
        assert!(!input.set_override(
            TwoBendReliefShapes::Round,
            None,
            TwoBendCornerOverridePlacements::Tangent
        ));
        assert!(!input.is_overridden());
        assert!(input.set_override(
            TwoBendReliefShapes::Tear,
            None,
            TwoBendCornerOverridePlacements::Vertex
        ));
        assert!(input.is_overridden());
        // The placement getter always returns the stored value (§5.4); the size accessors
        // are gated by the shape.
        assert_eq!(input.placement(), TwoBendCornerOverridePlacements::Vertex);
        assert!(input.size_value().is_none());
        // The placement setter has an effect only while active and Round/Square.
        assert!(input.set_placement(TwoBendCornerOverridePlacements::Intersection));
        assert_eq!(
            input.placement(),
            TwoBendCornerOverridePlacements::Vertex,
            "Tear shape: the setter does nothing"
        );
        input.set_override(
            TwoBendReliefShapes::Round,
            Some(ValueInput::Real(0.2)),
            TwoBendCornerOverridePlacements::Tangent,
        );
        assert!(input.set_placement(TwoBendCornerOverridePlacements::Intersection));
        assert_eq!(
            input.placement(),
            TwoBendCornerOverridePlacements::Intersection
        );
        assert_eq!(input.size_value(), Some(&ValueInput::Real(0.2)));
        // Square uses the size too; Tear after Round keeps the stored size (U-21 reading).
        assert!(input.set_shape(TwoBendReliefShapes::Square));
        assert_eq!(input.size_value(), Some(&ValueInput::Real(0.2)));
        assert!(input.set_shape(TwoBendReliefShapes::Tear));
        assert!(input.size_value().is_none());
        assert!(input.set_shape(TwoBendReliefShapes::Round));
        assert_eq!(input.size_value(), Some(&ValueInput::Real(0.2)));
        // Feature context: the size getter reads, the *Value setter throws.
        let mut feature = TwoBendCornerOverride::feature();
        feature.set_override(
            TwoBendReliefShapes::Round,
            Some(ValueInput::Real(0.3)),
            TwoBendCornerOverridePlacements::Vertex,
        );
        assert_eq!(feature.size(), Some(&ValueInput::Real(0.3)));
        assert!(feature.size_value().is_none());
        assert_eq!(
            feature
                .set_size_value(ValueInput::Real(0.4))
                .expect_err("feature")
                .message(),
            SIZE_VALUE_MSG
        );
    }

    #[test]
    fn three_bend_corner_override_rules() {
        let mut input = ThreeBendCornerOverride::input();
        // Never-activated placeholder: NoReplacement (§3 first value), pinned.
        assert_eq!(input.shape(), ThreeBendReliefShapes::NoReplacement);
        // RoundWithRadius needs the radius; the others may be null.
        assert!(!input.set_override(ThreeBendReliefShapes::RoundWithRadius, None));
        assert!(!input.is_overridden());
        assert!(input.set_override(
            ThreeBendReliefShapes::RoundWithRadius,
            Some(ValueInput::Real(0.15))
        ));
        assert!(input.is_overridden());
        assert_eq!(input.radius_value(), Some(&ValueInput::Real(0.15)));
        // FullRound does not use the radius: the accessor reads null, the stored value
        // survives the shape change (U-21 reading).
        assert!(input.set_shape(ThreeBendReliefShapes::FullRound));
        assert!(input.radius_value().is_none());
        assert!(input.set_shape(ThreeBendReliefShapes::RoundWithRadius));
        assert_eq!(input.radius_value(), Some(&ValueInput::Real(0.15)));
        // NoReplacement and Intersection accept null on setOverride.
        let mut other = ThreeBendCornerOverride::input();
        assert!(other.set_override(ThreeBendReliefShapes::NoReplacement, None));
        assert!(other.set_override(ThreeBendReliefShapes::Intersection, None));
        // The *Value setter on a feature fails with its message.
        let mut feature = ThreeBendCornerOverride::feature();
        feature.set_override(
            ThreeBendReliefShapes::RoundWithRadius,
            Some(ValueInput::Real(0.1)),
        );
        assert_eq!(feature.radius(), Some(&ValueInput::Real(0.1)));
        assert!(feature.radius_value().is_none());
        assert_eq!(
            feature
                .set_radius_value(ValueInput::Real(0.2))
                .expect_err("feature")
                .message(),
            RADIUS_VALUE_MSG
        );
    }

    #[test]
    fn value_setter_stores_without_activating() {
        // Modelled reading, pinned in UNCERTAIN.md: setting an *Value on an inactive input
        // override stores the value but does not turn the override on.
        let mut input = BendRadiusOverride::input();
        assert!(
            input
                .set_bend_radius_value(ValueInput::Real(0.5))
                .expect("input")
        );
        assert!(!input.is_overridden());
        assert!(input.bend_radius_value().is_none());
        // The stored value is what a later activation... replaces; the getter stays null
        // until setOverride turns the override on.
        input.set_override(Some(ValueInput::Real(0.25)));
        assert_eq!(input.bend_radius_value(), Some(&ValueInput::Real(0.25)));
    }

    #[test]
    fn corner_gate() {
        // Undefined fails both with code 3 (§5.6, U-23).
        let err =
            corner_override_access(CornerClosureTypes::Undefined, false).expect_err("undefined");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(corner_undefined_code(), FeatureErrorCode::BadApiCallError);
        // Two: the two-bend accessor is non-null, the three-bend reads null.
        assert_eq!(
            corner_override_access(CornerClosureTypes::TwoBend, false),
            Ok(true)
        );
        assert_eq!(
            corner_override_access(CornerClosureTypes::TwoBend, true),
            Ok(false)
        );
        // Three: the other way round.
        assert_eq!(
            corner_override_access(CornerClosureTypes::ThreeBend, false),
            Ok(false)
        );
        assert_eq!(
            corner_override_access(CornerClosureTypes::ThreeBend, true),
            Ok(true)
        );
        assert_eq!(corner_gate_kind(CornerClosureTypes::TwoBend), 1);
        assert_eq!(corner_gate_kind(CornerClosureTypes::ThreeBend), 2);
    }

    #[test]
    fn materialized_overrides_are_feature_side() {
        // §1.6: the copy a created feature keeps is not temporary: the feature-side getter
        // answers, the input-side getter reads null and the *Value setter is refused.
        let mut input = BendRadiusOverride::input();
        input.set_override(Some(ValueInput::Real(0.5)));
        let mut feature = input.materialized();
        assert!(!feature.is_temporary());
        assert!(feature.is_overridden());
        assert_eq!(feature.bend_radius(), Some(&ValueInput::Real(0.5)));
        assert!(feature.bend_radius_value().is_none());
        assert!(
            feature
                .set_bend_radius_value(ValueInput::Real(0.1))
                .is_err()
        );
        // The input keeps its own state.
        assert!(input.is_temporary());
        let relief = BendReliefOverride::input().materialized();
        assert!(!relief.is_temporary());
        assert!(!TwoBendCornerOverride::input().materialized().is_temporary());
        assert!(
            !ThreeBendCornerOverride::input()
                .materialized()
                .is_temporary()
        );
    }
}

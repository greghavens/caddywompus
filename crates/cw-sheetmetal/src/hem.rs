//! §8 Hem: the [`HemFeatures`] collection, the [`HemFeatureInput`] the factory
//! produces, the created [`HemFeature`] and its [`HemDefinition`], and the §8.5
//! compute-time value validation ([`hem_compute_check`]).
//!
//! A hem folds the sheet back on itself along one edge. The six `set*Hem` methods
//! replace the whole definition; the input has no type or value getters, so this is
//! only seen once the hem is added. The value order differs between kinds: teardrop
//! puts radius before length, double puts gap before length, and rope puts radius
//! last (§8.2).
//!
//! Set-time checks (§1.10): each `set*Hem` rejects a null edge, a null value and every
//! `bendPositionType` other than StartEdge (3) and TangentToSide (4); Legacy, Outside
//! and Inside are refused for hems even though the enum allows them. Values are not
//! range-checked when set; [`hem_compute_check`] tests them when the hem computes.
//!
//! The definition's own `bendPositionType` setter never rejects: it stores
//! TangentToSide (4) when given 4 and StartEdge (3) for any other value, and the
//! getter returns 4 for a stored 4 and 3 otherwise (§8.5).
//!
//! Units: lengths in cm, angles in radians (§1.5).

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::EdgeRef;
use cw_features::ValueInput;
use cw_math::tolerance::kernel;

use crate::enums::{BendPositionTypes, HemFeatureDefinitionTypes};
use crate::error::{SheetMetalError, failure};
use crate::geometry;
use crate::overrides::{
    BendRadiusOverride, BendReliefOverride, OverrideHost, ThreeBendCornerOverride,
    TwoBendCornerOverride,
};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
    parameter_number,
};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::{self, api};

/// §1.10/§8: a null hem edge, in the setters and at `add` (an input whose type was
/// never chosen has no edge either, so `add` refuses it with this message).
const INVALID_EDGE_MSG: &str = "a hem needs an edge";
/// §1.10/§8.2: the bend-position message — every `set*Hem` refuses every value
/// except StartEdge (3) and TangentToSide (4).
const INVALID_BEND_POSITION_MSG: &str =
    "a hem bends either at the edge or tangent to the side face";
/// §8 add path: the bend-position re-check message.
const UNSUPPORTED_BEND_LOCATION_MSG: &str = "the stored bend position is not one a hem can use";
/// §8.1: an input with an edge but no hem kind (not reachable through the setters).
const UNSUPPORTED_DEFINITION_MSG: &str = "no hem type has been chosen";
/// The null-value messages of the hem setters. A null double-hem setback reports the
/// length message: there is no setback message.
const INVALID_LENGTH_MSG: &str = "the hem needs a length";
const INVALID_GAP_MSG: &str = "the hem needs a gap";
const INVALID_RADIUS_MSG: &str = "the hem needs a radius";
const INVALID_ANGLE_MSG: &str = "the hem needs an angle";
/// A hem redefine whose update cannot run: the feature is not rolled back to (code 3).
/// A created hem value that no parameter holds (an internal inconsistency, code 2).
const UNHELD_VALUE_MSG: &str = "a value of a created hem has no parameter";
const HEM_UPDATE_FAILED_MSG: &str =
    "the hem could not be updated: roll the timeline back to just before it";
/// §8.5: the fixed flat-hem gap the compute writes (not a parameter).
const FLAT_HEM_GAP_CM: f64 = 0.002;
/// §8.4: the per-type definition member guards.
const NOT_A_FLAT_MSG: &str = "only a flat hem has this member";
const NOT_A_OPEN_MSG: &str = "only an open hem has this member";
const NOT_A_ROLLED_MSG: &str = "only a rolled hem has this member";
const NOT_A_TEARDROP_MSG: &str = "only a teardrop hem has this member";
const NOT_A_ROPE_MSG: &str = "only a rope hem has this member";
const NOT_A_DOUBLE_MSG: &str = "only a double hem has this member";
/// §5.6: an active bend-radius override on a Rolled, Rope or Teardrop hem (those hems
/// define their curl with their own radius; code 3).
const BEND_RADIUS_OVERRIDE_NOT_SUPPORTED_MSG: &str =
    "bendRadiusOverride is not supported for rolled, rope and teardrop hems";
/// §5.6: the corner-relief overrides do not apply to hem geometry (code 3).
const CORNER_OVERRIDE_NOT_SUPPORTED_MSG: &str =
    "corner relief overrides are not supported for hems";
/// §5.6: a bend-relief override on a hem other than an open or double one (code 3).
const BEND_RELIEF_OVERRIDE_NOT_SUPPORTED_MSG: &str =
    "bendReliefOverride is supported on open and double hems only";

/// Identity of a created hem feature, allocated by [`HemFeatures::add`].
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct HemId(u32);

impl HemId {
    /// Wraps a raw collection index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// §8.4: the per-type hem parameters — the values a hem of each kind is built from. The
/// variant fields follow the per-kind definitions (Flat: length; Open:
/// gap, length; Rolled: radius, angle; Teardrop: radius, length, gap; Rope: radius,
/// gap, length; Double: gap, length, setback).
///
/// The teardrop's angle member is not used by the compute (§8.5), so it is not
/// carried here.
#[derive(Clone, Debug, PartialEq)]
pub enum HemParameters {
    /// FlatHemFeatureDefinition: `length`.
    Flat { length: ValueInput },
    /// OpenHemFeatureDefinition: `gap`, `length`.
    Open { gap: ValueInput, length: ValueInput },
    /// RolledHemFeatureDefinition: `radius`, `angle`.
    Rolled {
        radius: ValueInput,
        angle: ValueInput,
    },
    /// TeardropHemFeatureDefinition: `radius`, `length`, `gap`.
    Teardrop {
        radius: ValueInput,
        length: ValueInput,
        gap: ValueInput,
    },
    /// RopeHemFeatureDefinition: `radius`, `gap`, `length`.
    Rope {
        radius: ValueInput,
        gap: ValueInput,
        length: ValueInput,
    },
    /// DoubleHemFeatureDefinition: `gap`, `length`, `setback`.
    Double {
        gap: ValueInput,
        length: ValueInput,
        setback: ValueInput,
    },
}

impl HemParameters {
    /// The hem kind the parameters belong to.
    #[must_use]
    pub const fn kind(&self) -> HemFeatureDefinitionTypes {
        match self {
            Self::Flat { .. } => HemFeatureDefinitionTypes::Flat,
            Self::Open { .. } => HemFeatureDefinitionTypes::Open,
            Self::Rolled { .. } => HemFeatureDefinitionTypes::Rolled,
            Self::Teardrop { .. } => HemFeatureDefinitionTypes::Teardrop,
            Self::Rope { .. } => HemFeatureDefinitionTypes::Rope,
            Self::Double { .. } => HemFeatureDefinitionTypes::Double,
        }
    }
}

/// The bend-position check every `set*Hem` and `redefineAs*` runs (§1.10): only
/// StartEdge (3) and TangentToSide (4) are accepted.
fn check_bend_position(bend_position: BendPositionTypes) -> Result<(), SheetMetalError> {
    matches!(
        bend_position,
        BendPositionTypes::StartEdge | BendPositionTypes::TangentToSide
    )
    .then_some(())
    .ok_or(SheetMetalError::BadApi(INVALID_BEND_POSITION_MSG))
}

/// The null-value check of one hem value argument (§1.10): a missing value fails with
/// `literal` (code 3).
fn check_value<T>(value: Option<T>, literal: &'static str) -> Result<T, SheetMetalError> {
    value.ok_or(SheetMetalError::BadApi(literal))
}

/// The resolved hem values a hem is built from (§8.5), in cm
/// and radians. Each kind uses its own subset: `length` for flat/open/rope/teardrop/
/// double, `gap` for open/rope/teardrop/double (flat uses the fixed 0.002 cm),
/// `radius` for rolled/rope/teardrop, `angle` for rolled, `setback` for double.
/// The caller resolves [`ValueInput`] expressions before calling (the standalone
/// model has no evaluator here).
#[derive(Clone, Debug, PartialEq)]
pub struct HemComputeValues {
    /// The `length` value (cm).
    pub length: f64,
    /// The `gap` value (cm).
    pub gap: f64,
    /// The `radius` value (cm).
    pub radius: f64,
    /// The `angle` value (rad).
    pub angle: f64,
    /// The `setback` value (cm).
    pub setback: f64,
}

/// The base test (§8.5), applied by Open, Rolled, Teardrop and Double **after** their
/// own test but **not** by Rope: the bend position must be 3 (StartEdge) or 4
/// (TangentToSide) and the thickness must be at least ε. On failure the option's
/// result becomes `FLANGE_PROFILE_REJECTED`, overwriting the per-type
/// code. A comparison written "≥ ε" passes when equal.
fn base_test_fails(bend_position: BendPositionTypes, thickness: f64, resabs: f64) -> bool {
    !matches!(
        bend_position,
        BendPositionTypes::StartEdge | BendPositionTypes::TangentToSide
    ) || thickness < resabs
}

/// The per-kind value test (§8.5), before the base test overwrites a
/// failure with `FLANGE_PROFILE_REJECTED`. `T` is the sheet thickness, ε is `resabs`.
fn per_type_failure(
    kind: HemFeatureDefinitionTypes,
    values: &HemComputeValues,
    thickness: f64,
    resabs: f64,
) -> Option<&'static str> {
    match kind {
        HemFeatureDefinitionTypes::Flat => {
            // Fixed gap 0.002 cm; length − (T + gap/2) ≥ ε. No base test.
            (values.length - (thickness + FLAT_HEM_GAP_CM / 2.0) >= resabs)
                .then_some(())
                .map_or(Some(failure::HEM_FLAT_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Open => {
            // length − (T + gap/2) ≥ ε; no lower bound on gap.
            (values.length - (thickness + values.gap / 2.0) >= resabs)
                .then_some(())
                .map_or(Some(failure::HEM_OPEN_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Rolled => {
            // radius ≥ ε and angle ≥ ε; no upper bound on the angle.
            (values.radius >= resabs && values.angle >= resabs)
                .then_some(())
                .map_or(Some(failure::HEM_ROLLED_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Teardrop => {
            // radius ≥ ε, gap ≥ ε, 2r − gap ≥ ε, then the length branches on the gap
            // versus the radius, with A = T + radius.
            let radius = values.radius;
            let gap = values.gap;
            let a = thickness + radius;
            let length_ok = if gap < radius {
                values.length >= 2.0 * a
            } else if gap - radius >= resabs {
                values.length >= a + resabs
            } else {
                values.length >= 2.0 * a + resabs
            };
            (radius >= resabs && gap >= resabs && 2.0 * radius - gap >= resabs && length_ok)
                .then_some(())
                .map_or(Some(failure::HEM_TEARDROP_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Rope => {
            // gap ≥ ε, length ≥ ε, gap ≤ 2 × radius, T + radius < length, and the curl
            // must clear the sheet. The base test is not applied.
            let radius = values.radius;
            let gap = values.gap;
            let clear = (thickness + 2.0 * radius).powi(2)
                < (thickness + gap).powi(2) + (thickness + radius - values.length).powi(2);
            (gap >= resabs
                && values.length >= resabs
                && gap <= 2.0 * radius
                && thickness + radius < values.length
                && clear)
                .then_some(())
                .map_or(Some(failure::HEM_ROPE_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Double => {
            // With L = length − gap − 2T: L ≥ ε, gap ≥ ε and
            // setback ≤ L + gap/2 − ε.
            let l = values.length - values.gap - 2.0 * thickness;
            (l >= resabs && values.gap >= resabs && values.setback <= l + values.gap / 2.0 - resabs)
                .then_some(())
                .map_or(Some(failure::HEM_DOUBLE_VALUES_REJECTED), |()| None)
        }
        HemFeatureDefinitionTypes::Undefined => None,
    }
}

/// §8.5: the hem compute-time validity check. Returns the failure identifier for a
/// failing input — `FLANGE_PROFILE_REJECTED` when the base test fails,
/// otherwise the per-type `HEM_*_VALUES_REJECTED`
/// — or `None` when the input passes.
/// Passing these tests does not guarantee success: the flange geometry built
/// afterwards can still fail.
///
/// The base test applies to Open, Rolled, Teardrop and Double only; Rope skips it,
/// so a non-{3,4} bend position never fails a rope hem through `FLANGE_PROFILE_REJECTED`.
#[must_use]
pub fn hem_compute_check(
    kind: HemFeatureDefinitionTypes,
    values: &HemComputeValues,
    thickness: f64,
    bend_position: BendPositionTypes,
    resabs: f64,
) -> Option<&'static str> {
    let per_type = per_type_failure(kind, values, thickness, resabs);
    if matches!(
        kind,
        HemFeatureDefinitionTypes::Open
            | HemFeatureDefinitionTypes::Rolled
            | HemFeatureDefinitionTypes::Teardrop
            | HemFeatureDefinitionTypes::Double
    ) && base_test_fails(bend_position, thickness, resabs)
    {
        // The base-test failure overwrites the per-type failure with `FLANGE_PROFILE_REJECTED`.
        return Some(failure::FLANGE_PROFILE_REJECTED);
    }
    per_type
}

// ---------------------------------------------------------------------------
// §8.2 HemFeatureInput
// ---------------------------------------------------------------------------

/// [`HemFeatureInput`]: the `createHemFeatureInput` product (§8.1, §8.2).
///
/// Its type is Undefined until a `set*Hem` method is called (§8.1), and the input
/// has no hem type or value getters (§8.2, §21.5) — the stored definition is
/// observable only through the created feature. The four override accessors are
/// preview members (§5.6); all default off.
#[derive(Clone, Debug)]
pub struct HemFeatureInput {
    hem_type: HemFeatureDefinitionTypes,
    edge: Option<EdgeRef>,
    is_flipped: bool,
    bend_position: Option<BendPositionTypes>,
    parameters: Option<HemParameters>,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
    three_bend_corner_override: ThreeBendCornerOverride,
}

impl HemFeatureInput {
    /// An empty input: type Undefined, no edge, no parameters (§8.1).
    #[must_use]
    pub fn new() -> Self {
        let mut input = Self {
            hem_type: HemFeatureDefinitionTypes::Undefined,
            edge: None,
            is_flipped: false,
            bend_position: None,
            parameters: None,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
            two_bend_corner_override: TwoBendCornerOverride::input(),
            three_bend_corner_override: ThreeBendCornerOverride::input(),
        };
        input.sync_override_support();
        input
    }

    /// Points the overrides' `setOverride` refusals at the hem kind the input holds now
    /// (§5.6). Overrides that are already on stay on; `add` checks them.
    fn sync_override_support(&mut self) {
        let kind = self.hem_type;
        self.bend_radius_override
            .set_refusal(bend_radius_refusal(kind));
        self.bend_relief_override
            .set_refusal(bend_relief_refusal(kind));
        self.two_bend_corner_override
            .set_refusal(Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG));
        self.three_bend_corner_override
            .set_refusal(Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG));
    }

    /// `setFlatHem(edge, length, isFlipped, bendPositionType)` (§8.2): replaces the
    /// whole hem definition. Rejects a null edge, a null value and every bend
    /// position except StartEdge (3) and TangentToSide (4).
    pub fn set_flat_hem(
        &mut self,
        edge: Option<EdgeRef>,
        length: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Flat;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Flat { length });
            Ok(true)
        })
    }

    /// `setOpenHem(edge, length, gap, isFlipped, bendPositionType)` (§8.2): the null
    /// checks run edge, length, then gap.
    pub fn set_open_hem(
        &mut self,
        edge: Option<EdgeRef>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Open;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Open { gap, length });
            Ok(true)
        })
    }

    /// `setRolledHem(edge, radius, angle, isFlipped, bendPositionType)` (§8.2): the null
    /// checks run edge, radius, then angle.
    pub fn set_rolled_hem(
        &mut self,
        edge: Option<EdgeRef>,
        radius: Option<ValueInput>,
        angle: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            let angle = check_value(angle, INVALID_ANGLE_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Rolled;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Rolled { radius, angle });
            Ok(true)
        })
    }

    /// `setRopeHem(edge, length, gap, radius, isFlipped, bendPositionType)` (§8.2):
    /// radius last among the values.
    pub fn set_rope_hem(
        &mut self,
        edge: Option<EdgeRef>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        radius: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Rope;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Rope {
                radius,
                gap,
                length,
            });
            Ok(true)
        })
    }

    /// `setTeardropHem(edge, radius, length, gap, isFlipped, bendPositionType)`
    /// (§8.2): the null checks run edge, length, gap, then radius.
    pub fn set_teardrop_hem(
        &mut self,
        edge: Option<EdgeRef>,
        radius: Option<ValueInput>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Teardrop;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Teardrop {
                radius,
                length,
                gap,
            });
            Ok(true)
        })
    }

    /// `setDoubleHem(edge, gap, length, setback, isFlipped, bendPositionType)`
    /// (§8.2): gap before length.
    pub fn set_double_hem(
        &mut self,
        edge: Option<EdgeRef>,
        gap: Option<ValueInput>,
        length: Option<ValueInput>,
        setback: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let setback = check_value(setback, INVALID_LENGTH_MSG)?;
            check_bend_position(bend_position)?;
            self.hem_type = HemFeatureDefinitionTypes::Double;
            self.sync_override_support();
            self.edge = Some(edge);
            self.is_flipped = is_flipped;
            self.bend_position = Some(bend_position);
            self.parameters = Some(HemParameters::Double {
                gap,
                length,
                setback,
            });
            Ok(true)
        })
    }

    /// `bendRadiusOverride` (§8.2, preview): never null; default off.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override (see [`Self::bend_radius_override`]).
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }

    /// `bendReliefOverride` (§8.2, preview): default off.
    #[must_use]
    pub fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// The mutable bend-relief override (see [`Self::bend_relief_override`]).
    pub fn bend_relief_override_mut(&mut self) -> &mut BendReliefOverride {
        &mut self.bend_relief_override
    }

    /// `twoBendCornerOverride` (§8.2, §5.6): never null. Corner relief does not apply to
    /// hem geometry: its `setOverride` is refused (code 3) whatever the hem kind.
    #[must_use]
    pub fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
    }

    /// The mutable two-bend corner override (see [`Self::two_bend_corner_override`]).
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        &mut self.two_bend_corner_override
    }

    /// `threeBendCornerOverride` (§8.2, §5.6): never null; its `setOverride` is refused
    /// (code 3) whatever the hem kind.
    #[must_use]
    pub fn three_bend_corner_override(&self) -> &ThreeBendCornerOverride {
        &self.three_bend_corner_override
    }

    /// The mutable three-bend corner override (see [`Self::three_bend_corner_override`]).
    pub fn three_bend_corner_override_mut(&mut self) -> &mut ThreeBendCornerOverride {
        &mut self.three_bend_corner_override
    }

    /// The first override that is on although the hem kind does not support it (§5.6), in
    /// the order bend radius, bend relief, two-bend corner, three-bend corner. An override
    /// can be on there when it was turned on before the kind changed, or through
    /// `bendRadiusValue`, which turns the radius override on without the check.
    fn unsupported_active_override(&self) -> Option<&'static str> {
        let kind = self.hem_type;
        [
            (
                self.bend_radius_override.is_overridden(),
                bend_radius_refusal(kind),
            ),
            (
                self.bend_relief_override.is_overridden(),
                bend_relief_refusal(kind),
            ),
            (
                self.two_bend_corner_override.is_overridden(),
                Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG),
            ),
            (
                self.three_bend_corner_override.is_overridden(),
                Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG),
            ),
        ]
        .into_iter()
        .find_map(|(on, refusal)| refusal.filter(|_| on))
    }
}

impl Default for HemFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// §8.4 HemFeatureDefinition
// ---------------------------------------------------------------------------

/// The stored definition of a created hem (§8.4).
#[derive(Clone, Debug)]
struct DefinitionData {
    hem_type: HemFeatureDefinitionTypes,
    edge: EdgeRef,
    is_flipped: bool,
    bend_position: BendPositionTypes,
    parameters: HemParameters,
}

/// The one record a created hem's handles share.
#[derive(Debug)]
struct HemRecord {
    id: HemId,
    name: String,
    definition: DefinitionData,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    timeline: TimelineObject,
    /// The parameters that hold the hem's values and its override values.
    numbers: Numbers,
}

/// The listing places of the hem values: gap, length, setback, radius, angle, whatever the
/// order the kind creates them in; the overrides follow.
const GAP_RANK: u32 = 0;
const LENGTH_RANK: u32 = 1;
const SETBACK_RANK: u32 = 2;
const RADIUS_RANK: u32 = 3;
const ANGLE_RANK: u32 = 4;
const OVERRIDE_RANK: u32 = 5;

/// One hem value a parameter holds.
fn hem_slot<'a>(role: &'static str, rank: u32, value: &'a mut ValueInput) -> Slot<'a> {
    let (quantity, display) = if role == "HemAngle" {
        (Quantity::Angle, Display::Radians)
    } else {
        (Quantity::Length, Display::Millimetres)
    };
    Slot {
        role,
        ordinal: 0,
        quantity,
        display,
        rank: Some(rank),
        value,
    }
}

/// The hem values parameters hold, in the order the hem's kind creates them.
fn value_slots(parameters: &mut HemParameters) -> Vec<Slot<'_>> {
    match parameters {
        HemParameters::Flat { length } => vec![hem_slot("HemLength", LENGTH_RANK, length)],
        HemParameters::Open { gap, length } => vec![
            hem_slot("HemGap", GAP_RANK, gap),
            hem_slot("HemLength", LENGTH_RANK, length),
        ],
        HemParameters::Double {
            gap,
            length,
            setback,
        } => vec![
            hem_slot("HemGap", GAP_RANK, gap),
            hem_slot("HemLength", LENGTH_RANK, length),
            hem_slot("HemSetback", SETBACK_RANK, setback),
        ],
        HemParameters::Rolled { radius, angle } => vec![
            hem_slot("HemAngle", ANGLE_RANK, angle),
            hem_slot("HemRadius", RADIUS_RANK, radius),
        ],
        HemParameters::Rope {
            radius,
            gap,
            length,
        } => vec![
            hem_slot("HemGap", GAP_RANK, gap),
            hem_slot("HemRadius", RADIUS_RANK, radius),
            hem_slot("HemLength", LENGTH_RANK, length),
        ],
        HemParameters::Teardrop {
            radius,
            length,
            gap,
        } => vec![
            hem_slot("HemLength", LENGTH_RANK, length),
            hem_slot("HemGap", GAP_RANK, gap),
            hem_slot("HemRadius", RADIUS_RANK, radius),
        ],
    }
}

impl HemRecord {
    /// Brings the hem's parameters in line with its values: the hem values in the order
    /// its kind creates them, then the active overrides.
    fn reconcile(&mut self) {
        let mut slots = value_slots(&mut self.definition.parameters);
        let mut rank = OVERRIDE_RANK;
        slots.extend(self.bend_radius_override.slots(&mut rank));
        slots.extend(self.bend_relief_override.slots(&mut rank));
        let timeline = self.timeline.timeline();
        self.numbers
            .reconcile(&timeline, self.timeline.entry(), slots);
    }
}

/// The collection state the feature handles see: the records and the rule the compute
/// checks run against.
#[derive(Debug, Default)]
struct HemShared {
    records: Vec<Rc<RefCell<HemRecord>>>,
    active_rule: RuleBinding,
}

impl HemShared {
    /// The sheet thickness the compute checks use: the active rule's, or the fail-safe
    /// rule's when none is set (§4.4).
    fn thickness(&self) -> Result<f64, SheetMetalError> {
        self.active_rule
            .rule()
            .cloned()
            .unwrap_or_else(SheetMetalRule::fail_safe)
            .thickness()
            .value()
    }
}

/// The value of one hem parameter in its unit context, or `message` (code 3) when it does
/// not evaluate to a finite value.
fn resolved(
    scope: &Scope,
    value: &ValueInput,
    units: &str,
    message: &'static str,
) -> Result<f64, SheetMetalError> {
    scope
        .evaluate(value, units)
        .ok_or(SheetMetalError::BadApi(message))
}

/// The resolved compute values of a hem definition (§8.5): lengths in cm, the angle in
/// radians (a string with a bare number reads degrees). A value that does not evaluate
/// fails with its missing-value message (code 3).
fn compute_values(
    parameters: &HemParameters,
    scope: &Scope,
) -> Result<HemComputeValues, SheetMetalError> {
    let length = |v: &ValueInput| resolved(scope, v, value::LENGTH, INVALID_LENGTH_MSG);
    let gap = |v: &ValueInput| resolved(scope, v, value::LENGTH, INVALID_GAP_MSG);
    let radius = |v: &ValueInput| resolved(scope, v, value::LENGTH, INVALID_RADIUS_MSG);
    let mut values = HemComputeValues {
        length: 0.0,
        gap: 0.0,
        radius: 0.0,
        angle: 0.0,
        setback: 0.0,
    };
    match parameters {
        HemParameters::Flat { length: l } => values.length = length(l)?,
        HemParameters::Open { gap: g, length: l } => {
            values.gap = gap(g)?;
            values.length = length(l)?;
        }
        HemParameters::Rolled {
            radius: r,
            angle: a,
        } => {
            values.radius = radius(r)?;
            values.angle = resolved(scope, a, value::ANGLE, INVALID_ANGLE_MSG)?;
        }
        HemParameters::Teardrop {
            radius: r,
            length: l,
            gap: g,
        } => {
            values.radius = radius(r)?;
            values.length = length(l)?;
            values.gap = gap(g)?;
        }
        HemParameters::Rope {
            radius: r,
            gap: g,
            length: l,
        } => {
            values.radius = radius(r)?;
            values.gap = gap(g)?;
            values.length = length(l)?;
        }
        HemParameters::Double {
            gap: g,
            length: l,
            setback: s,
        } => {
            values.gap = gap(g)?;
            values.length = length(l)?;
            values.setback = resolved(scope, s, value::LENGTH, INVALID_LENGTH_MSG)?;
        }
    }
    Ok(values)
}

/// The refusal of a bend-radius override on a hem kind (§5.6): Rolled, Rope and Teardrop
/// define their curl with their own radius. An Undefined kind is not refused.
const fn bend_radius_refusal(kind: HemFeatureDefinitionTypes) -> Option<&'static str> {
    match kind {
        HemFeatureDefinitionTypes::Rolled
        | HemFeatureDefinitionTypes::Rope
        | HemFeatureDefinitionTypes::Teardrop => Some(BEND_RADIUS_OVERRIDE_NOT_SUPPORTED_MSG),
        _ => None,
    }
}

/// The refusal of a bend-relief override on a hem kind (§5.6): only open and double hems
/// (and an input whose kind is not chosen yet) take it.
const fn bend_relief_refusal(kind: HemFeatureDefinitionTypes) -> Option<&'static str> {
    match kind {
        HemFeatureDefinitionTypes::Flat
        | HemFeatureDefinitionTypes::Rolled
        | HemFeatureDefinitionTypes::Rope
        | HemFeatureDefinitionTypes::Teardrop => Some(BEND_RELIEF_OVERRIDE_NOT_SUPPORTED_MSG),
        _ => None,
    }
}

/// The compute-time checks of a hem definition (§8.5): a value that does not evaluate,
/// then the per-kind value test against the sheet thickness. The first failure is
/// returned with code 3. Override support is not checked here: an override a redefine
/// carried onto a kind that does not take it stays stored and the hem still computes.
fn check_definition(
    definition: &DefinitionData,
    thickness: f64,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    let values = compute_values(&definition.parameters, scope)?;
    match hem_compute_check(
        definition.hem_type,
        &values,
        thickness,
        definition.bend_position,
        kernel::resabs(),
    ) {
        Some(failure) => Err(SheetMetalError::BadApi(failure)),
        None => Ok(()),
    }
}

/// [`HemDefinition`]: the hem definition of a created feature (§8.4), a handle onto the
/// feature's record — every handle of the same feature reads and edits the same state.
///
/// The base members are `hemEdge` (get/set), `isFlipped` (get/set, exists on every
/// type) and `bendPositionType` (get/set). The definition's bend-position setter
/// never rejects a value: it stores TangentToSide (4) when given 4 and StartEdge (3)
/// for any other value (§8.5); the getter returns the stored (normalized) value.
/// The setters edit an existing feature, so they need the timeline marker immediately
/// before the feature (§1.10); otherwise they fail with code 3 and change nothing. A
/// null edge given to the hemEdge setter fails with code 2 before that check.
///
/// The per-type members are the typed getters below; each fails with code 3 and the
/// other-type message when the feature is of another kind.
#[derive(Clone, Debug)]
pub struct HemDefinition {
    record: Rc<RefCell<HemRecord>>,
    timeline: TimelineObject,
}

impl HemDefinition {
    fn data(&self) -> std::cell::Ref<'_, DefinitionData> {
        std::cell::Ref::map(self.record.borrow(), |record| &record.definition)
    }

    /// The definition kind. A feature created through [`HemFeatures::add`] always
    /// has one of the six kinds.
    #[must_use]
    pub fn hem_type(&self) -> HemFeatureDefinitionTypes {
        self.data().hem_type
    }

    /// `hemEdge` (§8.4): get.
    #[must_use]
    pub fn hem_edge(&self) -> EdgeRef {
        self.data().edge
    }

    /// `hemEdge(value)` (§8.4): set — a null edge fails with code 2, then the feature
    /// must be rolled back to (code 3). The edge is written straight into the feature:
    /// nothing is checked and no update runs until the feature computes again.
    ///
    /// # Errors
    /// Code 2 for a null edge; code 3 when the feature is not rolled back to.
    pub fn set_hem_edge(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::InternalValidation(INVALID_EDGE_MSG))?;
            self.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            self.record.borrow_mut().definition.edge = edge;
            Ok(true)
        })
    }

    /// `isFlipped` (§8.4): get. The header describes it only for open hems, but it
    /// exists on every type.
    #[must_use]
    pub fn is_flipped(&self) -> bool {
        self.data().is_flipped
    }

    /// `isFlipped(value)` (§8.4): set — needs the roll-back (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) when the feature is not rolled back to.
    pub fn set_is_flipped(&self, is_flipped: bool) -> Result<bool, SheetMetalError> {
        api(|| {
            self.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            self.record.borrow_mut().definition.is_flipped = is_flipped;
            Ok(true)
        })
    }

    /// `bendPositionType` (§8.4, §8.5): get — 4 when the stored value is 4, 3
    /// otherwise; the stored value is always normalized.
    #[must_use]
    pub fn bend_position_type(&self) -> BendPositionTypes {
        self.data().bend_position
    }

    /// `bendPositionType(value)` (§8.4, §8.5): set — stores TangentToSide (4) when
    /// given 4 and StartEdge (3) for **any other value**; unlike the input setters, it
    /// never rejects the value. It needs the roll-back (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) when the feature is not rolled back to.
    pub fn set_bend_position_type(
        &self,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            self.record.borrow_mut().definition.bend_position =
                if bend_position == BendPositionTypes::TangentToSide {
                    BendPositionTypes::TangentToSide
                } else {
                    BendPositionTypes::StartEdge
                };
            Ok(true)
        })
    }

    /// One per-type member, the parameter that holds it: `pick` reads it from the values
    /// of its own kind; another kind fails with the type-guard `message`.
    fn member(
        &self,
        pick: impl FnOnce(&HemParameters) -> Option<&ValueInput>,
        message: &'static str,
    ) -> Result<SheetMetalParameter, SheetMetalError> {
        api(|| {
            let value = pick(&self.data().parameters)
                .cloned()
                .ok_or(SheetMetalError::BadApi(message))?;
            let number = match &value {
                ValueInput::Expression(name) => parameter_number(name),
                ValueInput::Real(_) => None,
            }
            .ok_or(SheetMetalError::InternalValidation(UNHELD_VALUE_MSG))?;
            Ok(SheetMetalParameter::new(self.timeline.timeline(), number))
        })
    }

    /// FlatHemFeatureDefinition.`length`: fails with the type-guard message when the
    /// feature is not a flat hem.
    pub fn flat_length(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Flat { length } => Some(length),
                _ => None,
            },
            NOT_A_FLAT_MSG,
        )
    }

    /// OpenHemFeatureDefinition.`gap`.
    pub fn open_gap(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Open { gap, .. } => Some(gap),
                _ => None,
            },
            NOT_A_OPEN_MSG,
        )
    }

    /// OpenHemFeatureDefinition.`length`.
    pub fn open_length(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Open { length, .. } => Some(length),
                _ => None,
            },
            NOT_A_OPEN_MSG,
        )
    }

    /// RolledHemFeatureDefinition.`radius`.
    pub fn rolled_radius(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Rolled { radius, .. } => Some(radius),
                _ => None,
            },
            NOT_A_ROLLED_MSG,
        )
    }

    /// RolledHemFeatureDefinition.`angle`.
    pub fn rolled_angle(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Rolled { angle, .. } => Some(angle),
                _ => None,
            },
            NOT_A_ROLLED_MSG,
        )
    }

    /// TeardropHemFeatureDefinition.`radius`.
    pub fn teardrop_radius(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Teardrop { radius, .. } => Some(radius),
                _ => None,
            },
            NOT_A_TEARDROP_MSG,
        )
    }

    /// TeardropHemFeatureDefinition.`length`.
    pub fn teardrop_length(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Teardrop { length, .. } => Some(length),
                _ => None,
            },
            NOT_A_TEARDROP_MSG,
        )
    }

    /// TeardropHemFeatureDefinition.`gap`.
    pub fn teardrop_gap(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Teardrop { gap, .. } => Some(gap),
                _ => None,
            },
            NOT_A_TEARDROP_MSG,
        )
    }

    /// RopeHemFeatureDefinition.`radius`.
    pub fn rope_radius(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Rope { radius, .. } => Some(radius),
                _ => None,
            },
            NOT_A_ROPE_MSG,
        )
    }

    /// RopeHemFeatureDefinition.`gap`.
    pub fn rope_gap(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Rope { gap, .. } => Some(gap),
                _ => None,
            },
            NOT_A_ROPE_MSG,
        )
    }

    /// RopeHemFeatureDefinition.`length`.
    pub fn rope_length(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Rope { length, .. } => Some(length),
                _ => None,
            },
            NOT_A_ROPE_MSG,
        )
    }

    /// DoubleHemFeatureDefinition.`gap`.
    pub fn double_gap(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Double { gap, .. } => Some(gap),
                _ => None,
            },
            NOT_A_DOUBLE_MSG,
        )
    }

    /// DoubleHemFeatureDefinition.`length`.
    pub fn double_length(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Double { length, .. } => Some(length),
                _ => None,
            },
            NOT_A_DOUBLE_MSG,
        )
    }

    /// DoubleHemFeatureDefinition.`setback`.
    pub fn double_setback(&self) -> Result<SheetMetalParameter, SheetMetalError> {
        self.member(
            |p| match p {
                HemParameters::Double { setback, .. } => Some(setback),
                _ => None,
            },
            NOT_A_DOUBLE_MSG,
        )
    }
}

// ---------------------------------------------------------------------------
// §8.3 HemFeature
// ---------------------------------------------------------------------------

/// [`HemFeature`]: the created hem feature (§8.3), a handle onto the one record the
/// collection keeps — `add`, `item`, `itemByName` and every clone see the same state.
///
/// Editing an existing feature needs the timeline rolled back to it (§1.10): the redefine
/// members, the definition setters and the override edits need
/// the marker immediately before the feature ([`HemFeature::timeline_object`] →
/// `roll_to(true)`); otherwise they fail with code 3 and change nothing. A redefine is
/// checked for their arguments only; the values are checked when the feature computes.
#[derive(Clone, Debug)]
pub struct HemFeature {
    record: Rc<RefCell<HemRecord>>,
    timeline: TimelineObject,
}

impl HemFeature {
    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> HemId {
        self.record.borrow().id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.timeline.clone()
    }

    /// `definitionType` (§8.3): get.
    #[must_use]
    pub fn definition_type(&self) -> HemFeatureDefinitionTypes {
        self.record.borrow().definition.hem_type
    }

    /// `definition` (§8.3): get — a handle onto this feature's definition; cast it to
    /// the matching kind through the typed getters of [`HemDefinition`].
    #[must_use]
    pub fn definition(&self) -> HemDefinition {
        HemDefinition {
            record: Rc::clone(&self.record),
            timeline: self.timeline.clone(),
        }
    }

    /// The shared redefine path (§8.3): the argument checks of the input setters (already
    /// run by the caller into `parameters`) and the bend-position check, then the update
    /// itself, which fails while the feature is not rolled back to. The values are not
    /// range-checked here: a bad value is written and shows up as the feature's compute
    /// failure.
    fn redefine(
        &self,
        parameters: Result<HemParameters, SheetMetalError>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let mut parameters = parameters?;
            check_bend_position(bend_position)?;
            normalize(value_slots(&mut parameters));
            if !self.timeline.can_be_edited() {
                return Err(SheetMetalError::BadApi(HEM_UPDATE_FAILED_MSG));
            }
            let candidate = {
                let record = self.record.borrow();
                DefinitionData {
                    hem_type: parameters.kind(),
                    edge: record.definition.edge,
                    is_flipped,
                    bend_position,
                    parameters,
                }
            };
            let mut record = self.record.borrow_mut();
            record.definition = candidate;
            record.reconcile();
            Ok(true)
        })
    }

    /// `redefineAsFlatHem(length, isFlipped, bendPositionType)` (§8.3): takes the
    /// same values as the input method **without the edge** (the current `hemEdge`
    /// is kept), in the same order and with the same types. The redefine members
    /// run the same argument checks (§1.10). A failed call changes nothing; values that
    /// pass the argument checks are written even when they will not compute.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) for a null value, a refused bend position or
    /// a feature that is not rolled back to.
    pub fn redefine_as_flat_hem(
        &self,
        length: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            Ok(HemParameters::Flat {
                length: check_value(length, INVALID_LENGTH_MSG)?,
            })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `redefineAsOpenHem(length, gap, isFlipped, bendPositionType)` (§8.3).
    ///
    /// # Errors
    /// As [`Self::redefine_as_flat_hem`].
    pub fn redefine_as_open_hem(
        &self,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            Ok(HemParameters::Open { gap, length })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `redefineAsRolledHem(radius, angle, isFlipped, bendPositionType)` (§8.3).
    ///
    /// # Errors
    /// As [`Self::redefine_as_flat_hem`].
    pub fn redefine_as_rolled_hem(
        &self,
        radius: Option<ValueInput>,
        angle: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            let angle = check_value(angle, INVALID_ANGLE_MSG)?;
            Ok(HemParameters::Rolled { radius, angle })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `redefineAsRopeHem(length, gap, radius, isFlipped, bendPositionType)` (§8.3).
    ///
    /// # Errors
    /// As [`Self::redefine_as_flat_hem`].
    pub fn redefine_as_rope_hem(
        &self,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        radius: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            Ok(HemParameters::Rope {
                radius,
                gap,
                length,
            })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `redefineAsTeardropHem(radius, length, gap, isFlipped, bendPositionType)`
    /// (§8.3): radius before length.
    ///
    /// # Errors
    /// As [`Self::redefine_as_flat_hem`].
    pub fn redefine_as_teardrop_hem(
        &self,
        radius: Option<ValueInput>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            let radius = check_value(radius, INVALID_RADIUS_MSG)?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            Ok(HemParameters::Teardrop {
                radius,
                length,
                gap,
            })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `redefineAsDoubleHem(gap, length, setback, isFlipped, bendPositionType)`
    /// (§8.3): gap before length.
    ///
    /// # Errors
    /// As [`Self::redefine_as_flat_hem`].
    pub fn redefine_as_double_hem(
        &self,
        gap: Option<ValueInput>,
        length: Option<ValueInput>,
        setback: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let parameters = (|| {
            let gap = check_value(gap, INVALID_GAP_MSG)?;
            let length = check_value(length, INVALID_LENGTH_MSG)?;
            let setback = check_value(setback, INVALID_LENGTH_MSG)?;
            Ok(HemParameters::Double {
                gap,
                length,
                setback,
            })
        })();
        self.redefine(parameters, is_flipped, bend_position)
    }

    /// `bendRadiusOverride` (§8.3, preview): the feature's override, a live view whose
    /// changes edit the feature (they need the roll-back). Never null; on a Rolled, Rope
    /// or Teardrop hem its `setOverride` is refused (code 3) before the roll-back is
    /// looked at (§5.6).
    #[must_use]
    pub fn bend_radius_override(&self) -> BendRadiusOverride {
        let (read, write, kind) = (self.clone(), self.clone(), self.clone());
        BendRadiusOverride::hosted(OverrideHost::new(
            self.timeline.timeline(),
            move || read.record.borrow().bend_radius_override.clone(),
            move |change| write.edit_record(|record| change(&mut record.bend_radius_override)),
        ))
        .with_support(move || {
            bend_radius_refusal(kind.record.borrow().definition.hem_type)
                .map_or(Ok(()), |refusal| Err(SheetMetalError::BadApi(refusal)))
        })
    }

    /// An override change: needs the roll-back (§1.10).
    fn edit_record(&self, change: impl FnOnce(&mut HemRecord)) -> Result<(), SheetMetalError> {
        self.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
        let mut record = self.record.borrow_mut();
        change(&mut record);
        record.reconcile();
        Ok(())
    }

    /// `bendReliefOverride` (§8.3, preview): the feature's override, a live view whose
    /// changes edit the feature (they need the roll-back). Never null; on a hem other
    /// than an open or double one its `setOverride` is refused (code 3) before the
    /// roll-back is looked at (§5.6).
    #[must_use]
    pub fn bend_relief_override(&self) -> BendReliefOverride {
        let (read, write, kind) = (self.clone(), self.clone(), self.clone());
        BendReliefOverride::hosted(OverrideHost::new(
            self.timeline.timeline(),
            move || read.record.borrow().bend_relief_override.clone(),
            move |change| write.edit_record(|record| change(&mut record.bend_relief_override)),
        ))
        .with_support(move || {
            bend_relief_refusal(kind.record.borrow().definition.hem_type)
                .map_or(Ok(()), |refusal| Err(SheetMetalError::BadApi(refusal)))
        })
    }

    /// `twoBendCornerOverride` (§8.3, §5.6): never null and never on. Corner relief does
    /// not apply to hem geometry: its `setOverride` is refused (code 3).
    #[must_use]
    pub fn two_bend_corner_override(&self) -> TwoBendCornerOverride {
        let mut override_ = TwoBendCornerOverride::feature();
        override_.set_refusal(Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG));
        override_
    }

    /// `threeBendCornerOverride` (§8.3, §5.6): never null and never on; its
    /// `setOverride` is refused (code 3).
    #[must_use]
    pub fn three_bend_corner_override(&self) -> ThreeBendCornerOverride {
        let mut override_ = ThreeBendCornerOverride::feature();
        override_.set_refusal(Some(CORNER_OVERRIDE_NOT_SUPPORTED_MSG));
        override_
    }
}

// ---------------------------------------------------------------------------
// The hem's geometric step
// ---------------------------------------------------------------------------

/// The hem edge does not lie on a sheet-metal body of the design (code 3 at compute).
const HEM_EDGE_BODY_MISSING_MSG: &str = "the hem edge does not lie on a sheet-metal body";

/// The geometric step of a hem: the feature's current definition (the one it was added
/// with until the record exists), checked like `add` and then built on its edge.
struct HemStep {
    record: OnceCell<Weak<RefCell<HemRecord>>>,
    initial: DefinitionData,
    shared: Weak<RefCell<HemShared>>,
}

impl ComputeStep for HemStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let definition = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().definition.clone(),
            None => self.initial.clone(),
        };
        let rule = self
            .shared
            .upgrade()
            .map_or_else(SheetMetalRule::fail_safe, |shared| {
                shared.borrow().active_rule.effective()
            });
        let thickness = rule.thickness().value()?;
        let scope = parameters.scope(Some(thickness));
        check_definition(&definition, thickness, &scope)?;
        let values = compute_values(&definition.parameters, &scope)?;
        let mut body = bodies
            .take_copy(definition.edge.body())
            .ok_or(SheetMetalError::Compute(HEM_EDGE_BODY_MISSING_MSG))?;
        geometry::hem(
            &mut body,
            definition.edge,
            &geometry::HemGeometry {
                kind: definition.hem_type,
                length: values.length,
                gap: if definition.hem_type == HemFeatureDefinitionTypes::Flat {
                    FLAT_HEM_GAP_CM
                } else {
                    values.gap
                },
                radius: values.radius,
                angle: values.angle,
                setback: values.setback,
                flipped: definition.is_flipped,
                position: definition.bend_position,
                k_factor: rule.k_factor(),
            },
        )?;
        bodies.replace(body)
    }
}

// ---------------------------------------------------------------------------
// §8.1 HemFeatures
// ---------------------------------------------------------------------------

/// §8.1 HemFeatures: the hem collection with the `createHemFeatureInput` factory and
/// `add`.
///
/// The collection lists features in creation order; `itemByName` is an exact match
/// (§6.1 pattern). Hems take their number from the design's flange counter, which
/// flanges and lofted flanges share (`Hem{n}`). `item`
/// also fails when the timeline entry at an index is not a hem
/// (code 3), and `itemByName` fails
/// when the named timeline entry is not a hem — the collection's timeline holds only
/// its own features, so those failures have no counterpart here.
///
/// `add` runs the compute checks (§8.5) against the rule set with
/// [`HemFeatures::set_active_rule`], or the fail-safe rule when none is set (§4.4).
#[derive(Debug, Default)]
pub struct HemFeatures {
    shared: Rc<RefCell<HemShared>>,
    timeline: Timeline,
}

impl HemFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline` (shared with the other
    /// collections of the design).
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            shared: Rc::default(),
            timeline: timeline.clone(),
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// Sets the rule the compute checks use (the component's active rule); `None` falls
    /// back to the fail-safe rule (§4.4).
    ///
    /// While set, the rule is used by the component: its `isUsed` reads true and its
    /// `deleteMe` is refused (§4.2).
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    fn handle(&self, record: &Rc<RefCell<HemRecord>>, timeline: TimelineObject) -> HemFeature {
        HemFeature {
            record: Rc::clone(record),
            timeline,
        }
    }

    /// `count` (§8.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    /// `item` (§8.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<HemFeature> {
        let shared = self.shared.borrow();
        let record = shared.records.get(index)?;
        let timeline = record.borrow().timeline.clone();
        Some(self.handle(record, timeline))
    }

    /// `itemByName` (§8.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<HemFeature> {
        let index = self
            .shared
            .borrow()
            .records
            .iter()
            .position(|record| record.borrow().name == name)?;
        self.item(index)
    }

    /// `createHemFeatureInput()` (§8.1): an empty input — its type is Undefined
    /// until a `set*Hem` method is called.
    #[must_use]
    pub fn create_hem_feature_input(&self) -> HemFeatureInput {
        HemFeatureInput::new()
    }

    /// `add(input)` (§8.1): null on failure, including an input whose type is still
    /// Undefined (§8.1, expected). The rejections, in order: the Undefined type, a
    /// missing edge, the bend-position re-check (`UNSUPPORTED_BEND_LOCATION_MSG` —
    /// unreachable through the setters, which restrict to StartEdge/TangentToSide), then the compute checks (§5.6, §8.5): an
    /// active bend-radius override on Rolled/Rope/Teardrop, a value that does not
    /// evaluate, and the per-kind value test against the rule's thickness (its failure
    /// identifier is the message, code 3). The created feature keeps feature-side
    /// overrides (`isTemporary` false, §1.6) and goes into the timeline at the marker.
    pub fn add(&mut self, input: HemFeatureInput) -> Result<HemFeature, SheetMetalError> {
        api(|| {
            if let Some(refusal) = input.unsupported_active_override() {
                return Err(SheetMetalError::BadApi(refusal));
            }
            let edge = input
                .edge
                .ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
            if input.hem_type == HemFeatureDefinitionTypes::Undefined {
                return Err(SheetMetalError::BadApi(UNSUPPORTED_DEFINITION_MSG));
            }
            let bend_position = match input.bend_position {
                Some(
                    position @ (BendPositionTypes::StartEdge | BendPositionTypes::TangentToSide),
                ) => position,
                _ => return Err(SheetMetalError::BadApi(UNSUPPORTED_BEND_LOCATION_MSG)),
            };
            let mut parameters = input
                .parameters
                .clone()
                .ok_or(SheetMetalError::BadApi(UNSUPPORTED_DEFINITION_MSG))?;
            // The hem computes with the values its parameters will hold.
            normalize(value_slots(&mut parameters));
            let definition = DefinitionData {
                hem_type: input.hem_type,
                edge,
                is_flipped: input.is_flipped,
                bend_position,
                parameters,
            };
            let thickness = self.shared.borrow().thickness()?;
            check_definition(
                &definition,
                thickness,
                &self.timeline.scope(Some(thickness)),
            )?;
            let bend_radius_override = input.bend_radius_override.materialized();
            let step = Rc::new(HemStep {
                record: OnceCell::new(),
                initial: definition.clone(),
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let name = format!("Hem{}", self.timeline.take_name_number(NameClass::Flange));
            let record = Rc::new(RefCell::new(HemRecord {
                id: HemId::new(shared.records.len() as u32),
                name,
                definition,
                bend_radius_override,
                bend_relief_override: input.bend_relief_override.materialized(),
                timeline: timeline.clone(),
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the hem's values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(self.handle(&record, timeline))
        })
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§8.1/§8.2 defaults and rejections, §8.4 definition
// semantics, §8.3 redefine, §8.5 compute validation)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{
        BendReliefShapes, ThreeBendReliefShapes, TwoBendCornerOverridePlacements,
        TwoBendReliefShapes,
    };
    use crate::testing::held;
    use cw_features::FeatureErrorCode;

    thread_local! {
        /// The measured plate each test hems (one per test thread).
        static PLATE: Timeline = crate::testing::plate();
    }

    /// The plate's far bottom edge.
    fn edge() -> EdgeRef {
        PLATE.with(crate::testing::far_bottom_edge)
    }

    /// The plate's near bottom edge (y = 0), for a second hem.
    fn near_edge() -> EdgeRef {
        PLATE.with(|t| crate::testing::edge(t, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]))
    }

    /// A flat hem input on `edge`.
    fn flat_input_on(edge: EdgeRef) -> HemFeatureInput {
        let mut input = HemFeatureInput::new();
        assert!(
            input
                .set_flat_hem(
                    Some(edge),
                    Some(real(2.0)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        input
    }

    /// A hem collection on the plate's timeline.
    fn plate_features() -> HemFeatures {
        PLATE.with(HemFeatures::with_timeline)
    }

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    #[test]
    fn add_reports_the_first_value_that_does_not_evaluate_in_kind_order() {
        // Teardrop reads radius, length, gap; rope reads radius, gap, length.
        let bad = || Some(ValueInput::Expression("unknown_name".to_owned()));
        let mut features = plate_features();
        let mut teardrop = HemFeatureInput::new();
        teardrop
            .set_teardrop_hem(
                Some(edge()),
                Some(real(0.5)),
                bad(),
                bad(),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        assert_eq!(
            features.add(teardrop).unwrap_err().message(),
            INVALID_LENGTH_MSG
        );
        let mut rope = HemFeatureInput::new();
        rope.set_rope_hem(
            Some(edge()),
            bad(),
            bad(),
            Some(real(0.5)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap();
        assert_eq!(features.add(rope).unwrap_err().message(), INVALID_GAP_MSG);
        assert_eq!(features.count(), 0);
    }

    fn flat_input() -> HemFeatureInput {
        let mut input = HemFeatureInput::new();
        assert!(
            input
                .set_flat_hem(
                    Some(edge()),
                    Some(real(2.0)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        input
    }

    #[test]
    fn undefined_type_fails_add() {
        // §8.1: an input whose type was never chosen has no edge, so add refuses it with
        // the null-edge message (code 3).
        let mut features = plate_features();
        let err = features
            .add(features.create_hem_feature_input())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_EDGE_MSG);
    }

    #[test]
    fn setters_replace_the_whole_definition() {
        // §8.2: calling one set*Hem replaces the whole definition. The input has no
        // getters, so the observation is through the created feature.
        let hem_edge = edge();
        let mut input = HemFeatureInput::new();
        assert!(
            input
                .set_flat_hem(
                    Some(edge()),
                    Some(real(2.0)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        // Replace the flat definition with a rolled one.
        assert!(
            input
                .set_rolled_hem(
                    Some(hem_edge),
                    Some(real(0.5)),
                    Some(real(1.0)),
                    true,
                    BendPositionTypes::TangentToSide
                )
                .unwrap()
        );
        let mut features = plate_features();
        let feature = features.add(input).unwrap();
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Rolled);
        assert_eq!(feature.definition().hem_edge(), hem_edge);
        assert!(feature.definition().is_flipped());
        assert_eq!(
            feature.definition().bend_position_type(),
            BendPositionTypes::TangentToSide
        );
        assert_eq!(
            held(Some(feature.definition().rolled_radius().unwrap())),
            Some(real(0.5))
        );
        assert_eq!(
            held(Some(feature.definition().rolled_angle().unwrap())),
            Some(real(1.0))
        );
    }

    #[test]
    fn every_setter_refuses_non_3_4_bend_positions() {
        // §1.10: Legacy, Outside and Inside are refused for hems even though the
        // enum allows them; StartEdge (3) and TangentToSide (4) are accepted.
        for bad in [
            BendPositionTypes::Legacy,
            BendPositionTypes::Outside,
            BendPositionTypes::Inside,
        ] {
            let mut input = HemFeatureInput::new();
            let err = input
                .set_flat_hem(Some(edge()), Some(real(2.0)), false, bad)
                .unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), INVALID_BEND_POSITION_MSG);

            let mut input = HemFeatureInput::new();
            let err = input
                .set_double_hem(
                    Some(edge()),
                    Some(real(0.2)),
                    Some(real(3.0)),
                    Some(real(0.5)),
                    false,
                    bad,
                )
                .unwrap_err();
            assert_eq!(err.message(), INVALID_BEND_POSITION_MSG);
        }
        let mut input = HemFeatureInput::new();
        assert!(
            input
                .set_flat_hem(
                    Some(edge()),
                    Some(real(2.0)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        assert!(
            input
                .set_open_hem(
                    Some(edge()),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    false,
                    BendPositionTypes::TangentToSide
                )
                .unwrap()
        );
    }

    #[test]
    fn null_values_are_rejected_with_their_literals() {
        // §1.10: each set*Hem rejects null value arguments, each with its own message;
        // a null double-hem setback reports the length message.
        let mut input = HemFeatureInput::new();
        let err = input
            .set_flat_hem(Some(edge()), None, false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_LENGTH_MSG);

        let err = input
            .set_open_hem(
                Some(edge()),
                Some(real(2.0)),
                None,
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_GAP_MSG);

        let err = input
            .set_rolled_hem(
                Some(edge()),
                None,
                Some(real(1.0)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_RADIUS_MSG);

        let err = input
            .set_rolled_hem(
                Some(edge()),
                Some(real(0.5)),
                None,
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_ANGLE_MSG);

        let err = input
            .set_double_hem(
                Some(edge()),
                Some(real(0.2)),
                Some(real(3.0)),
                None,
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_LENGTH_MSG);

        // A null edge is rejected too ([`INVALID_EDGE_MSG`]; unrepresentable through the
        // typed setter path is modeled with Option, so it is reachable here).
        let err = input
            .set_flat_hem(None, Some(real(2.0)), false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_EDGE_MSG);
    }

    #[test]
    fn definition_typed_getters_guard_by_type() {
        // §8.4: the per-type members fail with the type-guard message on another type.
        let mut features = plate_features();
        let feature = features.add(flat_input()).unwrap();
        {
            let definition = feature.definition();
            assert_eq!(
                held(Some(definition.flat_length().unwrap())),
                Some(real(2.0))
            );
            assert_eq!(definition.open_gap().unwrap_err().message(), NOT_A_OPEN_MSG);
            assert_eq!(
                definition.rolled_radius().unwrap_err().message(),
                NOT_A_ROLLED_MSG
            );
            assert_eq!(
                definition.teardrop_length().unwrap_err().message(),
                NOT_A_TEARDROP_MSG
            );
            assert_eq!(definition.rope_gap().unwrap_err().message(), NOT_A_ROPE_MSG);
            assert_eq!(
                definition.double_setback().unwrap_err().message(),
                NOT_A_DOUBLE_MSG
            );
        }

        // Redefine to a double hem (rolled back to the feature): the double members read,
        // the flat one throws.
        assert!(feature.timeline_object().roll_to(true));
        assert!(
            feature
                .redefine_as_double_hem(
                    Some(real(0.2)),
                    Some(real(3.0)),
                    Some(real(0.5)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Double);
        let definition = feature.definition();
        assert_eq!(
            held(Some(definition.double_gap().unwrap())),
            Some(real(0.2))
        );
        assert_eq!(
            held(Some(definition.double_length().unwrap())),
            Some(real(3.0))
        );
        assert_eq!(
            held(Some(definition.double_setback().unwrap())),
            Some(real(0.5))
        );
        assert_eq!(
            definition.flat_length().unwrap_err().message(),
            NOT_A_FLAT_MSG
        );
        // The hemEdge survived the redefine (§8.3: no edge argument).
        assert_eq!(definition.hem_edge(), edge());
    }

    #[test]
    fn definition_bend_position_never_rejects_and_normalizes() {
        // §8.5: the definition setter stores 4 for TangentToSide and 3 for any other
        // value, without an error; the getter returns the stored normalized value.
        let mut features = plate_features();
        let feature = features.add(flat_input()).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        let definition = feature.definition();
        assert!(
            definition
                .set_bend_position_type(BendPositionTypes::TangentToSide)
                .unwrap()
        );
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::TangentToSide
        );
        assert!(
            definition
                .set_bend_position_type(BendPositionTypes::Legacy)
                .unwrap()
        );
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::StartEdge
        );
        assert!(
            definition
                .set_bend_position_type(BendPositionTypes::Outside)
                .unwrap()
        );
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::StartEdge
        );
        // isFlipped and hemEdge get/set (§8.4).
        assert!(definition.set_is_flipped(true).unwrap());
        assert!(definition.is_flipped());
        assert!(
            definition
                .set_hem_edge(Some(crate::testing::loose_edge(3)))
                .unwrap()
        );
        assert_eq!(definition.hem_edge(), crate::testing::loose_edge(3));
    }

    #[test]
    fn redefine_refuses_the_same_values_as_the_setters() {
        // §1.10: the redefineAs* members build the same request and refuse the same
        // values. A failed call changes nothing.
        let mut features = plate_features();
        let feature = features.add(flat_input()).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        let err = feature
            .redefine_as_open_hem(None, Some(real(0.2)), false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_LENGTH_MSG);
        // Still flat after the failed redefine.
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Flat);

        let err = feature
            .redefine_as_rolled_hem(
                Some(real(0.5)),
                Some(real(1.0)),
                false,
                BendPositionTypes::Inside,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_BEND_POSITION_MSG);
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Flat);

        // A successful redefine replaces type, parameters, flip and bend position,
        // and keeps the hemEdge.
        assert!(
            feature
                .redefine_as_teardrop_hem(
                    Some(real(0.5)),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    true,
                    BendPositionTypes::TangentToSide
                )
                .unwrap()
        );
        assert_eq!(
            feature.definition_type(),
            HemFeatureDefinitionTypes::Teardrop
        );
        assert_eq!(feature.definition().hem_edge(), edge());
        assert!(feature.definition().is_flipped());
        assert_eq!(
            held(Some(feature.definition().teardrop_radius().unwrap())),
            Some(real(0.5))
        );
        assert_eq!(
            held(Some(feature.definition().teardrop_length().unwrap())),
            Some(real(2.0))
        );
        assert_eq!(
            held(Some(feature.definition().teardrop_gap().unwrap())),
            Some(real(0.2))
        );
    }

    /// Hems the far bottom edge (y = 6, z = 0) of a fresh plate and returns the bounds.
    fn hemmed_bounds(set: impl FnOnce(&mut HemFeatureInput, EdgeRef)) -> [f64; 6] {
        let timeline = crate::testing::plate();
        let mut features = HemFeatures::with_timeline(&timeline);
        let mut input = features.create_hem_feature_input();
        set(&mut input, crate::testing::far_bottom_edge(&timeline));
        features.add(input).unwrap();
        crate::testing::bounds(&timeline)
    }

    fn assert_near(got: [f64; 6], expected: [f64; 6]) {
        for (g, e) in got.iter().zip(expected) {
            assert!(
                (g - e).abs() < 1e-9,
                "bounds {got:?}, expected {expected:?}"
            );
        }
    }

    #[test]
    fn hems_build_their_measured_and_derived_shapes() {
        let start = BendPositionTypes::StartEdge;
        // §22.1 measured: a flat hem of length 2 reaches y = 6 + T + 0.001 and folds
        // under to z = −(0.002 + T); an open hem with gap 0.2 to 6.35 and −0.45.
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_flat_hem(Some(e), Some(real(2.0)), false, start)
                    .unwrap();
            }),
            [0.0, 0.0, -0.252, 10.0, 6.251, 0.25],
        );
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_open_hem(Some(e), Some(real(2.0)), Some(real(0.2)), false, start)
                    .unwrap();
            }),
            [0.0, 0.0, -0.45, 10.0, 6.35, 0.25],
        );
        // A half-turn roll of inner radius 0.5: its outer face reaches R + T past the
        // edge and 2R + T under the sheet.
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_rolled_hem(
                    Some(e),
                    Some(real(0.5)),
                    Some(real(std::f64::consts::PI)),
                    false,
                    start,
                )
                .unwrap();
            }),
            [0.0, 0.0, -1.25, 10.0, 6.75, 0.25],
        );
        // Rope and teardrop curls of radius 0.5 pass over the top of the curl.
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_rope_hem(
                    Some(e),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    Some(real(0.5)),
                    false,
                    start,
                )
                .unwrap();
            }),
            [0.0, 0.0, -1.25, 10.0, 6.75, 0.25],
        );
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_teardrop_hem(
                    Some(e),
                    Some(real(0.5)),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    false,
                    start,
                )
                .unwrap();
            }),
            [0.0, 0.0, -1.25, 10.0, 6.75, 0.25],
        );
        // A double hem with gap 0.2 stacks gap, layer, gap, layer under the sheet; its
        // first fold's outer face is gap/2 + T past the edge.
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_double_hem(
                    Some(e),
                    Some(real(0.2)),
                    Some(real(2.0)),
                    Some(real(0.0)),
                    false,
                    start,
                )
                .unwrap();
            }),
            [0.0, 0.0, -0.9, 10.0, 6.35, 0.25],
        );
        // TangentToSide moves the fold in so its outer face is the old side face; flipped,
        // the open hem folds over the top instead.
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_open_hem(
                    Some(e),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    false,
                    BendPositionTypes::TangentToSide,
                )
                .unwrap();
            }),
            [0.0, 0.0, -0.45, 10.0, 6.0, 0.25],
        );
        assert_near(
            hemmed_bounds(|i, e| {
                i.set_open_hem(Some(e), Some(real(2.0)), Some(real(0.2)), true, start)
                    .unwrap();
            }),
            [0.0, 0.0, 0.0, 10.0, 6.35, 0.7],
        );
    }

    #[test]
    fn collection_naming_and_lookup() {
        // Naming: Hem{n} from the shared flange counter; itemByName
        // exact.
        let mut features = plate_features();
        let first = features.add(flat_input()).unwrap();
        assert_eq!(first.name(), "Hem2");
        let mut second_input = features.create_hem_feature_input();
        assert!(
            second_input
                .set_rope_hem(
                    Some(near_edge()),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    Some(real(0.5)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        let second = features.add(second_input).unwrap();
        assert_eq!(second.name(), "Hem3");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("hem").is_none());
        assert!(features.item_by_name("Hem3").is_some());
        assert!(features.item(5).is_none());
        assert_eq!(first.id().index(), 0);
        assert_eq!(second.id().index(), 1);
    }

    fn vals(length: f64, gap: f64, radius: f64, angle: f64, setback: f64) -> HemComputeValues {
        HemComputeValues {
            length,
            gap,
            radius,
            angle,
            setback,
        }
    }

    #[test]
    fn compute_flat_uses_the_fixed_gap() {
        // §8.5: flat hem — fixed gap 0.002 cm, length − (T + gap/2) ≥ ε; no base test.
        let eps = 1e-7;
        let thickness = 0.1;
        // length ≥ T + 0.001 + ε.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Flat,
                &vals(thickness + 0.001 + eps, 0.0, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::Legacy, // no base test for flat
                eps
            ),
            None
        );
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Flat,
                &vals(thickness + 0.001, 0.0, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_flat_values_rejected")
        );
        // Equal passes ("≥ ε" passes when equal).
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Flat,
                &vals(thickness + 0.001 + eps, 0.0, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
    }

    #[test]
    fn compute_open_and_base_test() {
        // §8.5: open — length − (T + gap/2) ≥ ε, no lower bound on gap; the base
        // test (bend 3/4 and T ≥ ε) applies and overwrites with `FLANGE_PROFILE_REJECTED`.
        let eps = 1e-7;
        let thickness = 0.1;
        let open_values = vals(2.0, 0.2, 0.0, 0.0, 0.0);
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Open,
                &open_values,
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        // Zero gap passes this test (geometry may still fail later).
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Open,
                &vals(2.0, 0.0, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::TangentToSide,
                eps
            ),
            None
        );
        // Failing per-type test with a passing base test: 127.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Open,
                &vals(thickness + 0.05, 0.2, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_open_values_rejected")
        );
        // Base test failure overwrites the per-type code with 125.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Open,
                &vals(thickness + 0.05, 0.2, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::Legacy,
                eps
            ),
            Some("flange_profile_rejected")
        );
        // Near-zero thickness fails the base test.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Open,
                &open_values,
                eps / 2.0,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("flange_profile_rejected")
        );
    }

    #[test]
    fn compute_rolled_bounds() {
        // §8.5: rolled — radius ≥ ε and angle ≥ ε; no upper bound on the angle.
        let eps = 1e-7;
        let thickness = 0.1;
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rolled,
                &vals(0.0, 0.0, 0.5, 3.0 * std::f64::consts::PI, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rolled,
                &vals(0.0, 0.0, 0.0, 1.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_rolled_values_rejected")
        );
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rolled,
                &vals(0.0, 0.0, 0.5, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_rolled_values_rejected")
        );
        // The base test applies to rolled as well.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rolled,
                &vals(0.0, 0.0, 0.5, 1.0, 0.0),
                thickness,
                BendPositionTypes::Inside,
                eps
            ),
            Some("flange_profile_rejected")
        );
    }

    #[test]
    fn compute_rope_skips_the_base_test() {
        // §8.5: rope — gap ≥ ε, length ≥ ε, gap ≤ 2 × radius, T + radius < length,
        // and the curl-clear inequality. The base test is not applied.
        let eps = 1e-7;
        let thickness = 0.1;
        let radius = 0.5;
        let gap = 0.2;
        let length = 2.0;
        // curl clear: (T + 2r)² < (T + gap)² + (T + r − length)²
        // (0.1 + 1.0)² = 1.21 < (0.3)² + (0.1 + 0.5 − 2.0)² = 0.09 + 1.96 = 2.05 ✓
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rope,
                &vals(length, gap, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::Legacy, // base test not applied
                eps
            ),
            None
        );
        // gap ≤ 2 × radius violated.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rope,
                &vals(length, 1.5, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_rope_values_rejected")
        );
        // T + radius < length violated.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rope,
                &vals(0.5, gap, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_rope_values_rejected")
        );
        // curl-clear violated: length large enough that (T + r − length)² shrinks.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rope,
                &vals(1.6, gap, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_rope_values_rejected")
        );
    }

    #[test]
    fn compute_teardrop_length_branches() {
        // §8.5: teardrop — radius ≥ ε, gap ≥ ε, 2r − gap ≥ ε; with A = T + radius:
        // gap < radius → length ≥ 2A; gap − radius ≥ ε → length ≥ A + ε; gap within
        // ε of radius → length ≥ 2A + ε.
        let eps = 1e-7;
        let thickness = 0.1;
        let radius = 0.5;
        let a = thickness + radius; // 0.6
        // gap < radius branch.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(2.0 * a, 0.2, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(2.0 * a - eps, 0.2, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_teardrop_values_rejected")
        );
        // gap == radius (within ε of the radius): length ≥ 2A + ε fails.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(a + eps, radius, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_teardrop_values_rejected")
        );
        // gap − radius ≥ ε branch: length ≥ A + ε passes. (The gap uses 10ε:
        // radius + ε rounds so that gap − radius falls just below ε.)
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(a + eps, radius + 10.0 * eps, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        // gap within ε of radius branch: length ≥ 2A + ε passes.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(2.0 * a + eps, radius, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        // 2r − gap ≥ ε violated (gap 1.2 > 2r − ε with r = 0.5).
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Teardrop,
                &vals(2.0, 1.2, radius, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_teardrop_values_rejected")
        );
    }

    #[test]
    fn compute_double_bounds() {
        // §8.5: double — with L = length − gap − 2T: L ≥ ε, gap ≥ ε and
        // setback ≤ L + gap/2 − ε.
        let eps = 1e-7;
        let thickness = 0.1;
        let gap = 0.2;
        let length = 3.0;
        let l = length - gap - 2.0 * thickness; // 2.6
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Double,
                &vals(length, gap, 0.0, 0.0, l + gap / 2.0 - eps),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            None
        );
        // setback bound violated.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Double,
                &vals(length, gap, 0.0, 0.0, l + gap / 2.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_double_values_rejected")
        );
        // L ≥ ε violated.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Double,
                &vals(gap + 2.0 * thickness, gap, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("hem_double_values_rejected")
        );
        // The base test applies to double.
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Double,
                &vals(length, gap, 0.0, 0.0, 0.0),
                thickness,
                BendPositionTypes::Outside,
                eps
            ),
            Some("flange_profile_rejected")
        );
    }
    #[test]
    fn add_runs_the_compute_checks_against_the_rule() {
        // §8.5 at add: a flat hem of length 0 on the fail-safe 0.25 cm sheet fails with
        // its failure identifier (code 3) and nothing is added.
        let mut features = plate_features();
        let mut input = HemFeatureInput::new();
        input
            .set_flat_hem(
                Some(edge()),
                Some(real(0.0)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), failure::HEM_FLAT_VALUES_REJECTED);
        assert_eq!(features.count(), 0);
        // A value that does not evaluate as a length fails with its message.
        let mut input = HemFeatureInput::new();
        input
            .set_flat_hem(
                Some(edge()),
                Some(ValueInput::Expression("30 deg".to_owned())),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            INVALID_LENGTH_MSG
        );
        // An expression length is evaluated: "5 mm" is 0.5 cm, above the 0.251 floor.
        let mut input = HemFeatureInput::new();
        input
            .set_flat_hem(
                Some(edge()),
                Some(ValueInput::Expression("5 mm".to_owned())),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        assert!(features.add(input).is_ok());
    }

    #[test]
    fn handles_share_one_record() {
        // The handle add returns, item and itemByName read and edit the same feature.
        let mut features = plate_features();
        let feature = features.add(flat_input()).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        assert!(
            feature
                .redefine_as_open_hem(
                    Some(real(2.0)),
                    Some(real(0.2)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        assert_eq!(
            features.item(0).unwrap().definition_type(),
            HemFeatureDefinitionTypes::Open
        );
        let by_name = features.item_by_name("Hem2").unwrap();
        by_name.definition().set_is_flipped(true).unwrap();
        assert!(feature.definition().is_flipped());
    }

    #[test]
    fn edits_need_the_roll_back_and_change_nothing_without_it() {
        // §1.10: at the timeline end an edit fails with code 3 and the feature is
        // unchanged; rolled back to it, the edit applies.
        let mut features = plate_features();
        let hem_edge = edge();
        let feature = features.add(flat_input_on(hem_edge)).unwrap();
        let err = feature
            .redefine_as_open_hem(
                Some(real(2.0)),
                Some(real(0.2)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), HEM_UPDATE_FAILED_MSG);
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Flat);
        assert!(
            feature
                .definition()
                .set_hem_edge(Some(crate::testing::loose_edge(1)))
                .is_err()
        );
        assert_eq!(feature.definition().hem_edge(), hem_edge);
        assert!(
            feature
                .bend_radius_override()
                .set_override(Some(real(0.1)))
                .is_err()
        );
        // A second feature added after it puts the first behind the marker.
        let second = features.add(flat_input_on(near_edge())).unwrap();
        assert!(second.timeline_object().roll_to(true));
        assert!(feature.definition().set_is_flipped(true).is_err());
        assert!(second.definition().set_is_flipped(true).unwrap());
    }

    #[test]
    fn a_redefine_with_bad_values_succeeds_and_the_feature_reports_them() {
        // §22.1: rolled back, redefining as open with length −1 returns true and the kind
        // changes at once; the values are only checked when the feature computes.
        let mut features = plate_features();
        let timeline = features.timeline();
        let feature = features.add(flat_input()).unwrap();
        feature.timeline_object().roll_to(true);
        assert!(
            feature
                .redefine_as_open_hem(
                    Some(real(-1.0)),
                    Some(real(0.2)),
                    true,
                    BendPositionTypes::StartEdge,
                )
                .unwrap()
        );
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Open);
        assert!(feature.definition().is_flipped());
        // A null value is still refused by the argument checks.
        let err = feature
            .redefine_as_open_hem(None, Some(real(0.2)), false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_LENGTH_MSG);
        timeline.move_to_end();
        assert_eq!(
            feature
                .timeline_object()
                .compute_error()
                .map(|e| e.message()),
            Some(failure::HEM_OPEN_VALUES_REJECTED.to_owned())
        );
    }

    #[test]
    fn override_support_follows_the_hem_kind() {
        // §5.6: setOverride is refused (code 3) for a bend radius on Rolled, Rope and
        // Teardrop hems, for a bend relief on every hem but open and double ones, and for
        // the corner overrides on every hem. The getters always return the object.
        let mut input = HemFeatureInput::new();
        input
            .set_rolled_hem(
                Some(edge()),
                Some(real(0.5)),
                Some(real(1.0)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        let err = input
            .bend_radius_override_mut()
            .set_override(Some(real(0.1)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), BEND_RADIUS_OVERRIDE_NOT_SUPPORTED_MSG);
        assert!(!input.bend_radius_override().is_overridden());
        let err = input
            .bend_relief_override_mut()
            .set_override(BendReliefShapes::Tear, None, None, None)
            .unwrap_err();
        assert_eq!(err.message(), BEND_RELIEF_OVERRIDE_NOT_SUPPORTED_MSG);
        let err = input
            .two_bend_corner_override_mut()
            .set_override(
                TwoBendReliefShapes::Tear,
                None,
                TwoBendCornerOverridePlacements::Intersection,
            )
            .unwrap_err();
        assert_eq!(err.message(), CORNER_OVERRIDE_NOT_SUPPORTED_MSG);
        let err = input
            .three_bend_corner_override_mut()
            .set_override(ThreeBendReliefShapes::NoReplacement, None)
            .unwrap_err();
        assert_eq!(err.message(), CORNER_OVERRIDE_NOT_SUPPORTED_MSG);
        // The value setter turns the radius override on without the check; add then
        // refuses the input before it looks at anything else.
        input
            .bend_radius_override_mut()
            .set_bend_radius_value(Some(real(0.1)))
            .unwrap();
        let mut features = plate_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), BEND_RADIUS_OVERRIDE_NOT_SUPPORTED_MSG);
        assert_eq!(features.count(), 0);
        // An override turned on while the kind allowed it stays on when the kind changes;
        // add checks it then.
        let mut input = HemFeatureInput::new();
        input
            .bend_relief_override_mut()
            .set_override(BendReliefShapes::Tear, None, None, None)
            .unwrap();
        input
            .set_flat_hem(
                Some(edge()),
                Some(real(2.0)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            BEND_RELIEF_OVERRIDE_NOT_SUPPORTED_MSG
        );
        // A flat hem takes the radius override; the created feature keeps a feature-side
        // copy.
        let mut input = flat_input();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.1)))
            .unwrap();
        let feature = features.add(input).unwrap();
        let override_ = feature.bend_radius_override();
        assert!(!override_.is_temporary());
        assert!(override_.is_overridden());
        assert!(!feature.bend_relief_override().is_temporary());
        assert!(!feature.two_bend_corner_override().is_overridden());
        // On the feature the support check comes before the roll-back: at the end of the
        // timeline a relief override on a flat hem is refused as unsupported.
        let err = feature
            .bend_relief_override()
            .set_override(BendReliefShapes::Tear, None, None, None)
            .unwrap_err();
        assert_eq!(err.message(), BEND_RELIEF_OVERRIDE_NOT_SUPPORTED_MSG);
        let err = feature
            .two_bend_corner_override()
            .set_override(
                TwoBendReliefShapes::Tear,
                None,
                TwoBendCornerOverridePlacements::Intersection,
            )
            .unwrap_err();
        assert_eq!(err.message(), CORNER_OVERRIDE_NOT_SUPPORTED_MSG);
        // Redefining it as rolled carries the active override over silently: the
        // feature still computes.
        feature.timeline_object().roll_to(true);
        assert!(
            feature
                .redefine_as_rolled_hem(
                    Some(real(0.5)),
                    Some(real(1.0)),
                    false,
                    BendPositionTypes::StartEdge,
                )
                .unwrap()
        );
        features.timeline().move_to_end();
        assert!(feature.bend_radius_override().is_overridden());
        assert_eq!(feature.timeline_object().compute_error(), None);
        // Now a rolled hem, a new radius override is refused.
        let err = feature
            .bend_radius_override()
            .set_override(Some(real(0.2)))
            .unwrap_err();
        assert_eq!(err.message(), BEND_RADIUS_OVERRIDE_NOT_SUPPORTED_MSG);
    }

    #[test]
    fn failures_are_recorded_as_the_last_error() {
        // The public members record their failures at the boundary.
        cw_features::clear_last_error();
        let mut input = HemFeatureInput::new();
        assert!(
            input
                .set_flat_hem(None, Some(real(2.0)), false, BendPositionTypes::StartEdge)
                .is_err()
        );
        let last = cw_features::get_last_error();
        assert_eq!(last.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(last.message(), INVALID_EDGE_MSG);
    }
}

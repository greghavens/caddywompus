//! §8 Hem: the [`HemFeatures`] collection, the [`HemFeatureInput`] the factory
//! produces, the created [`HemFeature`] and its [`HemDefinition`], and the §8.5
//! compute-time value validation ([`hem_compute_check`]).
//!
//! A hem is a sheet-metal flange feature whose type string is `FeatureSMHemFlange`
//! (§8.4); the crate models it standalone like every other feature here. The six
//! `set*Hem` methods replace the whole definition (§8.2, unobservable on the input
//! before `add` — the input has no type or value getters). The parameter orders
//! differ between types: teardrop puts radius before length, double puts gap before
//! length, rope puts radius last among the values (§8.2, confirmed by the redefine
//! path's internal-validation strings).
//!
//! Set-time checks (§1.10, round 3b): each `set*Hem` rejects a null edge, null value
//! arguments and every `bendPositionType` other than StartEdge (3) and TangentToSide
//! (4) — Legacy, Outside and Inside are refused for hems even though the enum allows
//! them. There are no value range checks at set time; the toolkit value tests (§8.5)
//! run at compute and are modeled by [`hem_compute_check`].
//!
//! The definition's own `bendPositionType` setter never rejects: it stores
//! TangentToSide (4) when given 4 and StartEdge (3) for any other value, and the
//! getter returns 4 for a stored 4 and 3 otherwise (§8.5).
//!
//! The per-type definition members are read-only ModelParameters (§8.4); this crate
//! has no ModelParameter registry, so they are modeled as the stored values
//! (UNCERTAIN SM-30).
//!
//! Units: lengths in cm, angles in radians (§1.5).

use cw_features::ValueInput;
use cw_topology::EdgeId;

use crate::enums::{BendPositionTypes, HemFeatureDefinitionTypes};
use crate::error::{SheetMetalError, failure};
use crate::overrides::{
    BendRadiusOverride, BendReliefOverride, ThreeBendCornerOverride, TwoBendCornerOverride,
};

/// §8 add/conversion path: the null-edge literal (source line 0x292). The setters and
/// redefine methods use the distinct "Invalid edge argument" literal below.
const INVALID_EDGE_MSG: &str = "Invalid edge.";
/// §8.2/§8.3: the null-edge literal of every `set*Hem` and `redefineAs*` — verified on
/// all six input setters (flat `180727bf0`, source line 0x1b2).
const INVALID_EDGE_ARG_MSG: &str = "Invalid edge argument";
/// §1.10/§8.2: the bend-position literal — every `set*Hem` refuses every value
/// except StartEdge (3) and TangentToSide (4). Verified on the flat setter
/// (`180b05170`).
const INVALID_BEND_POSITION_MSG: &str = "Invalid bendPositionType argument";
/// §8 add path: the bend-position re-check literal (`180b05448`).
const UNSUPPORTED_BEND_LOCATION_MSG: &str = "Unsupported Bend Location Type";
/// §8.1: an input whose type is still Undefined fails `add`. Verified: the
/// input-side type dispatch throws this literal (code 3) for any definition
/// type outside 1..6, Undefined (0) included.
const UNSUPPORTED_DEFINITION_MSG: &str = "Unsupported Hem Feature Definition Type";
/// §8.2/§8.3: the per-value null literals of every `set*Hem` and `redefineAs*` —
/// verified on all six input setters. The product's input→definition conversion
/// re-checks the stored values with an "Invalid … distance" family (source lines
/// 0x2c4–0x2e9); this model resolves values in the setters, so the distance family
/// has no modeled use. The double-hem setback reuses the length literal — there is
/// no "Invalid setback argument" string.
const INVALID_LENGTH_ARG_MSG: &str = "Invalid length argument";
const INVALID_GAP_ARG_MSG: &str = "Invalid gap argument";
const INVALID_RADIUS_ARG_MSG: &str = "Invalid radius argument";
const INVALID_ANGLE_ARG_MSG: &str = "Invalid angle argument";
/// §8.5: the fixed flat-hem gap the compute writes (not a parameter).
const FLAT_HEM_GAP_CM: f64 = 0.002;
/// §8.4: the per-type definition member guards.
const NOT_A_FLAT_MSG: &str = "This hem feature is not a flat hem";
const NOT_A_OPEN_MSG: &str = "This hem feature is not an open hem";
const NOT_A_ROLLED_MSG: &str = "This hem feature is not a rolled hem";
const NOT_A_TEARDROP_MSG: &str = "This hem feature is not a teardrop hem";
const NOT_A_ROPE_MSG: &str = "This hem feature is not a rope hem";
const NOT_A_DOUBLE_MSG: &str = "This hem feature is not a double hem";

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

/// §8.4: the per-type hem parameters — the members the toolkit compute reads. The
/// variant fields follow the definition-subclass member tables (Flat: length; Open:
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

/// The null-value check of one hem value argument (§1.10: "null value arguments").
fn check_value<T>(value: Option<T>, literal: &'static str) -> Result<T, SheetMetalError> {
    value.ok_or(SheetMetalError::BadApi(literal))
}

/// The resolved hem values the compute passes to the toolkit options (§8.5), in cm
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
/// result code becomes 125 (`SM_COMPUTE_FLANGE_PROFILE`), overwriting the per-type
/// code. A comparison written "≥ ε" passes when equal.
fn base_test_fails(bend_position: BendPositionTypes, thickness: f64, resabs: f64) -> bool {
    !matches!(
        bend_position,
        BendPositionTypes::StartEdge | BendPositionTypes::TangentToSide
    ) || thickness < resabs
}

/// The per-type toolkit validity test (§8.5), before the base test overwrites a
/// failure with code 125. `T` is the sheet thickness, ε is `resabs`.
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
                .map_or(Some(failure::SM_HEM_FLAT_INVALID_INPUTS), |()| None)
        }
        HemFeatureDefinitionTypes::Open => {
            // length − (T + gap/2) ≥ ε; no lower bound on gap.
            (values.length - (thickness + values.gap / 2.0) >= resabs)
                .then_some(())
                .map_or(Some(failure::SM_HEM_OPEN_INVALID_INPUTS), |()| None)
        }
        HemFeatureDefinitionTypes::Rolled => {
            // radius ≥ ε and angle ≥ ε; no upper bound on the angle.
            (values.radius >= resabs && values.angle >= resabs)
                .then_some(())
                .map_or(Some(failure::SM_HEM_ROLLED_INVALID_INPUTS), |()| None)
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
                .map_or(Some(failure::SM_HEM_TEARDROP_INVALID_INPUTS), |()| None)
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
                .map_or(Some(failure::SM_HEM_ROPE_INVALID_INPUTS), |()| None)
        }
        HemFeatureDefinitionTypes::Double => {
            // With L = length − gap − 2T: L ≥ ε, gap ≥ ε and
            // setback ≤ L + gap/2 − ε.
            let l = values.length - values.gap - 2.0 * thickness;
            (l >= resabs && values.gap >= resabs && values.setback <= l + values.gap / 2.0 - resabs)
                .then_some(())
                .map_or(Some(failure::SM_HEM_DOUBLE_INVALID_INPUTS), |()| None)
        }
        HemFeatureDefinitionTypes::Undefined => None,
    }
}

/// §8.5: the hem compute-time validity check. Returns the toolkit diagnostic for a
/// failing input — `SM_COMPUTE_FLANGE_PROFILE` (code 125) when the base test fails,
/// otherwise the per-type `SM_HEM_*_INVALID_INPUTS` (126 flat, 127 open, 128
/// teardrop, 129 rope, 130 double, 131 rolled) — or `None` when the input passes.
/// Passing these tests does not guarantee success: the flange geometry built
/// afterwards can still fail.
///
/// The base test applies to Open, Rolled, Teardrop and Double only; Rope skips it,
/// so a non-{3,4} bend position never fails a rope hem through code 125.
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
        // The base-test failure overwrites the per-type code with 125.
        return Some(failure::SM_COMPUTE_FLANGE_PROFILE);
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
    edge: Option<EdgeId>,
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
        Self {
            hem_type: HemFeatureDefinitionTypes::Undefined,
            edge: None,
            is_flipped: false,
            bend_position: None,
            parameters: None,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
            two_bend_corner_override: TwoBendCornerOverride::input(),
            three_bend_corner_override: ThreeBendCornerOverride::input(),
        }
    }

    /// `setFlatHem(edge, length, isFlipped, bendPositionType)` (§8.2): replaces the
    /// whole hem definition. Rejects a null edge, a null value and every bend
    /// position except StartEdge (3) and TangentToSide (4).
    pub fn set_flat_hem(
        &mut self,
        edge: Option<EdgeId>,
        length: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Flat;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Flat { length });
        Ok(true)
    }

    /// `setOpenHem(edge, length, gap, isFlipped, bendPositionType)` (§8.2): the null
    /// edge/length/gap and bend-position rejections use the verified "Invalid …
    /// argument" family. The raw setter additionally has an edge-resolution failure
    /// ("InternalValidationError : brepEdge->edge()", code 2) that needs a raw pointer
    /// the typed model cannot represent.
    pub fn set_open_hem(
        &mut self,
        edge: Option<EdgeId>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Open;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Open { gap, length });
        Ok(true)
    }

    /// `setRolledHem(edge, radius, angle, isFlipped, bendPositionType)` (§8.2): the
    /// null radius/angle rejections use the verified "Invalid radius argument"
    /// (`180b05268`) and "Invalid angle argument" literals.
    pub fn set_rolled_hem(
        &mut self,
        edge: Option<EdgeId>,
        radius: Option<ValueInput>,
        angle: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        let angle = check_value(angle, INVALID_ANGLE_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Rolled;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Rolled { radius, angle });
        Ok(true)
    }

    /// `setRopeHem(edge, length, gap, radius, isFlipped, bendPositionType)` (§8.2):
    /// radius last among the values.
    pub fn set_rope_hem(
        &mut self,
        edge: Option<EdgeId>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        radius: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Rope;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Rope {
            radius,
            gap,
            length,
        });
        Ok(true)
    }

    /// `setTeardropHem(edge, radius, length, gap, isFlipped, bendPositionType)`
    /// (§8.2): radius before length.
    pub fn set_teardrop_hem(
        &mut self,
        edge: Option<EdgeId>,
        radius: Option<ValueInput>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        // The product checks length, gap, then radius (source lines 0x218–0x21a),
        // not the argument order.
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Teardrop;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Teardrop {
            radius,
            length,
            gap,
        });
        Ok(true)
    }

    /// `setDoubleHem(edge, gap, length, setback, isFlipped, bendPositionType)`
    /// (§8.2): gap before length.
    pub fn set_double_hem(
        &mut self,
        edge: Option<EdgeId>,
        gap: Option<ValueInput>,
        length: Option<ValueInput>,
        setback: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        // The product reuses the length literal for the setback slot (line 0x264).
        let setback = check_value(setback, INVALID_LENGTH_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.hem_type = HemFeatureDefinitionTypes::Double;
        self.edge = Some(edge);
        self.is_flipped = is_flipped;
        self.bend_position = Some(bend_position);
        self.parameters = Some(HemParameters::Double {
            gap,
            length,
            setback,
        });
        Ok(true)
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

    /// `twoBendCornerOverride` (§8.2, preview): default off.
    #[must_use]
    pub fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
    }

    /// The mutable two-bend corner override (see [`Self::two_bend_corner_override`]).
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        &mut self.two_bend_corner_override
    }

    /// `threeBendCornerOverride` (§8.2, preview): default off.
    #[must_use]
    pub fn three_bend_corner_override(&self) -> &ThreeBendCornerOverride {
        &self.three_bend_corner_override
    }

    /// The mutable three-bend corner override (see [`Self::three_bend_corner_override`]).
    pub fn three_bend_corner_override_mut(&mut self) -> &mut ThreeBendCornerOverride {
        &mut self.three_bend_corner_override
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

/// [`HemDefinition`]: the hem definition of a created feature (§8.4).
///
/// The base members are `hemEdge` (get/set), `isFlipped` (get/set, exists on every
/// type) and `bendPositionType` (get/set). The definition's bend-position setter
/// never rejects a value: it stores TangentToSide (4) when given 4 and StartEdge (3)
/// for any other value (§8.5); the getter returns the stored (normalized) value.
/// The verified `InternalValidationError : hemEdge` (code 2) on the hemEdge setter
/// is the null-edge internal failure, unrepresentable in the typed model
/// (UNCERTAIN SM-30).
///
/// The per-type members are read-only ModelParameters (§8.4); they are modeled as
/// the typed getters below, which throw the verified "This hem feature is not a …
/// hem" literal when the feature is of another type (UNCERTAIN SM-30).
#[derive(Clone, Debug)]
pub struct HemDefinition {
    hem_type: HemFeatureDefinitionTypes,
    edge: EdgeId,
    is_flipped: bool,
    bend_position: BendPositionTypes,
    parameters: Option<HemParameters>,
}

impl HemDefinition {
    /// The definition kind. A feature created through [`HemFeatures::add`] always
    /// has a known kind; reading a feature whose internal kind is outside 1..6
    /// throws BadApiCallError (§8.5), which this model cannot reach.
    #[must_use]
    pub const fn hem_type(&self) -> HemFeatureDefinitionTypes {
        self.hem_type
    }

    /// `hemEdge` (§8.4): get.
    #[must_use]
    pub const fn hem_edge(&self) -> EdgeId {
        self.edge
    }

    /// `hemEdge(value)` (§8.4): set. The typed edge cannot be null; the raw setter's
    /// internal-error path is UNCERTAIN SM-30. Roll-back applies immediately in this
    /// standalone model (U-1 residue).
    pub const fn set_hem_edge(&mut self, edge: EdgeId) -> bool {
        self.edge = edge;
        true
    }

    /// `isFlipped` (§8.4): get. The header describes it only for open hems, but it
    /// exists on every type.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped(value)` (§8.4): set.
    pub const fn set_is_flipped(&mut self, is_flipped: bool) -> bool {
        self.is_flipped = is_flipped;
        true
    }

    /// `bendPositionType` (§8.4, §8.5): get — 4 when the stored value is 4, 3
    /// otherwise; the stored value is always normalized.
    #[must_use]
    pub const fn bend_position_type(&self) -> BendPositionTypes {
        self.bend_position
    }

    /// `bendPositionType(value)` (§8.4, §8.5): set — stores TangentToSide (4) when
    /// given 4 and StartEdge (3) for **any other value**, without an error. Unlike
    /// the input setters, it never rejects.
    pub fn set_bend_position_type(&mut self, bend_position: BendPositionTypes) -> bool {
        self.bend_position = if bend_position == BendPositionTypes::TangentToSide {
            BendPositionTypes::TangentToSide
        } else {
            BendPositionTypes::StartEdge
        };
        true
    }

    /// FlatHemFeatureDefinition.`length`: throws the verified guard literal when the
    /// feature is not a flat hem.
    pub fn flat_length(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Flat { length }) => Ok(length),
            _ => Err(SheetMetalError::BadApi(NOT_A_FLAT_MSG)),
        }
    }

    /// OpenHemFeatureDefinition.`gap`.
    pub fn open_gap(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Open { gap, .. }) => Ok(gap),
            _ => Err(SheetMetalError::BadApi(NOT_A_OPEN_MSG)),
        }
    }

    /// OpenHemFeatureDefinition.`length`.
    pub fn open_length(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Open { length, .. }) => Ok(length),
            _ => Err(SheetMetalError::BadApi(NOT_A_OPEN_MSG)),
        }
    }

    /// RolledHemFeatureDefinition.`radius`.
    pub fn rolled_radius(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Rolled { radius, .. }) => Ok(radius),
            _ => Err(SheetMetalError::BadApi(NOT_A_ROLLED_MSG)),
        }
    }

    /// RolledHemFeatureDefinition.`angle`.
    pub fn rolled_angle(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Rolled { angle, .. }) => Ok(angle),
            _ => Err(SheetMetalError::BadApi(NOT_A_ROLLED_MSG)),
        }
    }

    /// TeardropHemFeatureDefinition.`radius`.
    pub fn teardrop_radius(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Teardrop { radius, .. }) => Ok(radius),
            _ => Err(SheetMetalError::BadApi(NOT_A_TEARDROP_MSG)),
        }
    }

    /// TeardropHemFeatureDefinition.`length`.
    pub fn teardrop_length(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Teardrop { length, .. }) => Ok(length),
            _ => Err(SheetMetalError::BadApi(NOT_A_TEARDROP_MSG)),
        }
    }

    /// TeardropHemFeatureDefinition.`gap`.
    pub fn teardrop_gap(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Teardrop { gap, .. }) => Ok(gap),
            _ => Err(SheetMetalError::BadApi(NOT_A_TEARDROP_MSG)),
        }
    }

    /// RopeHemFeatureDefinition.`radius`.
    pub fn rope_radius(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Rope { radius, .. }) => Ok(radius),
            _ => Err(SheetMetalError::BadApi(NOT_A_ROPE_MSG)),
        }
    }

    /// RopeHemFeatureDefinition.`gap`.
    pub fn rope_gap(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Rope { gap, .. }) => Ok(gap),
            _ => Err(SheetMetalError::BadApi(NOT_A_ROPE_MSG)),
        }
    }

    /// RopeHemFeatureDefinition.`length`.
    pub fn rope_length(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Rope { length, .. }) => Ok(length),
            _ => Err(SheetMetalError::BadApi(NOT_A_ROPE_MSG)),
        }
    }

    /// DoubleHemFeatureDefinition.`gap`.
    pub fn double_gap(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Double { gap, .. }) => Ok(gap),
            _ => Err(SheetMetalError::BadApi(NOT_A_DOUBLE_MSG)),
        }
    }

    /// DoubleHemFeatureDefinition.`length`.
    pub fn double_length(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Double { length, .. }) => Ok(length),
            _ => Err(SheetMetalError::BadApi(NOT_A_DOUBLE_MSG)),
        }
    }

    /// DoubleHemFeatureDefinition.`setback`.
    pub fn double_setback(&self) -> Result<&ValueInput, SheetMetalError> {
        match &self.parameters {
            Some(HemParameters::Double { setback, .. }) => Ok(setback),
            _ => Err(SheetMetalError::BadApi(NOT_A_DOUBLE_MSG)),
        }
    }
}

// ---------------------------------------------------------------------------
// §8.3 HemFeature
// ---------------------------------------------------------------------------

/// [`HemFeature`]: the created hem feature (§8.3).
///
/// Fusion edits an existing feature through an edit request and a timeline roll-back;
/// this standalone model has no timeline, so the redefine methods apply immediately
/// (U-1 residue; whether a failed redefine leaves the old type and parameters
/// unchanged is UNCERTAIN U-70 — the modeled methods check before storing, so a
/// failed call changes nothing).
#[derive(Clone, Debug)]
pub struct HemFeature {
    id: HemId,
    name: String,
    definition: HemDefinition,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
    three_bend_corner_override: ThreeBendCornerOverride,
}

impl HemFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> HemId {
        self.id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `definitionType` (§8.3): get.
    #[must_use]
    pub const fn definition_type(&self) -> HemFeatureDefinitionTypes {
        self.definition.hem_type
    }

    /// `definition` (§8.3): get — cast it to the matching subclass through the typed
    /// getters of [`HemDefinition`].
    #[must_use]
    pub const fn definition(&self) -> &HemDefinition {
        &self.definition
    }

    /// The mutable definition (the edit setters apply immediately in this standalone
    /// model; see [`HemFeature`]).
    pub const fn definition_mut(&mut self) -> &mut HemDefinition {
        &mut self.definition
    }

    /// `redefineAsFlatHem(length, isFlipped, bendPositionType)` (§8.3): takes the
    /// same values as the input method **without the edge** (the current `hemEdge`
    /// is kept), in the same order and with the same types. The redefine members
    /// build the same request and refuse the same values (§1.10). A failed call
    /// changes nothing (U-70 modeled).
    pub fn redefine_as_flat_hem(
        &mut self,
        length: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Flat { length });
        self.definition.hem_type = HemFeatureDefinitionTypes::Flat;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `redefineAsOpenHem(length, gap, isFlipped, bendPositionType)` (§8.3).
    pub fn redefine_as_open_hem(
        &mut self,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Open { gap, length });
        self.definition.hem_type = HemFeatureDefinitionTypes::Open;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `redefineAsRolledHem(radius, angle, isFlipped, bendPositionType)` (§8.3).
    pub fn redefine_as_rolled_hem(
        &mut self,
        radius: Option<ValueInput>,
        angle: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        let angle = check_value(angle, INVALID_ANGLE_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Rolled { radius, angle });
        self.definition.hem_type = HemFeatureDefinitionTypes::Rolled;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `redefineAsRopeHem(length, gap, radius, isFlipped, bendPositionType)` (§8.3).
    pub fn redefine_as_rope_hem(
        &mut self,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        radius: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Rope {
            radius,
            gap,
            length,
        });
        self.definition.hem_type = HemFeatureDefinitionTypes::Rope;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `redefineAsTeardropHem(radius, length, gap, isFlipped, bendPositionType)`
    /// (§8.3): radius before length.
    pub fn redefine_as_teardrop_hem(
        &mut self,
        radius: Option<ValueInput>,
        length: Option<ValueInput>,
        gap: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        // The product checks length, gap, then radius (setTeardropHem source lines
        // 0x218–0x21a); the edge slot is the kept hemEdge, never null here.
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let radius = check_value(radius, INVALID_RADIUS_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Teardrop {
            radius,
            length,
            gap,
        });
        self.definition.hem_type = HemFeatureDefinitionTypes::Teardrop;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `redefineAsDoubleHem(gap, length, setback, isFlipped, bendPositionType)`
    /// (§8.3): gap before length.
    pub fn redefine_as_double_hem(
        &mut self,
        gap: Option<ValueInput>,
        length: Option<ValueInput>,
        setback: Option<ValueInput>,
        is_flipped: bool,
        bend_position: BendPositionTypes,
    ) -> Result<bool, SheetMetalError> {
        let gap = check_value(gap, INVALID_GAP_ARG_MSG)?;
        let length = check_value(length, INVALID_LENGTH_ARG_MSG)?;
        // The product reuses the length literal for the setback slot (line 0x264).
        let setback = check_value(setback, INVALID_LENGTH_ARG_MSG)?;
        check_bend_position(bend_position)?;
        self.definition.parameters = Some(HemParameters::Double {
            gap,
            length,
            setback,
        });
        self.definition.hem_type = HemFeatureDefinitionTypes::Double;
        self.definition.is_flipped = is_flipped;
        self.definition.bend_position = bend_position;
        Ok(true)
    }

    /// `bendRadiusOverride` (§8.3, preview): never null; default off.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override (see [`Self::bend_radius_override`]).
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }

    /// `bendReliefOverride` (§8.3, preview): default off.
    #[must_use]
    pub fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// The mutable bend-relief override (see [`Self::bend_relief_override`]).
    pub fn bend_relief_override_mut(&mut self) -> &mut BendReliefOverride {
        &mut self.bend_relief_override
    }

    /// `twoBendCornerOverride` (§8.3, preview): default off.
    #[must_use]
    pub fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
    }

    /// The mutable two-bend corner override (see [`Self::two_bend_corner_override`]).
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        &mut self.two_bend_corner_override
    }

    /// `threeBendCornerOverride` (§8.3, preview): default off.
    #[must_use]
    pub fn three_bend_corner_override(&self) -> &ThreeBendCornerOverride {
        &self.three_bend_corner_override
    }

    /// The mutable three-bend corner override (see [`Self::three_bend_corner_override`]).
    pub fn three_bend_corner_override_mut(&mut self) -> &mut ThreeBendCornerOverride {
        &mut self.three_bend_corner_override
    }
}

// ---------------------------------------------------------------------------
// §8.1 HemFeatures
// ---------------------------------------------------------------------------

/// §8.1 HemFeatures: the hem collection with the `createHemFeatureInput` factory and
/// `add`.
///
/// The collection lists features in creation order; `itemByName` is an exact match
/// (§6.1 pattern). Naming: the base name `Hem` is verified (the flange-type name
/// resolver returns it for the hem-flagged edge type); the per-type counter
/// composition yields `Hem2`, `Hem3`, … for later instances and the first instance
/// is plain `Hem`, matching the flange convention (exact counter semantics tracked
/// for flanges as SM-21). The raw `item`
/// also fails when the timeline entry at an index is not a hem
/// ("Hem feature at index is not a HemFeature", `180b059a8`), and `itemByName` fails
/// when the named timeline entry is not a hem — both are timeline-specific and have
/// no counterpart in this standalone model.
#[derive(Clone, Debug, Default)]
pub struct HemFeatures {
    features: Vec<HemFeature>,
    count: u32,
}

impl HemFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§8.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§8.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&HemFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§8.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&HemFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createHemFeatureInput()` (§8.1): an empty input — its type is Undefined
    /// until a `set*Hem` method is called.
    #[must_use]
    pub fn create_hem_feature_input(&self) -> HemFeatureInput {
        HemFeatureInput::new()
    }

    /// `add(input)` (§8.1): null on failure, including an input whose type is still
    /// Undefined (§8.1, expected). The modeled rejections, in order: the Undefined
    /// type, a missing edge, and the bend-position re-check
    /// ("Unsupported Bend Location Type", `180b05448` — unreachable through the
    /// setters, which restrict to StartEdge/TangentToSide). The null-value literals
    /// of the add path are structurally unreachable: a set input always carries
    /// every value its type needs.
    pub fn add(&mut self, input: HemFeatureInput) -> Result<HemFeature, SheetMetalError> {
        if input.hem_type == HemFeatureDefinitionTypes::Undefined {
            return Err(SheetMetalError::BadApi(UNSUPPORTED_DEFINITION_MSG));
        }
        let edge = input
            .edge
            .ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
        match input.bend_position {
            Some(BendPositionTypes::StartEdge) | Some(BendPositionTypes::TangentToSide) => {}
            _ => return Err(SheetMetalError::BadApi(UNSUPPORTED_BEND_LOCATION_MSG)),
        }
        self.count += 1;
        let name = if self.count <= 1 {
            "Hem".to_owned()
        } else {
            format!("Hem{}", self.count)
        };
        let feature = HemFeature {
            id: HemId::new(self.features.len() as u32),
            name,
            definition: HemDefinition {
                hem_type: input.hem_type,
                edge,
                is_flipped: input.is_flipped,
                bend_position: input.bend_position.unwrap_or(BendPositionTypes::StartEdge),
                parameters: input.parameters,
            },
            bend_radius_override: input.bend_radius_override,
            bend_relief_override: input.bend_relief_override,
            two_bend_corner_override: input.two_bend_corner_override,
            three_bend_corner_override: input.three_bend_corner_override,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§8.1/§8.2 defaults and rejections, §8.4 definition
// semantics, §8.3 redefine, §8.5 compute validation)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    fn edge() -> EdgeId {
        EdgeId::new(7)
    }

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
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
        // §8.1: an input whose type is still Undefined fails add. The literal is
        // verified — the input-side type dispatch throws it (code 3) for any
        // definition type outside 1..6.
        let mut features = HemFeatures::new();
        let err = features
            .add(features.create_hem_feature_input())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Unsupported Hem Feature Definition Type");
    }

    #[test]
    fn setters_replace_the_whole_definition() {
        // §8.2: calling one set*Hem replaces the whole definition. The input has no
        // getters, so the observation is through the created feature.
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
                    Some(EdgeId::new(9)),
                    Some(real(0.5)),
                    Some(real(1.0)),
                    true,
                    BendPositionTypes::TangentToSide
                )
                .unwrap()
        );
        let mut features = HemFeatures::new();
        let feature = features.add(input).unwrap();
        assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Rolled);
        assert_eq!(feature.definition().hem_edge(), EdgeId::new(9));
        assert!(feature.definition().is_flipped());
        assert_eq!(
            feature.definition().bend_position_type(),
            BendPositionTypes::TangentToSide
        );
        assert_eq!(feature.definition().rolled_radius().unwrap(), &real(0.5));
        assert_eq!(feature.definition().rolled_angle().unwrap(), &real(1.0));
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
            assert_eq!(err.message(), "Invalid bendPositionType argument");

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
            assert_eq!(err.message(), "Invalid bendPositionType argument");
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
        // §1.10/§8.2: each set*Hem rejects null value arguments with the verified
        // "Invalid … argument" family (decompiled setter bodies, e.g. flat 180727bf0).
        let mut input = HemFeatureInput::new();
        let err = input
            .set_flat_hem(Some(edge()), None, false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid length argument");

        let err = input
            .set_open_hem(
                Some(edge()),
                Some(real(2.0)),
                None,
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid gap argument");

        let err = input
            .set_rolled_hem(
                Some(edge()),
                None,
                Some(real(1.0)),
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid radius argument");

        let err = input
            .set_rolled_hem(
                Some(edge()),
                Some(real(0.5)),
                None,
                false,
                BendPositionTypes::StartEdge,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid angle argument");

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
        // The setback slot reuses the length literal (source line 0x264).
        assert_eq!(err.message(), "Invalid length argument");

        // A null edge is rejected with the setter's "Invalid edge argument" literal.
        let err = input
            .set_flat_hem(None, Some(real(2.0)), false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.message(), "Invalid edge argument");
    }

    #[test]
    fn definition_typed_getters_guard_by_type() {
        // §8.4: the per-type members throw the verified guard literal on another type.
        let mut features = HemFeatures::new();
        let mut feature = features.add(flat_input()).unwrap();
        {
            let definition = feature.definition_mut();
            assert_eq!(definition.flat_length().unwrap(), &real(2.0));
            assert_eq!(
                definition.open_gap().unwrap_err().message(),
                "This hem feature is not an open hem"
            );
            assert_eq!(
                definition.rolled_radius().unwrap_err().message(),
                "This hem feature is not a rolled hem"
            );
            assert_eq!(
                definition.teardrop_length().unwrap_err().message(),
                "This hem feature is not a teardrop hem"
            );
            assert_eq!(
                definition.rope_gap().unwrap_err().message(),
                "This hem feature is not a rope hem"
            );
            assert_eq!(
                definition.double_setback().unwrap_err().message(),
                "This hem feature is not a double hem"
            );
        }

        // Redefine to a double hem: the double members read, the flat one throws.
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
        let definition = feature.definition_mut();
        assert_eq!(definition.double_gap().unwrap(), &real(0.2));
        assert_eq!(definition.double_length().unwrap(), &real(3.0));
        assert_eq!(definition.double_setback().unwrap(), &real(0.5));
        assert_eq!(
            definition.flat_length().unwrap_err().message(),
            "This hem feature is not a flat hem"
        );
        // The hemEdge survived the redefine (§8.3: no edge argument).
        assert_eq!(definition.hem_edge(), edge());
    }

    #[test]
    fn definition_bend_position_never_rejects_and_normalizes() {
        // §8.5: the definition setter stores 4 for TangentToSide and 3 for any other
        // value, without an error; the getter returns the stored normalized value.
        let mut features = HemFeatures::new();
        let mut feature = features.add(flat_input()).unwrap();
        let definition = feature.definition_mut();
        assert!(definition.set_bend_position_type(BendPositionTypes::TangentToSide));
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::TangentToSide
        );
        assert!(definition.set_bend_position_type(BendPositionTypes::Legacy));
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::StartEdge
        );
        assert!(definition.set_bend_position_type(BendPositionTypes::Outside));
        assert_eq!(
            definition.bend_position_type(),
            BendPositionTypes::StartEdge
        );
        // isFlipped and hemEdge get/set (§8.4).
        assert!(definition.set_is_flipped(true));
        assert!(definition.is_flipped());
        assert!(definition.set_hem_edge(EdgeId::new(3)));
        assert_eq!(definition.hem_edge(), EdgeId::new(3));
    }

    #[test]
    fn redefine_refuses_the_same_values_as_the_setters() {
        // §1.10: the redefineAs* members build the same request and refuse the same
        // values. A failed call changes nothing (U-70 modeled).
        let mut features = HemFeatures::new();
        let mut feature = features.add(flat_input()).unwrap();
        let err = feature
            .redefine_as_open_hem(None, Some(real(0.2)), false, BendPositionTypes::StartEdge)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid length argument");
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
        assert_eq!(err.message(), "Invalid bendPositionType argument");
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
        assert_eq!(feature.definition().teardrop_radius().unwrap(), &real(0.5));
        assert_eq!(feature.definition().teardrop_length().unwrap(), &real(2.0));
        assert_eq!(feature.definition().teardrop_gap().unwrap(), &real(0.2));
    }

    #[test]
    fn collection_naming_and_lookup() {
        // Base name "Hem" verified from the name resolver; first plain, nth is
        // Hem{n} per the flange convention; itemByName exact.
        let mut features = HemFeatures::new();
        let first = features.add(flat_input()).unwrap();
        assert_eq!(first.name(), "Hem");
        let mut second_input = features.create_hem_feature_input();
        assert!(
            second_input
                .set_rope_hem(
                    Some(edge()),
                    Some(real(2.0)),
                    Some(real(0.2)),
                    Some(real(0.5)),
                    false,
                    BendPositionTypes::StartEdge
                )
                .unwrap()
        );
        let second = features.add(second_input).unwrap();
        assert_eq!(second.name(), "Hem2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("hem").is_none());
        assert!(features.item_by_name("Hem2").is_some());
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
            Some("SM_HEM_FLAT_INVALID_INPUTS")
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
        // test (bend 3/4 and T ≥ ε) applies and overwrites with 125.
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
            Some("SM_HEM_OPEN_INVALID_INPUTS")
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
            Some("SM_COMPUTE_FLANGE_PROFILE")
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
            Some("SM_COMPUTE_FLANGE_PROFILE")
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
            Some("SM_HEM_ROLLED_INVALID_INPUTS")
        );
        assert_eq!(
            hem_compute_check(
                HemFeatureDefinitionTypes::Rolled,
                &vals(0.0, 0.0, 0.5, 0.0, 0.0),
                thickness,
                BendPositionTypes::StartEdge,
                eps
            ),
            Some("SM_HEM_ROLLED_INVALID_INPUTS")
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
            Some("SM_COMPUTE_FLANGE_PROFILE")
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
            Some("SM_HEM_ROPE_INVALID_INPUTS")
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
            Some("SM_HEM_ROPE_INVALID_INPUTS")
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
            Some("SM_HEM_ROPE_INVALID_INPUTS")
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
            Some("SM_HEM_TEARDROP_INVALID_INPUTS")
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
            Some("SM_HEM_TEARDROP_INVALID_INPUTS")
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
            Some("SM_HEM_TEARDROP_INVALID_INPUTS")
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
            Some("SM_HEM_DOUBLE_INVALID_INPUTS")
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
            Some("SM_HEM_DOUBLE_INVALID_INPUTS")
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
            Some("SM_COMPUTE_FLANGE_PROFILE")
        );
    }
}

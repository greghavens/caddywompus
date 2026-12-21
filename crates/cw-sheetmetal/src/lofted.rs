//! §7 Lofted flange: the [`LoftedFlangeFeatures`] collection, the
//! [`LoftedFlangeFeatureInput`] the factory produces, the created
//! [`LoftedFlangeFeature`], the U-35 facet gate and the U-33 compute gate.
//!
//! `createInput` takes exactly two profiles (start, then end); the input's `profiles`
//! setter (shared with the feature's) checks up front: exactly two entries, none null,
//! and a matching pair (two open or both closed). The U-35 executor gate makes `add`
//! fail unless one of the four `setFacetControlBy*` setters was called: a new input has
//! type ChordTolerance and **no** value, and the executor throws
//! "Facet control must be set before executing" (code 3) while that holds.
//!
//! The facet setters take a nullable `ValueInput`. On the input they check only for null
//! and store type and value, ignoring the forming type (U-35, §7.2); on the feature they
//! throw the verified "Invalid … argument" literals (§7.3) and delegate through the
//! input's setters (`180b08d20` …). A facet number given as a real is truncated to an
//! integer before the kernel sees it; the kernel does not range-check it (0 and 1001
//! both compute, §22.1).
//!
//! Unlike base and contour flanges, Join/Cut/Intersect operations **succeed** for a
//! lofted flange (§22.1 measured) — there is no operation rejection on this input.
//!
//! Units: lengths in cm, angles in radians (§1.5).

use cw_features::ValueInput;
use cw_features::extrude::ProfileId;

use crate::enums::{
    FeatureOperations, FlangeOrientations, LoftedFlangeFacetControlTypes, LoftedFlangeFormingTypes,
};
use crate::error::{SheetMetalError, failure};
use crate::overrides::BendRadiusOverride;

/// §7.2: the null-array literal of the profiles setter.
const PROFILES_NULL_MSG: &str = "Invalid profiles argument";
/// §7.2: the wrong-count literal of the profiles setter.
const PROFILES_COUNT_MSG: &str = "Lofted flange requires exactly two profiles";
/// §7.2: the null-element literal of the profiles setter.
const PROFILES_NULL_ENTRY_MSG: &str = "Profiles array contains null entries";
/// §7.2: the mixed-pair literal of the pair check.
const PROFILES_MIXED_MSG: &str =
    "All profiles must be of the same type: either both open or both closed";
/// §7.2 (U-35): the executor gate literal of `add`.
const FACET_GATE_MSG: &str = "Facet control must be set before executing";
/// §7.3: the null-check literals of the feature facet setters.
const CHORD_TOLERANCE_MSG: &str = "Invalid chordTolerance argument";
const FACET_ANGLE_MSG: &str = "Invalid facetAngle argument";
const FACET_DISTANCE_MSG: &str = "Invalid facetDistance argument";
const FACET_NUMBER_MSG: &str = "Invalid facetNumber argument";

/// Identity of a created lofted-flange feature, allocated by [`LoftedFlangeFeatures::add`].
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LoftedFlangeId(u32);

impl LoftedFlangeId {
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

/// §7.1/§7.2 the profiles pair check the kernel runs on the two resolved profiles: the
/// pair must be two open or two closed; a mixed pair is rejected with the verified
/// literal. `start_closed`/`end_closed` come from the profile geometry (a `Circle`
/// profile is closed; an open polygon is open; §7.1). Returns the literal for a mixed
/// pair, `None` for a matching pair.
///
/// The collection cannot inspect [`ProfileId`] geometry, so the caller resolves the
/// closedness and runs this check (UNCERTAIN SM-25).
#[must_use]
pub fn lofted_pair_check(start_closed: bool, end_closed: bool) -> Option<&'static str> {
    (start_closed != end_closed).then_some(PROFILES_MIXED_MSG)
}

/// §7.1 U-33: `Na::LoftedFlangeComputeUtil::createSmiDevLoftBody` proceeds only when it
/// receives **exactly two** profile bodies; any other count — or a profile body that
/// yields no wire — adds [`failure::LOFT_MIN_PROFILES_NOT_MEET`] and the feature fails
/// to compute. Three or more profiles can never produce a lofted flange, whatever the
/// API setters accept. The two-circle case computes (§22.1).
///
/// The same kernel function shifts the loft's thickness offset by half the thickness
/// when the thickness location is the centered value — compute behaviour, not modeled.
#[must_use]
pub fn loft_min_profiles_check(profile_body_count: usize) -> Option<&'static str> {
    (profile_body_count != 2).then_some(failure::LOFT_MIN_PROFILES_NOT_MEET)
}

/// The facet-control value the request carries: a facet number given as a real is
/// **truncated** to an integer before NaFusion10 sees it (§7.2, `LoftedFlangeRequest::setFacetNumber`).
/// The kernel does not range-check the count, so the documented 1..1000 range is not
/// enforced at set time (0 and 1001 both compute, §22.1). An expression is stored
/// untruncated — whether the kernel truncates after evaluating it is unverified
/// (UNCERTAIN SM-26).
fn facet_number_value(value: ValueInput) -> ValueInput {
    match value {
        ValueInput::Real(number) => ValueInput::Real(number.trunc()),
        other => other,
    }
}

/// The profiles-setter checks (§7.2), in the verified order: null array → wrong count →
/// null elements. A null array or a wrong count is rejected before anything changes;
/// otherwise the stored list is cleared and refilled entry by entry, so a null entry
/// leaves the already-refilled prefix stored (§1.10, `1807353a0`). The
/// matching-pair check needs profile geometry and lives in [`lofted_pair_check`].
fn profiles_set_check(
    target: &mut Vec<ProfileId>,
    profiles: &Option<Vec<Option<ProfileId>>>,
) -> Result<(), SheetMetalError> {
    let Some(profiles) = profiles else {
        return Err(SheetMetalError::BadApi(PROFILES_NULL_MSG));
    };
    if profiles.len() != 2 {
        return Err(SheetMetalError::BadApi(PROFILES_COUNT_MSG));
    }
    target.clear();
    for entry in profiles {
        match entry {
            Some(id) => target.push(*id),
            None => return Err(SheetMetalError::BadApi(PROFILES_NULL_ENTRY_MSG)),
        }
    }
    Ok(())
}

/// §7.3 `facetControlParameter`: the parameter a lofted-flange feature exposes for its
/// facet control — null for DieForm (§7.2, §7.3). Its meaning depends on
/// `facetControlType`: chord distance (cm), facet angle (rad), facet edge length (cm)
/// or facet count (unitless integer; documented 1..1000, not enforced).
///
/// Fusion exposes this as a `ModelParameter` — a named (`d<N>`) registry-owned object;
/// this crate models the value and its role units only (UNCERTAIN SM-27).
#[derive(Clone, Debug, PartialEq)]
pub struct LoftedFacetParameter {
    value: f64,
    units: &'static str,
}

impl LoftedFacetParameter {
    /// The parameter value in internal units (cm, rad or unitless count).
    #[must_use]
    pub const fn value(&self) -> f64 {
        self.value
    }

    /// The expected unit string of the parameter's meaning: `cm` for lengths, `rad` for
    /// the facet angle, empty for the unitless facet count.
    #[must_use]
    pub const fn units(&self) -> &'static str {
        self.units
    }
}

/// The units string of a facet control type (the `facetControlParameter` role).
fn facet_units(control: LoftedFlangeFacetControlTypes) -> &'static str {
    match control {
        LoftedFlangeFacetControlTypes::ChordTolerance
        | LoftedFlangeFacetControlTypes::FacetDistance => "cm",
        LoftedFlangeFacetControlTypes::FacetAngle => "rad",
        LoftedFlangeFacetControlTypes::FacetNumber => "",
    }
}

// ---------------------------------------------------------------------------
// §7.2 LoftedFlangeFeatureInput
// ---------------------------------------------------------------------------

/// [`LoftedFlangeFeatureInput`]: the `createInput` product (§7.1, §7.2).
///
/// Defaults on the new input (§6.1 pattern, §7.2): `orientation` = SideOne,
/// `formingType` = BrakeForm, `facetControlType` = ChordTolerance **with no value** (a
/// `setFacetControlBy*` call is required before `add`, U-35), `operation` = NewBody,
/// bend-radius override off.
#[derive(Clone, Debug)]
pub struct LoftedFlangeFeatureInput {
    profiles: Vec<ProfileId>,
    orientation: FlangeOrientations,
    forming_type: LoftedFlangeFormingTypes,
    facet_control: LoftedFlangeFacetControlTypes,
    facet_value: Option<ValueInput>,
    operation: FeatureOperations,
    bend_radius_override: BendRadiusOverride,
}

impl LoftedFlangeFeatureInput {
    /// `createInput(profiles)` (§7.1): exactly two profiles in order (start, then end),
    /// a matching pair (two open or two closed), each on its own plane. The typed
    /// signature cannot express a wrong count, a null element or a mixed pair; those
    /// checks live in [`profiles_set_check`] and [`lofted_pair_check`].
    pub fn new(profile_start: ProfileId, profile_end: ProfileId) -> Self {
        Self {
            profiles: vec![profile_start, profile_end],
            orientation: FlangeOrientations::SideOne,
            forming_type: LoftedFlangeFormingTypes::BrakeForm,
            facet_control: LoftedFlangeFacetControlTypes::ChordTolerance,
            facet_value: None,
            operation: FeatureOperations::NewBody,
            bend_radius_override: BendRadiusOverride::input(),
        }
    }

    /// `profiles` (§7.2): ordered, start then end.
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§7.2): the null array, the wrong count and the null entries are
    /// rejected with the verified literals, in that order; a null array or a wrong
    /// count leaves the stored list unchanged, a null entry leaves the refilled
    /// prefix stored (§1.10). The matching-pair check needs profile geometry and is
    /// [`lofted_pair_check`]. A null array, a one-entry array and an array with a
    /// null element all fail with code 3.
    pub fn set_profiles(
        &mut self,
        profiles: Option<Vec<Option<ProfileId>>>,
    ) -> Result<bool, SheetMetalError> {
        profiles_set_check(&mut self.profiles, &profiles)?;
        Ok(true)
    }

    /// `orientation` (§7.2): default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§7.2). The enum cannot represent out-of-range values; no
    /// literal is verified for them (UNCERTAIN SM-24 covers the flange family).
    pub const fn set_orientation(&mut self, orientation: FlangeOrientations) -> bool {
        self.orientation = orientation;
        true
    }

    /// `formingType` (§7.2): BrakeForm or DieForm; default BrakeForm.
    #[must_use]
    pub const fn forming_type(&self) -> LoftedFlangeFormingTypes {
        self.forming_type
    }

    /// `setFormingType` (§7.2): no range check is verified.
    pub const fn set_forming_type(&mut self, forming_type: LoftedFlangeFormingTypes) -> bool {
        self.forming_type = forming_type;
        true
    }

    /// `facetControlType` (§7.2): get only — changed through the four facet setters.
    /// Default ChordTolerance; ignored for DieForm by the compute.
    #[must_use]
    pub const fn facet_control(&self) -> LoftedFlangeFacetControlTypes {
        self.facet_control
    }

    /// The stored facet value, when a `setFacetControlBy*` setter ran (U-35: a new
    /// input has none, which is what the executor gate of [`LoftedFlangeFeatures::add`]
    /// rejects).
    #[must_use]
    pub fn facet_value(&self) -> Option<&ValueInput> {
        self.facet_value.as_ref()
    }

    /// `setFacetControlByChordTolerance(chordTolerance)` (§7.2): stores the type and
    /// value; the input ignores the forming type (U-35). A null argument is rejected —
    /// the raw setter returns false; the logged literal was not captured (UNCERTAIN
    /// SM-26).
    pub fn set_facet_control_by_chord_tolerance(&mut self, value: Option<ValueInput>) -> bool {
        let Some(value) = value else {
            return false;
        };
        self.facet_control = LoftedFlangeFacetControlTypes::ChordTolerance;
        self.facet_value = Some(value);
        true
    }

    /// `setFacetControlByFacetAngle(facetAngle)` (§7.2): radians; null → false.
    pub fn set_facet_control_by_facet_angle(&mut self, value: Option<ValueInput>) -> bool {
        let Some(value) = value else {
            return false;
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetAngle;
        self.facet_value = Some(value);
        true
    }

    /// `setFacetControlByFacetDistance(facetDistance)` (§7.2): length; null → false.
    pub fn set_facet_control_by_facet_distance(&mut self, value: Option<ValueInput>) -> bool {
        let Some(value) = value else {
            return false;
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetDistance;
        self.facet_value = Some(value);
        true
    }

    /// `setFacetControlByFacetNumber(facetNumber)` (§7.2): unitless integer, documented
    /// 1..1000 but not enforced; a real is truncated before the kernel sees it. Null →
    /// false.
    pub fn set_facet_control_by_facet_number(&mut self, value: Option<ValueInput>) -> bool {
        let Some(value) = value else {
            return false;
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetNumber;
        self.facet_value = Some(facet_number_value(value));
        true
    }

    /// `operation` (§7.2): default NewBody.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `setOperation` (§7.2): unlike base and contour flanges, Join, Cut and Intersect
    /// are **accepted** on this input (§22.1 measured: they compute). NewComponent is
    /// allowed in a hybrid design.
    pub const fn set_operation(&mut self, operation: FeatureOperations) -> bool {
        self.operation = operation;
        true
    }

    /// `bendRadiusOverride` (§7.2): get; default off. The mut accessor mirrors
    /// [`crate::overrides::BendRadiusOverride`]'s own setters, which the API exposes
    /// through the handle.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override (see [`Self::bend_radius_override`]).
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }
}

// ---------------------------------------------------------------------------
// §7.3 LoftedFlangeFeature
// ---------------------------------------------------------------------------

/// [`LoftedFlangeFeature`]: the created lofted-flange feature (§7.3).
///
/// Fusion edits an existing feature through an edit request and a timeline roll-back;
/// this standalone model has no timeline, so the edit setters apply immediately
/// (UNCERTAIN SM-27 covers the roll-back and DieForm residues of U-69).
#[derive(Clone, Debug)]
pub struct LoftedFlangeFeature {
    id: LoftedFlangeId,
    name: String,
    profiles: Vec<ProfileId>,
    orientation: FlangeOrientations,
    forming_type: LoftedFlangeFormingTypes,
    facet_control: LoftedFlangeFacetControlTypes,
    facet_value: Option<ValueInput>,
    operation: FeatureOperations,
    bend_radius_override: BendRadiusOverride,
}

impl LoftedFlangeFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> LoftedFlangeId {
        self.id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `profiles` (§7.3): get/set (roll-back).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§7.3): the same up-front checks as the input's setter (§7.2):
    /// null array, wrong count, null entries, in that order; a null entry leaves the
    /// refilled prefix stored (§1.10).
    pub fn set_profiles(
        &mut self,
        profiles: Option<Vec<Option<ProfileId>>>,
    ) -> Result<bool, SheetMetalError> {
        profiles_set_check(&mut self.profiles, &profiles)?;
        Ok(true)
    }

    /// `orientation` (§7.3): get/set (roll-back).
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§7.3).
    pub const fn set_orientation(&mut self, orientation: FlangeOrientations) -> bool {
        self.orientation = orientation;
        true
    }

    /// `formingType` (§7.3): get/set (roll-back).
    #[must_use]
    pub const fn forming_type(&self) -> LoftedFlangeFormingTypes {
        self.forming_type
    }

    /// `setFormingType` (§7.3).
    pub const fn set_forming_type(&mut self, forming_type: LoftedFlangeFormingTypes) -> bool {
        self.forming_type = forming_type;
        true
    }

    /// `facetControlType` (§7.3): get only.
    #[must_use]
    pub const fn facet_control(&self) -> LoftedFlangeFacetControlTypes {
        self.facet_control
    }

    /// `facetControlParameter` (§7.3): null for DieForm; otherwise the stored value
    /// with the role units of the facet control type.
    #[must_use]
    pub fn facet_control_parameter(&self) -> Option<LoftedFacetParameter> {
        if self.forming_type == LoftedFlangeFormingTypes::DieForm {
            return None;
        }
        let value = match &self.facet_value {
            Some(ValueInput::Real(value)) => *value,
            // An expression has no standalone value here (UNCERTAIN SM-27).
            Some(_) | None => return None,
        };
        Some(LoftedFacetParameter {
            value,
            units: facet_units(self.facet_control),
        })
    }

    /// The stored facet value (the input snapshot the feature was created from plus the
    /// edits applied through the facet setters).
    #[must_use]
    pub fn facet_value(&self) -> Option<&ValueInput> {
        self.facet_value.as_ref()
    }

    /// `setFacetControlByChordTolerance(chordTolerance)` (§7.3): roll-back edit; a null
    /// argument throws the verified literal (code 3). The call delegates through the
    /// input's setter (`180b08d20` …); the DieForm residue of U-69 is registered in
    /// UNCERTAIN SM-27.
    pub fn set_facet_control_by_chord_tolerance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let Some(value) = value else {
            return Err(SheetMetalError::BadApi(CHORD_TOLERANCE_MSG));
        };
        self.facet_control = LoftedFlangeFacetControlTypes::ChordTolerance;
        self.facet_value = Some(value);
        Ok(true)
    }

    /// `setFacetControlByFacetAngle(facetAngle)` (§7.3): roll-back edit.
    pub fn set_facet_control_by_facet_angle(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let Some(value) = value else {
            return Err(SheetMetalError::BadApi(FACET_ANGLE_MSG));
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetAngle;
        self.facet_value = Some(value);
        Ok(true)
    }

    /// `setFacetControlByFacetDistance(facetDistance)` (§7.3): roll-back edit.
    pub fn set_facet_control_by_facet_distance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let Some(value) = value else {
            return Err(SheetMetalError::BadApi(FACET_DISTANCE_MSG));
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetDistance;
        self.facet_value = Some(value);
        Ok(true)
    }

    /// `setFacetControlByFacetNumber(facetNumber)` (§7.3): roll-back edit; the real is
    /// truncated before the kernel sees it (§7.2).
    pub fn set_facet_control_by_facet_number(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let Some(value) = value else {
            return Err(SheetMetalError::BadApi(FACET_NUMBER_MSG));
        };
        self.facet_control = LoftedFlangeFacetControlTypes::FacetNumber;
        self.facet_value = Some(facet_number_value(value));
        Ok(true)
    }

    /// `operation` (§7.3): get only (read-only on the feature).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `bendRadiusOverride` (§7.3): get; the mut accessor mirrors the override's own
    /// setters.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override (see [`Self::bend_radius_override`]).
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }
}

// ---------------------------------------------------------------------------
// §7.1 LoftedFlangeFeatures
// ---------------------------------------------------------------------------

/// §7.1 LoftedFlangeFeatures: the lofted-flange collection with the `createInput`
/// factory and `add`.
///
/// The collection lists features in creation order; `itemByName` is an exact match
/// (§6.1 pattern). The naming counter follows the flange convention (first plain, nth is
/// `LoftedFlange{n}`); the exact counter semantics are UNCERTAIN SM-21.
#[derive(Clone, Debug, Default)]
pub struct LoftedFlangeFeatures {
    features: Vec<LoftedFlangeFeature>,
    count: u32,
}

impl LoftedFlangeFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§7.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§7.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&LoftedFlangeFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§7.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&LoftedFlangeFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(profiles)` (§7.1): exactly two profiles, start then end.
    #[must_use]
    pub fn create_input(
        &self,
        profile_start: ProfileId,
        profile_end: ProfileId,
    ) -> LoftedFlangeFeatureInput {
        LoftedFlangeFeatureInput::new(profile_start, profile_end)
    }

    /// `add(input)` (§7.1): the U-35 facet gate is the only verified executor check —
    /// `BadApiCallError` "Facet control must be set before executing" (code 3) while
    /// the facet control is still the default ChordTolerance with no value. Join/Cut/
    /// Intersect operations succeed (§22.1, unlike base/contour). The geometry failures
    /// (`LOFTED_FLANGE_UNABLE_BUILD_WIRE_BODY`, `LoftedFlangeInvalidSelection`,
    /// `LoftedFlangeUnableToMergeSketchProfiles`) are compute status IDs; the count
    /// gate is [`loft_min_profiles_check`].
    pub fn add(
        &mut self,
        input: LoftedFlangeFeatureInput,
    ) -> Result<LoftedFlangeFeature, SheetMetalError> {
        // U-35: type still ChordTolerance with no value.
        if input.facet_control == LoftedFlangeFacetControlTypes::ChordTolerance
            && input.facet_value.is_none()
        {
            return Err(SheetMetalError::BadApi(FACET_GATE_MSG));
        }
        self.count += 1;
        let name = if self.count <= 1 {
            "LoftedFlange".to_owned()
        } else {
            format!("LoftedFlange{}", self.count)
        };
        let feature = LoftedFlangeFeature {
            id: LoftedFlangeId::new(self.features.len() as u32),
            name,
            profiles: input.profiles,
            orientation: input.orientation,
            forming_type: input.forming_type,
            facet_control: input.facet_control,
            facet_value: input.facet_value,
            operation: input.operation,
            bend_radius_override: input.bend_radius_override,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§7.1/§7.2 defaults, the profiles setter order, the U-35
// facet gate, facet-number truncation, the feature literals, the U-33 compute gate)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{Component, FeatureErrorCode};
    use cw_math::{Point3, Vector3};

    /// Real profile ids through `Component::add_profile` (ProfileId has no public
    /// constructor outside `cw-features`).
    fn profile_ids(count: usize) -> Vec<ProfileId> {
        let mut component = Component::new();
        (0..count)
            .map(|_| {
                component.add_profile(ProfileGeometry {
                    normal: Vector3::new(0.0, 0.0, 1.0),
                    origin: Point3::ORIGIN,
                    shape: ProfileShape::Circle {
                        center: Point3::ORIGIN,
                        radius: 1.0,
                    },
                })
            })
            .collect()
    }

    fn two_profiles() -> (ProfileId, ProfileId) {
        let ids = profile_ids(2);
        (ids[0], ids[1])
    }

    fn ready_input() -> LoftedFlangeFeatureInput {
        let (start, end) = two_profiles();
        let mut input = LoftedFlangeFeatures::new().create_input(start, end);
        input.set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)));
        input
    }

    #[test]
    fn input_defaults() {
        // §7.1/§7.2 defaults: SideOne, BrakeForm, ChordTolerance with no value,
        // NewBody, override off.
        let (start, end) = two_profiles();
        let input = LoftedFlangeFeatureInput::new(start, end);
        assert_eq!(input.orientation(), FlangeOrientations::SideOne);
        assert_eq!(input.forming_type(), LoftedFlangeFormingTypes::BrakeForm);
        assert_eq!(
            input.facet_control(),
            LoftedFlangeFacetControlTypes::ChordTolerance
        );
        assert!(input.facet_value().is_none());
        assert_eq!(input.operation(), FeatureOperations::NewBody);
        assert!(!input.bend_radius_override().is_overridden());
        assert_eq!(input.profiles(), &[start, end][..]);
    }

    #[test]
    fn facet_gate_blocks_add_until_a_setter_runs() {
        // U-35: a new input has ChordTolerance and no value; add throws the gate
        // literal (code 3).
        let (start, end) = two_profiles();
        let mut features = LoftedFlangeFeatures::new();
        let input = features.create_input(start, end);
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Facet control must be set before executing");

        // Any one of the four setters satisfies the gate.
        let mut input = features.create_input(start, end);
        assert!(input.set_facet_control_by_chord_tolerance(Some(ValueInput::Real(0.1))));
        assert_eq!(
            input.facet_control(),
            LoftedFlangeFacetControlTypes::ChordTolerance
        );
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(0.1)));
        let feature = features.add(input).unwrap();
        assert_eq!(feature.name(), "LoftedFlange");
    }

    #[test]
    fn input_facet_setters_null_returns_false_and_stores_nothing() {
        // §7.2: the input setters check only for null; null stores nothing (the
        // logged literal was not captured, UNCERTAIN SM-26).
        let mut input = ready_input();
        assert!(!input.set_facet_control_by_chord_tolerance(None));
        assert!(!input.set_facet_control_by_facet_angle(None));
        assert!(!input.set_facet_control_by_facet_distance(None));
        assert!(!input.set_facet_control_by_facet_number(None));
        // The last successful setter's value survives.
        assert_eq!(
            input.facet_control(),
            LoftedFlangeFacetControlTypes::FacetNumber
        );
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(8.0)));
    }

    #[test]
    fn facet_number_is_truncated_and_not_range_checked() {
        // §7.2: a real facet number is truncated before the kernel sees it; 0 and 1001
        // both compute (§22.1), so the setter does not range-check.
        let mut input = ready_input();
        input.set_facet_control_by_facet_number(Some(ValueInput::Real(3.7)));
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(3.0)));
        assert!(input.set_facet_control_by_facet_number(Some(ValueInput::Real(0.0))));
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(0.0)));
        assert!(input.set_facet_control_by_facet_number(Some(ValueInput::Real(1001.0))));
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(1001.0)));
    }

    #[test]
    fn profiles_setter_check_order() {
        // §7.2/§1.10: null array → wrong count → null entries, verified literals.
        // A null array or a wrong count is rejected before anything changes; the
        // stored list is otherwise cleared and refilled entry by entry, so a null
        // entry leaves the refilled prefix stored.
        let (a, b) = two_profiles();
        let mut input = LoftedFlangeFeatures::new().create_input(a, b);

        let err = input.set_profiles(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid profiles argument");
        assert_eq!(input.profiles(), &[a, b][..]);

        let err = input.set_profiles(Some(vec![Some(a)])).unwrap_err();
        assert_eq!(err.message(), "Lofted flange requires exactly two profiles");
        assert_eq!(input.profiles(), &[a, b][..]);

        let err = input.set_profiles(Some(vec![None, None])).unwrap_err();
        assert_eq!(err.message(), "Profiles array contains null entries");
        assert!(input.profiles().is_empty());

        // A null second entry leaves only the first profile stored (§1.10).
        let err = input.set_profiles(Some(vec![Some(a), None])).unwrap_err();
        assert_eq!(err.message(), "Profiles array contains null entries");
        assert_eq!(input.profiles(), &[a][..]);

        // A successful set replaces the list.
        assert!(input.set_profiles(Some(vec![Some(a), Some(b)])).unwrap());
        assert_eq!(input.profiles(), &[a, b][..]);
    }

    #[test]
    fn pair_and_min_profiles_checks() {
        // §7.2 pair check: a mixed pair is rejected, a matching pair accepted.
        assert_eq!(
            lofted_pair_check(true, false),
            Some("All profiles must be of the same type: either both open or both closed")
        );
        assert_eq!(lofted_pair_check(true, true), None);
        assert_eq!(lofted_pair_check(false, false), None);

        // §7.1 U-33: exactly two profile bodies compute.
        assert_eq!(loft_min_profiles_check(2), None);
        assert_eq!(
            loft_min_profiles_check(1),
            Some("LOFT_MIN_PROFILES_NOT_MEET")
        );
        assert_eq!(
            loft_min_profiles_check(3),
            Some("LOFT_MIN_PROFILES_NOT_MEET")
        );
    }

    #[test]
    fn feature_facet_setters_carry_the_null_literals() {
        // §7.3: the feature-side setters throw the verified literals on null.
        type FacetSetter =
            fn(&mut LoftedFlangeFeature, Option<ValueInput>) -> Result<bool, SheetMetalError>;
        let mut features = LoftedFlangeFeatures::new();
        let mut feature = features.add(ready_input()).unwrap();
        let cases: &[(&str, FacetSetter)] = &[
            (
                "Invalid chordTolerance argument",
                LoftedFlangeFeature::set_facet_control_by_chord_tolerance,
            ),
            (
                "Invalid facetAngle argument",
                LoftedFlangeFeature::set_facet_control_by_facet_angle,
            ),
            (
                "Invalid facetDistance argument",
                LoftedFlangeFeature::set_facet_control_by_facet_distance,
            ),
            (
                "Invalid facetNumber argument",
                LoftedFlangeFeature::set_facet_control_by_facet_number,
            ),
        ];
        for (literal, setter) in cases {
            let err = setter(&mut feature, None).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), *literal);
            // The failed call changes nothing.
            assert_eq!(feature.facet_value(), Some(&ValueInput::Real(8.0)));
        }
        // A present argument edits the type and value (roll-back applies immediately
        // in this standalone model); chord tolerance is not truncated.
        assert!(
            feature
                .set_facet_control_by_chord_tolerance(Some(ValueInput::Real(2.5)))
                .unwrap()
        );
        assert_eq!(feature.facet_value(), Some(&ValueInput::Real(2.5)));
        assert_eq!(
            feature.facet_control(),
            LoftedFlangeFacetControlTypes::ChordTolerance
        );
    }

    #[test]
    fn facet_parameter_is_null_for_die_form() {
        // §7.3: facetControlParameter is null for DieForm; otherwise value + role units.
        let mut features = LoftedFlangeFeatures::new();
        let mut feature = features.add(ready_input()).unwrap();
        let parameter = feature.facet_control_parameter().unwrap();
        assert_eq!(parameter.value(), 8.0);
        assert_eq!(parameter.units(), "");
        feature.set_forming_type(LoftedFlangeFormingTypes::DieForm);
        assert!(feature.facet_control_parameter().is_none());
        // The facet control type still reads back while DieForm (§7.2: ignored by the
        // compute, not cleared).
        assert_eq!(
            feature.facet_control(),
            LoftedFlangeFacetControlTypes::FacetNumber
        );
    }

    #[test]
    fn join_cut_intersect_are_accepted() {
        // §22.1: unlike base/contour, Join/Cut/Intersect succeed for a lofted flange.
        let mut features = LoftedFlangeFeatures::new();
        let mut input = features.create_input(two_profiles().0, two_profiles().1);
        input.set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)));
        assert!(input.set_operation(FeatureOperations::Join));
        assert_eq!(input.operation(), FeatureOperations::Join);
        let feature = features.add(input).unwrap();
        assert_eq!(feature.operation(), FeatureOperations::Join);

        let mut input = ready_input();
        assert!(input.set_operation(FeatureOperations::Cut));
        assert!(input.set_operation(FeatureOperations::Intersect));
        assert!(input.set_operation(FeatureOperations::NewComponent));
        let _ = features.add(input).unwrap();
    }

    #[test]
    fn collection_naming_and_lookup() {
        // §6.1-pattern naming: first plain, nth is LoftedFlange{n}; itemByName exact.
        let mut features = LoftedFlangeFeatures::new();
        let first = features.add(ready_input()).unwrap();
        assert_eq!(first.name(), "LoftedFlange");
        let second = features.add(ready_input()).unwrap();
        assert_eq!(second.name(), "LoftedFlange2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("loftedflange").is_none());
        assert!(features.item_by_name("LoftedFlange2").is_some());
        assert!(features.item(5).is_none());
        assert_eq!(first.id().index(), 0);
        assert_eq!(second.id().index(), 1);
    }
}

//! §7 Lofted flange: the [`LoftedFlangeFeatures`] collection, the
//! [`LoftedFlangeFeatureInput`] the factory produces, the created
//! [`LoftedFlangeFeature`], the U-35 facet gate and the U-33 compute gate.
//!
//! `createInput` takes exactly two profiles (start, then end); the input's `profiles`
//! setter (shared with the feature's) checks up front: exactly two entries, none null,
//! and a matching pair (two open or both closed). The U-35 executor gate makes `add`
//! fail unless one of the four `setFacetControlBy*` setters was called: a new input has
//! type ChordTolerance and **no** value, and the executor throws
//! `FACET_GATE_MSG` (code 3) while that holds.
//!
//! The facet setters take a nullable `ValueInput`. On the input they check only for null
//! and store type and value, ignoring the forming type (U-35, §7.2); on the feature they
//! fail with their "Invalid … argument" messages (§7.3) and delegate through the
//! input's setters. A facet number given as a real is truncated to an
//! integer before the kernel sees it; the kernel does not range-check it (0 and 1001
//! both compute, §22.1).
//!
//! Unlike base and contour flanges, Join/Cut/Intersect operations **succeed** for a
//! lofted flange (§22.1 measured) — there is no operation rejection on this input.
//!
//! Units: lengths in cm, angles in radians (§1.5).

use std::cell::RefCell;
use std::rc::Rc;

use cw_features::extrude::{ProfileId, ProfileShape};
use cw_features::{Component, ValueInput};

use crate::enums::{
    FeatureOperations, FlangeOrientations, LoftedFlangeFacetControlTypes, LoftedFlangeFormingTypes,
};
use crate::error::{SheetMetalError, failure};
use crate::overrides::{BendRadiusOverride, OverrideHost};
use crate::timeline::{CANNOT_BE_EDITED_MSG, NameClass, Timeline, TimelineObject};
use crate::value::{self, api};

/// §7.2: the null-array literal of the profiles setter.
const PROFILES_NULL_MSG: &str = "a lofted flange needs its profiles";
/// §7.2: the wrong-count literal of the profiles setter.
const PROFILES_COUNT_MSG: &str = "a lofted flange takes exactly two profiles";
/// §7.2: the null-element literal of the profiles setter.
const PROFILES_NULL_ENTRY_MSG: &str = "a lofted flange profile is missing";
/// §7.2: the mixed-pair literal of the pair check.
const PROFILES_MIXED_MSG: &str = "the two profiles must both be open or both be closed";
/// §7.2 (U-35): the executor gate literal of `add`.
const FACET_GATE_MSG: &str = "choose how the lofted flange is faceted before adding it";
/// §7.3: the null-check literals of the feature facet setters.
const CHORD_TOLERANCE_MSG: &str = "the chord tolerance needs a value";
const FACET_ANGLE_MSG: &str = "the facet angle needs a value";
const FACET_DISTANCE_MSG: &str = "the facet distance needs a value";
const FACET_NUMBER_MSG: &str = "the facet number needs a whole-number value";
/// A profile that does not resolve to geometry in the given component (a foreign or
/// unresolved profile): code 3.
const PROFILE_UNRESOLVED_MSG: &str = "profile does not resolve to geometry in this component";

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
/// pair must be two open or two closed; a mixed pair is rejected with the mixed-pair
/// literal. `start_closed`/`end_closed` come from the profile geometry (a `Circle`
/// profile is closed; an open polygon is open; §7.1). Returns the literal for a mixed
/// pair, `None` for a matching pair.
///
/// The factory and the profiles setters resolve the closedness through the component and
/// run this check before anything changes.
#[must_use]
pub fn lofted_pair_check(start_closed: bool, end_closed: bool) -> Option<&'static str> {
    (start_closed != end_closed).then_some(PROFILES_MIXED_MSG)
}

/// Whether a profile is closed, from its geometry in `component` (§7.1: a circle is
/// closed, a polygon carries its own flag). A profile that does not resolve there fails
/// with code 3.
fn profile_closed(component: &Component, id: ProfileId) -> Result<bool, SheetMetalError> {
    match component.profile(id).map(|geometry| &geometry.shape) {
        Some(ProfileShape::Circle { .. }) => Ok(true),
        Some(ProfileShape::Polygon { closed, .. }) => Ok(*closed),
        Some(ProfileShape::Unresolved) | None => {
            Err(SheetMetalError::BadApi(PROFILE_UNRESOLVED_MSG))
        }
    }
}

/// The §7.2 pair check over two profiles resolved in `component`: both must resolve, and
/// the pair must be two open or two closed profiles.
fn resolved_pair_check(
    component: &Component,
    start: ProfileId,
    end: ProfileId,
) -> Result<(), SheetMetalError> {
    let start_closed = profile_closed(component, start)?;
    let end_closed = profile_closed(component, end)?;
    lofted_pair_check(start_closed, end_closed)
        .map_or(Ok(()), |message| Err(SheetMetalError::BadApi(message)))
}

/// §7.1 U-33: the lofted-flange body build proceeds only when it
/// receives **exactly two** profile bodies; any other count — or a profile body that
/// yields no wire — adds [`failure::LOFT_TOO_FEW_PROFILES`] and the feature fails
/// to compute. Three or more profiles can never produce a lofted flange, whatever the
/// API setters accept. The two-circle case computes (§22.1).
///
/// The same build step shifts the loft's thickness offset by half the thickness
/// when the thickness location is the centered value — compute behaviour, not modeled.
#[must_use]
pub fn loft_min_profiles_check(profile_body_count: usize) -> Option<&'static str> {
    (profile_body_count != 2).then_some(failure::LOFT_TOO_FEW_PROFILES)
}

/// The facet-control value the request carries: a facet number given as a real is
/// **truncated** to an integer when the request is built (§7.2).
/// The kernel does not range-check the count, so the documented 1..1000 range is not
/// enforced at set time (0 and 1001 both compute, §22.1). A real that is not finite, or
/// whose truncation does not fit the integer count, is not a facet number (`None`). An
/// expression is stored untruncated — whether the kernel truncates after evaluating it is
/// unverified (UNCERTAIN SM-26).
/// Resolves a facet value the way the feature keeps it: a facet number is evaluated as a
/// unitless count and truncated toward zero (`2.7` → 2, `-2.7` → -2; strings too), and
/// must be finite and fit an integer count; the expression text is not kept. A chord
/// tolerance or facet distance must evaluate as a length and a facet angle as an angle;
/// they are kept as given.
fn resolve_facet(
    control: LoftedFlangeFacetControlTypes,
    value: &ValueInput,
) -> Result<ValueInput, SheetMetalError> {
    let (units, message) = match control {
        LoftedFlangeFacetControlTypes::ChordTolerance => (value::LENGTH, CHORD_TOLERANCE_MSG),
        LoftedFlangeFacetControlTypes::FacetDistance => (value::LENGTH, FACET_DISTANCE_MSG),
        LoftedFlangeFacetControlTypes::FacetAngle => (value::ANGLE, FACET_ANGLE_MSG),
        LoftedFlangeFacetControlTypes::FacetNumber => (value::UNITLESS, FACET_NUMBER_MSG),
    };
    let number = value::evaluate(value, units).ok_or(SheetMetalError::BadApi(message))?;
    if control != LoftedFlangeFacetControlTypes::FacetNumber {
        return Ok(value.clone());
    }
    let count = number.trunc();
    if !count.is_finite() || count.abs() > f64::from(i32::MAX) {
        return Err(SheetMetalError::BadApi(FACET_NUMBER_MSG));
    }
    Ok(ValueInput::Real(count))
}

/// The profiles-setter checks (§7.2), in this order: null array → wrong count →
/// matching pair → null elements. A null array, a wrong count or a mixed (or
/// unresolvable) pair of two present profiles is rejected before anything changes;
/// otherwise the stored list is cleared and refilled entry by entry, so a null entry
/// leaves the already-refilled prefix stored (§1.10).
fn profiles_set_check(
    component: &Component,
    target: &mut Vec<ProfileId>,
    profiles: &Option<Vec<Option<ProfileId>>>,
) -> Result<(), SheetMetalError> {
    let Some(profiles) = profiles else {
        return Err(SheetMetalError::BadApi(PROFILES_NULL_MSG));
    };
    if profiles.len() != 2 {
        return Err(SheetMetalError::BadApi(PROFILES_COUNT_MSG));
    }
    if let [Some(start), Some(end)] = profiles[..] {
        resolved_pair_check(component, start, end)?;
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
    /// signature cannot express a wrong count or a null element; the collection factory
    /// runs the pair check.
    fn new(profile_start: ProfileId, profile_end: ProfileId) -> Self {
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
    /// rejected with their messages, in that order; a null array or a wrong
    /// count leaves the stored list unchanged, a null entry leaves the refilled
    /// prefix stored (§1.10). The pair check resolves the two profiles in `component` and
    /// rejects a mixed or unresolvable pair before anything changes. A null array, a one-entry array and an array with a
    /// null element all fail with code 3.
    pub fn set_profiles(
        &mut self,
        component: &Component,
        profiles: Option<Vec<Option<ProfileId>>>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            profiles_set_check(component, &mut self.profiles, &profiles)?;
            Ok(true)
        })
    }

    /// `orientation` (§7.2): default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§7.2). The enum cannot represent out-of-range values; no
    /// message is confirmed for them (UNCERTAIN SM-24 covers the flange family).
    pub const fn set_orientation(&mut self, orientation: FlangeOrientations) -> bool {
        self.orientation = orientation;
        true
    }

    /// `formingType` (§7.2): BrakeForm or DieForm; default BrakeForm.
    #[must_use]
    pub const fn forming_type(&self) -> LoftedFlangeFormingTypes {
        self.forming_type
    }

    /// `setFormingType` (§7.2): no range check is known.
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

    /// Stores a facet control and its value as given: no unit or range check here, add
    /// resolves the value. A null value is refused with `message` (code 3).
    fn set_facet(
        &mut self,
        control: LoftedFlangeFacetControlTypes,
        value: Option<ValueInput>,
        message: &'static str,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let value = value.ok_or(SheetMetalError::BadApi(message))?;
            self.facet_control = control;
            self.facet_value = Some(value);
            Ok(true)
        })
    }

    /// `setFacetControlByChordTolerance(chordTolerance)` (§7.2): a length; the input
    /// ignores the forming type (U-35).
    ///
    /// # Errors
    /// A null value (code 3).
    pub fn set_facet_control_by_chord_tolerance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::ChordTolerance,
            value,
            CHORD_TOLERANCE_MSG,
        )
    }

    /// `setFacetControlByFacetAngle(facetAngle)` (§7.2): an angle.
    ///
    /// # Errors
    /// A null value (code 3).
    pub fn set_facet_control_by_facet_angle(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetAngle,
            value,
            FACET_ANGLE_MSG,
        )
    }

    /// `setFacetControlByFacetDistance(facetDistance)` (§7.2): a length.
    ///
    /// # Errors
    /// A null value (code 3).
    pub fn set_facet_control_by_facet_distance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetDistance,
            value,
            FACET_DISTANCE_MSG,
        )
    }

    /// `setFacetControlByFacetNumber(facetNumber)` (§7.2): a unitless count, stored as
    /// given; add truncates it (no range check: 0 and 1001 both compute).
    ///
    /// # Errors
    /// A null value (code 3).
    pub fn set_facet_control_by_facet_number(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetNumber,
            value,
            FACET_NUMBER_MSG,
        )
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

/// The one record every handle of a created lofted flange shares.
#[derive(Debug)]
struct LoftedFlangeRecord {
    id: LoftedFlangeId,
    name: String,
    timeline: TimelineObject,
    profiles: Vec<ProfileId>,
    orientation: FlangeOrientations,
    forming_type: LoftedFlangeFormingTypes,
    facet_control: LoftedFlangeFacetControlTypes,
    facet_value: Option<ValueInput>,
    operation: FeatureOperations,
    bend_radius_override: BendRadiusOverride,
}

/// [`LoftedFlangeFeature`]: the created lofted-flange feature (§7.3) — a handle onto the
/// one record the collection keeps, so the handle `add` returned, `item`, `itemByName` and
/// every clone see the same state.
///
/// The feature's setters edit an existing feature (§1.4, §1.10): the feature must be
/// rolled back to (code 3 otherwise), and a failed edit changes nothing (UNCERTAIN SM-27
/// covers the DieForm residue of U-69).
#[derive(Clone, Debug)]
pub struct LoftedFlangeFeature {
    record: Rc<RefCell<LoftedFlangeRecord>>,
}

impl LoftedFlangeFeature {
    /// The roll-back gate, then `edit` on the record.
    fn edit<R>(
        &self,
        edit: impl FnOnce(&mut LoftedFlangeRecord) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        api(|| {
            self.record
                .borrow()
                .timeline
                .edit_gate(CANNOT_BE_EDITED_MSG)?;
            edit(&mut self.record.borrow_mut())
        })
    }

    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> LoftedFlangeId {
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
        self.record.borrow().timeline.clone()
    }

    /// `canBeEdited`: the feature is rolled back to and not suppressed.
    #[must_use]
    pub fn can_be_edited(&self) -> bool {
        self.record.borrow().timeline.can_be_edited()
    }

    /// `profiles` (§7.3): get/set (roll-back).
    #[must_use]
    pub fn profiles(&self) -> Vec<ProfileId> {
        self.record.borrow().profiles.clone()
    }

    /// `setProfiles` (§7.3): after the roll-back gate, the same up-front checks as the
    /// input's setter (§7.2): null array, wrong count, matching pair (resolved in
    /// `component`), null entries, in that order; a null entry leaves the refilled prefix
    /// stored (§1.10).
    ///
    /// # Errors
    /// The roll-back gate or the setter's literals (code 3).
    pub fn set_profiles(
        &self,
        component: &Component,
        profiles: Option<Vec<Option<ProfileId>>>,
    ) -> Result<bool, SheetMetalError> {
        self.edit(|record| {
            profiles_set_check(component, &mut record.profiles, &profiles)?;
            Ok(true)
        })
    }

    /// `orientation` (§7.3): get/set (roll-back).
    #[must_use]
    pub fn orientation(&self) -> FlangeOrientations {
        self.record.borrow().orientation
    }

    /// `setOrientation` (§7.3): roll-back edit.
    ///
    /// # Errors
    /// The roll-back gate (code 3).
    pub fn set_orientation(
        &self,
        orientation: FlangeOrientations,
    ) -> Result<bool, SheetMetalError> {
        self.edit(|record| {
            record.orientation = orientation;
            Ok(true)
        })
    }

    /// `formingType` (§7.3): get/set (roll-back).
    #[must_use]
    pub fn forming_type(&self) -> LoftedFlangeFormingTypes {
        self.record.borrow().forming_type
    }

    /// `setFormingType` (§7.3): roll-back edit.
    ///
    /// # Errors
    /// The roll-back gate (code 3).
    pub fn set_forming_type(
        &self,
        forming_type: LoftedFlangeFormingTypes,
    ) -> Result<bool, SheetMetalError> {
        self.edit(|record| {
            record.forming_type = forming_type;
            Ok(true)
        })
    }

    /// `facetControlType` (§7.3): get only.
    #[must_use]
    pub fn facet_control(&self) -> LoftedFlangeFacetControlTypes {
        self.record.borrow().facet_control
    }

    /// `facetControlParameter` (§7.3): null for DieForm; otherwise the stored value in
    /// internal units with the role units of the facet control type. An expression is
    /// evaluated in its role's unit context (a facet count is truncated); null when there
    /// is no value or the expression does not evaluate.
    #[must_use]
    pub fn facet_control_parameter(&self) -> Option<LoftedFacetParameter> {
        let record = self.record.borrow();
        if record.forming_type == LoftedFlangeFormingTypes::DieForm {
            return None;
        }
        let units = match record.facet_control {
            LoftedFlangeFacetControlTypes::ChordTolerance
            | LoftedFlangeFacetControlTypes::FacetDistance => value::LENGTH,
            LoftedFlangeFacetControlTypes::FacetAngle => value::ANGLE,
            LoftedFlangeFacetControlTypes::FacetNumber => value::UNITLESS,
        };
        let mut value = value::evaluate(record.facet_value.as_ref()?, units)?;
        if record.facet_control == LoftedFlangeFacetControlTypes::FacetNumber {
            value = value.trunc();
        }
        Some(LoftedFacetParameter {
            value,
            units: facet_units(record.facet_control),
        })
    }

    /// The stored facet value (the input snapshot the feature was created from plus the
    /// edits applied through the facet setters).
    #[must_use]
    pub fn facet_value(&self) -> Option<ValueInput> {
        self.record.borrow().facet_value.clone()
    }

    /// The facet setters' shared edit: a null `value` is refused with `message` first, then
    /// the roll-back gate, then the value resolved as add resolves it becomes the stored
    /// value of `control`.
    fn set_facet(
        &self,
        control: LoftedFlangeFacetControlTypes,
        value: Option<ValueInput>,
        message: &'static str,
    ) -> Result<bool, SheetMetalError> {
        let Some(value) = value else {
            return api(|| Err(SheetMetalError::BadApi(message)));
        };
        self.edit(|record| {
            record.facet_value = Some(resolve_facet(control, &value)?);
            record.facet_control = control;
            Ok(true)
        })
    }

    /// `setFacetControlByChordTolerance(chordTolerance)` (§7.3): roll-back edit; a null
    /// argument fails with its message (code 3). The call delegates through the
    /// input's setter; the DieForm residue of U-69 is registered in
    /// UNCERTAIN SM-27.
    ///
    /// # Errors
    /// The roll-back gate or the null-argument literal (code 3).
    pub fn set_facet_control_by_chord_tolerance(
        &self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::ChordTolerance,
            value,
            CHORD_TOLERANCE_MSG,
        )
    }

    /// `setFacetControlByFacetAngle(facetAngle)` (§7.3): roll-back edit.
    ///
    /// # Errors
    /// The roll-back gate or the null-argument literal (code 3).
    pub fn set_facet_control_by_facet_angle(
        &self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetAngle,
            value,
            FACET_ANGLE_MSG,
        )
    }

    /// `setFacetControlByFacetDistance(facetDistance)` (§7.3): roll-back edit.
    ///
    /// # Errors
    /// The roll-back gate or the null-argument literal (code 3).
    pub fn set_facet_control_by_facet_distance(
        &self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetDistance,
            value,
            FACET_DISTANCE_MSG,
        )
    }

    /// `setFacetControlByFacetNumber(facetNumber)` (§7.3): roll-back edit; the real is
    /// truncated before the kernel sees it (§7.2). Null, or a real that is not finite or
    /// does not fit the integer count, fails with the facet-number message (code 3) and
    /// changes nothing.
    ///
    /// # Errors
    /// The roll-back gate or the facet-number literal (code 3).
    pub fn set_facet_control_by_facet_number(
        &self,
        value: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_facet(
            LoftedFlangeFacetControlTypes::FacetNumber,
            value,
            FACET_NUMBER_MSG,
        )
    }

    /// `operation` (§7.3): get only (read-only on the feature).
    #[must_use]
    pub fn operation(&self) -> FeatureOperations {
        self.record.borrow().operation
    }

    /// `bendRadiusOverride` (§7.3): the feature's override, a live view whose changes
    /// edit the feature (they need the roll-back, §1.10).
    #[must_use]
    pub fn bend_radius_override(&self) -> BendRadiusOverride {
        let (read, write) = (self.clone(), self.clone());
        BendRadiusOverride::hosted(OverrideHost::new(
            move || read.record.borrow().bend_radius_override.clone(),
            move |change| {
                write.edit(|record| {
                    change(&mut record.bend_radius_override);
                    Ok(())
                })
            },
        ))
    }
}

// ---------------------------------------------------------------------------
// §7.1 LoftedFlangeFeatures
// ---------------------------------------------------------------------------

/// §7.1 LoftedFlangeFeatures: the lofted-flange collection with the `createInput`
/// factory and `add`.
///
/// The collection lists features in creation order; `itemByName` is an exact match
/// (§6.1 pattern). Lofted flanges take their number from the design's flange counter,
/// shared with flanges and hems (`LoftedFlange{n}`). The features go
/// into the collection's timeline.
#[derive(Debug, Default)]
pub struct LoftedFlangeFeatures {
    records: Vec<Rc<RefCell<LoftedFlangeRecord>>>,
    timeline: Timeline,
}

impl LoftedFlangeFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            ..Self::default()
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// `count` (§7.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.records.len()
    }

    /// `item` (§7.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<LoftedFlangeFeature> {
        let record = Rc::clone(self.records.get(index)?);
        Some(LoftedFlangeFeature { record })
    }

    /// `itemByName` (§7.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<LoftedFlangeFeature> {
        let record = self
            .records
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(LoftedFlangeFeature { record })
    }

    /// `createInput(profiles)` (§7.1): exactly two profiles, start then end, resolved in
    /// `component`. A profile that does not resolve there, or a mixed pair (one open, one
    /// closed), fails with code 3 and creates no input.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an unresolvable profile or a mixed pair.
    pub fn create_input(
        &self,
        component: &Component,
        profile_start: ProfileId,
        profile_end: ProfileId,
    ) -> Result<LoftedFlangeFeatureInput, SheetMetalError> {
        api(|| {
            resolved_pair_check(component, profile_start, profile_end)?;
            Ok(LoftedFlangeFeatureInput::new(profile_start, profile_end))
        })
    }

    /// `add(input)` (§7.1): the U-35 facet gate is the only known add-time check —
    /// `BadApiCallError` `FACET_GATE_MSG` (code 3) while
    /// the facet control is still the default ChordTolerance with no value. Join/Cut/
    /// Intersect operations succeed (§22.1, unlike base/contour). The geometry failures
    /// (`LOFT_OUTLINE_NOT_BUILT`, `LoftedFlangeInvalidSelection`,
    /// `LoftedFlangeUnableToMergeSketchProfiles`) are compute status IDs; the count
    /// gate is [`loft_min_profiles_check`].
    ///
    /// The profile count is re-checked first: a profiles setter that failed on a null
    /// entry leaves a one-profile prefix stored (§1.10), and such an input fails with the
    /// wrong-count message (code 3) whatever its facet control. The created feature keeps
    /// a feature-side copy of the bend-radius override (`isTemporary` false, §1.6) and goes
    /// into the timeline at the marker.
    pub fn add(
        &mut self,
        input: LoftedFlangeFeatureInput,
    ) -> Result<LoftedFlangeFeature, SheetMetalError> {
        api(|| self.add_checked(input))
    }

    fn add_checked(
        &mut self,
        input: LoftedFlangeFeatureInput,
    ) -> Result<LoftedFlangeFeature, SheetMetalError> {
        if input.profiles.len() != 2 {
            return Err(SheetMetalError::BadApi(PROFILES_COUNT_MSG));
        }
        // U-35: a brake-formed flange needs its facet control set; a die-formed one skips
        // the facet value altogether.
        let mut facet_value = input.facet_value;
        if input.forming_type == LoftedFlangeFormingTypes::BrakeForm {
            let Some(value) = &facet_value else {
                return Err(SheetMetalError::BadApi(FACET_GATE_MSG));
            };
            facet_value = Some(resolve_facet(input.facet_control, value)?);
        }
        let name = format!(
            "LoftedFlange{}",
            self.timeline.take_name_number(NameClass::Flange)
        );
        let record = Rc::new(RefCell::new(LoftedFlangeRecord {
            id: LoftedFlangeId::new(self.records.len() as u32),
            name,
            timeline: self.timeline.insert(),
            profiles: input.profiles,
            orientation: input.orientation,
            forming_type: input.forming_type,
            facet_control: input.facet_control,
            facet_value,
            operation: input.operation,
            bend_radius_override: input.bend_radius_override.materialized(),
        }));
        self.records.push(Rc::clone(&record));
        Ok(LoftedFlangeFeature { record })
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
    fn closed_profile(component: &mut Component) -> ProfileId {
        component.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius: 1.0,
            },
        })
    }

    fn open_profile(component: &mut Component) -> ProfileId {
        component.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)],
                closed: false,
            },
        })
    }

    /// A component with two closed profiles.
    fn two_profiles() -> (Component, ProfileId, ProfileId) {
        let mut component = Component::new();
        let start = closed_profile(&mut component);
        let end = closed_profile(&mut component);
        (component, start, end)
    }

    fn ready_input() -> LoftedFlangeFeatureInput {
        let (component, start, end) = two_profiles();
        let mut input = LoftedFlangeFeatures::new()
            .create_input(&component, start, end)
            .unwrap();
        input
            .set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)))
            .unwrap();
        input
    }

    #[test]
    fn input_defaults() {
        // §7.1/§7.2 defaults: SideOne, BrakeForm, ChordTolerance with no value,
        // NewBody, override off.
        let (_component, start, end) = two_profiles();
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
        let (component, start, end) = two_profiles();
        let mut features = LoftedFlangeFeatures::new();
        let input = features.create_input(&component, start, end).unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), FACET_GATE_MSG);

        // Any one of the four setters satisfies the gate.
        let mut input = features.create_input(&component, start, end).unwrap();
        assert!(
            input
                .set_facet_control_by_chord_tolerance(Some(ValueInput::Real(0.1)))
                .unwrap()
        );
        assert_eq!(
            input.facet_control(),
            LoftedFlangeFacetControlTypes::ChordTolerance
        );
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(0.1)));
        let feature = features.add(input).unwrap();
        assert_eq!(feature.name(), "LoftedFlange1");
        // A die-formed flange has no facets: add skips the gate.
        let mut input = features.create_input(&component, start, end).unwrap();
        input.set_forming_type(LoftedFlangeFormingTypes::DieForm);
        assert!(features.add(input).is_ok());
    }

    #[test]
    fn input_facet_setters_refuse_null_and_store_nothing() {
        // §7.2: the input setters check only for null, each with its own message
        // (code 3); null stores nothing.
        let mut input = ready_input();
        for (result, message) in [
            (
                input.set_facet_control_by_chord_tolerance(None),
                CHORD_TOLERANCE_MSG,
            ),
            (
                input.set_facet_control_by_facet_angle(None),
                FACET_ANGLE_MSG,
            ),
            (
                input.set_facet_control_by_facet_distance(None),
                FACET_DISTANCE_MSG,
            ),
            (
                input.set_facet_control_by_facet_number(None),
                FACET_NUMBER_MSG,
            ),
        ] {
            let err = result.unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), message);
        }
        // The last successful setter's value survives.
        assert_eq!(
            input.facet_control(),
            LoftedFlangeFacetControlTypes::FacetNumber
        );
        assert_eq!(input.facet_value(), Some(&ValueInput::Real(8.0)));
    }

    #[test]
    fn facet_number_is_truncated_at_add_and_not_range_checked() {
        // §7.2: the input keeps the facet number as given; add evaluates it as a unitless
        // count and truncates it toward zero, strings too, losing the text. 0 and 1001
        // both compute (§22.1), so nothing range-checks it.
        let (component, start, end) = two_profiles();
        let mut features = LoftedFlangeFeatures::new();
        for (given, kept) in [
            (ValueInput::Real(3.7), 3.0),
            (ValueInput::Real(-2.7), -2.0),
            (ValueInput::Expression("2.7".to_owned()), 2.0),
            (ValueInput::Real(0.0), 0.0),
            (ValueInput::Real(1001.0), 1001.0),
        ] {
            let mut input = features.create_input(&component, start, end).unwrap();
            assert!(
                input
                    .set_facet_control_by_facet_number(Some(given.clone()))
                    .unwrap()
            );
            assert_eq!(input.facet_value(), Some(&given));
            let feature = features.add(input).unwrap();
            assert_eq!(feature.facet_value(), Some(ValueInput::Real(kept)));
        }
    }

    #[test]
    fn profiles_setter_check_order() {
        // §7.2/§1.10: null array → wrong count → null entries, with their messages.
        // A null array or a wrong count is rejected before anything changes; the
        // stored list is otherwise cleared and refilled entry by entry, so a null
        // entry leaves the refilled prefix stored.
        let (component, a, b) = two_profiles();
        let mut input = LoftedFlangeFeatures::new()
            .create_input(&component, a, b)
            .unwrap();

        let err = input.set_profiles(&component, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), PROFILES_NULL_MSG);
        assert_eq!(input.profiles(), &[a, b][..]);

        let err = input
            .set_profiles(&component, Some(vec![Some(a)]))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_COUNT_MSG);
        assert_eq!(input.profiles(), &[a, b][..]);

        let err = input
            .set_profiles(&component, Some(vec![None, None]))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_NULL_ENTRY_MSG);
        assert!(input.profiles().is_empty());

        // A null second entry leaves only the first profile stored (§1.10).
        let err = input
            .set_profiles(&component, Some(vec![Some(a), None]))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_NULL_ENTRY_MSG);
        assert_eq!(input.profiles(), &[a][..]);

        // A successful set replaces the list.
        assert!(
            input
                .set_profiles(&component, Some(vec![Some(a), Some(b)]))
                .unwrap()
        );
        assert_eq!(input.profiles(), &[a, b][..]);
    }

    #[test]
    fn pair_and_min_profiles_checks() {
        // §7.2 pair check: a mixed pair is rejected, a matching pair accepted.
        assert_eq!(lofted_pair_check(true, false), Some(PROFILES_MIXED_MSG));
        assert_eq!(lofted_pair_check(true, true), None);
        assert_eq!(lofted_pair_check(false, false), None);

        // §7.1 U-33: exactly two profile bodies compute.
        assert_eq!(loft_min_profiles_check(2), None);
        assert_eq!(loft_min_profiles_check(1), Some("loft_too_few_profiles"));
        assert_eq!(loft_min_profiles_check(3), Some("loft_too_few_profiles"));
    }

    #[test]
    fn feature_facet_setters_carry_the_null_literals() {
        // §7.3: the feature-side setters fail with their messages on null.
        type FacetSetter =
            fn(&LoftedFlangeFeature, Option<ValueInput>) -> Result<bool, SheetMetalError>;
        let mut features = LoftedFlangeFeatures::new();
        let feature = features.add(ready_input()).unwrap();
        // The null check comes before the roll-back gate.
        let err = feature.set_facet_control_by_facet_angle(None).unwrap_err();
        assert_eq!(err.message(), FACET_ANGLE_MSG);
        let err = feature
            .set_facet_control_by_facet_angle(Some(ValueInput::Real(0.1)))
            .unwrap_err();
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        // Editing a created feature needs the roll-back (§1.4).
        assert!(feature.timeline_object().roll_to(true));
        let cases: &[(&str, FacetSetter)] = &[
            (
                CHORD_TOLERANCE_MSG,
                LoftedFlangeFeature::set_facet_control_by_chord_tolerance,
            ),
            (
                FACET_ANGLE_MSG,
                LoftedFlangeFeature::set_facet_control_by_facet_angle,
            ),
            (
                FACET_DISTANCE_MSG,
                LoftedFlangeFeature::set_facet_control_by_facet_distance,
            ),
            (
                FACET_NUMBER_MSG,
                LoftedFlangeFeature::set_facet_control_by_facet_number,
            ),
        ];
        for (literal, setter) in cases {
            let err = setter(&feature, None).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), *literal);
            // The failed call changes nothing.
            assert_eq!(feature.facet_value(), Some(ValueInput::Real(8.0)));
        }
        // A present argument edits the type and value; chord tolerance is not
        // truncated.
        assert!(
            feature
                .set_facet_control_by_chord_tolerance(Some(ValueInput::Real(2.5)))
                .unwrap()
        );
        assert_eq!(feature.facet_value(), Some(ValueInput::Real(2.5)));
        assert_eq!(
            feature.facet_control(),
            LoftedFlangeFacetControlTypes::ChordTolerance
        );
    }

    #[test]
    fn facet_parameter_is_null_for_die_form() {
        // §7.3: facetControlParameter is null for DieForm; otherwise value + role units.
        let mut features = LoftedFlangeFeatures::new();
        let feature = features.add(ready_input()).unwrap();
        // Editing a created feature needs the roll-back (§1.4).
        assert!(feature.timeline_object().roll_to(true));
        let parameter = feature.facet_control_parameter().unwrap();
        assert_eq!(parameter.value(), 8.0);
        assert_eq!(parameter.units(), "");
        feature
            .set_forming_type(LoftedFlangeFormingTypes::DieForm)
            .unwrap();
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
        let (component, start, end) = two_profiles();
        let mut input = features.create_input(&component, start, end).unwrap();
        input
            .set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)))
            .unwrap();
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
        // §6.1-pattern naming: LoftedFlange{n} from the shared counter; itemByName exact.
        let mut features = LoftedFlangeFeatures::new();
        let first = features.add(ready_input()).unwrap();
        assert_eq!(first.name(), "LoftedFlange1");
        let second = features.add(ready_input()).unwrap();
        assert_eq!(second.name(), "LoftedFlange2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("loftedflange").is_none());
        assert!(features.item_by_name("LoftedFlange2").is_some());
        assert!(features.item(5).is_none());
        assert_eq!(first.id().index(), 0);
        assert_eq!(second.id().index(), 1);
    }
    #[test]
    fn mixed_or_foreign_pairs_are_rejected_before_anything_changes() {
        // §7.1/§7.2: the factory and both profiles setters resolve the profiles in the
        // component and reject a mixed pair (code 3) without changing anything.
        let (mut component, a, b) = two_profiles();
        let open = open_profile(&mut component);
        let mut features = LoftedFlangeFeatures::new();
        let err = features.create_input(&component, a, open).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), PROFILES_MIXED_MSG);
        let mut input = features.create_input(&component, a, b).unwrap();
        let err = input
            .set_profiles(&component, Some(vec![Some(open), Some(b)]))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_MIXED_MSG);
        assert_eq!(input.profiles(), &[a, b][..]);
        // Two open profiles are a matching pair.
        let open_two = open_profile(&mut component);
        assert!(features.create_input(&component, open, open_two).is_ok());
        // A profile of another component does not resolve here.
        let (other, foreign, _) = two_profiles();
        let err = features.create_input(&component, a, foreign).unwrap_err();
        assert_eq!(err.message(), PROFILE_UNRESOLVED_MSG);
        assert!(features.create_input(&other, foreign, foreign).is_ok());
        // The feature-side setter runs the same check.
        input
            .set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)))
            .unwrap();
        let feature = features.add(input).unwrap();
        // Editing a created feature needs the roll-back (§1.4).
        assert!(feature.timeline_object().roll_to(true));
        let err = feature
            .set_profiles(&component, Some(vec![Some(a), Some(open)]))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_MIXED_MSG);
        assert_eq!(feature.profiles(), vec![a, b]);
    }

    #[test]
    fn add_rechecks_the_profile_count_before_the_facet_gate() {
        // §1.10: a null second entry leaves a one-profile prefix; add then fails with the
        // wrong-count message even with a facet value present.
        let (component, a, b) = two_profiles();
        let mut features = LoftedFlangeFeatures::new();
        let mut input = features.create_input(&component, a, b).unwrap();
        input
            .set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)))
            .unwrap();
        assert!(
            input
                .set_profiles(&component, Some(vec![Some(a), None]))
                .is_err()
        );
        assert_eq!(input.profiles(), &[a][..]);
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), PROFILES_COUNT_MSG);
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn non_finite_facet_numbers_are_rejected() {
        // A facet number that is not finite, or whose truncation does not fit the integer
        // count, is refused; finite 0 and 1001 stay accepted (§22.1).
        let mut features = LoftedFlangeFeatures::new();
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300] {
            let mut input = ready_input();
            assert!(
                input
                    .set_facet_control_by_facet_number(Some(ValueInput::Real(bad)))
                    .unwrap()
            );
            let err = features.add(input).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), FACET_NUMBER_MSG);
        }
        assert_eq!(features.count(), 0);
        let mut input = ready_input();
        assert!(
            input
                .set_facet_control_by_facet_number(Some(ValueInput::Real(1001.0)))
                .unwrap()
        );
        let feature = features.add(input).unwrap();
        // Editing a created feature needs the roll-back (§1.4).
        assert!(feature.timeline_object().roll_to(true));
        let err = feature
            .set_facet_control_by_facet_number(Some(ValueInput::Real(f64::NAN)))
            .unwrap_err();
        assert_eq!(err.message(), FACET_NUMBER_MSG);
        assert_eq!(feature.facet_value(), Some(ValueInput::Real(1001.0)));
        assert_eq!(feature.facet_control_parameter().unwrap().value(), 1001.0);
    }

    #[test]
    fn facet_parameter_evaluates_expressions_in_their_role_units() {
        // §7.3: an expression value is evaluated in the role's unit context.
        let mut features = LoftedFlangeFeatures::new();
        let feature = features.add(ready_input()).unwrap();
        // Editing a created feature needs the roll-back (§1.4).
        assert!(feature.timeline_object().roll_to(true));
        feature
            .set_facet_control_by_facet_distance(Some(ValueInput::Expression("5 mm".to_owned())))
            .unwrap();
        let parameter = feature.facet_control_parameter().unwrap();
        assert!((parameter.value() - 0.5).abs() < 1e-12);
        assert_eq!(parameter.units(), "cm");
        feature
            .set_facet_control_by_facet_angle(Some(ValueInput::Expression("90".to_owned())))
            .unwrap();
        let parameter = feature.facet_control_parameter().unwrap();
        assert!((parameter.value() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        feature
            .set_facet_control_by_facet_number(Some(ValueInput::Expression("7.9".to_owned())))
            .unwrap();
        assert_eq!(feature.facet_control_parameter().unwrap().value(), 7.0);
        // An expression that does not evaluate in the role is refused and changes nothing.
        let err = feature
            .set_facet_control_by_facet_distance(Some(ValueInput::Expression("3 deg".to_owned())))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), FACET_DISTANCE_MSG);
        assert_eq!(feature.facet_control_parameter().unwrap().value(), 7.0);
    }

    #[test]
    fn created_feature_keeps_a_feature_side_override() {
        // §1.6: the created feature's override is not temporary.
        let mut input = ready_input();
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.2)))
            .unwrap();
        let mut features = LoftedFlangeFeatures::new();
        let feature = features.add(input).unwrap();
        let override_ = feature.bend_radius_override();
        assert!(!override_.is_temporary());
        assert_eq!(override_.bend_radius(), Some(ValueInput::Real(0.2)));
        assert!(override_.bend_radius_value().is_none());
    }

    #[test]
    fn feature_edits_need_the_roll_back_and_every_handle_sees_them() {
        let mut features = LoftedFlangeFeatures::new();
        let feature = features.add(ready_input()).unwrap();
        // At the end of the timeline every edit is refused and changes nothing.
        let refusals = [
            feature
                .set_orientation(FlangeOrientations::SideTwo)
                .unwrap_err(),
            feature
                .set_forming_type(LoftedFlangeFormingTypes::DieForm)
                .unwrap_err(),
            feature
                .set_facet_control_by_facet_angle(Some(ValueInput::Real(0.1)))
                .unwrap_err(),
            feature
                .bend_radius_override()
                .set_override(Some(ValueInput::Real(0.3)))
                .unwrap_err(),
        ];
        for err in refusals {
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        }
        assert_eq!(feature.orientation(), FlangeOrientations::SideOne);
        assert_eq!(feature.forming_type(), LoftedFlangeFormingTypes::BrakeForm);
        assert_eq!(feature.facet_value(), Some(ValueInput::Real(8.0)));

        assert!(feature.timeline_object().roll_to(true));
        assert!(
            feature
                .set_orientation(FlangeOrientations::SideTwo)
                .unwrap()
        );
        // The collection's item is the same feature.
        let item = features.item(0).unwrap();
        assert_eq!(item.orientation(), FlangeOrientations::SideTwo);
        assert_eq!(features.timeline().count(), 1);
    }
}

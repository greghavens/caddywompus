//! The settings objects (§6 of the reference): copy semantics, general settings, mesh
//! settings, adaptive mesh refinement settings and solve settings.
//!
//! # Copy semantics (§6.1)
//!
//! `Study.settings` returns a copy taken at read time. Its sub-objects belong to that
//! copy, and so do their setters: getters return whatever the copy holds, including
//! values that have not been committed yet, and assigning the copy back writes **only
//! the properties edited on the copy**, all in one undo step. Each sub-object models
//! this as a set of dirty field ids over the values captured at read time; a setter
//! validates its value and, if it passes, stores it and marks the field dirty.
//!
//! # Ranges (§6.0)
//!
//! Every numeric setter validates against the settled range object; a rejected value
//! fails with code 3 and the value stays unchanged. NaN and the infinities always fail.
//! The turn-angle upper bound is the decimal constant 1.0471975512, slightly above
//! pi/3 (1.0471975511965976), so pi/3 itself is accepted, and the default turn angle is
//! that same constant, not pi/3.

use std::collections::BTreeSet;

use crate::enums::{
    BaselineAccuracyResultTypes, ElementOrderTypes, ElementSizeDeterminationTypes,
    RefinementControlTypes, StudyTypes,
};
use crate::error::{ErrorCode, SimError};
use crate::ranges::{BoundKind, DblRange, IntRange};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// The contact-detection-tolerance range: [0, 1e6] inclusive (§6.2).
#[must_use]
pub fn contact_tolerance_range() -> DblRange {
    DblRange::inclusive(0.0, 1e6)
}

/// The model-based element size range: [0.01, 0.1] (§6.3).
#[must_use]
pub fn model_based_element_size_range() -> DblRange {
    DblRange::inclusive(0.01, 0.1)
}

/// The absolute element size range: lower 0 exclusive, upper 1e30 with kind 0 (no
/// effective upper bound) (§6.3).
#[must_use]
pub fn absolute_element_size_range() -> DblRange {
    DblRange {
        min: 0.0,
        max: 1e30,
        lower: BoundKind::EXCLUSIVE,
        upper: BoundKind::NONE,
        unbounded: false,
    }
}

/// The minimum element size range: [0.01, 1.0] (§6.3).
#[must_use]
pub fn min_element_size_range() -> DblRange {
    DblRange::inclusive(0.01, 1.0)
}

/// The maximum aspect ratio range: [4.0, 20.0] (§6.3).
#[must_use]
pub fn max_aspect_ratio_range() -> DblRange {
    DblRange::inclusive(4.0, 20.0)
}

/// The grading factor (maximum adjacent mesh size ratio) range: [1.0, 3.0] (§6.3).
#[must_use]
pub fn grading_factor_range() -> DblRange {
    DblRange::inclusive(1.0, 3.0)
}

/// The maximum turn angle range: [0.17453292519943295, 1.0471975512] rad, both
/// inclusive (§6.3). The upper bound is the decimal constant slightly above pi/3.
#[must_use]
#[allow(clippy::approx_constant)]
pub fn max_turn_angle_range() -> DblRange {
    DblRange::inclusive(0.17453292519943295, 1.0471975512)
}

/// The results-convergence-tolerance range: [0, 100] (§6.4).
#[must_use]
pub fn convergence_tolerance_range() -> DblRange {
    DblRange::inclusive(0.0, 100.0)
}

/// The portion-of-elements-to-refine range as the API reports it: 0.1 to 100 (§6.4).
#[must_use]
pub fn portion_range() -> DblRange {
    DblRange::inclusive(0.1, 100.0)
}

/// The maximum-number-of-refinements range: [0, 10] (§6.4).
#[must_use]
pub fn refinements_range() -> IntRange {
    IntRange::limits(0, 10)
}

/// The upper bound of the turn angle: the decimal constant 1.0471975512, slightly above
/// pi/3 (1.0471975511965976), so pi/3 itself is accepted (§6.3).
#[allow(clippy::approx_constant)]
pub const MAX_TURN_ANGLE_DEFAULT: f64 = 1.0471975512;

/// The largest mode count a modal study can have (§6.2, range [1, 300]).
pub const MAX_MODE_COUNT: i32 = 300;

/// Study types with adaptive mesh refinement settings (§6.4).
///
/// Structural buckling, electronics cooling and injection molding have no adaptive
/// object and fail the read; static stress, modal, thermal and thermal stress carry it
/// (the modal object adds the modal `frequencyMode` field, the other three the portion
/// and baseline fields).
#[must_use]
pub const fn has_adaptive_refinement(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::ThermalStudyType
            | StudyTypes::ThermalStressStudyType
    )
}

/// Study types on which `portionOfElementsToRefine` and `resultsForBaselineAccuracy`
/// are valid (§6.4): static stress, thermal and thermal stress.
#[must_use]
pub const fn has_portion_and_baseline(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ThermalStudyType
            | StudyTypes::ThermalStressStudyType
    )
}

/// Study types on which `removeRigidBodyModes` succeeds (§6.2).
///
/// Only the static stress and thermal stress study types support the property; every
/// other type — the modal study included — fails the write.
#[must_use]
pub const fn supports_remove_rigid_body_modes(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType | StudyTypes::ThermalStressStudyType
    )
}

/// Study types that carry mesh settings (§6.3).
///
/// Electronics cooling and injection molding have no mesh settings object — their
/// meshing is driven by their own process settings — and the `UnknownStudyType`
/// has none either; every other study type has one.
#[must_use]
pub const fn has_mesh_settings(study_type: StudyTypes) -> bool {
    !matches!(
        study_type,
        StudyTypes::UnknownStudyType
            | StudyTypes::ElectronicsCoolingStudyType
            | StudyTypes::InjectionMoldingStudyType
    )
}

/// The preset table of the adaptive-refinement settings (§6.4).
///
/// Each row holds the control value, the refinement count, the tolerance and the
/// **stored kept fraction** (the portion is only applied on study types that support
/// it). The getter reports `(1 - stored) * 100`, which reads back exactly 40.0 (High)
/// and 25.0 (Medium) but 9.999999999999998 for None and Low.
pub const ADAPTIVE_PRESETS: &[(RefinementControlTypes, i32, f64, f64)] = &[
    (
        RefinementControlTypes::NoneRefinementControlType,
        0,
        20.0,
        0.9,
    ),
    (
        RefinementControlTypes::LowRefinementControlType,
        2,
        20.0,
        0.9,
    ),
    (
        RefinementControlTypes::MediumRefinementControlType,
        4,
        10.0,
        0.75,
    ),
    (
        RefinementControlTypes::HighRefinementControlType,
        6,
        5.0,
        0.6,
    ),
];

/// Dirty field ids of the adaptive-refinement copy, in the reference's commit order.
pub mod adaptive_field {
    /// The refinement-control field (0): the automatic-control flag on commit.
    pub const CONTROL: u8 = 0;
    /// The refinement-count field (1).
    pub const REFINEMENTS: u8 = 1;
    /// The convergence-tolerance field (2).
    pub const TOLERANCE: u8 = 2;
    /// The stored-portion field (3), only on types supporting the portion.
    pub const PORTION: u8 = 3;
    /// The baseline-result field (4), only on types supporting it.
    pub const BASELINE: u8 = 4;
    /// The modal frequency-mode field (5), only on modal studies.
    pub const FREQUENCY_MODE: u8 = 5;
}

/// Dirty field ids of the general-settings copy.
pub mod general_field {
    /// `removeRigidBodyModes`.
    pub const REMOVE_RIGID_BODY_MODES: u8 = 0;
    /// `contactDetectionTolerance`.
    pub const CONTACT_TOLERANCE: u8 = 1;
}

/// Dirty field ids of the mesh-settings copy.
pub mod mesh_field {
    /// `elementOrderType`.
    pub const ELEMENT_ORDER: u8 = 0;
    /// `elementSizeDeterminationType`.
    pub const SIZE_DETERMINATION: u8 = 1;
    /// `modelBasedElementSize`.
    pub const MODEL_BASED_SIZE: u8 = 2;
    /// `absoluteElementSize`.
    pub const ABSOLUTE_SIZE: u8 = 3;
    /// `minElementSize`.
    pub const MIN_SIZE: u8 = 4;
    /// `isCreatingCurvedMeshElements`.
    pub const CURVED: u8 = 5;
    /// `isScalingMeshSizePerPart`.
    pub const PER_PART: u8 = 6;
    /// `maxTurnAngle`.
    pub const TURN_ANGLE: u8 = 7;
    /// `maxAdjacentMeshSizeRatio`.
    pub const GRADING: u8 = 8;
    /// `maxAspectRatio`.
    pub const ASPECT_RATIO: u8 = 9;
}

/// `GeneralSettings` (§6.2).
#[derive(Debug, Clone, PartialEq)]
pub struct GeneralSettings {
    pub(crate) remove_rigid_body_modes: bool,
    pub(crate) contact_detection_tolerance: f64,
    pub(crate) study_type: StudyTypes,
    pub(crate) dirty: BTreeSet<u8>,
}

impl GeneralSettings {
    /// The settings of a new study of the given type: rigid-body modes kept, contact
    /// detection tolerance 0.01 cm.
    #[must_use]
    pub fn new(study_type: StudyTypes) -> Self {
        Self {
            remove_rigid_body_modes: false,
            contact_detection_tolerance: 0.01,
            study_type,
            dirty: BTreeSet::new(),
        }
    }

    /// The study type this copy was read for.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// `removeRigidBodyModes`: the default read back is false.
    #[must_use]
    pub const fn remove_rigid_body_modes(&self) -> bool {
        self.remove_rigid_body_modes
    }

    /// `contactDetectionTolerance` in cm; a freshly created study reads a non-negative
    /// tolerance (default 0.01 cm = 0.1 mm).
    #[must_use]
    pub const fn contact_detection_tolerance(&self) -> f64 {
        self.contact_detection_tolerance
    }

    /// Sets `removeRigidBodyModes`; succeeds only on study types that support it.
    pub fn set_remove_rigid_body_modes(&mut self, value: bool) -> Result<(), SimError> {
        if !supports_remove_rigid_body_modes(self.study_type) {
            return Err(bad_api(
                "removeRigidBodyModes is not supported on this study type",
            ));
        }
        self.remove_rigid_body_modes = value;
        self.dirty.insert(general_field::REMOVE_RIGID_BODY_MODES);
        Ok(())
    }

    /// Sets `contactDetectionTolerance`; rejected outside [0, 1e6] cm inclusive, with
    /// the value unchanged on failure. On the event-simulation types every set fails
    /// with code 3 (those studies report `UnknownStudyType`).
    pub fn set_contact_detection_tolerance(&mut self, value: f64) -> Result<(), SimError> {
        if self.study_type == StudyTypes::UnknownStudyType {
            return Err(bad_api("settings are not available on this study type"));
        }
        let range = contact_tolerance_range();
        if !range.is_in_range(value) {
            return Err(bad_api(format!(
                "contactDetectionTolerance must be a value within the valid range {}",
                range.text()
            )));
        }
        self.contact_detection_tolerance = value;
        self.dirty.insert(general_field::CONTACT_TOLERANCE);
        Ok(())
    }

    /// The dirty field ids, in ascending order.
    pub fn dirty_fields(&self) -> impl Iterator<Item = u8> + '_ {
        self.dirty.iter().copied()
    }

    /// Writes only the edited fields to the target (one undo step).
    pub fn commit(&self, target: &mut Self) {
        for id in &self.dirty {
            match *id {
                general_field::REMOVE_RIGID_BODY_MODES => {
                    target.remove_rigid_body_modes = self.remove_rigid_body_modes;
                }
                general_field::CONTACT_TOLERANCE => {
                    target.contact_detection_tolerance = self.contact_detection_tolerance;
                }
                _ => {}
            }
        }
        target.dirty.clear();
    }
}

/// `MeshSettings` (§6.3).
#[derive(Debug, Clone, PartialEq)]
pub struct MeshSettings {
    pub(crate) element_order_type: ElementOrderTypes,
    pub(crate) element_size_determination_type: ElementSizeDeterminationTypes,
    pub(crate) model_based_element_size: f64,
    pub(crate) absolute_element_size: f64,
    pub(crate) min_element_size: f64,
    pub(crate) is_creating_curved_mesh_elements: bool,
    pub(crate) is_scaling_mesh_size_per_part: bool,
    pub(crate) max_turn_angle: f64,
    pub(crate) max_adjacent_mesh_size_ratio: f64,
    pub(crate) max_aspect_ratio: f64,
    pub(crate) study_type: StudyTypes,
    pub(crate) dirty: BTreeSet<u8>,
}

impl MeshSettings {
    /// The mesh settings of a new study: `SizeByModel`, model-based size
    /// 0.1, `Parabolic`, minimum element size 0.2, curved mesh elements on,
    /// per-part scaling off, maximum turn angle 60 degrees, grading ratio
    /// 1.5, maximum aspect ratio 10.
    ///
    /// `isCreatingCurvedMeshElements` defaults to true; a study created on an
    /// assembly model resets it to false at creation (see the model-scoped
    /// `Studies::add`).
    #[must_use]
    pub fn new(study_type: StudyTypes) -> Self {
        Self {
            element_order_type: ElementOrderTypes::ParabolicElementOrderType,
            element_size_determination_type:
                ElementSizeDeterminationTypes::SizeByModelElementSizeDeterminationType,
            model_based_element_size: 0.1,
            absolute_element_size: 1.0,
            min_element_size: 0.2,
            is_creating_curved_mesh_elements: true,
            is_scaling_mesh_size_per_part: false,
            max_turn_angle: MAX_TURN_ANGLE_DEFAULT,
            max_adjacent_mesh_size_ratio: 1.5,
            max_aspect_ratio: 10.0,
            study_type,
            dirty: BTreeSet::new(),
        }
    }

    /// The study type this copy was read for.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// `elementOrderType`.
    #[must_use]
    pub const fn element_order_type(&self) -> ElementOrderTypes {
        self.element_order_type
    }

    /// `elementSizeDeterminationType`.
    #[must_use]
    pub const fn element_size_determination_type(&self) -> ElementSizeDeterminationTypes {
        self.element_size_determination_type
    }

    /// `modelBasedElementSize`, a fraction of the model size (the UI shows it as a
    /// percentage, 1% to 10%).
    #[must_use]
    pub const fn model_based_element_size(&self) -> f64 {
        self.model_based_element_size
    }

    /// `absoluteElementSize` in cm.
    #[must_use]
    pub const fn absolute_element_size(&self) -> f64 {
        self.absolute_element_size
    }

    /// `minElementSize`, a fraction of the average size.
    #[must_use]
    pub const fn min_element_size(&self) -> f64 {
        self.min_element_size
    }

    /// `isCreatingCurvedMeshElements`; only takes effect when the order is Parabolic.
    #[must_use]
    pub const fn is_creating_curved_mesh_elements(&self) -> bool {
        self.is_creating_curved_mesh_elements
    }

    /// `isScalingMeshSizePerPart`: true means size relative to each part's bounding
    /// box, false the assembly bounding box.
    #[must_use]
    pub const fn is_scaling_mesh_size_per_part(&self) -> bool {
        self.is_scaling_mesh_size_per_part
    }

    /// `maxTurnAngle` in rad.
    #[must_use]
    pub const fn max_turn_angle(&self) -> f64 {
        self.max_turn_angle
    }

    /// `maxAdjacentMeshSizeRatio`, the grading factor.
    #[must_use]
    pub const fn max_adjacent_mesh_size_ratio(&self) -> f64 {
        self.max_adjacent_mesh_size_ratio
    }

    /// `maxAspectRatio`.
    #[must_use]
    pub const fn max_aspect_ratio(&self) -> f64 {
        self.max_aspect_ratio
    }

    /// Sets `elementOrderType`; `Unknown` and out-of-enum values fail with code 3.
    pub fn set_element_order_type(&mut self, value: ElementOrderTypes) -> Result<(), SimError> {
        match value {
            ElementOrderTypes::LinearElementOrderType
            | ElementOrderTypes::ParabolicElementOrderType => {
                self.element_order_type = value;
                self.dirty.insert(mesh_field::ELEMENT_ORDER);
                Ok(())
            }
            _ => Err(bad_api("elementOrderType must be Linear or Parabolic")),
        }
    }

    /// Sets `elementSizeDeterminationType`; `Unknown` and out-of-enum values fail with
    /// code 3.
    pub fn set_element_size_determination_type(
        &mut self,
        value: ElementSizeDeterminationTypes,
    ) -> Result<(), SimError> {
        match value {
            ElementSizeDeterminationTypes::SizeByModelElementSizeDeterminationType
            | ElementSizeDeterminationTypes::AbsoluteElementSizeDeterminationType => {
                self.element_size_determination_type = value;
                self.dirty.insert(mesh_field::SIZE_DETERMINATION);
                Ok(())
            }
            _ => Err(bad_api(
                "elementSizeDeterminationType must be SizeByModel or Absolute",
            )),
        }
    }

    /// Sets `modelBasedElementSize`; rejected outside [0.01, 0.1].
    pub fn set_model_based_element_size(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::MODEL_BASED_SIZE,
            &model_based_element_size_range(),
            value,
            "modelBasedElementSize",
        )
    }

    /// Sets `absoluteElementSize`; must be greater than 0 (no effective upper bound,
    /// 1e11 accepted).
    pub fn set_absolute_element_size(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::ABSOLUTE_SIZE,
            &absolute_element_size_range(),
            value,
            "absoluteElementSize",
        )
    }

    /// Sets `minElementSize`; rejected outside [0.01, 1.0].
    pub fn set_min_element_size(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::MIN_SIZE,
            &min_element_size_range(),
            value,
            "minElementSize",
        )
    }

    /// Sets `isCreatingCurvedMeshElements`.
    pub fn set_is_creating_curved_mesh_elements(&mut self, value: bool) -> Result<(), SimError> {
        self.is_creating_curved_mesh_elements = value;
        self.dirty.insert(mesh_field::CURVED);
        Ok(())
    }

    /// Sets `isScalingMeshSizePerPart`.
    pub fn set_is_scaling_mesh_size_per_part(&mut self, value: bool) -> Result<(), SimError> {
        self.is_scaling_mesh_size_per_part = value;
        self.dirty.insert(mesh_field::PER_PART);
        Ok(())
    }

    /// Sets `maxTurnAngle`; rejected outside [0.17453292519943295, 1.0471975512] rad.
    pub fn set_max_turn_angle(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::TURN_ANGLE,
            &max_turn_angle_range(),
            value,
            "maxTurnAngle",
        )
    }

    /// Sets `maxAdjacentMeshSizeRatio`; rejected outside [1.0, 3.0].
    pub fn set_max_adjacent_mesh_size_ratio(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::GRADING,
            &grading_factor_range(),
            value,
            "maxAdjacentMeshSizeRatio",
        )
    }

    /// Sets `maxAspectRatio`; rejected outside [4.0, 20.0].
    pub fn set_max_aspect_ratio(&mut self, value: f64) -> Result<(), SimError> {
        self.set_bounded(
            mesh_field::ASPECT_RATIO,
            &max_aspect_ratio_range(),
            value,
            "maxAspectRatio",
        )
    }

    /// The dirty field ids, in ascending order.
    pub fn dirty_fields(&self) -> impl Iterator<Item = u8> + '_ {
        self.dirty.iter().copied()
    }

    /// Writes only the edited fields to the target (one undo step).
    pub fn commit(&self, target: &mut Self) {
        for id in &self.dirty {
            match *id {
                mesh_field::ELEMENT_ORDER => target.element_order_type = self.element_order_type,
                mesh_field::SIZE_DETERMINATION => {
                    target.element_size_determination_type = self.element_size_determination_type
                }
                mesh_field::MODEL_BASED_SIZE => {
                    target.model_based_element_size = self.model_based_element_size
                }
                mesh_field::ABSOLUTE_SIZE => {
                    target.absolute_element_size = self.absolute_element_size
                }
                mesh_field::MIN_SIZE => target.min_element_size = self.min_element_size,
                mesh_field::CURVED => {
                    target.is_creating_curved_mesh_elements = self.is_creating_curved_mesh_elements
                }
                mesh_field::PER_PART => {
                    target.is_scaling_mesh_size_per_part = self.is_scaling_mesh_size_per_part
                }
                mesh_field::TURN_ANGLE => target.max_turn_angle = self.max_turn_angle,
                mesh_field::GRADING => {
                    target.max_adjacent_mesh_size_ratio = self.max_adjacent_mesh_size_ratio
                }
                mesh_field::ASPECT_RATIO => target.max_aspect_ratio = self.max_aspect_ratio,
                _ => {}
            }
        }
        target.dirty.clear();
    }

    fn set_bounded(
        &mut self,
        field: u8,
        range: &DblRange,
        value: f64,
        name: &str,
    ) -> Result<(), SimError> {
        if !range.is_in_range(value) {
            return Err(bad_api(format!(
                "{name} must be a value within the valid range {}",
                range.text()
            )));
        }
        match field {
            mesh_field::MODEL_BASED_SIZE => self.model_based_element_size = value,
            mesh_field::ABSOLUTE_SIZE => self.absolute_element_size = value,
            mesh_field::MIN_SIZE => self.min_element_size = value,
            mesh_field::TURN_ANGLE => self.max_turn_angle = value,
            mesh_field::GRADING => self.max_adjacent_mesh_size_ratio = value,
            mesh_field::ASPECT_RATIO => self.max_aspect_ratio = value,
            _ => {}
        }
        self.dirty.insert(field);
        Ok(())
    }
}

/// `AdaptiveMeshRefinementSettings` (§6.4).
///
/// The stored portion is the fraction of elements **kept**, not refined: the getter
/// reports `(1 - stored) * 100` and the setter stores `1 - value / 100`. Storing and
/// reading back in IEEE double reads back exactly 40.0 (High) and 25.0 (Medium) but
/// 9.999999999999998 for None and Low; the port stores the kept fraction and computes
/// the getter the same way to match bit-for-bit.
#[derive(Debug, Clone, PartialEq)]
pub struct AdaptiveMeshRefinementSettings {
    pub(crate) refinement_control: RefinementControlTypes,
    pub(crate) refinement_auto_control: bool,
    pub(crate) maximum_number_of_refinements: i32,
    pub(crate) results_convergence_tolerance: f64,
    pub(crate) stored_portion: f64,
    pub(crate) results_for_baseline_accuracy: BaselineAccuracyResultTypes,
    pub(crate) frequency_mode: i32,
    /// The study's mode-count setting while the mode-count option is switched on.
    pub(crate) mode_count: i32,
    /// Whether the study's mode-count option is switched on.
    pub(crate) mode_count_option_enabled: bool,
    pub(crate) study_type: StudyTypes,
    pub(crate) dirty: BTreeSet<u8>,
}

impl AdaptiveMeshRefinementSettings {
    /// The adaptive settings of a new study: the `None` preset (default of a new
    /// study), 0 refinements, tolerance 20.0, stored kept fraction 0.9.
    #[must_use]
    pub fn new(study_type: StudyTypes) -> Self {
        Self {
            refinement_control: RefinementControlTypes::NoneRefinementControlType,
            refinement_auto_control: true,
            maximum_number_of_refinements: 0,
            results_convergence_tolerance: 20.0,
            stored_portion: 0.9,
            results_for_baseline_accuracy:
                BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType,
            frequency_mode: 1,
            mode_count: 8,
            mode_count_option_enabled: true,
            study_type,
            dirty: BTreeSet::new(),
        }
    }

    /// The study type this copy was read for.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// `refinementControl`.
    #[must_use]
    pub const fn refinement_control(&self) -> RefinementControlTypes {
        self.refinement_control
    }

    /// `maximumNumberOfRefinements`.
    #[must_use]
    pub const fn maximum_number_of_refinements(&self) -> i32 {
        self.maximum_number_of_refinements
    }

    /// `resultsConvergenceTolerance`, a percentage from 0 to 100.
    #[must_use]
    pub const fn results_convergence_tolerance(&self) -> f64 {
        self.results_convergence_tolerance
    }

    /// `portionOfElementsToRefine` as read: `(1 - stored) * 100`.
    ///
    /// # Errors
    /// Code 3 on study types other than static stress, thermal and thermal stress.
    pub fn portion_of_elements_to_refine(&self) -> Result<f64, SimError> {
        if !has_portion_and_baseline(self.study_type) {
            return Err(portion_baseline_type_error("portionOfElementsToRefine"));
        }
        Ok((1.0 - self.stored_portion) * 100.0)
    }

    /// The stored kept fraction (the value committed to the server object).
    #[must_use]
    pub const fn stored_portion(&self) -> f64 {
        self.stored_portion
    }

    /// `resultsForBaselineAccuracy`.
    ///
    /// # Errors
    /// Code 3 on study types other than static stress, thermal and thermal stress.
    pub fn results_for_baseline_accuracy(&self) -> Result<BaselineAccuracyResultTypes, SimError> {
        if !has_portion_and_baseline(self.study_type) {
            return Err(portion_baseline_type_error("resultsForBaselineAccuracy"));
        }
        Ok(self.results_for_baseline_accuracy)
    }

    /// `frequencyMode`.
    ///
    /// # Errors
    /// Code 3 on every study type but modal frequencies.
    pub fn frequency_mode(&self) -> Result<i32, SimError> {
        if self.study_type != StudyTypes::ModalFrequenciesStudyType {
            return Err(bad_api(
                "frequencyMode is valid only on modal frequency studies",
            ));
        }
        Ok(self.frequency_mode)
    }

    /// The upper bound of `frequencyMode`: the study's mode-count setting while that
    /// option is switched on (default 8), and the maximum mode count otherwise (§6.4).
    #[must_use]
    pub fn frequency_mode_upper_bound(&self) -> i32 {
        if self.mode_count_option_enabled {
            self.mode_count.min(MAX_MODE_COUNT)
        } else {
            MAX_MODE_COUNT
        }
    }

    /// Sets the mode-count option and value the `frequencyMode` upper bound follows.
    pub fn set_mode_count_option(&mut self, enabled: bool, mode_count: i32) {
        self.mode_count_option_enabled = enabled;
        self.mode_count = mode_count;
    }

    /// Sets `refinementControl`. Choosing one of the four presets at once replaces the
    /// refinement count, the tolerance and (only on study types that support the
    /// portion) the stored portion; the write order is count, tolerance, portion,
    /// control, each marking its field dirty. `Custom` stores only the control value.
    /// `Unknown` and out-of-enum values fail with code 3. Switching back to a preset
    /// discards earlier custom values.
    pub fn set_refinement_control(
        &mut self,
        value: RefinementControlTypes,
    ) -> Result<(), SimError> {
        if value == RefinementControlTypes::CustomRefinementControlType {
            self.refinement_control = value;
            self.dirty.insert(adaptive_field::CONTROL);
            return Ok(());
        }
        let Some((_, refinements, tolerance, stored)) =
            ADAPTIVE_PRESETS.iter().find(|(c, _, _, _)| *c == value)
        else {
            return Err(bad_api(
                "refinementControl must be None, Low, Medium, High or Custom",
            ));
        };
        self.maximum_number_of_refinements = *refinements;
        self.dirty.insert(adaptive_field::REFINEMENTS);
        self.results_convergence_tolerance = *tolerance;
        self.dirty.insert(adaptive_field::TOLERANCE);
        if has_portion_and_baseline(self.study_type) {
            self.stored_portion = *stored;
            self.dirty.insert(adaptive_field::PORTION);
        }
        self.refinement_control = value;
        self.dirty.insert(adaptive_field::CONTROL);
        Ok(())
    }

    /// Sets `maximumNumberOfRefinements`; only while the control is `Custom`, integer
    /// range [0, 10].
    pub fn set_maximum_number_of_refinements(&mut self, value: i32) -> Result<(), SimError> {
        if self.refinement_control != RefinementControlTypes::CustomRefinementControlType {
            return Err(bad_api(
                "maximumNumberOfRefinements can only be set while refinementControl is Custom",
            ));
        }
        if !refinements_range().is_in_range(value as i64) {
            return Err(bad_api(
                "maximumNumberOfRefinements must be a value within the valid range >= 0 and <= 10",
            ));
        }
        self.maximum_number_of_refinements = value;
        self.dirty.insert(adaptive_field::REFINEMENTS);
        Ok(())
    }

    /// Sets `resultsConvergenceTolerance`; only while the control is `Custom`, range
    /// [0, 100].
    pub fn set_results_convergence_tolerance(&mut self, value: f64) -> Result<(), SimError> {
        if self.refinement_control != RefinementControlTypes::CustomRefinementControlType {
            return Err(bad_api(
                "resultsConvergenceTolerance can only be set while refinementControl is Custom",
            ));
        }
        let range = convergence_tolerance_range();
        if !range.is_in_range(value) {
            return Err(bad_api(format!(
                "resultsConvergenceTolerance must be a value within the valid range {}",
                range.text()
            )));
        }
        self.results_convergence_tolerance = value;
        self.dirty.insert(adaptive_field::TOLERANCE);
        Ok(())
    }

    /// Sets `portionOfElementsToRefine`; valid only on static stress, thermal and
    /// thermal stress studies (other types raise), stores `1 - value / 100`, and only
    /// while the control is `Custom`; range 0.1 to 100.
    pub fn set_portion_of_elements_to_refine(&mut self, value: f64) -> Result<(), SimError> {
        if !has_portion_and_baseline(self.study_type) {
            return Err(portion_baseline_type_error("portionOfElementsToRefine"));
        }
        if self.refinement_control != RefinementControlTypes::CustomRefinementControlType {
            return Err(bad_api(
                "portionOfElementsToRefine can only be set while refinementControl is Custom",
            ));
        }
        let range = portion_range();
        if !range.is_in_range(value) {
            return Err(bad_api(format!(
                "portionOfElementsToRefine must be a value within the valid range {}",
                range.text()
            )));
        }
        self.stored_portion = 1.0 - value / 100.0;
        self.dirty.insert(adaptive_field::PORTION);
        Ok(())
    }

    /// Sets `resultsForBaselineAccuracy`; valid only on static stress, thermal and
    /// thermal stress studies (other types raise), and the baseline type must be one
    /// the study type supports. Independent of the preset/custom rule.
    pub fn set_results_for_baseline_accuracy(
        &mut self,
        value: BaselineAccuracyResultTypes,
    ) -> Result<(), SimError> {
        if !has_portion_and_baseline(self.study_type) {
            return Err(portion_baseline_type_error("resultsForBaselineAccuracy"));
        }
        if value == BaselineAccuracyResultTypes::UnknownBaselineAccuracyResultType {
            return Err(bad_api("the baseline result type is not a valid type"));
        }
        if !baseline_supported(self.study_type, value) {
            return Err(bad_api(
                "the baseline result type is not supported on this study type",
            ));
        }
        self.results_for_baseline_accuracy = value;
        self.dirty.insert(adaptive_field::BASELINE);
        Ok(())
    }

    /// Sets `frequencyMode`; valid only on modal frequency studies (other types
    /// raise). Values below 1 fail; values above the upper bound fail, each with its
    /// own message. Independent of the preset rule.
    pub fn set_frequency_mode(&mut self, value: i32) -> Result<(), SimError> {
        if self.study_type != StudyTypes::ModalFrequenciesStudyType {
            return Err(bad_api(
                "frequencyMode is valid only on modal frequency studies",
            ));
        }
        // Three checks in order, each with its own message (§6.4).
        if value < 1 {
            return Err(bad_api("frequencyMode must be 1 or more"));
        }
        if value > MAX_MODE_COUNT {
            return Err(bad_api(format!(
                "frequencyMode is above the largest mode count a study can have ({MAX_MODE_COUNT})"
            )));
        }
        if self.mode_count_option_enabled && value > self.mode_count {
            return Err(bad_api(format!(
                "frequencyMode is above the mode count set for this study ({})",
                self.mode_count
            )));
        }
        self.frequency_mode = value;
        self.dirty.insert(adaptive_field::FREQUENCY_MODE);
        Ok(())
    }

    /// The dirty field ids, in ascending order.
    pub fn dirty_fields(&self) -> impl Iterator<Item = u8> + '_ {
        self.dirty.iter().copied()
    }

    /// Writes the dirty fields to the target in ascending field-id order, matching the
    /// reference's commit order: 0 the automatic-control flag (true for a preset,
    /// false for Custom), 1 the refinement count, 2 the convergence threshold, 3 the
    /// stored kept fraction (only on types supporting the portion), 4 the target
    /// result component (same types), 5 the modal frequency mode (only on modal
    /// studies).
    pub fn commit(&self, target: &mut Self) {
        for id in &self.dirty {
            match *id {
                adaptive_field::CONTROL => {
                    target.refinement_auto_control = self.refinement_control
                        != RefinementControlTypes::CustomRefinementControlType;
                    target.refinement_control = self.refinement_control;
                }
                adaptive_field::REFINEMENTS => {
                    target.maximum_number_of_refinements = self.maximum_number_of_refinements;
                }
                adaptive_field::TOLERANCE => {
                    target.results_convergence_tolerance = self.results_convergence_tolerance;
                }
                adaptive_field::PORTION => {
                    if has_portion_and_baseline(self.study_type) {
                        target.stored_portion = self.stored_portion;
                    }
                }
                adaptive_field::BASELINE => {
                    if has_portion_and_baseline(self.study_type) {
                        target.results_for_baseline_accuracy = self.results_for_baseline_accuracy;
                    }
                }
                adaptive_field::FREQUENCY_MODE
                    if self.study_type == StudyTypes::ModalFrequenciesStudyType =>
                {
                    target.frequency_mode = self.frequency_mode;
                }
                _ => {}
            }
        }
        target.dirty.clear();
    }
}

/// The code-3 error for `portionOfElementsToRefine` / `resultsForBaselineAccuracy` read
/// or written on a study type other than static stress, thermal and thermal stress.
fn portion_baseline_type_error(property: &str) -> SimError {
    bad_api(format!(
        "{property} is supported only on static stress, thermal and thermal stress studies"
    ))
}

/// Whether a study type supports a baseline-accuracy result type (§6.4).
///
/// Static stress supports the four structural result types (Von Mises, first and
/// third principal stress and displacement), thermal supports the two thermal
/// result types (temperature and heat flux), and thermal stress supports all six;
/// every other study type supports none.
#[must_use]
pub const fn baseline_supported(
    study_type: StudyTypes,
    value: BaselineAccuracyResultTypes,
) -> bool {
    match study_type {
        StudyTypes::LinearStaticStressStudyType => matches!(
            value,
            BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType
                | BaselineAccuracyResultTypes::FirstPrincipalStressBaselineAccuracyResultType
                | BaselineAccuracyResultTypes::ThirdPrincipalStressBaselineAccuracyResultType
                | BaselineAccuracyResultTypes::DisplacementBaselineAccuracyResultType
        ),
        StudyTypes::ThermalStudyType => matches!(
            value,
            BaselineAccuracyResultTypes::TemperatureBaselineAccuracyResultType
                | BaselineAccuracyResultTypes::HeatFluxBaselineAccuracyResultType
        ),
        StudyTypes::ThermalStressStudyType => !matches!(
            value,
            BaselineAccuracyResultTypes::UnknownBaselineAccuracyResultType
        ),
        _ => false,
    }
}

/// `SolveSettings` (§6.5): `placeholder` is not implemented in preview, so both
/// the getter and the setter fail with code 5 and the one fixed developer message.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SolveSettings;

impl SolveSettings {
    /// The `placeholder` getter: fails with code 5 (`OperationFailed`).
    pub fn placeholder(&self) -> Result<f64, SimError> {
        Err(SimError::new(
            ErrorCode::OperationFailed,
            crate::error::NOT_IMPLEMENTED_MESSAGE,
        ))
    }

    /// The `placeholder` setter: fails with code 5 (`OperationFailed`).
    pub fn set_placeholder(&self, _value: f64) -> Result<(), SimError> {
        Err(SimError::new(
            ErrorCode::OperationFailed,
            crate::error::NOT_IMPLEMENTED_MESSAGE,
        ))
    }
}

/// The `Settings` copy of a study (§6.1): the four sub-objects taken at read time,
/// each with its own dirty-field set.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    pub(crate) study_type: StudyTypes,
    pub(crate) general: GeneralSettings,
    pub(crate) mesh: MeshSettings,
    pub(crate) solve: SolveSettings,
    pub(crate) adaptive: AdaptiveMeshRefinementSettings,
}

impl Settings {
    /// The settings copy of a new study of the given type.
    #[must_use]
    pub fn new(study_type: StudyTypes) -> Self {
        Self {
            study_type,
            general: GeneralSettings::new(study_type),
            mesh: MeshSettings::new(study_type),
            solve: SolveSettings,
            adaptive: AdaptiveMeshRefinementSettings::new(study_type),
        }
    }

    /// The study type this copy was read for.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// `generalSettings`; reading fails with code 3 on study types that have none
    /// (the event-simulation types, which report `UnknownStudyType`).
    pub fn general_settings(&self) -> Result<&GeneralSettings, SimError> {
        if self.study_type == StudyTypes::UnknownStudyType {
            return Err(bad_api("this study type has no general settings"));
        }
        Ok(&self.general)
    }

    /// `meshSettings`; reading fails with code 3 on study types that have none:
    /// electronics cooling and injection molding carry no mesh settings (their
    /// meshing is controlled by their own process settings), and so does the
    /// `UnknownStudyType`.
    pub fn mesh_settings(&self) -> Result<&MeshSettings, SimError> {
        if !has_mesh_settings(self.study_type) {
            return Err(bad_api("this study type has no mesh settings"));
        }
        Ok(&self.mesh)
    }

    /// `solveSettings`.
    #[must_use]
    pub const fn solve_settings(&self) -> &SolveSettings {
        &self.solve
    }

    /// `adaptiveMeshRefinementSettings`; reading raises with code 3 on study types
    /// without adaptive mesh refinement, including structural buckling (§6.4).
    pub fn adaptive_mesh_refinement_settings(
        &self,
    ) -> Result<&AdaptiveMeshRefinementSettings, SimError> {
        if !has_adaptive_refinement(self.study_type) {
            return Err(bad_api(
                "this study type has no adaptive mesh refinement settings",
            ));
        }
        Ok(&self.adaptive)
    }

    /// The editable `generalSettings` of a detached copy (§5.1: the caller
    /// reads a copy with [`Settings::general_settings`], edits it here, and
    /// commits it back with [`Settings::commit`]).
    pub fn general_settings_mut(&mut self) -> Result<&mut GeneralSettings, SimError> {
        if self.study_type == StudyTypes::UnknownStudyType {
            return Err(bad_api("this study type has no general settings"));
        }
        Ok(&mut self.general)
    }

    /// The editable `meshSettings` of a detached copy; same study-type gate as
    /// [`Settings::mesh_settings`].
    pub fn mesh_settings_mut(&mut self) -> Result<&mut MeshSettings, SimError> {
        if !has_mesh_settings(self.study_type) {
            return Err(bad_api("this study type has no mesh settings"));
        }
        Ok(&mut self.mesh)
    }

    /// The editable `adaptiveMeshRefinementSettings` of a detached copy.
    pub fn adaptive_mesh_refinement_settings_mut(
        &mut self,
    ) -> Result<&mut AdaptiveMeshRefinementSettings, SimError> {
        if !has_adaptive_refinement(self.study_type) {
            return Err(bad_api(
                "this study type has no adaptive mesh refinement settings",
            ));
        }
        Ok(&mut self.adaptive)
    }

    /// Assigns the edited copy back: writes only the properties edited on the copy,
    /// all in one undo step (§6.1).
    pub fn commit(&self, target: &mut Self) {
        self.general.commit(&mut target.general);
        self.mesh.commit(&mut target.mesh);
        self.adaptive.commit(&mut target.adaptive);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The default general settings of a new study: rigid-body modes kept, contact
    /// detection tolerance 0.01 cm (non-negative).
    #[test]
    fn general_settings_defaults() {
        let g = GeneralSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert!(!g.remove_rigid_body_modes());
        assert_eq!(g.contact_detection_tolerance(), 0.01);
        assert!(g.contact_detection_tolerance() >= 0.0);
    }

    /// `contactDetectionTolerance` rejects -1.0, 2e6, NaN and +inf; accepts the range
    /// ends 0.0 and 1e6 (both inclusive).
    #[test]
    fn contact_tolerance_rejections() {
        let mut g = GeneralSettings::new(StudyTypes::LinearStaticStressStudyType);
        let err = g.set_contact_detection_tolerance(-1.0).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(g.contact_detection_tolerance(), 0.01, "value unchanged");
        assert!(g.set_contact_detection_tolerance(2e6).is_err());
        assert!(g.set_contact_detection_tolerance(f64::NAN).is_err());
        assert!(g.set_contact_detection_tolerance(f64::INFINITY).is_err());
        assert!(g.set_contact_detection_tolerance(0.0).is_ok());
        assert_eq!(g.contact_detection_tolerance(), 0.0);
        assert!(g.set_contact_detection_tolerance(1e6).is_ok());
        assert_eq!(g.contact_detection_tolerance(), 1e6);
        assert!(g.set_contact_detection_tolerance(0.01).is_ok());
    }

    /// `removeRigidBodyModes(true)` succeeds only on the static stress and thermal
    /// stress study types; every other type — the modal study included — fails the
    /// write, and the default read back is false.
    #[test]
    fn remove_rigid_body_modes_support() {
        let mut g = GeneralSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert!(g.set_remove_rigid_body_modes(true).is_ok());
        assert!(g.remove_rigid_body_modes());
        let mut t = GeneralSettings::new(StudyTypes::ThermalStressStudyType);
        assert!(t.set_remove_rigid_body_modes(true).is_ok());
        assert!(t.remove_rigid_body_modes());
        let mut m = GeneralSettings::new(StudyTypes::ModalFrequenciesStudyType);
        assert!(m.set_remove_rigid_body_modes(true).is_err());
        assert!(!m.remove_rigid_body_modes());
    }

    /// On the event-simulation types (which report `UnknownStudyType`) every set fails
    /// with code 3 and the value stays unchanged.
    #[test]
    fn event_study_types_reject_every_set() {
        let mut g = GeneralSettings::new(StudyTypes::UnknownStudyType);
        let err = g.set_contact_detection_tolerance(0.5).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(g.contact_detection_tolerance(), 0.01);
        assert!(g.set_remove_rigid_body_modes(true).is_err());
    }

    /// The defaults of a new static stress study: `SizeByModel`, model-based size 0.1,
    /// `Parabolic`, minimum element size 0.2, per-part scaling off, maximum turn angle
    /// the 60-degree constant, grading ratio 1.5, maximum aspect ratio 10.
    #[test]
    fn mesh_settings_defaults() {
        let m = MeshSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert_eq!(
            m.element_size_determination_type(),
            ElementSizeDeterminationTypes::SizeByModelElementSizeDeterminationType
        );
        assert_eq!(m.model_based_element_size(), 0.1);
        assert_eq!(
            m.element_order_type(),
            ElementOrderTypes::ParabolicElementOrderType
        );
        assert_eq!(m.min_element_size(), 0.2);
        assert!(!m.is_scaling_mesh_size_per_part());
        assert_eq!(m.max_turn_angle(), MAX_TURN_ANGLE_DEFAULT);
        assert_eq!(m.max_adjacent_mesh_size_ratio(), 1.5);
        assert_eq!(m.max_aspect_ratio(), 10.0);
        assert_eq!(m.absolute_element_size(), 1.0);
        // §6.3: curved mesh elements default to true.
        assert!(m.is_creating_curved_mesh_elements());
    }

    /// Electronics cooling and injection molding carry no mesh settings; the
    /// read and the editable-copy accessor both fail with code 3 (§6.3).
    #[test]
    fn electronics_and_injection_molding_have_no_mesh_settings() {
        let s = Settings::new(StudyTypes::ElectronicsCoolingStudyType);
        assert_eq!(s.mesh_settings().unwrap_err().code(), ErrorCode::BadApiCall);
        let mut s = s;
        assert!(s.mesh_settings_mut().is_err());
        let s = Settings::new(StudyTypes::InjectionMoldingStudyType);
        assert!(s.mesh_settings().is_err());
        let mut s = s;
        assert!(s.mesh_settings_mut().is_err());
        // Every other study type keeps its mesh settings.
        for t in [
            StudyTypes::LinearStaticStressStudyType,
            StudyTypes::ModalFrequenciesStudyType,
            StudyTypes::ThermalStudyType,
            StudyTypes::ThermalStressStudyType,
            StudyTypes::StructuralBucklingStudyType,
            StudyTypes::GenerativeStudyType,
        ] {
            assert!(Settings::new(t).mesh_settings().is_ok());
        }
    }

    /// The tested mesh-settings rejections: model-based 0.0, 0.5, 1.5; minimum 0.0,
    /// 1.5; turn angle 0, pi, 5 degrees, 75 degrees; grading 0.5, 5.0, 15.0; absolute
    /// 0.0, -1.0; aspect 0, -5, 25, NaN, both infinities.
    #[test]
    fn mesh_settings_rejections() {
        let mut m = MeshSettings::new(StudyTypes::LinearStaticStressStudyType);
        for bad in [0.0, 0.5, 1.5] {
            assert!(
                m.set_model_based_element_size(bad).is_err(),
                "model-based {bad} rejected"
            );
        }
        for bad in [0.0, 1.5] {
            assert!(m.set_min_element_size(bad).is_err(), "min {bad} rejected");
        }
        let pi = core::f64::consts::PI;
        for bad in [0.0, pi, 5.0_f64.to_radians(), 75.0_f64.to_radians()] {
            assert!(m.set_max_turn_angle(bad).is_err(), "turn {bad} rejected");
        }
        for bad in [0.5, 5.0, 15.0] {
            assert!(
                m.set_max_adjacent_mesh_size_ratio(bad).is_err(),
                "grading {bad}"
            );
        }
        for bad in [0.0, -1.0] {
            assert!(m.set_absolute_element_size(bad).is_err(), "absolute {bad}");
        }
        for bad in [0.0, -5.0, 25.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(m.set_max_aspect_ratio(bad).is_err(), "aspect {bad}");
        }
        // The values stayed unchanged.
        assert_eq!(m.model_based_element_size(), 0.1);
        assert_eq!(m.min_element_size(), 0.2);
        assert_eq!(m.max_turn_angle(), MAX_TURN_ANGLE_DEFAULT);
        assert_eq!(m.max_adjacent_mesh_size_ratio(), 1.5);
        assert_eq!(m.absolute_element_size(), 1.0);
        assert_eq!(m.max_aspect_ratio(), 10.0);
    }

    /// The tested mesh-settings acceptances: model-based 0.01, 0.08, 0.10; turn angle
    /// 10 and 60 degrees; grading 1.0, 1.2, 3.0; aspect 4, 14, 20; absolute 0.5 and
    /// 1e11 (no upper bound).
    #[test]
    fn mesh_settings_acceptances() {
        let mut m = MeshSettings::new(StudyTypes::LinearStaticStressStudyType);
        for ok in [0.01, 0.08, 0.10] {
            assert!(
                m.set_model_based_element_size(ok).is_ok(),
                "model-based {ok}"
            );
        }
        assert!(m.set_max_turn_angle(10.0_f64.to_radians()).is_ok());
        assert!(m.set_max_turn_angle(60.0_f64.to_radians()).is_ok());
        // pi/3 itself is accepted: the upper constant is slightly above pi/3.
        assert!(m.set_max_turn_angle(core::f64::consts::FRAC_PI_3).is_ok());
        for ok in [1.0, 1.2, 3.0] {
            assert!(
                m.set_max_adjacent_mesh_size_ratio(ok).is_ok(),
                "grading {ok}"
            );
        }
        for ok in [4.0, 14.0, 20.0] {
            assert!(m.set_max_aspect_ratio(ok).is_ok(), "aspect {ok}");
        }
        assert!(m.set_absolute_element_size(0.5).is_ok());
        assert!(m.set_absolute_element_size(1e11).is_ok(), "no upper bound");
    }

    /// The pi/3 acceptance, stated directly: the upper bound 1.0471975512 is above
    /// pi/3 = 1.0471975511965976.
    #[test]
    fn turn_angle_upper_bound_is_above_pi_over_3() {
        let range = max_turn_angle_range();
        assert!(range.is_in_range(core::f64::consts::FRAC_PI_3));
        assert!(range.max > core::f64::consts::FRAC_PI_3);
        assert!(!range.is_in_range(1.0471975513));
    }

    /// The enum setters reject `Unknown` and out-of-enum values with code 3.
    #[test]
    fn mesh_enum_rejections() {
        let mut m = MeshSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert!(
            m.set_element_order_type(ElementOrderTypes::UnknownElementOrderType)
                .is_err()
        );
        assert!(
            m.set_element_size_determination_type(
                ElementSizeDeterminationTypes::UnknownElementSizeDeterminationType
            )
            .is_err()
        );
        // Out-of-enum value 999: modelled by a value outside the declared ordinals,
        // which from_api rejects; the typed setter cannot express it, so the settled
        // behaviour is that only the two known values pass.
        assert!(
            m.set_element_order_type(ElementOrderTypes::ParabolicElementOrderType)
                .is_ok()
        );
        assert!(
            m.set_element_size_determination_type(
                ElementSizeDeterminationTypes::AbsoluteElementSizeDeterminationType
            )
            .is_ok()
        );
    }

    /// The adaptive defaults: the `None` preset, 0 refinements, tolerance 20.0, and
    /// the portion getter reads `(1 - 0.9) * 100` = 9.999999999999998.
    #[test]
    fn adaptive_defaults() {
        let a = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert_eq!(
            a.refinement_control(),
            RefinementControlTypes::NoneRefinementControlType
        );
        assert_eq!(a.maximum_number_of_refinements(), 0);
        assert_eq!(a.results_convergence_tolerance(), 20.0);
        assert_eq!(
            a.portion_of_elements_to_refine().unwrap(),
            9.999999999999998
        );
        assert_eq!(a.stored_portion(), 0.9);
    }

    /// The preset table reads back through the kept-fraction round trip: High exactly
    /// 40.0, Medium exactly 25.0, None and Low exactly 9.999999999999998.
    #[test]
    fn preset_readback_bit_patterns() {
        let mut a = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        a.set_refinement_control(RefinementControlTypes::NoneRefinementControlType)
            .unwrap();
        assert_eq!(a.maximum_number_of_refinements(), 0);
        assert_eq!(a.results_convergence_tolerance(), 20.0);
        assert_eq!(
            a.portion_of_elements_to_refine().unwrap(),
            9.999999999999998
        );
        a.set_refinement_control(RefinementControlTypes::LowRefinementControlType)
            .unwrap();
        assert_eq!(a.maximum_number_of_refinements(), 2);
        assert_eq!(a.results_convergence_tolerance(), 20.0);
        assert_eq!(
            a.portion_of_elements_to_refine().unwrap(),
            9.999999999999998
        );
        a.set_refinement_control(RefinementControlTypes::MediumRefinementControlType)
            .unwrap();
        assert_eq!(a.maximum_number_of_refinements(), 4);
        assert_eq!(a.results_convergence_tolerance(), 10.0);
        assert_eq!(a.portion_of_elements_to_refine().unwrap(), 25.0);
        a.set_refinement_control(RefinementControlTypes::HighRefinementControlType)
            .unwrap();
        assert_eq!(a.maximum_number_of_refinements(), 6);
        assert_eq!(a.results_convergence_tolerance(), 5.0);
        assert_eq!(a.portion_of_elements_to_refine().unwrap(), 40.0);
    }

    /// Choosing `Unknown` or an out-of-enum value fails with code 3; `Custom` stores
    /// only the control value and keeps the three numeric fields.
    #[test]
    fn adaptive_control_rules() {
        let mut a = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        a.set_refinement_control(RefinementControlTypes::HighRefinementControlType)
            .unwrap();
        assert!(
            a.set_refinement_control(RefinementControlTypes::UnknownRefinementControlType)
                .is_err()
        );
        assert_eq!(
            a.refinement_control(),
            RefinementControlTypes::HighRefinementControlType
        );
        a.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        assert_eq!(
            a.refinement_control(),
            RefinementControlTypes::CustomRefinementControlType
        );
        // Custom keeps the numeric fields of the last preset (High).
        assert_eq!(a.maximum_number_of_refinements(), 6);
        assert_eq!(a.results_convergence_tolerance(), 5.0);
        assert_eq!(a.portion_of_elements_to_refine().unwrap(), 40.0);
    }

    /// Switching back to a preset discards earlier custom values: a committed custom
    /// value of 8 refinements reads 4 after Medium is chosen and committed.
    #[test]
    fn preset_discards_custom_values_on_commit() {
        let mut target =
            AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        let mut copy = target.clone();
        copy.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        copy.set_maximum_number_of_refinements(8).unwrap();
        copy.commit(&mut target);
        assert_eq!(target.maximum_number_of_refinements(), 8);
        // Now choose Medium and commit.
        let mut copy2 = target.clone();
        copy2
            .set_refinement_control(RefinementControlTypes::MediumRefinementControlType)
            .unwrap();
        copy2.commit(&mut target);
        assert_eq!(target.maximum_number_of_refinements(), 4);
        assert_eq!(target.results_convergence_tolerance(), 10.0);
        assert_eq!(target.portion_of_elements_to_refine().unwrap(), 25.0);
    }

    /// The three numeric fields can only be set while the control is `Custom`.
    #[test]
    fn numeric_fields_need_custom_control() {
        let mut a = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        // Default control is None (a preset).
        assert!(a.set_maximum_number_of_refinements(3).is_err());
        assert!(a.set_results_convergence_tolerance(50.0).is_err());
        assert!(a.set_portion_of_elements_to_refine(50.0).is_err());
        a.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        assert!(a.set_maximum_number_of_refinements(3).is_ok());
        assert!(a.set_results_convergence_tolerance(50.0).is_ok());
        assert!(a.set_portion_of_elements_to_refine(50.0).is_ok());
    }

    /// Tested adaptive ranges: refinements 0 and 10 accepted, 11 and -1 rejected;
    /// tolerance 0.0 and 100.0 accepted, -1.0 and 100.1 rejected; portion 0.1 and
    /// 100.0 accepted, 0.05 and 100.1 rejected.
    #[test]
    fn adaptive_range_tests() {
        let mut a = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        a.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        assert!(a.set_maximum_number_of_refinements(0).is_ok());
        assert!(a.set_maximum_number_of_refinements(10).is_ok());
        assert!(a.set_maximum_number_of_refinements(11).is_err());
        assert!(a.set_maximum_number_of_refinements(-1).is_err());
        assert!(a.set_results_convergence_tolerance(0.0).is_ok());
        assert!(a.set_results_convergence_tolerance(100.0).is_ok());
        assert!(a.set_results_convergence_tolerance(-1.0).is_err());
        assert!(a.set_results_convergence_tolerance(100.1).is_err());
        assert!(a.set_portion_of_elements_to_refine(0.1).is_ok());
        assert!(a.set_portion_of_elements_to_refine(100.0).is_ok());
        assert!(a.set_portion_of_elements_to_refine(0.05).is_err());
        assert!(a.set_portion_of_elements_to_refine(100.1).is_err());
    }

    /// `portionOfElementsToRefine` and `resultsForBaselineAccuracy` raise on study
    /// types outside static stress, thermal and thermal stress; the setter stores
    /// `1 - value / 100`.
    #[test]
    fn portion_and_baseline_study_type_gates() {
        let mut modal = AdaptiveMeshRefinementSettings::new(StudyTypes::ModalFrequenciesStudyType);
        modal
            .set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        assert!(modal.set_portion_of_elements_to_refine(50.0).is_err());
        assert!(
            modal
                .set_results_for_baseline_accuracy(
                    BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType
                )
                .is_err()
        );
        // On static stress the setter stores the kept fraction.
        let mut lss = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        lss.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        lss.set_portion_of_elements_to_refine(40.0).unwrap();
        assert_eq!(lss.stored_portion(), 0.6);
        assert_eq!(lss.portion_of_elements_to_refine().unwrap(), 40.0);
        lss.set_results_for_baseline_accuracy(
            BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType,
        )
        .unwrap();
        // A baseline type the study type does not support fails: HeatFlux is thermal.
        assert!(
            lss.set_results_for_baseline_accuracy(
                BaselineAccuracyResultTypes::HeatFluxBaselineAccuracyResultType
            )
            .is_err()
        );
    }

    /// `frequencyMode`: valid only on modal studies; values below 1 fail; values above
    /// the study's mode-count setting (default 8) fail; the tests reject 0, -1, 999.
    #[test]
    fn frequency_mode_rules() {
        let mut lss = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert!(lss.set_frequency_mode(1).is_err(), "non-modal raises");
        let mut modal = AdaptiveMeshRefinementSettings::new(StudyTypes::ModalFrequenciesStudyType);
        assert!(modal.set_frequency_mode(0).is_err());
        assert!(modal.set_frequency_mode(-1).is_err());
        assert!(modal.set_frequency_mode(999).is_err());
        assert!(modal.set_frequency_mode(8).is_ok(), "default upper bound 8");
        assert_eq!(modal.frequency_mode().unwrap(), 8);
        assert!(modal.set_frequency_mode(9).is_err());
        // With the mode-count option switched off the bound is 300.
        modal.set_mode_count_option(false, 8);
        assert_eq!(modal.frequency_mode_upper_bound(), 300);
        assert!(modal.set_frequency_mode(300).is_ok());
        assert!(modal.set_frequency_mode(301).is_err());
        // Three checks, three distinct messages: below 1, above the maximum mode
        // count, above the configured mode count.
        modal.set_mode_count_option(true, 8);
        let messages: Vec<String> = [0, 301, 9]
            .into_iter()
            .map(|v| {
                modal
                    .set_frequency_mode(v)
                    .unwrap_err()
                    .message()
                    .to_owned()
            })
            .collect();
        assert_eq!(messages.len(), 3);
        assert_ne!(messages[0], messages[1]);
        assert_ne!(messages[1], messages[2]);
        assert_ne!(messages[0], messages[2]);
        // frequencyMode is independent of the preset/custom rule.
        assert_eq!(
            modal.refinement_control(),
            RefinementControlTypes::NoneRefinementControlType
        );
    }

    /// `Settings.adaptiveMeshRefinementSettings` fails with code 3 on study types
    /// without adaptive refinement, including structural buckling.
    #[test]
    fn adaptive_read_gates() {
        let ok = Settings::new(StudyTypes::LinearStaticStressStudyType);
        assert!(ok.adaptive_mesh_refinement_settings().is_ok());
        let buckling = Settings::new(StudyTypes::StructuralBucklingStudyType);
        let err = buckling.adaptive_mesh_refinement_settings().unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        let generative = Settings::new(StudyTypes::GenerativeStudyType);
        assert!(generative.adaptive_mesh_refinement_settings().is_err());
        let unknown = Settings::new(StudyTypes::UnknownStudyType);
        assert!(unknown.general_settings().is_err());
        assert!(unknown.mesh_settings().is_err());
    }

    /// The commit writes only the edited properties: an unedited property keeps the
    /// target's current value even when the copy was read earlier.
    #[test]
    fn commit_writes_only_edited_properties() {
        let mut target = Settings::new(StudyTypes::LinearStaticStressStudyType);
        let mut copy = target.clone();
        copy.general.set_contact_detection_tolerance(0.5).unwrap();
        copy.mesh.set_max_aspect_ratio(15.0).unwrap();
        // Concurrent change to another property of the target.
        target.mesh.set_min_element_size(0.5).unwrap();
        copy.commit(&mut target);
        assert_eq!(
            target
                .general_settings()
                .unwrap()
                .contact_detection_tolerance(),
            0.5,
            "edited property written"
        );
        assert_eq!(target.mesh_settings().unwrap().max_aspect_ratio(), 15.0);
        assert_eq!(
            target.mesh_settings().unwrap().min_element_size(),
            0.5,
            "unedited property keeps the target's value"
        );
    }

    /// The adaptive commit applies dirty fields in ascending order: the control field
    /// sets the automatic-control flag (true for a preset, false for Custom).
    #[test]
    fn adaptive_commit_auto_control_flag() {
        let mut target =
            AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        let mut copy = target.clone();
        copy.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        copy.set_maximum_number_of_refinements(7).unwrap();
        copy.commit(&mut target);
        assert!(!target.refinement_auto_control, "Custom clears the flag");
        assert_eq!(target.maximum_number_of_refinements(), 7);
        let mut copy2 = target.clone();
        copy2
            .set_refinement_control(RefinementControlTypes::LowRefinementControlType)
            .unwrap();
        copy2.commit(&mut target);
        assert!(target.refinement_auto_control, "preset sets the flag");
        assert_eq!(target.maximum_number_of_refinements(), 2);
    }

    /// The portion is only committed on study types that support it.
    #[test]
    fn portion_commit_respects_study_type() {
        let mut target =
            AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        let mut copy = target.clone();
        copy.set_refinement_control(RefinementControlTypes::CustomRefinementControlType)
            .unwrap();
        copy.set_portion_of_elements_to_refine(50.0).unwrap();
        copy.commit(&mut target);
        assert_eq!(target.stored_portion(), 0.5);
    }

    /// `SolveSettings.placeholder` fails with code 5 and the fixed developer message.
    #[test]
    fn solve_settings_placeholder_not_implemented() {
        let s = SolveSettings;
        let err = s.placeholder().unwrap_err();
        assert_eq!(err.code(), ErrorCode::OperationFailed);
        assert_eq!(err.message(), crate::error::NOT_IMPLEMENTED_MESSAGE);
        assert!(s.set_placeholder(1.0).is_err());
    }

    /// The preset table itself: four rows with the settled values.
    #[test]
    fn preset_table_values() {
        assert_eq!(ADAPTIVE_PRESETS.len(), 4);
        assert_eq!(
            ADAPTIVE_PRESETS[0],
            (
                RefinementControlTypes::NoneRefinementControlType,
                0,
                20.0,
                0.9
            )
        );
        assert_eq!(
            ADAPTIVE_PRESETS[1],
            (
                RefinementControlTypes::LowRefinementControlType,
                2,
                20.0,
                0.9
            )
        );
        assert_eq!(
            ADAPTIVE_PRESETS[2],
            (
                RefinementControlTypes::MediumRefinementControlType,
                4,
                10.0,
                0.75
            )
        );
        assert_eq!(
            ADAPTIVE_PRESETS[3],
            (
                RefinementControlTypes::HighRefinementControlType,
                6,
                5.0,
                0.6
            )
        );
    }

    /// The type-restricted adaptive members fail on read as well as on write, and the
    /// baseline default is Von Mises on every supporting type.
    #[test]
    fn adaptive_type_restricted_getters() {
        let modal = AdaptiveMeshRefinementSettings::new(StudyTypes::ModalFrequenciesStudyType);
        assert_eq!(
            modal.portion_of_elements_to_refine().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            modal.results_for_baseline_accuracy().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(modal.frequency_mode(), Ok(1));
        let lss = AdaptiveMeshRefinementSettings::new(StudyTypes::LinearStaticStressStudyType);
        assert_eq!(
            lss.frequency_mode().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let mut thermal = AdaptiveMeshRefinementSettings::new(StudyTypes::ThermalStudyType);
        assert_eq!(
            thermal.results_for_baseline_accuracy(),
            Ok(BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType)
        );
        let err = thermal
            .set_results_for_baseline_accuracy(
                BaselineAccuracyResultTypes::UnknownBaselineAccuracyResultType,
            )
            .unwrap_err();
        assert!(err.message().contains("not a valid type"));
        assert!(
            thermal
                .set_results_for_baseline_accuracy(
                    BaselineAccuracyResultTypes::VonMisesStressBaselineAccuracyResultType
                )
                .is_err()
        );
    }
}

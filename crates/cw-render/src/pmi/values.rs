//! PMI value objects: `PMIGeometricValue`, `PMIGeometricValueTolerance`,
//! `PMIDisplaySettings` and the document-level `PMISettings`.

use super::iso286;
use crate::enums::{PmiStandardType, PmiToleranceType, PmiUnitType};
use crate::error::{ApiError, ApiResult};

/// A fit class split into deviation letters and grade (`H` + `7`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ToleranceClass {
    /// Deviation letters.
    pub deviation: String,
    /// Grade digits.
    pub grade: String,
}

impl ToleranceClass {
    /// Splits a fit at the first digit: the letters before it are the deviation, the rest
    /// the grade.
    #[must_use]
    pub fn split(fit: &str) -> Self {
        let at = fit.find(|c: char| c.is_ascii_digit()).unwrap_or(fit.len());
        Self {
            deviation: fit[..at].to_owned(),
            grade: fit[at..].to_owned(),
        }
    }

    /// Deviation and grade joined.
    #[must_use]
    pub fn value(&self) -> String {
        format!("{}{}", self.deviation, self.grade)
    }

    fn is_set(&self) -> bool {
        !self.deviation.is_empty() || !self.grade.is_empty()
    }
}

/// `PMIGeometricValueTolerance`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GeometricValueTolerance {
    /// `hasTolerances`.
    has_tolerances: bool,
    has_lower: bool,
    lower: f64,
    has_upper: bool,
    upper: f64,
    has_class: bool,
    class: ToleranceClass,
    has_shaft_class: bool,
    shaft_class: ToleranceClass,
    has_type: bool,
    tolerance_type: i32,
}

/// The value a fit-class side resolves to.
enum FitSide {
    Skip,
    Values(f64, f64),
}

impl GeometricValueTolerance {
    /// `create()`: every field zero, so the type reads as symmetric with none set.
    #[must_use]
    pub fn create() -> Self {
        Self::default()
    }

    /// `hasTolerances`.
    #[must_use]
    pub const fn has_tolerances(&self) -> bool {
        self.has_tolerances
    }

    /// `hasTolerances` (set): only the flag changes.
    pub fn set_has_tolerances(&mut self, v: bool) -> bool {
        self.has_tolerances = v;
        true
    }

    /// `hasLowerTolerance`.
    #[must_use]
    pub const fn has_lower_tolerance(&self) -> bool {
        self.has_lower
    }

    /// `lowerTolerance` (cm): the stored value, whatever the flags say.
    #[must_use]
    pub const fn lower_tolerance(&self) -> f64 {
        self.lower
    }

    /// `hasUpperTolerance`.
    #[must_use]
    pub const fn has_upper_tolerance(&self) -> bool {
        self.has_upper
    }

    /// `upperTolerance` (cm): the stored value, whatever the flags say.
    #[must_use]
    pub const fn upper_tolerance(&self) -> f64 {
        self.upper
    }

    /// `hasToleranceClass`.
    #[must_use]
    pub const fn has_tolerance_class(&self) -> bool {
        self.has_class
    }

    /// `toleranceClassDeviation`.
    #[must_use]
    pub fn tolerance_class_deviation(&self) -> &str {
        &self.class.deviation
    }

    /// `toleranceClassGrade`.
    #[must_use]
    pub fn tolerance_class_grade(&self) -> &str {
        &self.class.grade
    }

    /// `hasShaftToleranceClass`.
    #[must_use]
    pub const fn has_shaft_tolerance_class(&self) -> bool {
        self.has_shaft_class
    }

    /// `shaftToleranceClassDeviation`.
    #[must_use]
    pub fn shaft_tolerance_class_deviation(&self) -> &str {
        &self.shaft_class.deviation
    }

    /// `shaftToleranceClassGrade`.
    #[must_use]
    pub fn shaft_tolerance_class_grade(&self) -> &str {
        &self.shaft_class.grade
    }

    /// `hasToleranceType`.
    #[must_use]
    pub const fn has_tolerance_type(&self) -> bool {
        self.has_type
    }

    /// `toleranceType`: the stored type, whatever `hasToleranceType` says.
    #[must_use]
    pub fn tolerance_type(&self) -> PmiToleranceType {
        PmiToleranceType::from_value(self.tolerance_type).unwrap_or(PmiToleranceType::Symmetric)
    }

    fn set_type(&mut self, t: PmiToleranceType) {
        self.has_type = true;
        self.tolerance_type = t.value();
    }

    /// Clears the tolerances, limits and fit classes, keeping the type.
    fn reset(&mut self) {
        *self = Self {
            has_type: self.has_type,
            tolerance_type: self.tolerance_type,
            ..Self::default()
        };
    }

    fn set_limits(&mut self, lower: f64, upper: f64) {
        self.has_tolerances = true;
        self.has_lower = true;
        self.lower = lower;
        self.has_upper = true;
        self.upper = upper;
    }

    /// `setSymmetric(t)`: upper `+t`, lower `−t`; earlier fit classes are kept.
    pub fn set_symmetric(&mut self, t: f64) -> bool {
        self.set_limits(-t, t);
        self.set_type(PmiToleranceType::Symmetric);
        true
    }

    /// `setDeviation(upper, lower)`: stored as given; earlier fit classes are kept.
    pub fn set_deviation(&mut self, upper: f64, lower: f64) -> bool {
        self.set_limits(lower, upper);
        self.set_type(PmiToleranceType::Deviation);
        true
    }

    /// `setLimitsStacked(min, max)`: after a reset, the limits are stored as given
    /// (lower = min, upper = max).
    pub fn set_limits_stacked(&mut self, min: f64, max: f64) -> bool {
        self.reset();
        self.set_limits(min, max);
        self.set_type(PmiToleranceType::LimitsStacked);
        true
    }

    /// `setLimitsLinear(min, max)`: as [`Self::set_limits_stacked`].
    pub fn set_limits_linear(&mut self, min: f64, max: f64) -> bool {
        self.reset();
        self.set_limits(min, max);
        self.set_type(PmiToleranceType::LimitsLinear);
        true
    }

    fn set_flag_type(&mut self, t: PmiToleranceType) -> bool {
        self.reset();
        self.has_tolerances = true;
        self.set_type(t);
        true
    }

    /// `setMAX()`: after a reset, tolerances on with no limits.
    pub fn set_max(&mut self) -> bool {
        self.set_flag_type(PmiToleranceType::Max)
    }

    /// `setMIN()`: as [`Self::set_max`].
    pub fn set_min(&mut self) -> bool {
        self.set_flag_type(PmiToleranceType::Min)
    }

    /// `setBasic()`: as [`Self::set_max`].
    pub fn set_basic(&mut self) -> bool {
        self.set_flag_type(PmiToleranceType::Basic)
    }

    fn reset_for_fit(&mut self) {
        self.reset();
        self.has_tolerances = true;
    }

    fn resolve_side(class: &ToleranceClass, size_mm: f64, hole: bool) -> Option<FitSide> {
        let value = class.value();
        let valid = if hole {
            iso286::is_valid_hole_tolerance(&value, size_mm)
        } else {
            iso286::is_valid_shaft_tolerance(&value, size_mm)
        };
        if valid {
            let (lo, hi) = if hole {
                (
                    iso286::hole_lower_tolerance(&value, size_mm),
                    iso286::hole_upper_tolerance(&value, size_mm),
                )
            } else {
                (
                    iso286::shaft_lower_tolerance(&value, size_mm),
                    iso286::shaft_upper_tolerance(&value, size_mm),
                )
            };
            Some(FitSide::Values(lo, hi))
        } else if value == "N/A" {
            Some(FitSide::Skip)
        } else {
            None
        }
    }

    /// Whether the type is one of the limits-and-fits types.
    #[must_use]
    pub fn is_limits_fits(&self) -> bool {
        (6..=9).contains(&self.tolerance_type)
    }

    /// The shaft tolerance a limits-and-fits value passes on: this tolerance's type and
    /// shaft class, with the limits of that class at `size_cm`. `None` when the class has no
    /// limits at that size.
    #[must_use]
    pub fn shaft_fit_at(&self, size_cm: f64) -> Option<Self> {
        let mut t = Self {
            has_type: self.has_type,
            tolerance_type: self.tolerance_type,
            ..Self::default()
        };
        if self.shaft_class.is_set() {
            t.has_shaft_class = true;
            t.shaft_class = self.shaft_class.clone();
            let mut probe = Self {
                shaft_class: self.shaft_class.clone(),
                has_shaft_class: true,
                ..Self::default()
            };
            if !probe.update_from_tolerance_class(size_cm) {
                return None;
            }
            t.has_upper = probe.has_upper;
            t.upper = probe.upper;
            t.has_lower = probe.has_lower;
            t.lower = probe.lower;
            t.has_tolerances = true;
        }
        Some(t)
    }

    /// Resolves the class strings at `size` (cm): shaft first, then hole (a hole result
    /// overwrites the shaft's); `N/A` skips a side; results stored in cm.
    fn update_from_tolerance_class(&mut self, size_cm: f64) -> bool {
        let hole_set = self.class.is_set();
        let shaft_set = self.shaft_class.is_set();
        if !hole_set && !shaft_set {
            return true;
        }
        let size_mm = size_cm * 10.0;
        let mut result = None;
        if shaft_set {
            match Self::resolve_side(&self.shaft_class, size_mm, false) {
                Some(FitSide::Values(lo, hi)) => result = Some((lo, hi)),
                Some(FitSide::Skip) => {}
                None => return false,
            }
            self.has_shaft_class = true;
        }
        if hole_set {
            match Self::resolve_side(&self.class, size_mm, true) {
                Some(FitSide::Values(lo, hi)) => result = Some((lo, hi)),
                Some(FitSide::Skip) => {}
                None => return false,
            }
            self.has_class = true;
        }
        match result {
            None => {
                self.has_lower = false;
                self.has_upper = false;
            }
            Some((lo, hi)) => self.set_limits(lo / 10.0, hi / 10.0),
        }
        true
    }

    fn set_fit(
        &mut self,
        size: f64,
        hole_fit: Option<&str>,
        shaft_fit: Option<&str>,
        t: PmiToleranceType,
    ) -> ApiResult<bool> {
        self.reset_for_fit();
        let hole_fit = hole_fit.ok_or_else(|| ApiError::bad_call("the hole fit is missing"))?;
        let shaft_fit = shaft_fit.ok_or_else(|| ApiError::bad_call("the shaft fit is missing"))?;
        if !hole_fit.is_empty() {
            self.class = ToleranceClass::split(hole_fit);
        }
        if !shaft_fit.is_empty() {
            self.shaft_class = ToleranceClass::split(shaft_fit);
        }
        let mut probe = self.clone();
        if !probe.update_from_tolerance_class(size) {
            return Err(ApiError::bad_call("the fit is not defined for this size"));
        }
        probe.set_type(t);
        *self = probe;
        Ok(true)
    }

    /// `setLimitsFitsStacked(size, holeFit, shaftFit)`: the state is reset first; null fits
    /// and fits not defined at `size` (cm) fail, leaving the reset state plus the class
    /// strings — the call is not atomic. An empty fit skips that side.
    ///
    /// # Errors
    /// Code 3 for a null fit or a fit not defined at the size.
    pub fn set_limits_fits_stacked(
        &mut self,
        size: f64,
        hole_fit: Option<&str>,
        shaft_fit: Option<&str>,
    ) -> ApiResult<bool> {
        self.set_fit(
            size,
            hole_fit,
            shaft_fit,
            PmiToleranceType::LimitsFitsStacked,
        )
    }

    /// `setLimitsFitsLinear(size, holeFit, shaftFit)`.
    ///
    /// # Errors
    /// As [`Self::set_limits_fits_stacked`].
    pub fn set_limits_fits_linear(
        &mut self,
        size: f64,
        hole_fit: Option<&str>,
        shaft_fit: Option<&str>,
    ) -> ApiResult<bool> {
        self.set_fit(
            size,
            hole_fit,
            shaft_fit,
            PmiToleranceType::LimitsFitsLinear,
        )
    }

    /// `setLimitsFitsSizeLimits(size, holeFit, shaftFit)`.
    ///
    /// # Errors
    /// As [`Self::set_limits_fits_stacked`].
    pub fn set_limits_fits_size_limits(
        &mut self,
        size: f64,
        hole_fit: Option<&str>,
        shaft_fit: Option<&str>,
    ) -> ApiResult<bool> {
        self.set_fit(
            size,
            hole_fit,
            shaft_fit,
            PmiToleranceType::LimitsFitsSizeLimits,
        )
    }

    /// `setLimitsFitsTolerance(size, holeFit, shaftFit)`.
    ///
    /// # Errors
    /// As [`Self::set_limits_fits_stacked`].
    pub fn set_limits_fits_tolerance(
        &mut self,
        size: f64,
        hole_fit: Option<&str>,
        shaft_fit: Option<&str>,
    ) -> ApiResult<bool> {
        self.set_fit(
            size,
            hole_fit,
            shaft_fit,
            PmiToleranceType::LimitsFitsTolerance,
        )
    }
}

/// `PMIGeometricValue`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GeometricValue {
    has_value: bool,
    is_overridden: bool,
    value: f64,
    /// `tolerance`.
    pub tolerance: GeometricValueTolerance,
}

impl GeometricValue {
    /// `create()`: no value, 0, no tolerances.
    #[must_use]
    pub fn create() -> Self {
        Self::default()
    }

    /// A value carried by the model (not overridden).
    #[must_use]
    pub fn modeled(value: f64) -> Self {
        Self {
            has_value: true,
            is_overridden: false,
            value,
            tolerance: GeometricValueTolerance::default(),
        }
    }

    /// `hasValue`.
    #[must_use]
    pub const fn has_value(&self) -> bool {
        self.has_value
    }

    /// `hasValue` (set): leaves `value` as it is.
    pub fn set_has_value(&mut self, v: bool) -> bool {
        self.has_value = v;
        true
    }

    /// `isOverriddenValue`.
    #[must_use]
    pub const fn is_overridden_value(&self) -> bool {
        self.is_overridden
    }

    /// `value` (cm or rad).
    #[must_use]
    pub const fn value(&self) -> f64 {
        self.value
    }

    /// `value` (set): also sets `hasValue` and `isOverriddenValue`.
    pub fn set_value(&mut self, v: f64) -> bool {
        self.value = v;
        self.has_value = true;
        self.is_overridden = true;
        true
    }

    /// Takes a hole's modeled `value` when this one has `hasValue` and is essentially zero,
    /// then flags the value as overridden unless it is essentially the modeled one.
    pub(crate) fn resolve_against(&mut self, modeled: f64, may_take_modeled: bool) {
        if may_take_modeled && self.has_value && essentially_equal(self.value, 0.0) {
            self.value = modeled;
            self.has_value = true;
            self.is_overridden = false;
        }
        if !essentially_equal(self.value, modeled) {
            self.is_overridden = true;
        }
    }
}

/// Checks a precision value.
///
/// # Errors
/// Code 3 outside 0..9.
pub fn check_precision(v: i32) -> ApiResult<i32> {
    if (0..=9).contains(&v) {
        Ok(v)
    } else {
        Err(ApiError::bad_call("the precision must be between 0 and 9"))
    }
}

/// `PMIDisplaySettings`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DisplaySettings {
    /// `unitType`.
    pub unit_type: PmiUnitType,
    precision: i32,
    /// `hasLeadingZeros`.
    pub has_leading_zeros: bool,
    /// `hasTrailingZeros`.
    pub has_trailing_zeros: bool,
    /// `hasUnitAbbreviation`.
    pub has_unit_abbreviation: bool,
}

/// The application's unit-value display preferences that display settings start from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitDisplayPreferences {
    /// General precision (decimal places).
    pub general_precision: i32,
    /// Whether trailing zeros are hidden.
    pub hide_trailing_zeros: bool,
}

impl Default for UnitDisplayPreferences {
    /// The standard preferences: precision 3, trailing zeros hidden.
    fn default() -> Self {
        Self {
            general_precision: 3,
            hide_trailing_zeros: true,
        }
    }
}

impl DisplaySettings {
    /// `create()`: document units, the application's general precision, trailing zeros
    /// shown unless the application hides them, leading zeros on, no unit abbreviation.
    /// The values are copied now; later preference changes do not reach it.
    #[must_use]
    pub const fn create(preferences: UnitDisplayPreferences) -> Self {
        Self {
            unit_type: PmiUnitType::UseDocumentUnit,
            precision: preferences.general_precision,
            has_leading_zeros: true,
            has_trailing_zeros: !preferences.hide_trailing_zeros,
            has_unit_abbreviation: false,
        }
    }

    /// `precision`.
    #[must_use]
    pub const fn precision(&self) -> i32 {
        self.precision
    }

    /// `precision` (set).
    ///
    /// # Errors
    /// Code 3 outside 0..9.
    pub fn set_precision(&mut self, v: i32) -> ApiResult<bool> {
        self.precision = check_precision(v)?;
        Ok(true)
    }
}

/// The tolerance of the settings' "essentially" comparisons.
const ESSENTIAL: f64 = 1e-8;

pub(crate) fn essentially_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < ESSENTIAL
}

fn essentially_zero(a: f64) -> bool {
    a.abs() <= ESSENTIAL && a.abs() != ESSENTIAL
}

fn essentially_greater(a: f64, b: f64) -> bool {
    ESSENTIAL <= (a - b).abs() && b < a
}

fn essentially_less(a: f64, b: f64) -> bool {
    ESSENTIAL <= (a - b).abs() && a < b
}

/// The application's PMI preferences a design's settings are seeded from when its first
/// annotation is made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PmiPreferences {
    /// Whether the annotation size follows the design's size.
    pub use_automatic_annotation_size: bool,
    /// The annotation size used otherwise (cm).
    pub default_annotation_size: f64,
    /// The default tolerance (cm).
    pub default_annotation_tolerance: f64,
}

impl Default for PmiPreferences {
    /// Automatic size on, 0.5 cm otherwise, tolerance 0.01 cm.
    fn default() -> Self {
        Self {
            use_automatic_annotation_size: true,
            default_annotation_size: 0.5,
            default_annotation_tolerance: 0.01,
        }
    }
}

/// The automatic annotation size of a design (cm): 0.5 when it has no bodies, else 2.5 %
/// of the diameter of their bounding box, rounded in the document's length unit
/// (`cm_per_unit` cm each) to one significant digit and a tenth, with halves kept outside
/// 1..2.
#[must_use]
pub fn automatic_annotation_size(box_diameter: Option<f64>, cm_per_unit: f64) -> f64 {
    let Some(d) = box_diameter else {
        return 0.5;
    };
    let x = d * 0.025 / cm_per_unit;
    let p = 10.0_f64.powf(x.log10().floor());
    let whole = (x / p).round();
    let tenth = ((x / p) * 10.0).round() / 10.0;
    let mut r = tenth;
    if !(essentially_greater(x, 1.0) && essentially_less(x, 2.0))
        && !essentially_equal((whole - tenth).abs(), 0.5)
    {
        r = whole;
        if essentially_greater(tenth - 0.25, whole) && essentially_less(tenth - 0.5, whole) {
            r = whole + 0.5;
        }
    }
    p * r * cm_per_unit
}

/// `Design.pmiSettings`.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiSettings {
    /// The standard set explicitly; `None` while it is inferred from the unit system.
    standard: Option<PmiStandardType>,
    annotation_size: f64,
    use_automatic_annotation_size: bool,
    automatic_annotation_size: f64,
    default_tolerance: f64,
    default_precision: i32,
    /// `isLeadingZeroShown`.
    pub is_leading_zero_shown: bool,
    /// `isTrailingZeroShown`.
    pub is_trailing_zero_shown: bool,
}

impl Default for PmiSettings {
    /// A new design's settings: the standard inferred, size 3 cm with automatic sizing on,
    /// tolerance 0.01 cm, precision 3, leading zeros shown, trailing zeros hidden.
    fn default() -> Self {
        Self {
            standard: None,
            annotation_size: 3.0,
            use_automatic_annotation_size: true,
            automatic_annotation_size: 0.0,
            default_tolerance: 0.01,
            default_precision: 3,
            is_leading_zero_shown: true,
            is_trailing_zero_shown: false,
        }
    }
}

impl PmiSettings {
    /// `pmiStandardType`: the standard set explicitly, else ASME for a design in an
    /// imperial unit system and ISO otherwise.
    #[must_use]
    pub fn pmi_standard_type(&self, imperial: bool) -> PmiStandardType {
        self.standard.unwrap_or(if imperial {
            PmiStandardType::Asme
        } else {
            PmiStandardType::Iso
        })
    }

    /// `pmiStandardType` (set): stops the inference.
    pub fn set_pmi_standard_type(&mut self, v: PmiStandardType) -> bool {
        self.standard = Some(v);
        true
    }

    /// `annotationSize` (cm).
    #[must_use]
    pub const fn annotation_size(&self) -> f64 {
        self.annotation_size
    }

    /// `annotationSize` (set): a size given turns automatic sizing off; a size essentially
    /// equal to the current one changes nothing.
    ///
    /// # Errors
    /// Code 3 for a size that is not essentially greater than zero.
    pub fn set_annotation_size(&mut self, v: f64) -> ApiResult<bool> {
        if v <= 0.0 || !essentially_greater(v, 0.0) {
            return Err(ApiError::bad_call(
                "the annotation size must be greater than zero",
            ));
        }
        self.use_automatic_annotation_size = false;
        if !essentially_equal(v, self.annotation_size) {
            self.annotation_size = v;
        }
        Ok(true)
    }

    /// Whether the annotation size follows the design's size.
    #[must_use]
    pub const fn use_automatic_annotation_size(&self) -> bool {
        self.use_automatic_annotation_size
    }

    /// Turns automatic sizing on or off; either way the size becomes the automatic size,
    /// unless it is already on and the sizes are essentially equal.
    pub fn set_use_automatic_annotation_size(&mut self, on: bool) {
        if on == self.use_automatic_annotation_size
            && (!on || essentially_equal(self.annotation_size, self.automatic_annotation_size))
        {
            return;
        }
        self.annotation_size = self.automatic_annotation_size;
        self.use_automatic_annotation_size = on;
    }

    /// Records the design's automatic size (cm); it becomes the size while automatic
    /// sizing is on. A size essentially equal to the recorded one, or essentially zero, is
    /// ignored.
    pub fn set_automatic_annotation_size(&mut self, v: f64) {
        if essentially_equal(v, self.automatic_annotation_size) || essentially_zero(v) {
            return;
        }
        self.automatic_annotation_size = v;
        if self.use_automatic_annotation_size {
            self.annotation_size = v;
        }
    }

    /// Seeds the settings when the design's first annotation is made: automatic sizing
    /// from the preferences, the automatic size, the preferred size when automatic sizing
    /// is off, and the preferred tolerance.
    pub fn initialize_for_first_annotation(
        &mut self,
        preferences: PmiPreferences,
        automatic_size: f64,
    ) {
        self.set_use_automatic_annotation_size(preferences.use_automatic_annotation_size);
        self.set_automatic_annotation_size(automatic_size);
        if !self.use_automatic_annotation_size {
            let v = preferences.default_annotation_size;
            if !essentially_equal(v, self.annotation_size) && !essentially_zero(v) {
                self.annotation_size = v;
            }
        }
        let t = preferences.default_annotation_tolerance;
        if !essentially_equal(t, self.default_tolerance) {
            self.default_tolerance = t;
        }
    }

    /// `defaultTolerance` (cm).
    #[must_use]
    pub const fn default_tolerance(&self) -> f64 {
        self.default_tolerance
    }

    /// `defaultTolerance` (set): a tolerance essentially equal to the current one changes
    /// nothing.
    ///
    /// # Errors
    /// Code 3 for a tolerance that is not essentially greater than zero.
    pub fn set_default_tolerance(&mut self, v: f64) -> ApiResult<bool> {
        if v <= 0.0 || !essentially_greater(v, 0.0) {
            return Err(ApiError::bad_call(
                "the default tolerance must be greater than zero",
            ));
        }
        if !essentially_equal(v, self.default_tolerance) {
            self.default_tolerance = v;
        }
        Ok(true)
    }

    /// `defaultPrecision`.
    #[must_use]
    pub const fn default_precision(&self) -> i32 {
        self.default_precision
    }

    /// `defaultPrecision` (set).
    ///
    /// # Errors
    /// Code 3 outside 0..9.
    pub fn set_default_precision(&mut self, v: i32) -> ApiResult<bool> {
        self.default_precision = check_precision(v)?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometric_value() {
        let mut v = GeometricValue::create();
        assert!(!v.has_value() && v.value() == 0.0 && !v.tolerance.has_tolerances());
        v.set_has_value(true);
        assert!(!v.is_overridden_value());
        v.set_value(1.5);
        assert!(v.has_value() && v.is_overridden_value());
    }

    #[test]
    fn plain_tolerances() {
        let mut t = GeometricValueTolerance::create();
        assert_eq!(t.tolerance_type(), PmiToleranceType::Symmetric);
        assert!(!t.has_tolerance_type());
        t.set_symmetric(0.01);
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (-0.01, 0.01));
        assert_eq!(t.tolerance_type(), PmiToleranceType::Symmetric);
        t.set_deviation(0.02, -0.01);
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (-0.01, 0.02));
        t.set_limits_linear(1.0, 1.1);
        assert_eq!(t.tolerance_type(), PmiToleranceType::LimitsLinear);
        // Turning tolerances off changes only that flag.
        t.set_has_tolerances(false);
        assert!(!t.has_tolerances());
        assert!(t.has_tolerance_type() && t.has_lower_tolerance());
        assert_eq!(t.tolerance_type(), PmiToleranceType::LimitsLinear);
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (1.0, 1.1));
        // MAX resets the limits but keeps nothing else.
        t.set_max();
        assert!(t.has_tolerances() && !t.has_lower_tolerance() && !t.has_upper_tolerance());
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (0.0, 0.0));
        assert_eq!(t.tolerance_type(), PmiToleranceType::Max);
    }

    #[test]
    fn symmetric_and_deviation_keep_fit_classes() {
        let mut t = GeometricValueTolerance::create();
        t.set_limits_fits_stacked(1.0, Some("H7"), Some("g6"))
            .unwrap();
        t.set_symmetric(0.1);
        assert!(t.has_tolerance_class() && t.has_shaft_tolerance_class());
        assert_eq!(t.tolerance_class_grade(), "7");
        t.set_deviation(0.2, 0.1);
        assert!(t.has_tolerance_class());
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (0.1, 0.2));
        t.set_limits_stacked(5.9, 6.1);
        assert!(!t.has_tolerance_class() && !t.has_shaft_tolerance_class());
        assert_eq!(t.tolerance_class_grade(), "");
        assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (5.9, 6.1));
        // A fit that fails resets first and keeps the old type.
        assert!(t.set_limits_fits_linear(1.0, None, Some("h6")).is_err());
        assert_eq!(t.tolerance_type(), PmiToleranceType::LimitsStacked);
        assert!(t.has_tolerances() && !t.has_lower_tolerance());
    }

    #[test]
    fn fits_resolve_in_cm() {
        let mut t = GeometricValueTolerance::create();
        // 1 cm = 10 mm: H7 → 0 .. +0.015 mm → 0 .. 0.0015 cm.
        t.set_limits_fits_stacked(1.0, Some("H7"), Some("g6"))
            .unwrap();
        assert!((t.upper_tolerance() - 0.0015).abs() < 1e-12);
        assert_eq!(t.lower_tolerance(), 0.0);
        assert_eq!(
            (t.tolerance_class_deviation(), t.tolerance_class_grade()),
            ("H", "7")
        );
        assert_eq!(
            (
                t.shaft_tolerance_class_deviation(),
                t.shaft_tolerance_class_grade()
            ),
            ("g", "6")
        );
        assert!(t.has_tolerance_class() && t.has_shaft_tolerance_class());
        assert_eq!(t.tolerance_type(), PmiToleranceType::LimitsFitsStacked);
        // Shaft only.
        t.set_limits_fits_linear(1.0, Some(""), Some("h6")).unwrap();
        assert!((t.lower_tolerance() + 0.0009).abs() < 1e-12);
        assert!(!t.has_tolerance_class());
        // N/A skips a side; nothing resolved clears the limits.
        t.set_limits_fits_tolerance(1.0, Some("N/A"), Some(""))
            .unwrap();
        assert!(!t.has_lower_tolerance() && !t.has_upper_tolerance());
    }

    #[test]
    fn failed_fits_are_not_atomic() {
        let mut t = GeometricValueTolerance::create();
        t.set_symmetric(0.5);
        assert_eq!(
            t.set_limits_fits_stacked(1.0, Some("Q7"), Some("h6"))
                .unwrap_err()
                .code_value(),
            3
        );
        assert!(t.has_tolerances());
        assert!(t.has_tolerance_type() && !t.has_lower_tolerance());
        assert_eq!(t.tolerance_type(), PmiToleranceType::Symmetric);
        assert_eq!(t.tolerance_class_deviation(), "Q");
        assert_eq!(t.shaft_tolerance_class_deviation(), "h");
        let mut u = GeometricValueTolerance::create();
        u.set_symmetric(0.5);
        assert!(
            u.set_limits_fits_size_limits(1.0, None, Some("h6"))
                .is_err()
        );
        assert!(u.has_tolerance_type() && u.has_tolerances());
        assert_eq!(u.shaft_tolerance_class_deviation(), "");
    }

    #[test]
    fn settings_ranges() {
        let mut s = PmiSettings::default();
        assert!(s.set_annotation_size(0.0).is_err());
        assert!(s.set_default_tolerance(-1.0).is_err());
        assert!(s.set_default_precision(10).is_err());
        assert!(s.set_annotation_size(1e-9).is_err());
        assert!(s.set_annotation_size(f64::NAN).is_err());
        s.set_default_precision(4).unwrap();
        let mut d = DisplaySettings::create(UnitDisplayPreferences {
            general_precision: 4,
            hide_trailing_zeros: false,
        });
        assert_eq!(d.precision(), 4);
        assert!(d.has_trailing_zeros && d.has_leading_zeros && !d.has_unit_abbreviation);
        assert_eq!(d.unit_type, PmiUnitType::UseDocumentUnit);
        assert!(d.set_precision(-1).is_err());
        d.set_precision(9).unwrap();
    }
}

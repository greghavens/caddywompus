//! Segment signatures: the per-face parts of a hole signature (cylinder, cone, chamfer, flat,
//! torus, fillet), as held by Hole Manager groups and hole templates.
//!
//! Every segment has an id, a face type, three operation-id sets, an optional colour and
//! optional PMI notes, and optional source geometry (present for segments recognised in the
//! document, absent for template segments). The kind-specific data holds radii, heights and
//! angles as [`DimensionConstraint`]s, which may be exact values, ranges or open limits.
//!
//! Lengths are millimetres and angles radians, as in the signature XML.

use std::collections::BTreeSet;

use super::dimension::{DimensionConstraint as Dc, DimensionType, NumberError};
use crate::xml::Element;

/// The tolerance of the segment comparisons (`EPS_MM`).
pub const EPS_MM: f64 = 1e-5;

/// A failure while reading a signature or template element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TemplateError {
    /// A required attribute is missing.
    AttributeMissing(String),
    /// An attribute that must not be negative holds a minus sign.
    AttributeNegative(String),
    /// An enumeration attribute holds an unknown name.
    UnrecognizedEnumValue {
        /// The attribute.
        attribute: String,
        /// The value found.
        value: String,
    },
    /// The signature is not valid; the message is the one shown.
    Invalid(String),
    /// The signature was written by a newer version than this reader knows.
    VersionTooNew(i32),
    /// A number the standard conversions refuse (`invalid stoi argument`, `stoul argument out
    /// of range` and so on).
    Number(String),
}

impl From<NumberError> for TemplateError {
    fn from(e: NumberError) -> Self {
        TemplateError::Number(format!("{e:?}"))
    }
}

/// `std::stoi` on a wide string: leading white space, an optional sign and decimal digits;
/// trailing text is ignored.
pub fn stoi(text: &str) -> Result<i32, TemplateError> {
    let v = strtol_prefix(text).ok_or_else(|| TemplateError::Number("invalid stoi argument".into()))?;
    i32::try_from(v).map_err(|_| TemplateError::Number("stoi argument out of range".into()))
}

/// `std::stoul` on a wide string (32-bit `unsigned long`). A leading minus negates modulo
/// 2^32, as `wcstoul` does.
pub fn stoul(text: &str) -> Result<u32, TemplateError> {
    let t = text.trim_start_matches(is_c_space);
    let (neg, rest) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let digits: &str = &rest[..rest.bytes().take_while(u8::is_ascii_digit).count()];
    if digits.is_empty() {
        return Err(TemplateError::Number("invalid stoul argument".into()));
    }
    let v: u64 = match digits.parse::<u64>() {
        Ok(v) if v <= u64::from(u32::MAX) => v,
        _ => return Err(TemplateError::Number("stoul argument out of range".into())),
    };
    let v = v as u32;
    Ok(if neg { v.wrapping_neg() } else { v })
}

fn is_c_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r')
}

/// `wcstol` base 10 on the leading part of `text`; `None` when no digits are found. Values
/// outside the 32-bit range come back as they are so the caller can refuse them.
fn strtol_prefix(text: &str) -> Option<i64> {
    let t = text.trim_start_matches(is_c_space);
    let (neg, rest) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let n = rest.bytes().take_while(u8::is_ascii_digit).count();
    if n == 0 {
        return None;
    }
    let mut v: i64 = 0;
    for b in rest[..n].bytes() {
        v = v.saturating_mul(10).saturating_add(i64::from(b - b'0'));
    }
    Some(if neg { -v } else { v })
}

/// The surface kind of a segment (`HoleFaceType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum HoleFaceType {
    /// Not a hole face; such segments are skipped when read.
    Unsupported = 0,
    Cylinder = 1,
    Cone = 2,
    Flat = 3,
    Torus = 4,
}

impl HoleFaceType {
    /// The `type` attribute.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cylinder => "Cylinder",
            Self::Cone => "Cone",
            Self::Flat => "Flat",
            Self::Torus => "Torus",
            Self::Unsupported => "Unsupported",
        }
    }

    /// The face type named by a `type` attribute.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "Cylinder" => Self::Cylinder,
            "Cone" => Self::Cone,
            "Flat" => Self::Flat,
            "Torus" => Self::Torus,
            "Unsupported" => Self::Unsupported,
            _ => return Err(unrecognized("type", s)),
        })
    }
}

fn unrecognized(attribute: &str, value: &str) -> TemplateError {
    TemplateError::UnrecognizedEnumValue {
        attribute: attribute.to_string(),
        value: value.to_string(),
    }
}

/// Whether a cone or torus segment is the fillet or chamfer above or below a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum FilletType {
    #[default]
    None = 0,
    Upper = 1,
    Lower = 2,
}

impl FilletType {
    /// The `filletType` attribute.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::Upper => "Upper",
            Self::Lower => "Lower",
        }
    }

    /// The fillet type named by a `filletType` attribute.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "None" => Self::None,
            "Upper" => Self::Upper,
            "Lower" => Self::Lower,
            _ => return Err(unrecognized("filletType", s)),
        })
    }
}

/// How the radius changes from the top of a segment to its bottom.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum RadialChange {
    Constant = 0,
    /// The radius grows downwards (the segment expands).
    Increasing = 1,
    /// The radius shrinks downwards (the segment contracts).
    Decreasing = 2,
    #[default]
    Undefined = 3,
}

impl RadialChange {
    /// The `radialChange` attribute.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Constant => "Constant",
            Self::Increasing => "Increasing",
            Self::Decreasing => "Decreasing",
            Self::Undefined => "Undefined",
        }
    }

    /// The pre-version-11 `isExpanding` attribute value.
    #[must_use]
    pub fn legacy_str(self) -> Option<&'static str> {
        match self {
            Self::Constant => Some("Neither"),
            Self::Increasing => Some("Expanding"),
            Self::Decreasing => Some("Contracting"),
            Self::Undefined => None,
        }
    }

    /// The radial change named by `radialChange` or `isExpanding` (both spellings are read).
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "Increasing" | "Expanding" => Self::Increasing,
            "Decreasing" | "Contracting" => Self::Decreasing,
            "Constant" | "Neither" => Self::Constant,
            _ => return Err(unrecognized("radialChange", s)),
        })
    }

    /// The change seen from the other end.
    #[must_use]
    pub fn reversed(self) -> Self {
        match self {
            Self::Increasing => Self::Decreasing,
            Self::Decreasing => Self::Increasing,
            r => r,
        }
    }
}

/// Whether a dimension is matched against the design geometry or against its PMI annotation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DimensionMatchingType {
    #[default]
    Geometry = 0,
    Pmi = 1,
}

impl DimensionMatchingType {
    /// The attribute value.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Geometry => "Geometry",
            Self::Pmi => "PMI",
        }
    }

    /// The matching type named by an attribute; `attribute` names it in the error.
    pub fn from_name(s: &str, attribute: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "Geometry" => Self::Geometry,
            "PMI" => Self::Pmi,
            _ => return Err(unrecognized(attribute, s)),
        })
    }
}

/// Which three cone values a cone segment is defined by; the fourth is derived.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ConeDefinitionType {
    #[default]
    TopRadiusBottomRadiusHeight = 0,
    TopRadiusHalfAngleHeight = 1,
    BottomRadiusHalfAngleHeight = 2,
    TopRadiusBottomRadiusHalfAngle = 3,
    TopRadiusZeroBottomRadiusFullAngle = 4,
    ZeroBottomRadiusFullAngleHeight = 5,
}

impl ConeDefinitionType {
    /// The `definitionType` attribute.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::TopRadiusBottomRadiusHeight => "TopRadiusBottomRadiusHeight",
            Self::TopRadiusHalfAngleHeight => "TopRadiusHalfAngleHeight",
            Self::BottomRadiusHalfAngleHeight => "BottomRadiusHalfAngleHeight",
            Self::TopRadiusBottomRadiusHalfAngle => "TopRadiusBottomRadiusHalfAngle",
            Self::TopRadiusZeroBottomRadiusFullAngle => "TopRadiusZeroBottomRadiusFullAngle",
            Self::ZeroBottomRadiusFullAngleHeight => "ZeroBottomRadiusFullAngleHeight",
        }
    }

    /// The definition named by a `definitionType` attribute.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "TopRadiusBottomRadiusHeight" => Self::TopRadiusBottomRadiusHeight,
            "TopRadiusHalfAngleHeight" => Self::TopRadiusHalfAngleHeight,
            "BottomRadiusHalfAngleHeight" => Self::BottomRadiusHalfAngleHeight,
            "TopRadiusBottomRadiusHalfAngle" => Self::TopRadiusBottomRadiusHalfAngle,
            "TopRadiusZeroBottomRadiusFullAngle" => Self::TopRadiusZeroBottomRadiusFullAngle,
            "ZeroBottomRadiusFullAngleHeight" => Self::ZeroBottomRadiusFullAngleHeight,
            _ => return Err(unrecognized("definitionType", s)),
        })
    }

    /// Whether the definition gives the bottom radius (types 0 and 3).
    #[must_use]
    pub fn has_bottom_radius(self) -> bool {
        (self as u32) & !3 == 0 && self as u32 != 1
    }

    /// Whether the definition gives the full angle (types 4 and 5).
    #[must_use]
    pub fn has_full_angle(self) -> bool {
        (self as u32).wrapping_sub(4) < 2
    }

    /// Whether the definition gives the half angle (types 1, 2 and 3).
    #[must_use]
    pub fn has_half_angle(self) -> bool {
        (self as u32).wrapping_sub(1) < 3
    }

    /// Whether the definition gives the height (types 0, 1, 2 and 5).
    #[must_use]
    pub fn has_height(self) -> bool {
        (self as u32) < 3 || self as u32 == 5
    }

    /// Whether the definition gives the upper radius (types 0, 1, 3 and 4).
    #[must_use]
    pub fn has_upper_radius(self) -> bool {
        !matches!(self as u32, 2 | 5)
    }

    /// Whether the definition uses an angle (types 1 to 5).
    #[must_use]
    pub fn uses_angle(self) -> bool {
        (self as u32).wrapping_sub(1) < 5
    }
}

/// The segment errors (`SegmentSignatureErrorType`), by their stored numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SegmentError {
    /// The top (or only) radius is invalid.
    TopRadius = 1,
    /// The bottom radius is invalid.
    BottomRadius = 2,
    /// PMI notes are flagged but empty.
    EmptyPmiNotes = 3,
    /// The height is invalid.
    Height = 4,
    /// The half angle is invalid.
    HalfAngle = 5,
    /// The radial change does not fit the radii.
    RadialChange = 6,
    /// The thread depth is invalid.
    ThreadDepth = 7,
    /// The thread signature is invalid.
    Thread = 8,
    /// The minor radius is invalid.
    MinorRadius = 9,
    /// The major radius is invalid.
    MajorRadius = 10,
    /// The top angle is invalid.
    TopAngle = 11,
    /// The sweep angle is invalid.
    SweepAngle = 12,
    /// The fillet or chamfer cannot be built between its neighbours.
    Construction = 13,
    /// The full height is invalid.
    FullHeight = 14,
}

/// The top and bottom radii of a segment whose radius may change, with its radial change.
#[derive(Debug, Clone, PartialEq)]
pub struct TopBottom {
    pub radial_change: RadialChange,
    pub top: Dc,
    pub bottom: Dc,
}

impl Default for TopBottom {
    fn default() -> Self {
        Self {
            radial_change: RadialChange::Undefined,
            top: Dc::undefined(),
            bottom: Dc::undefined(),
        }
    }
}

impl TopBottom {
    /// `inferRadialChange` of a changing-radius segment: from the order of the radii, Constant
    /// when both nominals agree within 1e-5. Unordered radii keep the current value.
    pub fn infer_radial_change(&mut self) {
        let (t, b) = (self.top, self.bottom);
        if t.less_than(&b) {
            self.radial_change = RadialChange::Increasing;
        } else if t.greater_than(&b) {
            self.radial_change = RadialChange::Decreasing;
        } else if t.has_nominal_value() && b.has_nominal_value() {
            let d = t.exact_or_nominal_value() - b.exact_or_nominal_value();
            if -EPS_MM < d && d < EPS_MM {
                self.radial_change = RadialChange::Constant;
            }
        }
    }

    /// The top radius intersected with its smallest possible value: zero when the segment is
    /// Constant or Decreasing, 2e-5 otherwise.
    #[must_use]
    pub fn fully_bounded_top(&self) -> Dc {
        let floor = if matches!(
            self.radial_change,
            RadialChange::Constant | RadialChange::Decreasing
        ) {
            0.0
        } else {
            2e-5
        };
        self.top.intersect(&Dc::minimum(floor), EPS_MM)
    }

    /// The bottom radius intersected with its smallest possible value: 2e-5 when the segment
    /// is Constant or Increasing, zero otherwise.
    #[must_use]
    pub fn fully_bounded_bottom(&self) -> Dc {
        let floor = if matches!(
            self.radial_change,
            RadialChange::Constant | RadialChange::Increasing
        ) {
            2e-5
        } else {
            0.0
        };
        self.bottom.intersect(&Dc::minimum(floor), EPS_MM)
    }

    /// The smaller radius by the radial change (Undefined when unknown).
    #[must_use]
    pub fn min_radius(&self) -> Dc {
        match self.radial_change {
            RadialChange::Constant | RadialChange::Increasing => self.top,
            RadialChange::Decreasing => self.bottom,
            RadialChange::Undefined => Dc::undefined(),
        }
    }

    /// The larger radius by the radial change (Undefined when unknown).
    #[must_use]
    pub fn max_radius(&self) -> Dc {
        match self.radial_change {
            RadialChange::Constant | RadialChange::Decreasing => self.top,
            RadialChange::Increasing => self.bottom,
            RadialChange::Undefined => Dc::undefined(),
        }
    }

    /// Whether both radii are defined and the radial change is known.
    #[must_use]
    pub fn is_fully_defined(&self) -> bool {
        !self.top.is_undefined()
            && !self.bottom.is_undefined()
            && self.radial_change != RadialChange::Undefined
    }

    /// Swaps the radii and the radial change.
    pub fn reverse(&mut self) {
        std::mem::swap(&mut self.top, &mut self.bottom);
        self.radial_change = self.radial_change.reversed();
    }

    /// The radius errors: TopRadius when the top fails the length check, BottomRadius when the
    /// bottom fails the non-negative check.
    fn errors(&self, out: &mut Vec<SegmentError>) {
        if !self.top.is_valid() || !passes_length_check(&self.top) {
            out.push(SegmentError::TopRadius);
        }
        if !self.bottom.is_valid() || !passes_non_negative_check(&self.bottom) {
            out.push(SegmentError::BottomRadius);
        }
    }

    fn read_xml(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        if version < 2 {
            return Ok(());
        }
        if version < 11 {
            let v = e
                .get("isExpanding")
                .ok_or_else(|| TemplateError::AttributeMissing("isExpanding".into()))?;
            self.radial_change = RadialChange::from_name(v)?;
        } else {
            if let Some(v) = e.get("radialChange") {
                self.radial_change = RadialChange::from_name(v)?;
            }
            for c in &e.children {
                if c.name == "topRadius" {
                    self.top = Dc::from_xml(c, "")?;
                }
                if c.name == "bottomRadius" {
                    self.bottom = Dc::from_xml(c, "")?;
                }
            }
        }
        Ok(())
    }

    fn write_xml(&self, mut e: Element, version: i32) -> Element {
        if version < 11 {
            if let Some(s) = self.radial_change.legacy_str() {
                e.set_attr("isExpanding", s);
            }
            return e;
        }
        if self.radial_change != RadialChange::Undefined {
            e.set_attr("radialChange", self.radial_change.as_str());
        }
        e.child(self.top.to_xml("topRadius", ""))
            .child(self.bottom.to_xml("bottomRadius", ""))
    }
}

/// `passesLengthCheck`: an Undefined constraint passes and an Invalid one fails; otherwise
/// the minimum may not be below -1e-5 and the nominal and maximum must exceed 1e-5.
#[must_use]
pub fn passes_length_check(d: &Dc) -> bool {
    match d.kind {
        DimensionType::Undefined => return true,
        DimensionType::Invalid => return false,
        _ => {}
    }
    let min_ok = !d.has_minimum_value() || -EPS_MM <= d.minimum;
    let nom_ok = !d.has_nominal_value() || EPS_MM < d.exact_or_nominal_value();
    let max_ok = !d.has_maximum_value() || d.maximum > EPS_MM;
    min_ok && nom_ok && max_ok
}

/// `passesNonNegativeCheck`: like [`passes_length_check`] with every bound at least -1e-5.
#[must_use]
pub fn passes_non_negative_check(d: &Dc) -> bool {
    match d.kind {
        DimensionType::Undefined => return true,
        DimensionType::Invalid => return false,
        _ => {}
    }
    let min_ok = !d.has_minimum_value() || -EPS_MM <= d.minimum;
    let nom_ok = !d.has_nominal_value() || -EPS_MM <= d.exact_or_nominal_value();
    let max_ok = !d.has_maximum_value() || !(d.maximum < -EPS_MM);
    min_ok && nom_ok && max_ok
}

/// SSE `maxsd`: the first value when it is strictly larger, otherwise the second.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// SSE `minsd`: the first value when it is strictly smaller, otherwise the second.
fn minsd(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The cone-specific values of a cone or chamfer segment.
#[derive(Debug, Clone, PartialEq)]
pub struct ConeData {
    pub radii: TopBottom,
    pub height: Dc,
    pub half_angle: Dc,
    pub definition: ConeDefinitionType,
    pub matching: DimensionMatchingType,
    /// Whether the PMI cone angle takes part.
    pub has_angle: bool,
    pub pmi_cone_angle: Dc,
}

impl Default for ConeData {
    fn default() -> Self {
        Self {
            radii: TopBottom::default(),
            height: Dc::undefined(),
            half_angle: Dc::undefined(),
            definition: ConeDefinitionType::TopRadiusBottomRadiusHeight,
            matching: DimensionMatchingType::Geometry,
            has_angle: false,
            pmi_cone_angle: Dc::undefined(),
        }
    }
}

impl ConeData {
    /// `computeDependentValue`: when the segment is valid, derives the value the definition
    /// leaves out from the three it gives (all exact), or makes it Undefined.
    ///
    /// `valid` is the segment's `isValid` before the update.
    pub fn compute_dependent_value(&mut self, valid: bool) {
        if !valid {
            return;
        }
        let r = &self.radii;
        let expanding = r.radial_change == RadialChange::Increasing;
        match self.definition {
            ConeDefinitionType::TopRadiusBottomRadiusHeight => {
                let (t, b, h) = (r.top, r.bottom, self.height);
                self.half_angle = if t.is_exact() && b.is_exact() && h.is_exact() {
                    let (tv, bv) = (t.nominal, b.nominal);
                    Dc::exact(((maxsd(bv, tv) - minsd(bv, tv)) / h.nominal).atan())
                } else {
                    Dc::undefined()
                };
            }
            ConeDefinitionType::TopRadiusHalfAngleHeight => {
                let (t, a, h) = (r.top, self.half_angle, self.height);
                let bottom = if t.is_exact() && h.is_exact() && a.is_exact() {
                    let sign = if expanding { 1.0 } else { -1.0 };
                    let step = h.nominal * (a.nominal.tan() * sign);
                    Dc::exact(t.nominal + step)
                } else {
                    Dc::undefined()
                };
                self.set_bottom_raw(bottom);
            }
            ConeDefinitionType::BottomRadiusHalfAngleHeight => {
                let (b, a, h) = (r.bottom, self.half_angle, self.height);
                let top = if b.is_exact() && h.is_exact() && a.is_exact() {
                    let sign = if expanding { -1.0 } else { 1.0 };
                    let step = h.nominal * (a.nominal.tan() * sign);
                    Dc::exact(b.nominal + step)
                } else {
                    Dc::undefined()
                };
                self.set_top_raw(top);
            }
            ConeDefinitionType::TopRadiusBottomRadiusHalfAngle => {
                let (t, b, a) = (r.top, r.bottom, self.half_angle);
                self.height = if t.is_exact() && b.is_exact() && a.is_exact() {
                    let tan = a.nominal.tan();
                    if tan == 0.0 {
                        Dc::undefined()
                    } else {
                        let (tv, bv) = (t.nominal, b.nominal);
                        Dc::exact((maxsd(bv, tv) - minsd(bv, tv)) / tan)
                    }
                } else {
                    Dc::undefined()
                };
            }
            ConeDefinitionType::TopRadiusZeroBottomRadiusFullAngle => {
                let (t, a) = (r.top, self.half_angle);
                self.radii.radial_change = RadialChange::Decreasing;
                self.set_bottom_raw(Dc::exact(0.0));
                self.height = if t.is_exact() && a.is_exact() {
                    let tan = a.nominal.tan();
                    if tan == 0.0 {
                        Dc::undefined()
                    } else {
                        Dc::exact(t.nominal / tan)
                    }
                } else {
                    Dc::undefined()
                };
            }
            ConeDefinitionType::ZeroBottomRadiusFullAngleHeight => {
                let (h, a) = (self.height, self.half_angle);
                self.radii.radial_change = RadialChange::Decreasing;
                self.set_bottom_raw(Dc::exact(0.0));
                let top = if h.is_exact() && a.is_exact() {
                    Dc::exact(h.nominal * a.nominal.tan())
                } else {
                    Dc::undefined()
                };
                self.set_top_raw(top);
            }
        }
    }

    /// The base-class radius setter: stores the radius and re-infers the radial change.
    fn set_top_raw(&mut self, d: Dc) {
        self.radii.top = d;
        self.infer();
    }

    fn set_bottom_raw(&mut self, d: Dc) {
        self.radii.bottom = d;
        self.infer();
    }

    /// `ConeSegmentSignature::inferRadialChange`: the base inference, except that a cone never
    /// becomes Constant once its direction is known (the previous change is kept).
    fn infer(&mut self) {
        let old = self.radii.radial_change;
        self.radii.infer_radial_change();
        if self.radii.radial_change == RadialChange::Constant && old != RadialChange::Undefined {
            self.radii.radial_change = old;
        }
    }
}

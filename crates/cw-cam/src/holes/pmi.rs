//! PMI dimensions and tolerances of hole segments: the design annotation (a diameter, a depth,
//! a cone angle) a segment may match on instead of its measured geometry.
//!
//! A [`PmiTolerance`] is one of the PMI tolerance kinds with the values that kind uses; a
//! LimitsFits tolerance names an ISO 286 hole fit (`H7`) whose deviations come from the
//! standard tables at the dimension's nominal size. A [`PmiDimension`] pairs a
//! [`DimensionConstraint`] with an optional tolerance.
//!
//! Lengths are millimetres and angles radians.

use cw_render::pmi::iso286;

use super::dimension::DimensionConstraint as Dc;
use super::segment::{TemplateError, extract_double_attribute};
use crate::additive::fea::format_f;
use crate::xml::Element;

/// The comparison tolerance of the validity checks.
const EPS: f64 = 1e-5;

/// A value the tolerance kind needs is not set (`std::bad_optional_access`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BadOptionalAccess;

impl std::fmt::Display for BadOptionalAccess {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("bad optional access")
    }
}

impl From<BadOptionalAccess> for TemplateError {
    fn from(_: BadOptionalAccess) -> Self {
        TemplateError::Invalid("bad optional access".into())
    }
}

/// The kind of a PMI tolerance (`PMIToleranceType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PmiToleranceType {
    #[default]
    None = 0,
    Symmetric = 1,
    Deviation = 2,
    Limits = 3,
    Max = 4,
    Min = 5,
    LimitsFits = 6,
    Any = 7,
}

impl PmiToleranceType {
    /// The XML name (`toleranceTypeToWString`).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::Symmetric => "Symmetric",
            Self::Deviation => "Deviation",
            Self::Limits => "Limits",
            Self::Max => "MAX",
            Self::Min => "MIN",
            Self::LimitsFits => "LimitsFits",
            Self::Any => "Any",
        }
    }

    /// `WStringToToleranceType`; an unknown name is refused for the `type` attribute.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "None" => Self::None,
            "Symmetric" => Self::Symmetric,
            "Deviation" => Self::Deviation,
            "Limits" => Self::Limits,
            "MAX" => Self::Max,
            "MIN" => Self::Min,
            "LimitsFits" => Self::LimitsFits,
            "Any" => Self::Any,
            _ => {
                return Err(TemplateError::UnrecognizedEnumValue {
                    attribute: "type".into(),
                    value: s.into(),
                });
            }
        })
    }
}

/// A PMI tolerance (`PMIToleranceSignature`). Only the values of its kind are meaningful.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PmiTolerance {
    pub kind: PmiToleranceType,
    /// The symmetric tolerance, or the upper deviation.
    pub upper: Option<f64>,
    /// The lower deviation.
    pub lower: Option<f64>,
    pub minimum: Option<f64>,
    pub maximum: Option<f64>,
    /// The ISO 286 hole fit of a LimitsFits tolerance.
    pub designation: Option<String>,
}

/// `(upper, lower)` deviations of an ISO 286 hole fit at the dimension's nominal size
/// (`getTolerancesFromDesignation`).
#[must_use]
pub fn tolerances_from_designation(designation: &str, dimension: &Dc) -> (f64, f64) {
    let size = dimension.exact_or_nominal_value();
    (
        iso286::hole_upper_tolerance(designation, size),
        iso286::hole_lower_tolerance(designation, size),
    )
}

/// `isValidDesignation`: a hole fit defined at the nominal size, or any hole fit when the
/// dimension has no nominal value.
#[must_use]
pub fn is_valid_designation(designation: &str, dimension: &Dc) -> bool {
    if dimension.has_nominal_value() {
        return iso286::is_valid_hole_tolerance(designation, dimension.exact_or_nominal_value());
    }
    iso286::all_hole_designations()
        .iter()
        .any(|d| d == designation)
}

impl PmiTolerance {
    /// `createEmptyTolerance`.
    #[must_use]
    pub fn empty() -> Self {
        Self::default()
    }

    /// `createSymmetricTolerance`.
    #[must_use]
    pub fn symmetric(tolerance: f64) -> Self {
        Self {
            kind: PmiToleranceType::Symmetric,
            upper: Some(tolerance),
            ..Self::default()
        }
    }

    /// `createDeviationTolerance`.
    #[must_use]
    pub fn deviation(upper: f64, lower: f64) -> Self {
        Self {
            kind: PmiToleranceType::Deviation,
            upper: Some(upper),
            lower: Some(lower),
            ..Self::default()
        }
    }

    /// `createLimitTolerance`.
    #[must_use]
    pub fn limits(minimum: f64, maximum: f64) -> Self {
        Self {
            kind: PmiToleranceType::Limits,
            minimum: Some(minimum),
            maximum: Some(maximum),
            ..Self::default()
        }
    }

    /// `createMAXTolerance`.
    #[must_use]
    pub fn max() -> Self {
        Self {
            kind: PmiToleranceType::Max,
            ..Self::default()
        }
    }

    /// `createMINTolerance`.
    #[must_use]
    pub fn min() -> Self {
        Self {
            kind: PmiToleranceType::Min,
            ..Self::default()
        }
    }

    /// `createAnyTolerance`.
    #[must_use]
    pub fn any() -> Self {
        Self {
            kind: PmiToleranceType::Any,
            ..Self::default()
        }
    }

    /// `createLimitsFitsTolerance`.
    #[must_use]
    pub fn limits_fits(designation: &str) -> Self {
        Self {
            kind: PmiToleranceType::LimitsFits,
            designation: Some(designation.to_string()),
            ..Self::default()
        }
    }

    /// `isValid`: the values of the kind are set and ordered.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        match self.kind {
            PmiToleranceType::None
            | PmiToleranceType::Max
            | PmiToleranceType::Min
            | PmiToleranceType::Any => true,
            PmiToleranceType::Symmetric => self.upper.is_some_and(|t| t >= -EPS),
            PmiToleranceType::Deviation => match (self.upper, self.lower) {
                (Some(u), Some(l)) => u - l >= -EPS,
                _ => false,
            },
            PmiToleranceType::Limits => match (self.minimum, self.maximum) {
                (Some(lo), Some(hi)) => hi - lo >= -EPS,
                _ => false,
            },
            PmiToleranceType::LimitsFits => self.designation.is_some(),
        }
    }

    /// `isEqual`: the same kind with its values strictly within `tol` (designations equal).
    pub fn is_equal(&self, other: &Self, tol: f64) -> Result<bool, BadOptionalAccess> {
        if self.kind != other.kind {
            return Ok(false);
        }
        let close = |a: Option<f64>, b: Option<f64>| -> Result<bool, BadOptionalAccess> {
            let (a, b) = (a.ok_or(BadOptionalAccess)?, b.ok_or(BadOptionalAccess)?);
            let d = a - b;
            Ok(-tol < d && d < tol)
        };
        Ok(match self.kind {
            PmiToleranceType::None
            | PmiToleranceType::Max
            | PmiToleranceType::Min
            | PmiToleranceType::Any => true,
            PmiToleranceType::Symmetric => close(self.upper, other.upper)?,
            PmiToleranceType::Deviation => {
                close(self.upper, other.upper)? && close(self.lower, other.lower)?
            }
            PmiToleranceType::Limits => {
                close(self.minimum, other.minimum)? && close(self.maximum, other.maximum)?
            }
            PmiToleranceType::LimitsFits => {
                let b = other.designation.as_ref().ok_or(BadOptionalAccess)?;
                let a = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                a == b
            }
        })
    }

    /// `getEffectiveUpperTolerance`: the upper deviation from the nominal.
    pub fn effective_upper(&self, nominal: f64) -> Result<f64, BadOptionalAccess> {
        Ok(match self.kind {
            PmiToleranceType::Symmetric | PmiToleranceType::Deviation => {
                self.upper.ok_or(BadOptionalAccess)?
            }
            PmiToleranceType::Limits => self.maximum.ok_or(BadOptionalAccess)? - nominal,
            PmiToleranceType::LimitsFits => {
                let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                tolerances_from_designation(d, &Dc::exact(nominal)).0
            }
            _ => 0.0,
        })
    }

    /// `getEffectiveLowerTolerance`: the lower deviation from the nominal.
    pub fn effective_lower(&self, nominal: f64) -> Result<f64, BadOptionalAccess> {
        Ok(match self.kind {
            PmiToleranceType::Symmetric => -self.upper.ok_or(BadOptionalAccess)?,
            PmiToleranceType::Deviation => self.lower.ok_or(BadOptionalAccess)?,
            PmiToleranceType::Limits => self.minimum.ok_or(BadOptionalAccess)? - nominal,
            PmiToleranceType::LimitsFits => {
                let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                tolerances_from_designation(d, &Dc::exact(nominal)).1
            }
            _ => 0.0,
        })
    }

    /// `setType`: changes the kind, carrying the values over from the previous kind where it
    /// can and filling the rest with defaults (0.01 mm tolerances, 10.01/9.99 limits without
    /// a nominal, the first hole fit valid at the nominal).
    pub fn set_type(
        &mut self,
        kind: PmiToleranceType,
        dimension: &Dc,
    ) -> Result<(), BadOptionalAccess> {
        use PmiToleranceType as T;
        let old = self.kind;
        self.kind = kind;
        let has_nominal = dimension.has_nominal_value();
        let nominal = || dimension.exact_or_nominal_value();
        match kind {
            T::Symmetric => {
                if has_nominal {
                    match old {
                        T::Limits => {
                            let max = self.maximum.ok_or(BadOptionalAccess)?;
                            self.upper = Some((nominal() - max).abs());
                        }
                        T::Max | T::Min => self.upper = Some(dimension.nominal * 0.001),
                        T::LimitsFits => {
                            let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                            self.upper = Some(tolerances_from_designation(d, dimension).0.abs());
                        }
                        _ => {}
                    }
                }
                if self.upper.is_none() {
                    self.upper = Some(0.01);
                }
            }
            T::Deviation => {
                if has_nominal {
                    match old {
                        T::Limits => {
                            let max = self.maximum.ok_or(BadOptionalAccess)?;
                            self.upper = Some(max - nominal());
                            let min = self.minimum.ok_or(BadOptionalAccess)?;
                            self.lower = Some(min - nominal());
                        }
                        T::Max => {
                            self.upper = Some(0.0);
                            self.lower = Some(-nominal() * 0.001);
                        }
                        T::Min => {
                            self.upper = Some(nominal() * 0.001);
                            self.lower = Some(0.0);
                        }
                        T::LimitsFits => {
                            let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                            let (u, l) = tolerances_from_designation(d, dimension);
                            self.upper = Some(u);
                            self.lower = Some(l);
                        }
                        _ => {}
                    }
                }
                if self.upper.is_none() {
                    self.upper = Some(match self.lower {
                        Some(l) => -l,
                        None => 0.01,
                    });
                }
                if self.lower.is_none() {
                    self.lower = Some(-self.upper.ok_or(BadOptionalAccess)?);
                }
            }
            T::Limits => self.set_limits_from(old, dimension)?,
            T::LimitsFits => {
                let keep = match &self.designation {
                    Some(d) => is_valid_designation(d, dimension),
                    None => false,
                };
                if !keep {
                    let all = iso286::all_hole_designations();
                    let pick = if has_nominal {
                        all.iter()
                            .find(|d| is_valid_designation(d, dimension))
                            .or_else(|| all.first())
                    } else {
                        all.first()
                    };
                    self.designation = pick.cloned();
                }
                if has_nominal {
                    let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                    let (u, l) = tolerances_from_designation(d, dimension);
                    self.upper = Some(u);
                    self.lower = Some(l);
                } else {
                    self.upper = None;
                    self.lower = None;
                }
            }
            T::None | T::Max | T::Min | T::Any => {}
        }
        Ok(())
    }

    fn set_limits_from(
        &mut self,
        old: PmiToleranceType,
        dimension: &Dc,
    ) -> Result<(), BadOptionalAccess> {
        use PmiToleranceType as T;
        let has_nominal = dimension.has_nominal_value();
        let nominal = || dimension.exact_or_nominal_value();
        match old {
            T::Max => {
                let n = dimension.nominal;
                self.maximum = Some(if 0.001 > n { 0.001 } else { n });
                self.minimum = Some(0.0);
                return Ok(());
            }
            T::Min => {
                let n = dimension.nominal;
                self.maximum = Some(if 0.001 > n { 0.01 } else { n * 10.0 });
                self.minimum = Some(n);
                return Ok(());
            }
            T::LimitsFits => {
                let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                let (u, _) = tolerances_from_designation(d, dimension);
                self.maximum = Some(dimension.nominal + u);
                let d = self.designation.as_ref().ok_or(BadOptionalAccess)?;
                let (_, l) = tolerances_from_designation(d, dimension);
                self.minimum = Some(dimension.nominal + l);
                return Ok(());
            }
            _ => {}
        }
        // The maximum.
        if self.upper.is_some() && has_nominal {
            self.maximum = Some(nominal() + self.upper.ok_or(BadOptionalAccess)?);
        } else if self.maximum.is_none() {
            if has_nominal {
                self.maximum = Some(match self.minimum {
                    Some(min) => nominal() + (nominal() - min).abs(),
                    None => nominal() + 0.01,
                });
            } else {
                self.maximum = Some(10.01);
            }
        }
        // The minimum.
        if self.lower.is_some() && has_nominal {
            self.minimum = Some(nominal() + self.lower.ok_or(BadOptionalAccess)?);
        } else if self.upper.is_some() && has_nominal {
            self.minimum = Some(nominal() - self.upper.ok_or(BadOptionalAccess)?);
        } else if self.minimum.is_none() {
            if has_nominal {
                self.minimum = Some(match self.maximum {
                    Some(max) => nominal() - (nominal() - max).abs(),
                    None => nominal() - 0.01,
                });
            } else {
                self.minimum = Some(9.99);
            }
        }
        Ok(())
    }

    /// Reads a `tolerance` element: `type`, then the values of that kind; the result must
    /// be valid.
    pub fn from_xml(e: &Element) -> Result<Self, TemplateError> {
        let type_name = e
            .get("type")
            .ok_or_else(|| TemplateError::AttributeMissing("type".into()))?;
        let mut t = Self {
            kind: PmiToleranceType::from_name(type_name)?,
            ..Self::default()
        };
        match t.kind {
            PmiToleranceType::Symmetric => {
                t.upper = Some(extract_double_attribute(e, "tolerance")?)
            }
            PmiToleranceType::Deviation => {
                t.upper = Some(extract_double_attribute(e, "upperTolerance")?);
                t.lower = Some(extract_double_attribute(e, "lowerTolerance")?);
            }
            PmiToleranceType::Limits => {
                t.minimum = Some(extract_double_attribute(e, "minimum")?);
                t.maximum = Some(extract_double_attribute(e, "maximum")?);
            }
            PmiToleranceType::LimitsFits => {
                let d = e
                    .get("designation")
                    .ok_or_else(|| TemplateError::AttributeMissing("designation".into()))?;
                t.designation = Some(d.to_string());
            }
            _ => {}
        }
        if !t.is_valid() {
            return Err(TemplateError::Invalid(
                "The PMI tolerance was not valid".into(),
            ));
        }
        Ok(t)
    }

    /// Writes the `tolerance` element (`getAsXmlFragment`); values in `%f`.
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut e = Element::new("tolerance").attr("type", self.kind.as_str());
        let v = |o: Option<f64>| o.map(format_f).ok_or(BadOptionalAccess);
        match self.kind {
            PmiToleranceType::LimitsFits => {
                e = e.attr(
                    "designation",
                    self.designation.clone().ok_or(BadOptionalAccess)?,
                );
            }
            PmiToleranceType::Limits => {
                e = e
                    .attr("minimum", v(self.minimum)?)
                    .attr("maximum", v(self.maximum)?);
            }
            PmiToleranceType::Deviation => {
                e = e
                    .attr("upperTolerance", v(self.upper)?)
                    .attr("lowerTolerance", v(self.lower)?);
            }
            PmiToleranceType::Symmetric => e = e.attr("tolerance", v(self.upper)?),
            _ => {}
        }
        Ok(e)
    }
}

/// A PMI dimension: the annotated value and its optional tolerance (`PMIDimensionSignature`).
#[derive(Debug, Clone, PartialEq)]
pub struct PmiDimension {
    pub dimension: Dc,
    /// Whether the tolerance takes part (it only does when the dimension has a nominal).
    pub has_tolerance_flag: bool,
    pub tolerance: PmiTolerance,
}

impl Default for PmiDimension {
    fn default() -> Self {
        Self {
            dimension: Dc::undefined(),
            has_tolerance_flag: false,
            tolerance: PmiTolerance::empty(),
        }
    }
}

/// The first signature version that writes PMI dimensions as child elements.
const CHILD_ELEMENT_VERSION: i32 = 18;

impl PmiDimension {
    #[must_use]
    pub fn new(dimension: Dc, tolerance: PmiTolerance) -> Self {
        Self {
            dimension,
            has_tolerance_flag: false,
            tolerance,
        }
    }

    /// `hasTolerance`.
    #[must_use]
    pub fn has_tolerance(&self) -> bool {
        self.dimension.has_nominal_value() && self.has_tolerance_flag
    }

    /// `getEffectiveNominal`: the middle of a Limits tolerance, otherwise the dimension.
    pub fn effective_nominal(&self) -> Result<f64, BadOptionalAccess> {
        if self.tolerance.kind == PmiToleranceType::Limits {
            let min = self.tolerance.minimum.ok_or(BadOptionalAccess)?;
            let max = self.tolerance.maximum.ok_or(BadOptionalAccess)?;
            return Ok((min + max) * 0.5);
        }
        Ok(self.dimension.exact_or_nominal_value())
    }

    /// `isToleranceValid`: no tolerance, or a valid one whose hole fit (if any) is defined at
    /// the dimension.
    #[must_use]
    pub fn is_tolerance_valid(&self) -> bool {
        if !self.has_tolerance() {
            return true;
        }
        if !self.tolerance.is_valid() {
            return false;
        }
        if self.tolerance.kind != PmiToleranceType::LimitsFits {
            return true;
        }
        self.tolerance
            .designation
            .as_ref()
            .is_some_and(|d| is_valid_designation(d, &self.dimension))
    }

    /// `isValid`.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.dimension.is_valid() && self.is_tolerance_valid()
    }

    /// `isEqual`: equal dimensions, both with or both without a tolerance, equal tolerances.
    pub fn is_equal(&self, other: &Self, tol: f64) -> Result<bool, BadOptionalAccess> {
        if !self.dimension.is_equal(&other.dimension, tol) {
            return Ok(false);
        }
        if self.has_tolerance() != other.has_tolerance() {
            return Ok(false);
        }
        if self.has_tolerance() && !self.tolerance.is_equal(&other.tolerance, tol)? {
            return Ok(false);
        }
        Ok(true)
    }

    /// `matches`: whether the document dimension `other` fits this template dimension.
    ///
    /// With `pmi_check`, a template Limits tolerance stands in for the dimension match, and
    /// for other kinds the nominals need not agree, only the effective deviations.
    pub fn matches(
        &self,
        other: &Self,
        tol: f64,
        pmi_check: bool,
    ) -> Result<bool, BadOptionalAccess> {
        use PmiToleranceType as T;
        let (a, b) = (&self.dimension, &other.dimension);
        if !a.has_nominal_value() && !b.has_nominal_value() && !a.is_none() && !b.is_none() {
            return Ok(false);
        }
        let limits_stand_in = pmi_check
            && a.has_nominal_value()
            && self.has_tolerance_flag
            && self.tolerance.kind == T::Limits;
        let matched = limits_stand_in || a.matches(b, tol);
        if !(a.has_nominal_value()
            && b.has_nominal_value()
            && self.has_tolerance_flag
            && other.has_tolerance_flag)
        {
            return Ok(matched);
        }
        let (t1, t2) = (self.tolerance.kind, other.tolerance.kind);
        for k in [T::None, T::Max, T::Min] {
            if t1 == k || t2 == k {
                return Ok(matched && t1 == k && t2 == k);
            }
        }
        if t1 == T::Any || t2 == T::Any {
            return Ok(matched);
        }
        let n1 = self.effective_nominal()?;
        let n2 = other.effective_nominal()?;
        if !matched {
            return Ok(false);
        }
        let within = |d: f64| -tol < d && d < tol;
        if !(pmi_check && t1 != T::Limits) && !within(n1 - n2) {
            return Ok(false);
        }
        let du = self.tolerance.effective_upper(n1)? - other.tolerance.effective_upper(n2)?;
        if !within(du) {
            return Ok(false);
        }
        let dl = self.tolerance.effective_lower(n1)? - other.tolerance.effective_lower(n2)?;
        Ok(within(dl))
    }

    /// Reads a PMI dimension element written by signature `version`; `custom_name` is the
    /// name the dimension's Custom kind is written under.
    ///
    /// From version 18 the dimension and tolerance are `dimension` and `tolerance` children;
    /// before, the element held `type`, `nominal`, `upperTolerance` and `lowerTolerance`
    /// attributes (and a `tolerance` fit name for `NominalWithDesignation`).
    pub fn from_xml(e: &Element, version: i32, custom_name: &str) -> Result<Self, TemplateError> {
        let mut out = Self::default();
        if version >= CHILD_ELEMENT_VERSION {
            let mut found = false;
            for c in &e.children {
                if c.name == "dimension" {
                    out.dimension = Dc::from_xml(c, custom_name)?;
                    if !out.dimension.is_valid() {
                        return Err(TemplateError::AttributeInvalid("dimension".into()));
                    }
                    found = true;
                } else if c.name == "tolerance" {
                    out.tolerance = PmiTolerance::from_xml(c)?;
                    out.has_tolerance_flag = true;
                }
            }
            if !found {
                return Err(TemplateError::AttributeMissing("dimension".into()));
            }
            return Ok(out);
        }
        let type_name = e
            .get("type")
            .ok_or_else(|| TemplateError::AttributeMissing("type".into()))?;
        let nominal = extract_double_attribute(e, "nominal")?;
        let upper = extract_double_attribute(e, "upperTolerance")?;
        let lower = extract_double_attribute(e, "lowerTolerance")?;
        out.dimension = Dc::exact(nominal);
        out.has_tolerance_flag = true;
        match type_name {
            "Nominal" => out.tolerance = PmiTolerance::empty(),
            "NominalWithTol" => out.tolerance = PmiTolerance::symmetric(upper),
            "NominalWithSeparateTols" => out.tolerance = PmiTolerance::deviation(upper, lower),
            "MinMax" => out.tolerance = PmiTolerance::limits(lower + nominal, upper + nominal),
            "NominalWithDesignation" => {
                let d = e
                    .get("tolerance")
                    .ok_or_else(|| TemplateError::AttributeMissing("tolerance".into()))?;
                if !is_valid_designation(d, &out.dimension) {
                    return Err(TemplateError::AttributeInvalid("tolerance".into()));
                }
                out.tolerance = PmiTolerance::limits_fits(d);
            }
            _ => {}
        }
        Ok(out)
    }

    /// Writes the element `name` with its `dimension` child and, when it has one, its
    /// `tolerance` child.
    pub fn to_xml(&self, name: &str, custom_name: &str) -> Result<Element, BadOptionalAccess> {
        let mut e = Element::new(name).child(self.dimension.to_xml("dimension", custom_name));
        if self.has_tolerance() {
            e = e.child(self.tolerance.to_xml()?);
        }
        Ok(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_type_carries_values_between_kinds() {
        let dim = Dc::exact(10.0);
        let mut t = PmiTolerance::limits(9.98, 10.03);
        t.set_type(PmiToleranceType::Deviation, &dim).unwrap();
        assert!((t.upper.unwrap() - 0.03).abs() < 1e-12);
        assert!((t.lower.unwrap() + 0.02).abs() < 1e-12);
        t.set_type(PmiToleranceType::Limits, &dim).unwrap();
        assert!((t.maximum.unwrap() - 10.03).abs() < 1e-12);
        assert!((t.minimum.unwrap() - 9.98).abs() < 1e-12);

        let mut s = PmiTolerance::max();
        s.set_type(PmiToleranceType::Symmetric, &dim).unwrap();
        assert!((s.upper.unwrap() - 0.01).abs() < 1e-12);
        let mut l = PmiTolerance::empty();
        l.set_type(PmiToleranceType::Limits, &Dc::undefined())
            .unwrap();
        assert_eq!((l.minimum, l.maximum), (Some(9.99), Some(10.01)));
    }

    #[test]
    fn limits_fits_takes_the_first_fit_defined_at_the_size() {
        let dim = Dc::exact(25.0);
        let mut t = PmiTolerance::empty();
        t.set_type(PmiToleranceType::LimitsFits, &dim).unwrap();
        let d = t.designation.clone().unwrap();
        assert!(iso286::is_valid_hole_tolerance(&d, 25.0));
        assert_eq!(t.upper, Some(iso286::hole_upper_tolerance(&d, 25.0)));
    }

    #[test]
    fn legacy_and_child_element_forms_read_the_same() {
        let legacy = Element::new("pmiDiameter")
            .attr("type", "MinMax")
            .attr("nominal", "10")
            .attr("upperTolerance", "0.02")
            .attr("lowerTolerance", "-0.01");
        let a = PmiDimension::from_xml(&legacy, 17, "").unwrap();
        assert_eq!(a.tolerance.kind, PmiToleranceType::Limits);
        assert!((a.tolerance.minimum.unwrap() - 9.99).abs() < 1e-12);
        let written = a.to_xml("pmiDiameter", "").unwrap();
        let b = PmiDimension::from_xml(&written, 18, "").unwrap();
        assert!(a.is_equal(&b, 1e-5).unwrap());
    }

    #[test]
    fn matching_compares_effective_deviations() {
        let template = PmiDimension {
            dimension: Dc::exact(10.0),
            has_tolerance_flag: true,
            tolerance: PmiTolerance::symmetric(0.02),
        };
        let doc = PmiDimension {
            dimension: Dc::exact(10.0),
            has_tolerance_flag: true,
            tolerance: PmiTolerance::deviation(0.02, -0.02),
        };
        assert!(template.matches(&doc, 1e-5, false).unwrap());
        let other = PmiDimension {
            tolerance: PmiTolerance::deviation(0.03, -0.02),
            ..doc
        };
        assert!(!template.matches(&other, 1e-5, false).unwrap());
    }
}

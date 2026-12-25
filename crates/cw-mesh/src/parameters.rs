//! The model parameters a mesh feature creates (§8.1 item 7).
//!
//! A feature's numeric settings become entries of the design's parameter table when the feature
//! is added. Their names come from one design-wide counter (`d1`, `d2`, ...), shared by every
//! feature of the design and never reused; each parameter also carries the role it plays in its
//! feature (`Tolerance`, `Angle Threshold`, ...), the unit it is shown in and its expression.
//!
//! The expression is written from the value the feature was given: a length in the design's
//! length unit with three decimals (trailing zeros hidden down to two), an angle in degrees with
//! one decimal, a unitless value with up to three decimals and no trailing zeros. Values below
//! 1e-4 or with more than six whole digits are written as a mantissa with three decimals and a
//! signed two-digit exponent (`1.000E-05 mm`). The parameter's value is then read back from that
//! expression, so it is the written number converted to internal units (`0.05 mm` gives
//! `0.05 * 0.1` cm), not the value the feature was given.

use cw_units::{ComplexUnit, parse_unit};

/// The quantity a parameter measures, which decides the unit it is shown in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ParameterUnit {
    /// A length: shown in the design's length unit, stored in centimetres.
    Length,
    /// An angle: shown in degrees, stored in radians.
    Angle,
    /// A plain number.
    Unitless,
}

/// The decimals of a length expression.
const LENGTH_DECIMALS: usize = 3;
/// The decimals of an angle expression.
const ANGLE_DECIMALS: usize = 1;
/// The decimals of a unitless expression.
const UNITLESS_DECIMALS: usize = 3;
/// The fewest decimals a length or angle expression keeps when trailing zeros are hidden.
const MINIMUM_DECIMALS: usize = 2;
/// The decimals of a scientific mantissa.
const SCIENTIFIC_DECIMALS: usize = 3;
/// A value with more whole digits than this is written in scientific form.
const SCIENTIFIC_ABOVE_DIGITS: i32 = 6;
/// A value below this magnitude (and not zero) is written in scientific form.
const SCIENTIFIC_BELOW: f64 = 1e-4;

/// A numeric parameter of an existing feature: an entry of the design's parameter table.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelParameter {
    name: String,
    role: String,
    unit: ParameterUnit,
    unit_text: String,
    expression: String,
    value: f64,
    comment: String,
}

impl ModelParameter {
    /// The parameter name (`d1`, `d2`, ...).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The role the parameter plays in its feature (`Tolerance`, `Thickness`, ...).
    #[must_use]
    pub fn role(&self) -> &str {
        &self.role
    }

    /// The quantity the parameter measures.
    #[must_use]
    pub fn unit_kind(&self) -> ParameterUnit {
        self.unit
    }

    /// The unit text (`mm`, `deg`, or empty for a plain number).
    #[must_use]
    pub fn unit(&self) -> &str {
        &self.unit_text
    }

    /// The expression (`1.00 mm`, `25.0 deg`, `0.02`).
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.expression
    }

    /// The value in internal units (cm, radians), read back from the expression.
    #[must_use]
    pub fn value(&self) -> f64 {
        self.value
    }

    /// The comment: empty for a parameter a feature created.
    #[must_use]
    pub fn comment(&self) -> &str {
        &self.comment
    }
}

/// A parameter a feature is about to create: its role, quantity and value in internal units.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ParameterRequest {
    pub(crate) role: &'static str,
    pub(crate) unit: ParameterUnit,
    pub(crate) value: f64,
}

impl ParameterRequest {
    pub(crate) fn new(role: &'static str, unit: ParameterUnit, value: f64) -> Self {
        Self { role, unit, value }
    }
}

/// The design's parameter table as far as the mesh features fill it: the parameters in creation
/// order and the counter their names come from.
#[derive(Clone, Debug, PartialEq)]
pub struct ParameterTable {
    length_unit: String,
    parameters: Vec<ModelParameter>,
    last_number: u32,
}

impl Default for ParameterTable {
    fn default() -> Self {
        Self::new()
    }
}

impl ParameterTable {
    /// An empty table of a design whose length unit is millimetres (a new design's default).
    #[must_use]
    pub fn new() -> Self {
        Self {
            length_unit: "mm".to_owned(),
            parameters: Vec::new(),
            last_number: 0,
        }
    }

    /// The design's length unit, in which length parameters are written.
    #[must_use]
    pub fn length_unit(&self) -> &str {
        &self.length_unit
    }

    /// Sets the design's length unit (any length unit text, `in`, `cm`, `m`, ...). Parameters
    /// already created keep their expressions.
    ///
    /// # Errors
    /// The text when it is not a length unit.
    pub fn set_length_unit(&mut self, unit: &str) -> Result<(), String> {
        let parsed = parse_unit(unit).map_err(|_| unit.to_owned())?;
        if !parsed.dimensions().is_length() {
            return Err(unit.to_owned());
        }
        unit.clone_into(&mut self.length_unit);
        Ok(())
    }

    /// The parameters, in creation order.
    #[must_use]
    pub fn parameters(&self) -> &[ModelParameter] {
        &self.parameters
    }

    /// The parameter with the given name.
    #[must_use]
    pub fn by_name(&self, name: &str) -> Option<&ModelParameter> {
        self.parameters.iter().find(|p| p.name == name)
    }

    /// The parameter count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.parameters.len()
    }

    /// The parameters `requests` would create, numbered after the last one, without adding them.
    pub(crate) fn prepare(&self, requests: &[ParameterRequest]) -> Vec<ModelParameter> {
        requests
            .iter()
            .zip(self.last_number + 1..)
            .map(|(r, number)| self.make(number, r))
            .collect()
    }

    /// Adds parameters made by [`prepare`](Self::prepare) on this table's current state.
    pub(crate) fn commit(&mut self, parameters: &[ModelParameter]) {
        self.last_number += u32::try_from(parameters.len()).unwrap_or(u32::MAX);
        self.parameters.extend_from_slice(parameters);
    }

    fn make(&self, number: u32, request: &ParameterRequest) -> ModelParameter {
        let unit = match request.unit {
            ParameterUnit::Length => Some(self.length_unit.as_str()),
            ParameterUnit::Angle => Some("deg"),
            ParameterUnit::Unitless => None,
        };
        let parsed = unit.and_then(|u| parse_unit(u).ok());
        let (expression, value) = expression_and_value(request.value, parsed.as_ref());
        let unit_text = match (unit, &parsed) {
            (Some(u), Some(_)) => u.to_owned(),
            _ => String::new(),
        };
        ModelParameter {
            name: format!("d{number}"),
            role: request.role.to_owned(),
            unit: request.unit,
            unit_text,
            expression,
            value,
            comment: String::new(),
        }
    }
}

/// The expression written for `value` (internal units) in `unit`, and the value read back.
fn expression_and_value(value: f64, unit: Option<&ComplexUnit>) -> (String, f64) {
    let Some(unit) = unit else {
        let number = write_number(value, UNITLESS_DECIMALS, 0);
        let read = number.parse::<f64>().unwrap_or(value);
        return (number, read);
    };
    let is_angle = unit.dimensions().is_angle();
    let decimals = if is_angle {
        ANGLE_DECIMALS
    } else {
        LENGTH_DECIMALS
    };
    let number = write_number(
        unit.from_internal(value),
        decimals,
        MINIMUM_DECIMALS.min(decimals),
    );
    let read = number.parse::<f64>().map_or(value, |n| unit.to_internal(n));
    let mut text = number;
    text.push(' ');
    let mut unit_text = String::new();
    let _ = unit.write_canonical(&mut unit_text);
    text.push_str(&unit_text);
    (text, read)
}

/// `v` with `decimals` decimals and trailing zeros hidden down to `minimum`, or in scientific
/// form when it is very small or very large.
fn write_number(v: f64, decimals: usize, minimum: usize) -> String {
    if v.is_finite() && v != 0.0 {
        let a = v.abs();
        let whole_digits = if a >= 1.0 {
            a.log10().floor() as i32 + 1
        } else {
            0
        };
        if whole_digits > SCIENTIFIC_ABOVE_DIGITS || a < SCIENTIFIC_BELOW {
            let text = format!("{v:.SCIENTIFIC_DECIMALS$e}");
            if let Some((mantissa, exponent)) = text.split_once('e') {
                let exponent: i32 = exponent.parse().unwrap_or(0);
                let sign = if exponent < 0 { '-' } else { '+' };
                return format!("{mantissa}E{sign}{:02}", exponent.unsigned_abs());
            }
            return text;
        }
    }
    let mut text = format!("{v:.decimals$}");
    if let Some(dot) = text.find('.') {
        let keep = dot + 1 + minimum;
        while text.len() > keep && text.ends_with('0') {
            text.pop();
        }
        if text.len() == dot + 1 {
            text.pop();
        }
    }
    if text.starts_with('-') && text[1..].bytes().all(|b| b == b'0' || b == b'.') {
        text.remove(0);
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(unit: ParameterUnit, value: f64) -> ModelParameter {
        let table = ParameterTable::new();
        table
            .prepare(&[ParameterRequest::new("Role", unit, value)])
            .remove(0)
    }

    /// The expressions and read-back values the reference writes for the values its mesh
    /// features were given.
    #[test]
    fn expressions_and_values_match_the_reference() {
        let cases: &[(ParameterUnit, f64, &str, &str)] = &[
            (
                ParameterUnit::Length,
                0.1,
                "1.00 mm",
                "0x1.999999999999ap-4",
            ),
            (
                ParameterUnit::Length,
                1.0e9,
                "1.000E+10 mm",
                "0x1.dcd65p+29",
            ),
            (
                ParameterUnit::Length,
                0.005,
                "0.05 mm",
                "0x1.47ae147ae147cp-8",
            ),
            (
                ParameterUnit::Length,
                0.01,
                "0.10 mm",
                "0x1.47ae147ae147cp-7",
            ),
            (
                ParameterUnit::Length,
                1.0e-8,
                "1.000E-07 mm",
                "0x1.5798ee2308c3ap-27",
            ),
            (
                ParameterUnit::Length,
                1.0e-6,
                "1.000E-05 mm",
                "0x1.0c6f7a0b5ed8ep-20",
            ),
            (
                ParameterUnit::Length,
                0.001,
                "0.01 mm",
                "0x1.0624dd2f1a9fcp-10",
            ),
            (ParameterUnit::Length, 0.0, "0.00 mm", "0x0p+0"),
            (
                ParameterUnit::Angle,
                25f64.to_radians(),
                "25.0 deg",
                "0x1.becde5da115a9p-2",
            ),
            (
                ParameterUnit::Unitless,
                0.02,
                "0.02",
                "0x1.47ae147ae147bp-6",
            ),
            (ParameterUnit::Unitless, 128.0, "128", "0x1p+7"),
            (ParameterUnit::Unitless, 21.5, "21.5", "0x1.58p+4"),
            (ParameterUnit::Unitless, 0.0, "0", "0x0p+0"),
        ];
        for &(unit, value, expression, bits) in cases {
            let p = one(unit, value);
            assert_eq!(p.expression(), expression, "{value}");
            assert_eq!(p.value(), hex(bits), "{value}");
        }
    }

    /// Parameter names come from one counter: a prepared set is numbered after the last
    /// committed one, and an uncommitted set uses no number.
    #[test]
    fn names_are_numbered_design_wide() {
        let mut table = ParameterTable::new();
        let a = table.prepare(&[
            ParameterRequest::new("A", ParameterUnit::Unitless, 1.0),
            ParameterRequest::new("B", ParameterUnit::Unitless, 2.0),
        ]);
        let _abandoned = table.prepare(&[ParameterRequest::new("C", ParameterUnit::Length, 1.0)]);
        table.commit(&a);
        let c = table.prepare(&[ParameterRequest::new("C", ParameterUnit::Length, 1.0)]);
        table.commit(&c);
        let names: Vec<&str> = table
            .parameters()
            .iter()
            .map(ModelParameter::name)
            .collect();
        assert_eq!(names, ["d1", "d2", "d3"]);
        assert_eq!(table.by_name("d3").map(ModelParameter::unit), Some("mm"));
    }

    fn hex(text: &str) -> f64 {
        let (mantissa, exponent) = text.split_once('p').expect("binary exponent");
        let exponent: i32 = exponent.parse().expect("exponent");
        let digits = mantissa.trim_start_matches("0x");
        let (whole, fraction) = digits.split_once('.').unwrap_or((digits, ""));
        let mut m = u64::from_str_radix(whole, 16).expect("whole") as f64;
        let mut scale = 1.0 / 16.0;
        for c in fraction.chars() {
            m += f64::from(c.to_digit(16).expect("digit")) * scale;
            scale /= 16.0;
        }
        m * 2f64.powi(exponent)
    }
}

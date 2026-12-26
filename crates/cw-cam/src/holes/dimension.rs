//! Dimension constraints: the exact values, ranges and one-sided limits that hole signatures and
//! hole templates use for radii, heights and angles.
//!
//! A constraint has a kind, an optional nominal value and a minimum/maximum. Exact constraints
//! keep the value in all three slots. Arithmetic keeps the kinds closed (a minimum times a
//! negative factor becomes a maximum, and so on) and treats products of values closer to zero
//! than the epsilon as zero.

// The original's negated comparisons are kept as written so NaN handling matches it exactly.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::sim::format::strtod_prefix;
use crate::xml::Element;

/// The kind of a constraint, with the stored numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DimensionType {
    Exact = 0,
    Range = 1,
    Minimum = 2,
    Maximum = 3,
    Undefined = 4,
    Invalid = 5,
    None = 6,
    Custom = 7,
}

impl DimensionType {
    /// The kind for a stored number; anything outside 0..=7 is `Invalid`.
    #[must_use]
    pub fn from_index(i: i32) -> Self {
        match i {
            0 => Self::Exact,
            1 => Self::Range,
            2 => Self::Minimum,
            3 => Self::Maximum,
            4 => Self::Undefined,
            6 => Self::None,
            7 => Self::Custom,
            _ => Self::Invalid,
        }
    }

    /// The name written to the `type` attribute. Undefined, Invalid and Custom all read
    /// `Undefined` (Custom elements are written with their own name by the caller).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Exact => "Exact",
            Self::Range => "Range",
            Self::Minimum => "Minimum",
            Self::Maximum => "Maximum",
            Self::None => "None",
            Self::Undefined | Self::Invalid | Self::Custom => "Undefined",
        }
    }

    /// The kind named by a `type` attribute; unknown names are `Invalid`.
    #[must_use]
    pub fn from_name(s: &str) -> Self {
        match s {
            "Exact" => Self::Exact,
            "Range" => Self::Range,
            "Minimum" => Self::Minimum,
            "Maximum" => Self::Maximum,
            "Undefined" => Self::Undefined,
            "None" => Self::None,
            _ => Self::Invalid,
        }
    }

    fn range_like(self) -> bool {
        matches!(self, Self::Range | Self::Minimum | Self::Maximum)
    }

    fn with_min(self) -> bool {
        matches!(self, Self::Exact | Self::Range | Self::Minimum)
    }

    fn with_max(self) -> bool {
        matches!(self, Self::Exact | Self::Range | Self::Maximum)
    }
}

/// A dimension constraint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DimensionConstraint {
    pub kind: DimensionType,
    /// The nominal value (the value itself for Exact).
    pub nominal: f64,
    pub maximum: f64,
    pub minimum: f64,
    pub has_nominal: bool,
}

impl Default for DimensionConstraint {
    fn default() -> Self {
        Self::undefined()
    }
}

/// A number attribute that `std::stod` refuses.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NumberError {
    /// No number at the start of the text.
    Invalid(String),
    /// The number is outside the range of a double.
    OutOfRange(String),
}

/// `std::stod`: a `wcstod` prefix parse that refuses text without a number and values that
/// overflow or underflow.
pub fn stod(text: &str) -> Result<f64, NumberError> {
    let (v, used) = strtod_prefix(text);
    if used == 0 {
        return Err(NumberError::Invalid(text.to_string()));
    }
    let lexeme = text[..used].trim_start().trim_start_matches(['+', '-']);
    let lower = lexeme.to_ascii_lowercase();
    let literal = lower.starts_with("inf") || lower.starts_with("nan");
    if !literal {
        if v.is_infinite() {
            return Err(NumberError::OutOfRange(text.to_string()));
        }
        let mantissa = lower
            .strip_prefix("0x")
            .map_or_else(|| lower.split('e').next(), |h| h.split('p').next())
            .unwrap_or("");
        let nonzero = mantissa.chars().any(|c| c.is_ascii_hexdigit() && c != '0');
        if nonzero && (v == 0.0 || v.is_subnormal()) {
            return Err(NumberError::OutOfRange(text.to_string()));
        }
    }
    Ok(v)
}

fn within(x: f64, eps: f64) -> bool {
    -eps < x && x < eps
}

/// Product that is zero when either factor is within `eps` of zero (`multiplyWithEps`).
#[must_use]
pub fn multiply_with_eps(a: f64, b: f64, eps: f64) -> f64 {
    if within(a, eps) || within(b, eps) {
        0.0
    } else {
        a * b
    }
}

/// Reverses an angle: 0 and π stay, anything else becomes 2π − a (both within 1e-9).
#[must_use]
pub fn reverse_angle_value(a: f64) -> f64 {
    const EPS: f64 = 1e-9;
    if (0.0 - a).abs() <= EPS || (a - std::f64::consts::PI).abs() <= EPS {
        a
    } else {
        2.0 * std::f64::consts::PI - a
    }
}

impl DimensionConstraint {
    fn raw(kind: DimensionType, nominal: f64, maximum: f64, minimum: f64, has: bool) -> Self {
        Self {
            kind,
            nominal,
            maximum,
            minimum,
            has_nominal: has,
        }
    }

    fn bare(kind: DimensionType) -> Self {
        Self::raw(kind, 0.0, 0.0, 0.0, false)
    }

    #[must_use]
    pub fn exact(v: f64) -> Self {
        Self::raw(DimensionType::Exact, v, v, v, true)
    }
    #[must_use]
    pub fn range(min: f64, max: f64) -> Self {
        Self::raw(DimensionType::Range, 0.0, max, min, false)
    }
    #[must_use]
    pub fn range_nominal(nominal: f64, min: f64, max: f64) -> Self {
        Self::raw(DimensionType::Range, nominal, max, min, true)
    }
    #[must_use]
    pub fn minimum(min: f64) -> Self {
        Self::raw(DimensionType::Minimum, 0.0, 0.0, min, false)
    }
    #[must_use]
    pub fn minimum_nominal(nominal: f64, min: f64) -> Self {
        Self::raw(DimensionType::Minimum, nominal, 0.0, min, true)
    }
    #[must_use]
    pub fn maximum(max: f64) -> Self {
        Self::raw(DimensionType::Maximum, 0.0, max, 0.0, false)
    }
    #[must_use]
    pub fn maximum_nominal(nominal: f64, max: f64) -> Self {
        Self::raw(DimensionType::Maximum, nominal, max, 0.0, true)
    }
    #[must_use]
    pub fn undefined() -> Self {
        Self::bare(DimensionType::Undefined)
    }
    #[must_use]
    pub fn invalid() -> Self {
        Self::bare(DimensionType::Invalid)
    }
    #[must_use]
    pub fn none() -> Self {
        Self::bare(DimensionType::None)
    }
    #[must_use]
    pub fn custom() -> Self {
        Self::bare(DimensionType::Custom)
    }

    #[must_use]
    pub fn is_exact(&self) -> bool {
        self.kind == DimensionType::Exact
    }
    #[must_use]
    pub fn is_range(&self) -> bool {
        self.kind == DimensionType::Range
    }
    #[must_use]
    pub fn is_minimum(&self) -> bool {
        self.kind == DimensionType::Minimum
    }
    #[must_use]
    pub fn is_maximum(&self) -> bool {
        self.kind == DimensionType::Maximum
    }
    #[must_use]
    pub fn is_undefined(&self) -> bool {
        self.kind == DimensionType::Undefined
    }
    #[must_use]
    pub fn is_none(&self) -> bool {
        self.kind == DimensionType::None
    }
    #[must_use]
    pub fn is_custom(&self) -> bool {
        self.kind == DimensionType::Custom
    }
    /// Range, Minimum or Maximum.
    #[must_use]
    pub fn is_range_like(&self) -> bool {
        self.kind.range_like()
    }
    /// Exact, Undefined or None.
    #[must_use]
    pub fn is_matchable(&self) -> bool {
        matches!(
            self.kind,
            DimensionType::Exact | DimensionType::Undefined | DimensionType::None
        )
    }
    #[must_use]
    pub fn has_minimum_value(&self) -> bool {
        self.kind.with_min()
    }
    #[must_use]
    pub fn has_maximum_value(&self) -> bool {
        self.kind.with_max()
    }
    #[must_use]
    pub fn has_nominal_value(&self) -> bool {
        self.has_nominal
    }
    /// The nominal slot (the value for Exact); the stored number whatever the kind.
    #[must_use]
    pub fn exact_or_nominal_value(&self) -> f64 {
        self.nominal
    }

    /// Whether the stored numbers are consistent with the kind.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        match self.kind {
            DimensionType::Exact
            | DimensionType::Undefined
            | DimensionType::None
            | DimensionType::Custom => true,
            DimensionType::Invalid => false,
            DimensionType::Range => {
                if self.has_nominal {
                    self.nominal >= self.minimum && self.maximum >= self.nominal
                } else {
                    self.maximum >= self.minimum
                }
            }
            DimensionType::Minimum => !self.has_nominal || self.nominal >= self.minimum,
            DimensionType::Maximum => !self.has_nominal || self.maximum >= self.nominal,
        }
    }

    /// Whether `x` satisfies the constraint within `tol`.
    #[must_use]
    pub fn is_within_range(&self, x: f64, tol: f64) -> bool {
        match self.kind {
            DimensionType::Exact => within(x - self.nominal, tol),
            DimensionType::Range => {
                self.is_valid() && !(-tol > x - self.minimum) && !(x - self.maximum > tol)
            }
            DimensionType::Minimum => self.is_valid() && !(-tol > x - self.minimum),
            DimensionType::Maximum => self.is_valid() && !(x - self.maximum > tol),
            DimensionType::Undefined => true,
            _ => false,
        }
    }

    /// Whether a concrete dimension and a constraint agree (in either order).
    #[must_use]
    pub fn matches(&self, other: &Self, tol: f64) -> bool {
        if self.kind == DimensionType::None {
            return other.kind == DimensionType::None;
        }
        if other.kind == DimensionType::None {
            return false;
        }
        if self.kind == DimensionType::Undefined || other.kind == DimensionType::Undefined {
            return true;
        }
        if self.kind == DimensionType::Exact {
            return other.is_within_range(self.nominal, tol);
        }
        if other.kind == DimensionType::Exact {
            return self.is_within_range(other.nominal, tol);
        }
        if other.kind == DimensionType::Range {
            return self.is_within_range(other.minimum, tol)
                && self.is_within_range(other.maximum, tol);
        }
        false
    }

    /// Whether two constraints are the same within `tol`.
    #[must_use]
    pub fn is_equal(&self, other: &Self, tol: f64) -> bool {
        if !self.is_valid() {
            return !other.is_valid();
        }
        let close = |a: f64, b: f64| within(a - b, tol);
        match self.kind {
            DimensionType::Undefined | DimensionType::Custom | DimensionType::None => {
                other.kind == self.kind
            }
            DimensionType::Exact => {
                other.kind == DimensionType::Exact && close(self.nominal, other.nominal)
            }
            DimensionType::Range => {
                other.kind == DimensionType::Range
                    && self.has_nominal == other.has_nominal
                    && (!self.has_nominal || close(self.nominal, other.nominal))
                    && close(self.minimum, other.minimum)
                    && close(self.maximum, other.maximum)
            }
            DimensionType::Minimum => {
                other.kind == DimensionType::Minimum
                    && self.has_nominal == other.has_nominal
                    && (!self.has_nominal || close(self.nominal, other.nominal))
                    && close(self.minimum, other.minimum)
            }
            DimensionType::Maximum => {
                other.kind == DimensionType::Maximum
                    && self.has_nominal == other.has_nominal
                    && (!self.has_nominal || close(self.nominal, other.nominal))
                    && close(self.maximum, other.maximum)
            }
            DimensionType::Invalid => false,
        }
    }

    /// `operator<`: both have nominals and this one is smaller.
    #[must_use]
    pub fn less_than(&self, other: &Self) -> bool {
        self.has_nominal && other.has_nominal && other.nominal > self.nominal
    }

    /// `operator>`: both have nominals and this one is larger.
    #[must_use]
    pub fn greater_than(&self, other: &Self) -> bool {
        self.has_nominal && other.has_nominal && self.nominal > other.nominal
    }

    /// Scales by `s`; a negative factor swaps minimum and maximum.
    #[must_use]
    pub fn scale(&self, s: f64) -> Self {
        use DimensionType as T;
        match self.kind {
            T::Exact => Self::exact(s * self.nominal),
            k if !k.range_like() => Self::bare(k),
            k => {
                let (kind, max, min) = if s >= 0.0 {
                    (k, s * self.maximum, s * self.minimum)
                } else {
                    match k {
                        T::Minimum => (T::Maximum, s * self.minimum, 0.0),
                        T::Maximum => (T::Minimum, 0.0, s * self.maximum),
                        _ => (T::Range, s * self.minimum, s * self.maximum),
                    }
                };
                let (nominal, has) = if self.has_nominal {
                    (s * self.nominal, true)
                } else {
                    (0.0, false)
                };
                Self::raw(kind, nominal, max, min, has)
            }
        }
    }

    /// Divides by `d`; when 1/d is infinite or NaN the result is Invalid.
    #[must_use]
    pub fn divide(&self, d: f64) -> Self {
        let r = 1.0 / d;
        if r.is_infinite() || r.is_nan() {
            Self::invalid()
        } else {
            self.scale(r)
        }
    }

    /// Shifts every slot by `d` (`operator+`); the nominal is only kept when present.
    #[must_use]
    pub fn offset(&self, d: f64) -> Self {
        let (nominal, has) = if self.has_nominal {
            (d + self.nominal, true)
        } else {
            (0.0, false)
        };
        Self::raw(self.kind, nominal, d + self.maximum, d + self.minimum, has)
    }

    /// `operator-`: shifts by −d.
    #[must_use]
    pub fn offset_neg(&self, d: f64) -> Self {
        self.offset(-d)
    }

    /// Sum of two constraints (`addDimension`).
    #[must_use]
    pub fn add(&self, b: &Self) -> Self {
        use DimensionType as T;
        if !self.is_valid() || !b.is_valid() {
            return Self::invalid();
        }
        let (kind, max, min) = match (self.kind, b.kind) {
            (T::Exact, T::Exact) => return Self::exact(b.nominal + self.nominal),
            (T::Exact, T::Range) => (T::Range, self.nominal + b.maximum, self.nominal + b.minimum),
            (T::Exact, T::Minimum) => (T::Minimum, 0.0, b.minimum + self.nominal),
            (T::Exact, T::Maximum) => (T::Maximum, b.maximum + self.nominal, 0.0),
            (T::Range, T::Exact) => (T::Range, b.nominal + self.maximum, b.nominal + self.minimum),
            (T::Minimum, T::Exact) => (T::Minimum, 0.0, self.minimum + b.nominal),
            (T::Maximum, T::Exact) => (T::Maximum, b.nominal + self.maximum, 0.0),
            (T::Range | T::Minimum, T::Minimum) | (T::Minimum, T::Range) => {
                (T::Minimum, 0.0, b.minimum + self.minimum)
            }
            (T::Range | T::Maximum, T::Maximum) | (T::Maximum, T::Range) => {
                (T::Maximum, b.maximum + self.maximum, 0.0)
            }
            (T::Range, T::Range) => (T::Range, b.maximum + self.maximum, b.minimum + self.minimum),
            _ => (T::Undefined, 0.0, 0.0),
        };
        let (nominal, has) = if self.has_nominal && b.has_nominal && kind.range_like() {
            (b.nominal + self.nominal, true)
        } else {
            (0.0, false)
        };
        Self::raw(kind, nominal, max, min, has)
    }

    /// Difference of two constraints (`subtractDimension`).
    #[must_use]
    pub fn subtract(&self, b: &Self) -> Self {
        self.add(&b.scale(-1.0))
    }

    /// Intersection of two constraints within `tol` (`intersectDimensions`). The nominal comes
    /// from this constraint, clamped into the result.
    #[must_use]
    pub fn intersect(&self, b: &Self, tol: f64) -> Self {
        use DimensionType as T;
        if !self.is_valid() || !b.is_valid() {
            return Self::invalid();
        }
        if self.kind == T::None || b.kind == T::None {
            return Self::none();
        }
        if self.kind == T::Undefined {
            return *b;
        }
        if b.kind == T::Undefined {
            return *self;
        }
        if self.kind == T::Exact {
            return if b.is_within_range(self.nominal, tol) {
                *self
            } else {
                Self::invalid()
            };
        }
        if b.kind == T::Exact {
            return if self.is_within_range(b.nominal, tol) {
                *b
            } else {
                Self::invalid()
            };
        }
        let mut has_min = matches!(self.kind, T::Range | T::Minimum);
        let mut has_max = matches!(self.kind, T::Range | T::Maximum);
        let mut lo = if has_min { self.minimum } else { -f64::MAX };
        let mut hi = if has_max { self.maximum } else { f64::MAX };
        if matches!(b.kind, T::Range | T::Minimum) {
            has_min = true;
            lo = if b.minimum > lo { b.minimum } else { lo };
        }
        if matches!(b.kind, T::Range | T::Maximum) {
            has_max = true;
            hi = if b.maximum < hi { b.maximum } else { hi };
        }
        let (kind, max, min) = match (has_min, has_max) {
            (true, true) => {
                let d = lo - hi;
                if within(d, tol) {
                    return Self::exact(lo);
                }
                if d > tol {
                    return Self::invalid();
                }
                (T::Range, hi, lo)
            }
            (true, false) => (T::Minimum, 0.0, lo),
            (false, true) => (T::Maximum, hi, 0.0),
            (false, false) => (T::Invalid, 0.0, 0.0),
        };
        let mut out = Self::raw(kind, 0.0, max, min, false);
        if self.has_nominal
            && (kind == T::Minimum || kind == T::Maximum || (kind == T::Range && max >= min))
        {
            out.nominal = clamp_nominal(kind, self.nominal, min, max);
            out.has_nominal = true;
        }
        out
    }

    /// Product of two constraints with zero snapping at `eps` (`multiplyDimension`).
    #[must_use]
    pub fn multiply(&self, b: &Self, eps: f64) -> Self {
        use DimensionType as T;
        if !self.is_valid() || !b.is_valid() {
            return Self::invalid();
        }
        if self.kind == T::Exact && b.kind == T::Exact {
            return Self::exact(b.nominal * self.nominal);
        }
        if (self.kind == T::Exact && within(self.nominal, eps))
            || (b.kind == T::Exact && within(b.nominal, eps))
        {
            return Self::exact(0.0);
        }
        if self.kind == T::Undefined || b.kind == T::Undefined {
            return Self::undefined();
        }
        match (self.kind, b.kind) {
            (T::Exact, T::Minimum) => exact_with_minimum(self, b, eps),
            (T::Exact, T::Maximum) => exact_with_maximum(self, b, eps),
            (T::Exact, T::Range) => exact_with_range(self, b, eps),
            (T::Minimum, T::Exact) => exact_with_minimum(b, self, eps),
            (T::Minimum, T::Minimum) => minimums(self, b, eps),
            (T::Minimum, T::Maximum) => minimum_with_maximum(self, b, eps),
            (T::Minimum, T::Range) => minimum_with_range(self, b, eps),
            (T::Maximum, T::Exact) => exact_with_maximum(b, self, eps),
            (T::Maximum, T::Maximum) => maximums(self, b, eps),
            (T::Maximum, T::Minimum) => minimum_with_maximum(b, self, eps),
            (T::Maximum, T::Range) => maximum_with_range(self, b, eps),
            (T::Range, T::Exact) => exact_with_range(b, self, eps),
            (T::Range, T::Range) => ranges(self, b, eps),
            (T::Range, T::Minimum) => minimum_with_range(b, self, eps),
            (T::Range, T::Maximum) => maximum_with_range(b, self, eps),
            _ => Self::invalid(),
        }
    }

    /// Reverses an angle constraint (`reverseAngle`).
    #[must_use]
    pub fn reverse_angle(&self) -> Self {
        use DimensionType as T;
        match self.kind {
            T::Exact => Self::exact(reverse_angle_value(self.nominal)),
            T::Range => {
                let nominal = if self.has_nominal {
                    reverse_angle_value(self.nominal)
                } else {
                    0.0
                };
                let a = reverse_angle_value(self.minimum);
                let b = reverse_angle_value(self.maximum);
                let (max, min) = if a > b { (a, b) } else { (b, a) };
                Self::raw(T::Range, nominal, max, min, self.has_nominal)
            }
            T::Minimum => {
                let min = reverse_angle_value(self.minimum);
                if self.has_nominal {
                    Self::minimum_nominal(reverse_angle_value(self.nominal), min)
                } else {
                    Self::minimum(min)
                }
            }
            T::Maximum => {
                let max = reverse_angle_value(self.maximum);
                if self.has_nominal {
                    Self::maximum_nominal(reverse_angle_value(self.nominal), max)
                } else {
                    Self::maximum(max)
                }
            }
            k => Self::bare(k),
        }
    }

    /// Sets the nominal to `x` clamped into the limits (`setClosestPossibleNominalValue`);
    /// only Range, Minimum and Maximum constraints that are valid change.
    pub fn set_closest_possible_nominal_value(&mut self, x: f64) {
        if !self.is_valid() || !self.kind.range_like() {
            return;
        }
        self.nominal = clamp_nominal(self.kind, x, self.minimum, self.maximum);
        self.has_nominal = true;
    }

    /// Writes the value into the nominal, maximum and minimum slots.
    pub fn set_exact_value(&mut self, x: f64) {
        self.nominal = x;
        self.maximum = x;
        self.minimum = x;
    }
    pub fn set_minimum_value(&mut self, x: f64) {
        self.minimum = x;
    }
    pub fn set_maximum_value(&mut self, x: f64) {
        self.maximum = x;
    }
    pub fn set_nominal_value(&mut self, x: f64) {
        self.nominal = x;
        self.has_nominal = true;
    }

    /// Changes the kind (`setType`): Exact copies the nominal (0 when absent) into the limits,
    /// the range kinds mark the nominal present, Undefined/None/Custom clear it.
    pub fn set_type(&mut self, kind: DimensionType) {
        self.kind = kind;
        match kind {
            DimensionType::Exact => {
                if !self.has_nominal {
                    self.has_nominal = true;
                    self.nominal = 0.0;
                }
                self.maximum = self.nominal;
                self.minimum = self.nominal;
            }
            k if k.range_like() => self.has_nominal = true,
            DimensionType::Invalid => {}
            _ => self.has_nominal = false,
        }
    }

    /// Reads a constraint from an element's attributes (`dimensionFromXmlFragment`). An element
    /// whose `type` equals `custom_name` is Custom. Numbers are read with `std::stod`, whose
    /// failures propagate.
    pub fn from_xml(e: &Element, custom_name: &str) -> Result<Self, NumberError> {
        use DimensionType as T;
        let Some(type_name) = e.get("type") else {
            return Ok(Self::invalid());
        };
        let kind = if type_name == custom_name {
            T::Custom
        } else {
            T::from_name(type_name)
        };
        let num = |k: &str| -> Result<Option<f64>, NumberError> { e.get(k).map(stod).transpose() };
        let (kind, max, min) = match kind {
            T::Undefined => return Ok(Self::undefined()),
            T::Exact => {
                return Ok(match num("value")? {
                    Some(v) => Self::exact(v),
                    None => Self::invalid(),
                });
            }
            T::Range => {
                if e.get("minimum").is_none() || e.get("maximum").is_none() {
                    return Ok(Self::invalid());
                }
                let min = num("minimum")?.unwrap_or(0.0);
                let max = num("maximum")?.unwrap_or(0.0);
                if max < min {
                    return Ok(Self::invalid());
                }
                (T::Range, max, min)
            }
            T::Maximum => match num("maximum")? {
                Some(max) => (T::Maximum, max, 0.0),
                None => return Ok(Self::invalid()),
            },
            T::Minimum => match num("minimum")? {
                Some(min) => (T::Minimum, 0.0, min),
                None => return Ok(Self::invalid()),
            },
            T::None => return Ok(Self::none()),
            T::Custom => return Ok(Self::custom()),
            T::Invalid => return Ok(Self::invalid()),
        };
        let mut out = Self::raw(kind, 0.0, max, min, false);
        if let Some(n) = num("nominal")? {
            out.nominal = clamp_nominal(kind, n, min, max);
            out.has_nominal = true;
        }
        Ok(out)
    }

    /// Writes the constraint as an element named `name` (`getAsXmlFragment`). A Custom
    /// constraint is typed `custom_name`.
    #[must_use]
    pub fn to_xml(&self, name: &str, custom_name: &str) -> Element {
        use crate::additive::fea::format_f;
        use DimensionType as T;
        let type_name = if self.kind == T::Custom {
            custom_name
        } else {
            self.kind.as_str()
        };
        let mut e = Element::new(name).attr("type", type_name);
        match self.kind {
            T::Exact => e = e.attr("value", format_f(self.nominal)),
            T::Range => {
                if self.has_nominal {
                    e = e.attr("nominal", format_f(self.nominal));
                }
                e = e
                    .attr("minimum", format_f(self.minimum))
                    .attr("maximum", format_f(self.maximum));
            }
            T::Minimum => {
                if self.has_nominal {
                    e = e.attr("nominal", format_f(self.nominal));
                }
                e = e.attr("minimum", format_f(self.minimum));
            }
            T::Maximum => {
                if self.has_nominal {
                    e = e.attr("nominal", format_f(self.nominal));
                }
                e = e.attr("maximum", format_f(self.maximum));
            }
            _ => {}
        }
        e
    }
}

/// Clamps a nominal into the limits a kind has (below the minimum for Range/Minimum, above the
/// maximum for Range/Maximum).
fn clamp_nominal(kind: DimensionType, x: f64, min: f64, max: f64) -> f64 {
    if matches!(kind, DimensionType::Range | DimensionType::Minimum) && min > x {
        min
    } else if matches!(kind, DimensionType::Range | DimensionType::Maximum) && x > max {
        max
    } else {
        x
    }
}

fn nominal_product(a: &DimensionConstraint, b: &DimensionConstraint, eps: f64) -> (f64, bool) {
    if a.has_nominal && b.has_nominal {
        (multiply_with_eps(a.nominal, b.nominal, eps), true)
    } else {
        (0.0, false)
    }
}

fn exact_with_maximum(
    e: &DimensionConstraint,
    m: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    let p = multiply_with_eps(m.maximum, e.nominal, eps);
    let mut out = if -eps > e.nominal {
        DimensionConstraint::minimum(p)
    } else {
        DimensionConstraint::maximum(p)
    };
    if m.has_nominal {
        out.nominal = multiply_with_eps(m.nominal, e.nominal, eps);
        out.has_nominal = true;
    }
    out
}

fn exact_with_minimum(
    e: &DimensionConstraint,
    m: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    let p = multiply_with_eps(m.minimum, e.nominal, eps);
    let mut out = if -eps > e.nominal {
        DimensionConstraint::maximum(p)
    } else {
        DimensionConstraint::minimum(p)
    };
    if m.has_nominal {
        out.nominal = multiply_with_eps(m.nominal, e.nominal, eps);
        out.has_nominal = true;
    }
    out
}

fn exact_with_range(
    e: &DimensionConstraint,
    r: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    let a = multiply_with_eps(r.minimum, e.nominal, eps);
    let b = multiply_with_eps(r.maximum, e.nominal, eps);
    if within(a - b, eps) {
        return DimensionConstraint::exact((b + a) * 0.5);
    }
    let (max, min) = if 0.0 > e.nominal { (a, b) } else { (b, a) };
    let (nominal, has) = if r.has_nominal {
        (multiply_with_eps(r.nominal, e.nominal, eps), true)
    } else {
        (0.0, false)
    };
    DimensionConstraint::raw(DimensionType::Range, nominal, max, min, has)
}

fn maximum_with_range(
    m: &DimensionConstraint,
    r: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    let (kind, max, min) = if -eps > r.minimum {
        if r.maximum > eps {
            return DimensionConstraint::undefined();
        }
        let p = if -eps > m.maximum {
            multiply_with_eps(m.maximum, r.maximum, eps)
        } else {
            multiply_with_eps(m.maximum, r.minimum, eps)
        };
        (DimensionType::Minimum, 0.0, p)
    } else {
        let p = if -eps > m.maximum {
            multiply_with_eps(m.maximum, r.minimum, eps)
        } else {
            multiply_with_eps(m.maximum, r.maximum, eps)
        };
        (DimensionType::Maximum, p, 0.0)
    };
    let (nominal, has) = nominal_product(m, r, eps);
    DimensionConstraint::raw(kind, nominal, max, min, has)
}

fn minimum_with_range(
    m: &DimensionConstraint,
    r: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    let (kind, max, min) = if -eps > r.minimum {
        if r.maximum > eps {
            return DimensionConstraint::undefined();
        }
        let p = if -eps > m.minimum {
            multiply_with_eps(m.minimum, r.minimum, eps)
        } else {
            multiply_with_eps(m.minimum, r.maximum, eps)
        };
        (DimensionType::Maximum, p, 0.0)
    } else {
        let p = if -eps > m.minimum {
            multiply_with_eps(m.minimum, r.maximum, eps)
        } else {
            multiply_with_eps(m.minimum, r.minimum, eps)
        };
        (DimensionType::Minimum, 0.0, p)
    };
    let (nominal, has) = nominal_product(m, r, eps);
    DimensionConstraint::raw(kind, nominal, max, min, has)
}

fn maximums(a: &DimensionConstraint, b: &DimensionConstraint, eps: f64) -> DimensionConstraint {
    if a.maximum > eps || b.maximum > eps {
        return DimensionConstraint::undefined();
    }
    let p = multiply_with_eps(a.maximum, b.maximum, eps);
    let (nominal, has) = nominal_product(a, b, eps);
    DimensionConstraint::raw(DimensionType::Minimum, nominal, 0.0, p, has)
}

fn minimums(a: &DimensionConstraint, b: &DimensionConstraint, eps: f64) -> DimensionConstraint {
    if -eps > a.minimum || -eps > b.minimum {
        return DimensionConstraint::undefined();
    }
    let p = multiply_with_eps(a.minimum, b.minimum, eps);
    let (nominal, has) = nominal_product(a, b, eps);
    DimensionConstraint::raw(DimensionType::Minimum, nominal, 0.0, p, has)
}

fn minimum_with_maximum(
    mn: &DimensionConstraint,
    mx: &DimensionConstraint,
    eps: f64,
) -> DimensionConstraint {
    if -eps > mn.minimum || mx.maximum > eps {
        return DimensionConstraint::undefined();
    }
    let p = multiply_with_eps(mn.minimum, mx.maximum, eps);
    let (nominal, has) = nominal_product(mn, mx, eps);
    DimensionConstraint::raw(DimensionType::Maximum, nominal, p, 0.0, has)
}

fn ranges(a: &DimensionConstraint, b: &DimensionConstraint, eps: f64) -> DimensionConstraint {
    let p = [
        multiply_with_eps(a.minimum, b.minimum, eps),
        multiply_with_eps(a.minimum, b.maximum, eps),
        multiply_with_eps(a.maximum, b.minimum, eps),
        multiply_with_eps(a.maximum, b.maximum, eps),
    ];
    let mut lo = p[0];
    let mut hi = p[0];
    for &v in &p[1..] {
        if v < lo {
            lo = v;
        }
        if hi < v {
            hi = v;
        }
    }
    let (nominal, has) = nominal_product(a, b, eps);
    DimensionConstraint::raw(DimensionType::Range, nominal, hi, lo, has)
}

#[cfg(test)]
mod tests {
    use super::*;
    use DimensionType as T;

    #[test]
    fn matching_and_ranges() {
        let r = DimensionConstraint::range(1.0, 2.0);
        assert!(r.is_within_range(0.9995, 1e-3));
        assert!(!r.is_within_range(0.998, 1e-3));
        assert!(DimensionConstraint::exact(1.5).matches(&r, 1e-6));
        assert!(r.matches(&DimensionConstraint::range(1.2, 1.8), 1e-6));
        // A range only contains another range, not a one-sided limit.
        assert!(!r.matches(&DimensionConstraint::minimum(1.2), 1e-6));
        assert!(!DimensionConstraint::none().matches(&DimensionConstraint::undefined(), 1.0));
        assert!(DimensionConstraint::undefined().matches(&r, 0.0));
        // Exact compares strictly inside the tolerance.
        assert!(!DimensionConstraint::exact(1.0).is_within_range(1.5, 0.5));
    }

    #[test]
    fn arithmetic_keeps_kinds_closed() {
        let m = DimensionConstraint::minimum_nominal(3.0, 2.0);
        let s = m.scale(-2.0);
        assert_eq!((s.kind, s.maximum, s.nominal), (T::Maximum, -4.0, -6.0));
        let sum = DimensionConstraint::exact(1.0).add(&DimensionConstraint::range(2.0, 3.0));
        assert_eq!((sum.kind, sum.minimum, sum.maximum), (T::Range, 3.0, 4.0));
        let u = DimensionConstraint::minimum(1.0).add(&DimensionConstraint::maximum(1.0));
        assert_eq!(u.kind, T::Undefined);
        assert_eq!(DimensionConstraint::exact(1.0).divide(0.0).kind, T::Invalid);
        let p = DimensionConstraint::range(-1.0, 2.0)
            .multiply(&DimensionConstraint::range(3.0, 4.0), 1e-9);
        assert_eq!((p.kind, p.minimum, p.maximum), (T::Range, -4.0, 8.0));
        let z =
            DimensionConstraint::exact(1e-12).multiply(&DimensionConstraint::minimum(5.0), 1e-9);
        assert_eq!(z, DimensionConstraint::exact(0.0));
        let e = DimensionConstraint::exact(-2.0).multiply(&DimensionConstraint::minimum(1.0), 1e-9);
        assert_eq!((e.kind, e.maximum), (T::Maximum, -2.0));
    }

    #[test]
    fn intersection_clamps_and_collapses() {
        let a = DimensionConstraint::range_nominal(5.0, 1.0, 6.0);
        let b = DimensionConstraint::maximum(3.0);
        let i = a.intersect(&b, 1e-6);
        assert_eq!(
            (i.kind, i.minimum, i.maximum, i.nominal),
            (T::Range, 1.0, 3.0, 3.0)
        );
        let c = DimensionConstraint::minimum(3.0).intersect(&b, 1e-6);
        assert_eq!(c, DimensionConstraint::exact(3.0));
        assert_eq!(
            DimensionConstraint::minimum(4.0).intersect(&b, 1e-6).kind,
            T::Invalid
        );
    }

    #[test]
    fn xml_round_trip() {
        let e = Element::new("radius")
            .attr("type", "Range")
            .attr("minimum", "2")
            .attr("maximum", "3")
            .attr("nominal", "9");
        let d = DimensionConstraint::from_xml(&e, "Custom").unwrap();
        assert_eq!((d.kind, d.nominal, d.has_nominal), (T::Range, 3.0, true));
        let w = d.to_xml("radius", "Custom");
        let attrs: Vec<(&str, &str)> = w
            .attrs
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        assert_eq!(
            attrs,
            vec![
                ("type", "Range"),
                ("nominal", "3.000000"),
                ("minimum", "2.000000"),
                ("maximum", "3.000000")
            ]
        );
        let bad = Element::new("x")
            .attr("type", "Range")
            .attr("minimum", "4")
            .attr("maximum", "3");
        assert_eq!(
            DimensionConstraint::from_xml(&bad, "").unwrap().kind,
            T::Invalid
        );
        let custom = Element::new("x").attr("type", "Geometry");
        assert_eq!(
            DimensionConstraint::from_xml(&custom, "Geometry")
                .unwrap()
                .kind,
            T::Custom
        );
        let junk = Element::new("x").attr("type", "Exact").attr("value", "abc");
        assert!(DimensionConstraint::from_xml(&junk, "").is_err());
        assert_eq!(
            DimensionConstraint::invalid().to_xml("x", "").get("type"),
            Some("Undefined")
        );
    }

    #[test]
    fn angles_reverse_about_the_axis() {
        let r = DimensionConstraint::range(0.5, 1.0).reverse_angle();
        let two_pi = 2.0 * std::f64::consts::PI;
        assert_eq!((r.minimum, r.maximum), (two_pi - 1.0, two_pi - 0.5));
        assert_eq!(
            reverse_angle_value(std::f64::consts::PI),
            std::f64::consts::PI
        );
        let mut t = DimensionConstraint::undefined();
        t.set_type(T::Exact);
        assert_eq!(t, DimensionConstraint::exact(0.0));
    }
}

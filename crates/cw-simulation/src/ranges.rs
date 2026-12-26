//! The double and integer setting-range objects and their check rules
//! (§6.0 of the reference).
//!
//! `isInRange` applies these rules in order:
//!
//! 1. NaN and the infinities fail.
//! 2. A default-constructed (unbounded) range accepts every finite value.
//! 3. A bounded range whose min and max are both 0.0 accepts only non-zero values.
//! 4. The lower bound is checked by its kind: 0 none, 1 inclusive (fails below min),
//!    2 exclusive (fails at or below min). Any other kind fails every value.
//! 5. The upper bound is checked the same way.
//! 6. A bound whose magnitude is 1e10 or more is **ignored**.
//!
//! A rejected value fails with code 3 and a message composed of the property name, a
//! fixed phrase and the range's own text form ([`DblRange::text`]).

/// A bound whose magnitude is 1e10 or more is ignored by the check (§6.0 rule 6).
pub const IGNORE_BOUND_MAGNITUDE: f64 = 1e10;

/// The magnitude threshold for integer bounds (§6.0 rule 6).
pub const IGNORE_BOUND_MAGNITUDE_INT: i64 = 10_000_000_000;

/// The bound kind of a range side: 0 none, 1 inclusive, 2 exclusive. Any other value
/// fails every value (§6.0 rules 4/5), so the kind is kept raw.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoundKind(pub i32);

impl BoundKind {
    /// No bound: the side is not checked.
    pub const NONE: Self = Self(0);
    /// Inclusive bound: fails below (double) or under (int) the bound value.
    pub const INCLUSIVE: Self = Self(1);
    /// Exclusive bound: fails at or below the bound value.
    pub const EXCLUSIVE: Self = Self(2);

    /// Whether a value passes a lower bound of this kind (inclusive semantics for 1,
    /// strict for 2). Any other kind fails every value.
    #[must_use]
    pub fn allows_lower_dbl(self, value: f64, min: f64) -> bool {
        match self.0 {
            0 => true,
            1 => value >= min,
            2 => value > min,
            _ => false,
        }
    }

    /// Whether a value passes an upper bound of this kind.
    #[must_use]
    pub fn allows_upper_dbl(self, value: f64, max: f64) -> bool {
        match self.0 {
            0 => true,
            1 => value <= max,
            2 => value < max,
            _ => false,
        }
    }

    /// Whether an integer value passes a lower bound of this kind.
    #[must_use]
    pub fn allows_lower_int(self, value: i64, min: i64) -> bool {
        match self.0 {
            0 => true,
            1 => value >= min,
            2 => value > min,
            _ => false,
        }
    }

    /// Whether an integer value passes an upper bound of this kind.
    #[must_use]
    pub fn allows_upper_int(self, value: i64, max: i64) -> bool {
        match self.0 {
            0 => true,
            1 => value <= max,
            2 => value < max,
            _ => false,
        }
    }
}

/// A double range: two bounds, two bound kinds and an "unbounded" flag (§6.0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DblRange {
    /// Lower bound value.
    pub min: f64,
    /// Upper bound value.
    pub max: f64,
    /// Lower bound kind (raw).
    pub lower: BoundKind,
    /// Upper bound kind (raw).
    pub upper: BoundKind,
    /// The default-constructed unbounded flag.
    pub unbounded: bool,
}

impl Default for DblRange {
    /// A default-constructed range is unbounded and accepts every finite value.
    fn default() -> Self {
        Self {
            min: 0.0,
            max: 0.0,
            lower: BoundKind::NONE,
            upper: BoundKind::NONE,
            unbounded: true,
        }
    }
}

impl DblRange {
    /// A range with both bounds inclusive.
    #[must_use]
    pub const fn limits(min: f64, max: f64) -> Self {
        Self {
            min,
            max,
            lower: BoundKind::INCLUSIVE,
            upper: BoundKind::INCLUSIVE,
            unbounded: false,
        }
    }

    /// Both bounds inclusive: the database-limits builder's shape.
    #[must_use]
    pub fn inclusive(min: f64, max: f64) -> Self {
        Self::limits(min, max)
    }

    /// The six-rule range check of §6.0.
    #[must_use]
    pub fn is_in_range(&self, value: f64) -> bool {
        // Rule 1: NaN and the infinities always fail.
        if !value.is_finite() {
            return false;
        }
        // Rule 2: an unbounded range accepts every finite value.
        if self.unbounded {
            return true;
        }
        // Rule 3: a bounded [0, 0] range accepts only non-zero values.
        if self.min == 0.0 && self.max == 0.0 {
            return value != 0.0;
        }
        // Rule 4 (with rule 6): the lower bound, unless its magnitude is 1e10 or more.
        if self.min.abs() < IGNORE_BOUND_MAGNITUDE && !self.lower.allows_lower_dbl(value, self.min)
        {
            return false;
        }
        // Rule 5 (with rule 6): the upper bound.
        if self.max.abs() < IGNORE_BOUND_MAGNITUDE && !self.upper.allows_upper_dbl(value, self.max)
        {
            return false;
        }
        true
    }

    /// The range's own text form used in rejection messages: interval notation
    /// with the bracket or parenthesis of each side taken from its bound kind,
    /// the bound values rendered with the C `%g` style (see [`format_g`]). A
    /// side that is not checked — kind none, an unknown kind, or a bound whose
    /// magnitude is 1e10 or more — is open and reads `-infinity`/`infinity`.
    #[must_use]
    pub fn text(&self) -> String {
        if self.unbounded {
            return "(-infinity, infinity)".to_string();
        }
        let mut out = String::new();
        // Lower side: bracket or parenthesis plus the value, or the open end.
        if self.lower.0 == 1 && self.min.abs() < IGNORE_BOUND_MAGNITUDE {
            out.push('[');
            out.push_str(&format_g(self.min));
        } else if self.lower.0 == 2 && self.min.abs() < IGNORE_BOUND_MAGNITUDE {
            out.push('(');
            out.push_str(&format_g(self.min));
        } else {
            out.push_str("(-infinity");
        }
        out.push_str(", ");
        // Upper side: the value plus bracket or parenthesis, or the open end.
        if self.upper.0 == 1 && self.max.abs() < IGNORE_BOUND_MAGNITUDE {
            out.push_str(&format_g(self.max));
            out.push(']');
        } else if self.upper.0 == 2 && self.max.abs() < IGNORE_BOUND_MAGNITUDE {
            out.push_str(&format_g(self.max));
            out.push(')');
        } else {
            out.push_str("infinity)");
        }
        out
    }
}

/// Renders a value with the C `%g` family: the shortest precision from 6 to 16
/// whose output parses back to the exact same value, falling back to 17 digits
/// (which always round-trips a double). This keeps the range text short while
/// never losing information.
#[must_use]
pub fn format_g(value: f64) -> String {
    for precision in 6..=16 {
        let candidate = format_g_at(value, precision);
        if candidate.parse::<f64>() == Ok(value) {
            return candidate;
        }
    }
    format_g_at(value, 17)
}

/// The C `%g` rendering of `value` at exactly `precision` significant digits:
/// fixed notation while the decimal exponent is in `-4..precision`, otherwise
/// scientific; trailing zeros and a trailing point are stripped.
fn format_g_at(value: f64, precision: usize) -> String {
    if !value.is_finite() {
        return if value.is_nan() {
            "nan".to_string()
        } else if value.is_sign_negative() {
            "-inf".to_string()
        } else {
            "inf".to_string()
        };
    }
    if value == 0.0 {
        return if value.is_sign_negative() {
            "-0".to_string()
        } else {
            "0".to_string()
        };
    }
    let mut exponent = value.abs().log10().floor() as i32;
    if exponent >= -4 && exponent < precision as i32 {
        // Fixed notation. Rounding can carry into the next power of ten
        // (9.999995 at precision 6 rounds to 10), so re-derive the exponent
        // from the rounded text once.
        let mut fixed = format!(
            "{:.*}",
            (precision as i32 - 1 - exponent).max(0) as usize,
            value
        );
        if let Ok(parsed) = fixed.parse::<f64>() {
            let rounded_exp = if parsed == 0.0 {
                0
            } else {
                parsed.abs().log10().floor() as i32
            };
            if rounded_exp != exponent {
                exponent = rounded_exp;
                fixed = format!(
                    "{:.*}",
                    (precision as i32 - 1 - exponent).max(0) as usize,
                    value
                );
            }
        }
        trim_trailing_zeros(fixed)
    } else {
        // Scientific notation: the mantissa with `precision - 1` decimals,
        // trailing zeros stripped, and the exponent with sign and at least
        // two digits.
        let scientific = format!("{:.*e}", precision - 1, value);
        let (mantissa, exp) = scientific
            .split_once('e')
            .expect("e format always has an exponent");
        let mantissa = trim_trailing_zeros(mantissa.to_string());
        format!("{mantissa}e{}", format_c_exponent(exp))
    }
}

/// Re-renders a Rust exponent field (`e6`, `e-5`, `e12`) the way C does:
/// an explicit sign and at least two digits.
fn format_c_exponent(exp: &str) -> String {
    let (sign, digits) = match exp.strip_prefix('-') {
        Some(rest) => ('-', rest),
        None => ('+', exp),
    };
    format!("{sign}{digits:0>2}")
}

/// Strips trailing zeros (and a now-empty fractional point) from a fixed or
/// scientific mantissa, the way `%g` does.
fn trim_trailing_zeros(mut s: String) -> String {
    if let Some(dot) = s.find('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
        let _ = dot;
    }
    s
}

/// An integer range with the same six rules (§6.0), for the integer settings such as
/// `maximumNumberOfRefinements` and the mode count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntRange {
    /// Lower bound value.
    pub min: i64,
    /// Upper bound value.
    pub max: i64,
    /// Lower bound kind (raw).
    pub lower: BoundKind,
    /// Upper bound kind (raw).
    pub upper: BoundKind,
    /// The default-constructed unbounded flag.
    pub unbounded: bool,
}

impl Default for IntRange {
    /// A default-constructed integer range is unbounded.
    fn default() -> Self {
        Self {
            min: 0,
            max: 0,
            lower: BoundKind::NONE,
            upper: BoundKind::NONE,
            unbounded: true,
        }
    }
}

impl IntRange {
    /// A range with both bounds inclusive.
    #[must_use]
    pub const fn limits(min: i64, max: i64) -> Self {
        Self {
            min,
            max,
            lower: BoundKind::INCLUSIVE,
            upper: BoundKind::INCLUSIVE,
            unbounded: false,
        }
    }

    /// The six-rule integer range check of §6.0.
    #[must_use]
    pub fn is_in_range(&self, value: i64) -> bool {
        if self.unbounded {
            return true;
        }
        if self.min == 0 && self.max == 0 {
            return value != 0;
        }
        if self.min.abs() < IGNORE_BOUND_MAGNITUDE_INT
            && !self.lower.allows_lower_int(value, self.min)
        {
            return false;
        }
        if self.max.abs() < IGNORE_BOUND_MAGNITUDE_INT
            && !self.upper.allows_upper_int(value, self.max)
        {
            return false;
        }
        true
    }

    /// The range's own text form used in rejection messages: the two bounds
    /// joined by "to", ignoring the bound kinds; an unbounded range reads
    /// like the double form.
    #[must_use]
    pub fn text(&self) -> String {
        if self.unbounded {
            return "(-infinity, infinity)".to_string();
        }
        format!("{} to {}", self.min, self.max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rule 1: NaN and the infinities fail on every range, bounded or not.
    #[test]
    fn non_finite_always_fails() {
        let bounded = DblRange::limits(0.0, 1e6);
        assert!(!bounded.is_in_range(f64::NAN));
        assert!(!bounded.is_in_range(f64::INFINITY));
        assert!(!bounded.is_in_range(f64::NEG_INFINITY));
        let unbounded = DblRange::default();
        assert!(!unbounded.is_in_range(f64::NAN));
        assert!(!unbounded.is_in_range(f64::INFINITY));
    }

    /// Rule 2: an unbounded range accepts every finite value.
    #[test]
    fn unbounded_accepts_all_finite() {
        let r = DblRange::default();
        assert!(r.is_in_range(0.0));
        assert!(r.is_in_range(-1e300));
        assert!(r.is_in_range(1e300));
        assert!(r.is_in_range(0.01));
    }

    /// Rule 3: a bounded [0, 0] range accepts only non-zero values.
    #[test]
    fn zero_zero_range_accepts_only_non_zero() {
        let r = DblRange {
            min: 0.0,
            max: 0.0,
            lower: BoundKind::NONE,
            upper: BoundKind::NONE,
            unbounded: false,
        };
        assert!(!r.is_in_range(0.0));
        assert!(r.is_in_range(0.5));
        assert!(r.is_in_range(-0.5));
    }

    /// Rules 4/5: inclusive bounds fail below min and above max.
    #[test]
    fn inclusive_bounds() {
        let r = DblRange::limits(1.0, 10.0);
        assert!(r.is_in_range(1.0));
        assert!(r.is_in_range(10.0));
        assert!(r.is_in_range(5.5));
        assert!(!r.is_in_range(0.9));
        assert!(!r.is_in_range(10.1));
    }

    /// Rules 4/5: exclusive bounds fail at the bound value itself.
    #[test]
    fn exclusive_bounds() {
        let r = DblRange {
            min: 1.0,
            max: 10.0,
            lower: BoundKind::EXCLUSIVE,
            upper: BoundKind::INCLUSIVE,
            unbounded: false,
        };
        // The absolute-element-size range: lower 0 exclusive, no effective upper bound.
        assert!(!r.is_in_range(1.0), "exclusive lower fails at the bound");
        assert!(r.is_in_range(1.1));
        assert!(r.is_in_range(10.0), "inclusive upper passes at the bound");
    }

    /// Rule 4: kind 0 (none) does not check the side.
    #[test]
    fn none_kind_skips_side() {
        let r = DblRange {
            min: 0.0,
            max: 1e30,
            lower: BoundKind::EXCLUSIVE,
            upper: BoundKind::NONE,
            unbounded: false,
        };
        // The absoluteElementSize range as set: lower 0 exclusive, upper 1e30 kind 0.
        assert!(r.is_in_range(0.5));
        assert!(r.is_in_range(1e11), "no upper bound: 1e11 accepted");
        assert!(!r.is_in_range(0.0), "exclusive lower 0 rejects 0");
        assert!(!r.is_in_range(-1.0));
    }

    /// Rule 4: any kind other than 0/1/2 fails every value.
    #[test]
    fn unknown_kind_fails_every_value() {
        let r = DblRange {
            min: 1.0,
            max: 10.0,
            lower: BoundKind(3),
            upper: BoundKind(1),
            unbounded: false,
        };
        assert!(!r.is_in_range(5.0));
        let r2 = DblRange {
            min: 1.0,
            max: 10.0,
            lower: BoundKind(1),
            upper: BoundKind(7),
            unbounded: false,
        };
        assert!(!r2.is_in_range(5.0));
    }

    /// Rule 6: a bound whose magnitude is 1e10 or more is ignored.
    #[test]
    fn huge_bounds_are_ignored() {
        // [0, 1e6] inclusive: both bounds checked.
        let r = DblRange::limits(0.0, 1e6);
        assert!(r.is_in_range(0.0));
        assert!(r.is_in_range(1e6));
        assert!(!r.is_in_range(2e6));
        // An upper bound of exactly 1e10 is ignored.
        let r2 = DblRange::limits(0.0, 1e10);
        assert!(r2.is_in_range(1e10));
        assert!(r2.is_in_range(5e9));
        // A lower bound of -1e10 is ignored too.
        let r3 = DblRange::limits(-1e10, 5.0);
        assert!(r3.is_in_range(-1e10));
        assert!(!r3.is_in_range(6.0));
    }

    /// The inclusive alias sets both bounds inclusive.
    #[test]
    fn inclusive_alias_is_inclusive() {
        let r = DblRange::inclusive(0.0, 1e6);
        assert_eq!(r.lower, BoundKind::INCLUSIVE);
        assert_eq!(r.upper, BoundKind::INCLUSIVE);
        assert!(!r.unbounded);
        assert_eq!(r.min, 0.0);
        assert_eq!(r.max, 1e6);
        // The contact-detection-tolerance range: rejects -1.0 and 2e6, accepts 0 and 1e6.
        assert!(!r.is_in_range(-1.0));
        assert!(!r.is_in_range(2e6));
        assert!(r.is_in_range(0.01));
    }

    /// The integer ranges of the settings: refinements [0, 10], modes [1, 300].
    #[test]
    fn int_ranges() {
        let refinements = IntRange::limits(0, 10);
        assert!(refinements.is_in_range(0));
        assert!(refinements.is_in_range(10));
        assert!(!refinements.is_in_range(11));
        assert!(!refinements.is_in_range(-1));
        let modes = IntRange::limits(1, 300);
        assert!(modes.is_in_range(1));
        assert!(modes.is_in_range(300));
        assert!(!modes.is_in_range(0));
        assert!(!modes.is_in_range(301));
        // Rule 1 has no non-finite case for integers; rule 3 applies to [0, 0].
        let zero_zero = IntRange {
            min: 0,
            max: 0,
            lower: BoundKind::NONE,
            upper: BoundKind::NONE,
            unbounded: false,
        };
        assert!(!zero_zero.is_in_range(0));
        assert!(zero_zero.is_in_range(3));
    }

    /// The text form is interval notation: brackets for inclusive sides,
    /// parentheses for exclusive sides, open ends for unchecked sides.
    #[test]
    fn text_form() {
        assert_eq!(DblRange::default().text(), "(-infinity, infinity)");
        assert_eq!(DblRange::limits(0.0, 1e6).text(), "[0, 1e+06]");
        assert_eq!(DblRange::limits(0.01, 0.1).text(), "[0.01, 0.1]");
        let exclusive = DblRange {
            min: 0.0,
            max: 1e30,
            lower: BoundKind::EXCLUSIVE,
            upper: BoundKind::NONE,
            unbounded: false,
        };
        // Exclusive lower, unchecked upper: open at the top.
        assert_eq!(exclusive.text(), "(0, infinity)");
        // A bound at or beyond the ignore magnitude reads as an open end.
        let huge = DblRange::limits(0.0, 1e10);
        assert_eq!(huge.text(), "[0, infinity)");
        // Mixed kinds keep their own brackets.
        let mixed = DblRange {
            min: 1.0,
            max: 10.0,
            lower: BoundKind::EXCLUSIVE,
            upper: BoundKind::INCLUSIVE,
            unbounded: false,
        };
        assert_eq!(mixed.text(), "(1, 10]");
    }

    /// The integer text form joins the bounds with "to" and ignores the kinds.
    #[test]
    fn int_text_form() {
        assert_eq!(IntRange::limits(0, 10).text(), "0 to 10");
        assert_eq!(IntRange::limits(1, 300).text(), "1 to 300");
        assert_eq!(IntRange::default().text(), "(-infinity, infinity)");
        let exclusive = IntRange {
            min: 0,
            max: 10,
            lower: BoundKind::EXCLUSIVE,
            upper: BoundKind::EXCLUSIVE,
            unbounded: false,
        };
        assert_eq!(exclusive.text(), "0 to 10");
    }

    /// The %g renderer: shortest precision from 6 to 16 that round-trips.
    #[test]
    fn format_g_round_trips() {
        assert_eq!(format_g(0.0), "0");
        assert_eq!(format_g(0.01), "0.01");
        assert_eq!(format_g(0.1), "0.1");
        assert_eq!(format_g(1.0), "1");
        assert_eq!(format_g(1e6), "1e+06");
        assert_eq!(format_g(1e-5), "1e-05");
        assert_eq!(format_g(-0.5), "-0.5");
        // A value that needs more than six digits keeps them.
        assert_eq!(format_g(123456.789), "123456.789");
        // Every rendered value parses back to the original.
        for v in [0.01, 0.1, 1.0 / 3.0, 1e-300, 1e300, 2.5e-7, -98765.4321] {
            let s = format_g(v);
            assert_eq!(s.parse::<f64>(), Ok(v), "round-trip failed for {s}");
        }
    }
}

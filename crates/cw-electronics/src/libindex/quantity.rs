//! Quantities in attribute values: `10k`, `4k7`, `100nF`, `10 kohm`, `1R5`.
//!
//! A quantity is an optional sign, a decimal number (ASCII digits, an optional
//! fraction and exponent) and an optional suffix. The suffix is either a unit,
//! or an SI prefix letter followed by a unit, or — directly after an integer
//! with no blank in between — the European notation where the prefix letter
//! (or `R` for ohms) takes the place of the decimal point (`4k7` = 4.7k,
//! `1R5` = 1.5 ohm, `R5` = 0.5 ohm). Units are normalised to lower case:
//! `ohm` (also `ohms`, `r`, `Ω`, `ω`), `f`, `h`, `v`, `a`, `w`, `hz`, `%`.
//! The value is rounded to twelve significant digits.

/// A parsed quantity: the value in base units and the normalised unit
/// (empty when none was given).
#[derive(Clone, Debug, PartialEq)]
pub struct Quantity {
    /// Value in base units.
    pub value: f64,
    /// Normalised unit, lower case; empty if none.
    pub unit: String,
}

/// Multiplier of an SI prefix letter; 0 when the letter is not a prefix.
pub fn prefix_multiplier(c: char) -> f64 {
    match c {
        'p' => 1e-12,
        'n' => 1e-9,
        'u' | '\u{b5}' | '\u{3bc}' => 1e-6,
        'm' => 1e-3,
        'k' | 'K' => 1e3,
        'M' => 1e6,
        'G' => 1e9,
        _ => 0.0,
    }
}

/// Normalises a unit text; empty when the text is not a known unit.
pub fn normalize_unit(s: &str) -> String {
    let mut chars = s.chars();
    if let (Some(c), None) = (chars.next(), chars.next())
        && matches!(c, '\u{3a9}' | '\u{2126}' | '\u{3c9}')
    {
        return "ohm".into();
    }
    if s.is_empty() {
        return String::new();
    }
    let lower = s.to_lowercase();
    match lower.as_str() {
        "ohm" | "ohms" | "r" => "ohm".into(),
        "f" | "h" | "v" | "a" | "w" | "hz" => lower,
        "%" => "%".into(),
        _ => String::new(),
    }
}

/// Rounds to twelve significant digits (general format, then read back).
pub fn round12(v: f64) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    format!("{v:.11e}").parse().unwrap_or(v)
}

fn is_ascii_digit(c: char) -> bool {
    c.is_ascii_digit()
}

/// Parses a quantity; `None` when the text is not one.
pub fn parse_quantity(text: &str) -> Option<Quantity> {
    let s: Vec<char> = text.trim().chars().collect();
    let n = s.len();
    if n == 0 {
        return None;
    }
    let negative = s[0] == '-';
    let start = usize::from(s[0] == '+' || s[0] == '-');
    if start >= n {
        return None;
    }
    let mut j = start;
    // `r_start`: a leading `R` with digits after it (`R5`): mantissa 0 and the
    // European form below supplies the fraction.
    let mut r_start = false;
    if is_ascii_digit(s[j]) || s[j] == '.' {
        while j < n && is_ascii_digit(s[j]) {
            j += 1;
        }
        if j < n && s[j] == '.' {
            if j + 1 < n && is_ascii_digit(s[j + 1]) {
                j += 1;
                while j < n && is_ascii_digit(s[j]) {
                    j += 1;
                }
            } else if j == start {
                return None;
            }
        }
    } else if s[j] == 'R' && j + 1 < n && is_ascii_digit(s[j + 1]) {
        r_start = true;
    } else {
        return None;
    }
    let mut mantissa: String = s[start..j].iter().collect();
    let has_dot = mantissa.contains('.');
    let mut has_exp = false;
    let number_end;
    if r_start {
        mantissa = "0".into();
        number_end = j;
    } else if j < n && (s[j] == 'e' || s[j] == 'E') {
        let mut k = j + 1;
        let mut valid = k < n;
        if valid && (s[k] == '+' || s[k] == '-') {
            k = j + 2;
            valid = k < n;
        }
        if valid && is_ascii_digit(s[k]) {
            while k < n && is_ascii_digit(s[k]) {
                k += 1;
            }
            mantissa.extend(&s[j..k]);
            has_exp = true;
            j = k;
        }
        number_end = j;
    } else {
        number_end = j;
    }
    let mut after_blanks = number_end;
    while after_blanks < n && s[after_blanks].is_whitespace() {
        after_blanks += 1;
    }
    let mut suffix: String = s[after_blanks..]
        .iter()
        .collect::<String>()
        .trim()
        .to_string();
    let mut multiplier = 1.0;
    let mut unit = String::new();
    let suffix_chars: Vec<char> = suffix.chars().collect();
    let european = !(suffix.is_empty() || has_dot || has_exp)
        && (suffix_chars[0] == 'R' || prefix_multiplier(suffix_chars[0]) > 0.0)
        && suffix_chars.len() >= 2
        && is_ascii_digit(suffix_chars[1])
        && after_blanks == number_end;
    if european {
        let mut k = 1;
        while k < suffix_chars.len() && is_ascii_digit(suffix_chars[k]) {
            k += 1;
        }
        mantissa.push('.');
        mantissa.extend(&suffix_chars[1..k]);
        if suffix_chars[0] == 'R' {
            unit = "ohm".into();
        } else {
            multiplier = prefix_multiplier(suffix_chars[0]);
        }
        suffix = suffix_chars[k..]
            .iter()
            .collect::<String>()
            .trim()
            .to_string();
        if !suffix.is_empty() {
            unit = normalize_unit(&suffix);
            if unit.is_empty() {
                return None;
            }
        }
    } else if !suffix.is_empty() {
        let u = normalize_unit(&suffix);
        if u.is_empty() {
            let first = suffix_chars[0];
            multiplier = prefix_multiplier(first);
            if multiplier == 0.0 {
                return None;
            }
            let rest: String = suffix_chars[1..].iter().collect();
            if !rest.is_empty() {
                unit = normalize_unit(&rest);
                if unit.is_empty() {
                    return None;
                }
            }
        } else {
            unit = u;
        }
    }
    let base: f64 = parse_decimal(&mantissa)?;
    let mut value = round12(base * multiplier);
    if negative && value != 0.0 {
        value = -value;
    }
    Some(Quantity { value, unit })
}

/// Reads the mantissa text (digits, optional fraction, optional exponent);
/// overflow to infinity is not a number.
fn parse_decimal(s: &str) -> Option<f64> {
    let v: f64 = s.parse().ok()?;
    v.is_finite().then_some(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn q(s: &str) -> Option<(f64, String)> {
        parse_quantity(s).map(|q| (q.value, q.unit))
    }

    #[test]
    fn documented_forms() {
        assert_eq!(q("4k7"), Some((4700.0, String::new())));
        assert_eq!(q("100nF"), Some((1e-7, "f".into())));
        assert_eq!(q("10 kohm"), Some((10000.0, "ohm".into())));
        assert_eq!(q("10k\u{3a9}"), Some((10000.0, "ohm".into())));
        assert_eq!(q("1R5"), Some((1.5, "ohm".into())));
        assert_eq!(q("R5"), Some((0.5, "ohm".into())));
        assert_eq!(q("10K"), Some((10000.0, String::new())));
        assert_eq!(q("10000"), Some((10000.0, String::new())));
        assert_eq!(q("-5V"), Some((-5.0, "v".into())));
        assert_eq!(q("1e3"), Some((1000.0, String::new())));
        assert_eq!(q(".5"), Some((0.5, String::new())));
    }

    #[test]
    fn rejected_forms() {
        for s in ["", "abc", "1x", "1kk", "1kohmx", ".", "e", "1e"] {
            assert_eq!(q(s), None, "{s}");
        }
    }

    #[test]
    fn twelve_digits() {
        assert_eq!(round12(1.234_567_890_123_45e3), 1234.56789012);
    }
}

//! Number text in simulation settings and commands.
//!
//! Values are read the way the simulator settings read them: first with a
//! dot decimal separator and no group separators, then, if that fails, with
//! a comma decimal separator. Single precision is used throughout, as the
//! settings store their numbers as text and convert them to `f32` whenever
//! they are checked or combined.

use crate::libindex::qtnum::format_g;

/// Unit suffixes dropped from a value before its scale suffix is read
/// (compared without regard to case, in this order; only the first match is
/// dropped).
pub const UNIT_SUFFIXES: [&str; 6] = ["V", "A", "F", "Hz", "H", "s"];

/// Scale suffixes and the exponent each stands for (compared without regard
/// to case, in this order; only the first match is read).
pub const SCALE_SUFFIXES: [(&str, &str); 9] = [
    ("f", "e-15"),
    ("p", "e-12"),
    ("n", "e-9"),
    ("u", "e-6"),
    ("m", "e-3"),
    ("K", "e3"),
    ("Meg", "e6"),
    ("G", "e9"),
    ("T", "e12"),
];

/// True when `text` (already trimmed) is a plain decimal number with the
/// given decimal separator: optional sign, digits with at most one separator
/// (at least one digit), optional exponent.
fn plain_number(text: &str, decimal: char) -> bool {
    let b: Vec<char> = text.chars().collect();
    let mut i = 0;
    if i < b.len() && (b[i] == '+' || b[i] == '-') {
        i += 1;
    }
    let mut digits = 0;
    let mut seen_point = false;
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_digit() {
            digits += 1;
        } else if c == decimal && !seen_point {
            seen_point = true;
        } else {
            break;
        }
        i += 1;
    }
    if digits == 0 {
        return false;
    }
    if i < b.len() && (b[i] == 'e' || b[i] == 'E') {
        i += 1;
        if i < b.len() && (b[i] == '+' || b[i] == '-') {
            i += 1;
        }
        let start = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        if i == start {
            return false;
        }
    }
    i == b.len()
}

/// Infinity and not-a-number words accepted in place of digits.
fn special(text: &str) -> Option<f64> {
    match text.to_ascii_lowercase().as_str() {
        "nan" | "+nan" | "-nan" => Some(f64::NAN),
        "inf" | "+inf" => Some(f64::INFINITY),
        "-inf" => Some(f64::NEG_INFINITY),
        _ => None,
    }
}

/// Reads a double: dot decimal separator first, comma second. Leading and
/// trailing white space is ignored.
pub fn parse_double(text: &str) -> Option<f64> {
    let t = text.trim();
    if let Some(v) = special(t) {
        return Some(v);
    }
    if plain_number(t, '.') {
        return t.parse::<f64>().ok();
    }
    if plain_number(t, ',') {
        return t.replace(',', ".").parse::<f64>().ok();
    }
    None
}

/// Reads a single-precision number the same way; values outside the `f32`
/// range fail.
pub fn parse_float(text: &str) -> Option<f32> {
    let v = parse_double(text)?;
    if v.is_finite() && v.abs() > f32::MAX as f64 {
        return None;
    }
    Some(v as f32)
}

/// Reads a base-10 integer (optional sign, surrounding white space allowed)
/// that fits 32 bits.
pub fn parse_int(text: &str) -> Option<i32> {
    let t = text.trim();
    let digits = t.strip_prefix(['+', '-']).unwrap_or(t);
    if digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    t.parse::<i32>().ok()
}

/// `parse_int` with 0 for text that is not an integer.
pub fn int_or_zero(text: &str) -> i32 {
    parse_int(text).unwrap_or(0)
}

/// Ends-with test without regard to ASCII case.
fn ends_with_ci(s: &str, suffix: &str) -> bool {
    s.len() >= suffix.len()
        && s.is_char_boundary(s.len() - suffix.len())
        && s[s.len() - suffix.len()..].eq_ignore_ascii_case(suffix)
}

/// Normalises a value as the settings do before using it: white space
/// trimmed, a unit suffix dropped, then a scale suffix replaced by the
/// scaled number in the general format (`1Meg` gives `1e+06`, `5m` gives
/// `0.005`). Text that is not a number keeps its remaining characters.
pub fn normalize(text: &str) -> String {
    let mut s = text.trim().to_string();
    for unit in UNIT_SUFFIXES {
        if ends_with_ci(&s, unit) {
            s.truncate(s.len() - unit.len());
            break;
        }
    }
    let mut s = s.trim().to_string();
    for (suffix, exponent) in SCALE_SUFFIXES {
        if ends_with_ci(&s, suffix) {
            s.truncate(s.len() - suffix.len());
            let mantissa = parse_float(&s);
            if (s.is_empty() || mantissa.is_some())
                && let Some(scale) = parse_float(&format!("1.0{exponent}"))
            {
                let m = mantissa.unwrap_or(0.0);
                s = format_g((m * scale) as f64, 6);
            }
            break;
        }
    }
    s.trim().to_string()
}

/// The step of a sweep: `(end − start) / points` in single precision,
/// printed in the general format; `points` is the integer text of the
/// number-of-points setting (0 when it is not an integer).
pub fn sweep_step(start: &str, end: &str, points: &str) -> String {
    let e = parse_float(end.trim()).unwrap_or(0.0);
    let s = parse_float(start.trim()).unwrap_or(0.0);
    let n = int_or_zero(points) as f32;
    format_g(((e - s) / n) as f64, 6)
}

/// Qt-style `QString::number(v, 'g', 6)` of a double.
pub fn general(v: f64) -> String {
    format_g(v, 6)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalizes_scale_and_unit_suffixes() {
        assert_eq!(normalize("1Meg"), "1e+06");
        assert_eq!(normalize("5m"), "0.005");
        assert_eq!(normalize(" 100k "), "100000");
        assert_eq!(normalize("1u"), "1e-06");
        assert_eq!(normalize("5ms"), "0.005");
        assert_eq!(normalize("0"), "0");
        assert_eq!(normalize("5"), "5");
        // A trailing F is read as farad, so femto needs the explicit unit.
        assert_eq!(normalize("1f"), "1");
        assert_eq!(normalize("V1"), "V1");
    }

    #[test]
    fn steps_in_single_precision() {
        assert_eq!(sweep_step("0", "0.005", "500"), "1e-05");
        assert_eq!(sweep_step("0", "0.001", "500"), "2e-06");
        assert_eq!(sweep_step("0", "5", "500"), "0.01");
    }

    #[test]
    fn reads_both_decimal_separators() {
        assert_eq!(parse_float("1.5"), Some(1.5));
        assert_eq!(parse_float("1,5"), Some(1.5));
        assert_eq!(parse_float("1,000.5"), None);
        assert_eq!(parse_float("abc"), None);
        assert_eq!(parse_float(""), None);
        assert_eq!(parse_float("1e40"), None);
        assert_eq!(parse_int(" 42 "), Some(42));
        assert_eq!(parse_int("4.2"), None);
    }
}

//! View scales as the drawing view editor reads and offers them.
//!
//! [`parse_view_scale`] turns the text of the editor's scale field into a scale. It takes a
//! plain number (`0.5`), a ratio with `:` or `=` (`1:2`, `1/4" = 1'-0"`), or a single
//! fraction (`1/2`). A value followed by [`FROM_PARENT`] in parentheses asks a dependent view
//! to take its parent's scale. Zero and negative scales are refused.
//!
//! The two halves of a ratio are read as distances, in a unit style chosen from the whole
//! text: feet and inches when it holds `'` or `"`, fractional when it holds `/`, decimal
//! otherwise. [`read_distance`] is that reader.
//!
//! [`available_view_scales`] is the list the field offers: the named scales stored in the
//! drawing template of each standard, in their stored order.

use crate::enums::DrawingStandardTypes;

/// The suffix, in parentheses, that marks the parent's scale on a dependent view.
pub const FROM_PARENT: &str = "From parent";

/// The named scales of the ISO drawing template, in stored order.
pub const ISO_TEMPLATE_SCALES: [&str; 17] = [
    "1:1", "1:2", "1:4", "1:5", "1:8", "1:10", "1:16", "1:20", "1:30", "1:40", "1:50", "1:100",
    "2:1", "4:1", "8:1", "10:1", "100:1",
];

/// The named scales of the ASME drawing template, in stored order: the ISO list followed by
/// the architectural scales.
pub const ASME_TEMPLATE_SCALES: [&str; 33] = [
    "1:1",
    "1:2",
    "1:4",
    "1:5",
    "1:8",
    "1:10",
    "1:16",
    "1:20",
    "1:30",
    "1:40",
    "1:50",
    "1:100",
    "2:1",
    "4:1",
    "8:1",
    "10:1",
    "100:1",
    "1/128\" = 1'-0\"",
    "1/64\" = 1'-0\"",
    "1/32\" = 1'-0\"",
    "1/16\" = 1'-0\"",
    "3/32\" = 1'-0\"",
    "1/8\" = 1'-0\"",
    "3/16\" = 1'-0\"",
    "1/4\" = 1'-0\"",
    "3/8\" = 1'-0\"",
    "1/2\" = 1'-0\"",
    "3/4\" = 1'-0\"",
    "1\" = 1'-0\"",
    "1-1/2\" = 1'-0\"",
    "3\" = 1'-0\"",
    "6\" = 1'-0\"",
    "1'-0\" = 1'-0\"",
];

/// The named scales a drawing of `standard` offers, in the order its template stores them.
#[must_use]
pub fn available_view_scales(standard: DrawingStandardTypes) -> &'static [&'static str] {
    match standard {
        DrawingStandardTypes::Iso => &ISO_TEMPLATE_SCALES,
        DrawingStandardTypes::Asme => &ASME_TEMPLATE_SCALES,
    }
}

/// The entry after which the scale menu draws a separator: `100:1`, or with ANSI annotation
/// formatting the last architectural scale.
#[must_use]
pub fn scale_menu_separator_after(ansi_annotations: bool) -> &'static str {
    if ansi_annotations {
        "1'-0\" = 1'-0\""
    } else {
        "100:1"
    }
}

/// A scale read from the editor's scale field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScaleEntry {
    /// A scale of its own: the ratio, always above zero.
    Explicit(f64),
    /// The parent's scale, followed by the value the text showed for it.
    FromParent(f64),
}

/// The unit style a distance is read in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DistanceStyle {
    /// Scientific.
    Scientific = 1,
    /// Decimal.
    Decimal = 2,
    /// Feet and decimal inches.
    Engineering = 3,
    /// Feet and fractional inches.
    Architectural = 4,
    /// Fractional.
    Fractional = 5,
}

/// Reads the text of the scale field. `None` when the text is not a scale above zero.
#[must_use]
pub fn parse_view_scale(text: &str) -> Option<ScaleEntry> {
    let mut s: Vec<char> = trim(&text.chars().collect::<Vec<_>>()).to_vec();
    let tag: Vec<char> = format!("({FROM_PARENT})").chars().collect();
    let mut from_parent = false;
    if let Some(at) = find(&s, &tag) {
        s.truncate(at);
        from_parent = true;
    }
    let wrap = |v: f64| {
        if from_parent {
            ScaleEntry::FromParent(v)
        } else {
            ScaleEntry::Explicit(v)
        }
    };
    let split = s.iter().position(|&c| c == ':' || c == '=').or_else(|| {
        let first = s.iter().position(|&c| c == '/')?;
        (s.iter().rposition(|&c| c == '/') == Some(first)).then_some(first)
    });
    let Some(at) = split else {
        if s.contains(&'/') {
            return None;
        }
        // as the editor compares: only a value at or below zero is refused
        let (v, _) = scan_float(&s)?;
        return (v > 0.0 || v.is_nan()).then(|| wrap(v));
    };
    let style = if s.contains(&'\'') || s.contains(&'"') {
        DistanceStyle::Engineering
    } else if s.contains(&'/') {
        DistanceStyle::Fractional
    } else {
        DistanceStyle::Decimal
    };
    let side = |part: &[char]| {
        let text: String = trim(part).iter().collect();
        read_distance(&text, style).unwrap_or(0.0)
    };
    let (left, right) = (side(&s[..at]), side(&s[at + 1..]));
    if right.abs() <= 1e-10 {
        return None;
    }
    let ratio = left / right;
    (ratio > 1e-10 || ratio.is_nan()).then(|| wrap(ratio))
}

/// Reads a distance in a unit style, in inches for the feet-and-inch styles: `2'` is 24,
/// `1'-6"` 18, `1 1/2` 1.5. Trailing white space is ignored; anything else after the value
/// fails, but for a closing `'` or `"` in the feet-and-inch styles, which may also stand in
/// parentheses.
#[must_use]
pub fn read_distance(text: &str, style: DistanceStyle) -> Option<f64> {
    let s: Vec<char> = text.trim_end_matches(char::is_whitespace).chars().collect();
    let feet_allowed = matches!(
        style,
        DistanceStyle::Engineering | DistanceStyle::Architectural
    );
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut start = 0;
    let mut sign = '\0';
    let mut feet = None;
    if feet_allowed {
        let mut p = 0;
        if matches!(at(0), '-' | '+') {
            sign = at(0);
            p = 1;
        }
        let f = scan_natural(&s, &mut p);
        if f >= 0.0 && at(p) == '\'' {
            p += if matches!(at(p + 1), '-' | ' ') { 2 } else { 1 };
            if at(p) == '.' || is_digit(at(p)) {
                feet = Some(f);
                start = p;
            }
        }
        if feet.is_none() {
            sign = '\0';
        }
    }
    let (mut value, used) = scan_real(&s[start..], feet_allowed)?;
    let mut rest: Vec<char> = s[(start + used).min(s.len())..].to_vec();
    if let Some(f) = feet {
        if rest.is_empty() {
            rest = vec!['"'];
        } else if rest[0] != '"' {
            return None;
        }
        if value >= 12.0 {
            return None;
        }
        value += f * 12.0;
    }
    if sign == '-' {
        value = -value;
    }
    let mut suffix: &[char] = &rest;
    if suffix.first() == Some(&'(') {
        let inner = &suffix[1..];
        suffix = if !inner.is_empty() && suffix.last() == Some(&')') {
            &inner[..inner.len() - 1]
        } else {
            inner
        };
    }
    let suffix = &suffix[..suffix.len().min(0x83)];
    match suffix {
        [] => Some(value),
        ['\''] if feet_allowed => Some(value * 12.0),
        ['"'] if feet_allowed => Some(value),
        _ => None,
    }
}

fn trim(s: &[char]) -> &[char] {
    let start = s.iter().position(|c| !c.is_whitespace()).unwrap_or(s.len());
    let end = s
        .iter()
        .rposition(|c| !c.is_whitespace())
        .map_or(start, |e| e + 1);
    &s[start..end]
}

fn find(s: &[char], needle: &[char]) -> Option<usize> {
    (needle.len() <= s.len())
        .then(|| s.windows(needle.len()).position(|w| w == needle))
        .flatten()
}

fn is_digit(c: char) -> bool {
    c.is_ascii_digit()
}

/// The digits at `p` as a whole number, `p` moved past them; -1 when there are none.
fn scan_natural(s: &[char], p: &mut usize) -> f64 {
    let mut value = 0.0;
    let mut any = false;
    while let Some(&c) = s.get(*p) {
        if !is_digit(c) || value >= 1.797_693_134_862_315_8e307 {
            break;
        }
        value = value * 10.0 + f64::from(c.to_digit(10).unwrap_or(0));
        *p += 1;
        any = true;
    }
    if any { value } else { -1.0 }
}

/// A real value at the start of `s`, with the number of characters it used: one optional
/// sign, then a fraction `n/d`, a mixed number `w n/d` or `w-n/d` with `n < d`, or a floating
/// point number. With `trailing`, characters may follow the value.
fn scan_real(s: &[char], trailing: bool) -> Option<(f64, usize)> {
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut sign = '\0';
    let mut p = 0;
    while matches!(at(p), '-' | '+') {
        if sign != '\0' {
            return None;
        }
        sign = at(p);
        p += 1;
    }
    let digits = p;
    let mut result = None;
    if at(digits) != '\0' {
        let mut q = digits;
        let whole = scan_natural(s, &mut q);
        if whole >= 0.0 {
            let c = at(q);
            q += 1;
            let mut mixed = None;
            let mut numerator = whole;
            let mut fraction = c == '/';
            if !fraction && matches!(c, '-' | ' ') {
                let n = scan_natural(s, &mut q);
                if n < 0.0 {
                    return None;
                }
                let c = at(q);
                q += 1;
                if c != '/' {
                    return None;
                }
                mixed = Some(whole);
                numerator = n;
                fraction = true;
            }
            if fraction {
                let d = scan_natural(s, &mut q);
                if d < 1.0 || (mixed.is_some() && d <= numerator) {
                    return None;
                }
                if at(q) != '\0' && !trailing {
                    return None;
                }
                result = Some((mixed.unwrap_or(0.0) + numerator / d, q));
            }
        }
    }
    let (value, used) = match result {
        Some(r) => r,
        None => {
            let (v, n) = scan_float(&s[digits..])?;
            if n < s.len() - digits && !trailing {
                return None;
            }
            (v, n + usize::from(sign != '\0'))
        }
    };
    Some((if sign == '-' { -value } else { value }, used))
}

/// A floating point number as a C `%le` conversion reads it: leading white space, a sign,
/// then decimal digits with an optional point and exponent, a hexadecimal number, or an
/// infinity or NaN. Returns it with the characters used.
fn scan_float(s: &[char]) -> Option<(f64, usize)> {
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut p = 0;
    while at(p).is_whitespace() {
        p += 1;
    }
    let begin = p;
    if matches!(at(p), '+' | '-') {
        p += 1;
    }
    let word = |p: usize, w: &str| {
        w.chars()
            .enumerate()
            .all(|(i, c)| at(p + i).eq_ignore_ascii_case(&c))
    };
    let negative = at(begin) == '-';
    let signed = |v: f64| if negative { -v } else { v };
    if word(p, "infinity") {
        return Some((signed(f64::INFINITY), p + 8));
    }
    if word(p, "inf") {
        return Some((signed(f64::INFINITY), p + 3));
    }
    if word(p, "nan") {
        let mut q = p + 3;
        if at(q) == '(' {
            let mut r = q + 1;
            while at(r).is_ascii_alphanumeric() || at(r) == '_' {
                r += 1;
            }
            if at(r) == ')' {
                q = r + 1;
            }
        }
        return Some((f64::NAN, q));
    }
    if at(p) == '0' && matches!(at(p + 1), 'x' | 'X') {
        let mut q = p + 2;
        let mut mantissa = 0.0f64;
        let mut any = false;
        while let Some(d) = at(q).to_digit(16) {
            mantissa = mantissa * 16.0 + f64::from(d);
            q += 1;
            any = true;
        }
        let mut scale = 0i32;
        if at(q) == '.' {
            q += 1;
            while let Some(d) = at(q).to_digit(16) {
                mantissa = mantissa * 16.0 + f64::from(d);
                scale -= 4;
                q += 1;
                any = true;
            }
        }
        if !any {
            // only the leading zero is a number
            return Some((signed(0.0), p + 1));
        }
        if matches!(at(q), 'p' | 'P') {
            let mut r = q + 1;
            let neg = at(r) == '-';
            if matches!(at(r), '+' | '-') {
                r += 1;
            }
            let mut e = 0i32;
            let mut digits = false;
            while let Some(d) = at(r).to_digit(10) {
                e = e.saturating_mul(10).saturating_add(d as i32);
                r += 1;
                digits = true;
            }
            if digits {
                scale = scale.saturating_add(if neg { -e } else { e });
                q = r;
            }
        }
        return Some((signed(mantissa * 2f64.powi(scale)), q));
    }
    let mut q = p;
    let mut any = false;
    while is_digit(at(q)) {
        q += 1;
        any = true;
    }
    if at(q) == '.' {
        q += 1;
        while is_digit(at(q)) {
            q += 1;
            any = true;
        }
    }
    if !any {
        return None;
    }
    if matches!(at(q), 'e' | 'E') {
        let mut r = q + 1;
        if matches!(at(r), '+' | '-') {
            r += 1;
        }
        if is_digit(at(r)) {
            while is_digit(at(r)) {
                r += 1;
            }
            q = r;
        }
    }
    let text: String = s[begin..q].iter().collect();
    Some((text.parse().ok()?, q))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn explicit(text: &str) -> Option<f64> {
        match parse_view_scale(text)? {
            ScaleEntry::Explicit(v) => Some(v),
            ScaleEntry::FromParent(_) => None,
        }
    }

    #[test]
    fn ratios_fractions_and_numbers() {
        assert_eq!(explicit("1:2"), Some(0.5));
        assert_eq!(explicit("  4:1  "), Some(4.0));
        assert_eq!(explicit("2 = 1"), Some(2.0));
        assert_eq!(explicit("1/2"), Some(0.5));
        assert_eq!(explicit("0.25"), Some(0.25));
        assert_eq!(explicit("3abc"), Some(3.0));
        assert_eq!(explicit("1.5:3"), Some(0.5));
        assert_eq!(explicit("1:1/2"), Some(2.0));
        assert_eq!(explicit("1 1/2:3"), Some(0.5));
    }

    #[test]
    fn zero_negative_and_malformed_scales_are_refused() {
        for text in [
            "", "0", "0:1", "1:0", "-1", "-1:2", "1/2/3", "abc", "1:x", "1:2:3x", "x:1", "1 :",
            "/2",
        ] {
            assert_eq!(parse_view_scale(text), None, "{text:?}");
        }
        // a ratio below 1e-10 is refused
        assert_eq!(parse_view_scale("1:100000000000"), None);
    }

    #[test]
    fn architectural_scales_read_feet_and_inches() {
        for (text, value) in [
            ("1/4\" = 1'-0\"", 0.25 / 12.0),
            ("3/32\" = 1'-0\"", 3.0 / 32.0 / 12.0),
            ("1-1/2\" = 1'-0\"", 1.5 / 12.0),
            ("1\" = 1'-0\"", 1.0 / 12.0),
            ("1'-0\" = 1'-0\"", 1.0),
            ("6\" = 1'", 0.5),
        ] {
            let v = explicit(text).unwrap();
            assert!((v - value).abs() < 1e-15, "{text}: {v}");
        }
    }

    #[test]
    fn the_parent_tag_marks_the_parents_scale() {
        assert_eq!(
            parse_view_scale("1:2 (From parent)"),
            Some(ScaleEntry::FromParent(0.5))
        );
        assert_eq!(
            parse_view_scale("2(From parent)"),
            Some(ScaleEntry::FromParent(2.0))
        );
        assert_eq!(parse_view_scale("(From parent)"), None);
    }

    #[test]
    fn every_template_scale_reads_back() {
        for name in ASME_TEMPLATE_SCALES {
            assert!(explicit(name).is_some_and(|v| v > 0.0), "{name}");
        }
        assert!(ASME_TEMPLATE_SCALES.starts_with(&ISO_TEMPLATE_SCALES));
    }

    #[test]
    fn distances_in_each_style() {
        use DistanceStyle::*;
        assert_eq!(read_distance("2", Decimal), Some(2.0));
        assert_eq!(read_distance("2  ", Decimal), Some(2.0));
        assert_eq!(read_distance("2mm", Decimal), None);
        assert_eq!(read_distance("2'", Decimal), None);
        assert_eq!(read_distance("2'", Engineering), Some(24.0));
        assert_eq!(read_distance("2\"", Engineering), Some(2.0));
        assert_eq!(read_distance("1'-6\"", Engineering), Some(18.0));
        assert_eq!(read_distance("1' 6", Engineering), Some(18.0));
        assert_eq!(read_distance("-1'6\"", Engineering), Some(-18.0));
        assert_eq!(read_distance("1'-12\"", Engineering), None);
        assert_eq!(read_distance("2(\")", Engineering), Some(2.0));
        assert_eq!(read_distance("1 1/2", Fractional), Some(1.5));
        assert_eq!(read_distance("1-1/2", Fractional), Some(1.5));
        assert_eq!(read_distance("1 3/2", Fractional), None);
        assert_eq!(read_distance("1/0", Fractional), None);
        assert_eq!(read_distance("--1", Decimal), None);
        assert_eq!(read_distance("-.5", Decimal), Some(-0.5));
        assert_eq!(read_distance("1e2", Decimal), Some(100.0));
    }
}

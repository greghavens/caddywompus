//! Number and length text as the board-to-EDB exporter reads and writes it.
//!
//! The exporter runs with the `en-US` culture: numbers are read with a decimal
//! point (thousands commas allowed before it, surrounding blanks ignored) and
//! written with fifteen significant digits, switching to exponent form
//! (`1E-05`, `1.5E+20`) below 1e-4 and from 1e15 up; negative zero prints `0`.
//! Lengths carry a unit (`0.035mm`, `8mil`, `0.1in`) and are converted to
//! millimetres; a missing or unknown unit is an error.

/// Writes a double with fifteen significant digits in general form.
pub fn format_double(v: f64) -> String {
    if v.is_nan() {
        return "NaN".into();
    }
    if v.is_infinite() {
        return if v > 0.0 {
            "Infinity".into()
        } else {
            "-Infinity".into()
        };
    }
    if v == 0.0 {
        return "0".into();
    }
    let e = format!("{:.14e}", v);
    let (mant, exp) = e.split_once('e').unwrap_or((&e, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    // Rounding to 15 digits can carry into the next decade; the exponent from
    // the formatted mantissa is authoritative.
    if !(-4..15).contains(&exp) {
        let mant = trim(mant);
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{mant}E{sign}{:02}", exp.abs())
    } else {
        // Recompose the digits in fixed form from the rounded mantissa.
        let neg = mant.starts_with('-');
        let digits: String = mant.chars().filter(|c| c.is_ascii_digit()).collect();
        let point = exp + 1; // digits before the decimal point
        let mut out = String::new();
        if neg {
            out.push('-');
        }
        if point <= 0 {
            out.push_str("0.");
            for _ in 0..(-point) {
                out.push('0');
            }
            out.push_str(&digits);
        } else {
            let p = point as usize;
            if digits.len() <= p {
                out.push_str(&digits);
                for _ in digits.len()..p {
                    out.push('0');
                }
            } else {
                out.push_str(&digits[..p]);
                out.push('.');
                out.push_str(&digits[p..]);
            }
        }
        if out.contains('.') {
            let t = out.trim_end_matches('0').trim_end_matches('.').to_string();
            return t;
        }
        out
    }
}

fn trim(m: &str) -> &str {
    if m.contains('.') {
        m.trim_end_matches('0').trim_end_matches('.')
    } else {
        m
    }
}

/// Blanks a number may have around it: tab, line feed, vertical tab, form feed,
/// carriage return and space.
fn is_number_blank(c: char) -> bool {
    c == ' ' || ('\t'..='\r').contains(&c)
}

/// Reads a number the way the exporter does; `None` when it is not one.
///
/// The grammar: blanks, an optional `+`/`-`, digits with optional thousands
/// commas (each after at least one digit, before any decimal point), an optional
/// `.` with digits, an optional exponent (`e`/`E`, optional sign, digits),
/// blanks; at least one digit overall. A value too large for a double is an
/// error. When the grammar does not match, the text trimmed of all white space
/// may still be `Infinity`, `-Infinity`, `NaN`, `+Infinity` or `+NaN`.
pub fn parse_double(text: &str) -> Option<f64> {
    if let Some(v) = parse_decimal(text) {
        return if v.is_infinite() { None } else { Some(v) };
    }
    let t = text.trim();
    match t {
        "Infinity" | "+Infinity" => Some(f64::INFINITY),
        "-Infinity" => Some(f64::NEG_INFINITY),
        "NaN" | "+NaN" => Some(f64::NAN),
        _ => None,
    }
}

fn parse_decimal(text: &str) -> Option<f64> {
    let c: Vec<char> = text.chars().collect();
    let mut i = 0;
    while i < c.len() && is_number_blank(c[i]) {
        i += 1;
    }
    let mut out = String::new();
    if i < c.len() && (c[i] == '+' || c[i] == '-') {
        out.push(c[i]);
        i += 1;
    }
    let mut digits = 0;
    let mut decimal = false;
    while i < c.len() {
        let ch = c[i];
        if ch.is_ascii_digit() {
            out.push(ch);
            digits += 1;
        } else if ch == '.' && !decimal {
            out.push('.');
            decimal = true;
        } else if ch == ',' && digits > 0 && !decimal {
            // thousands separator: skipped
        } else {
            break;
        }
        i += 1;
    }
    if digits == 0 {
        return None;
    }
    if i < c.len() && (c[i] == 'e' || c[i] == 'E') {
        let mut k = i + 1;
        let mut exp = String::from("e");
        if k < c.len() && (c[k] == '+' || c[k] == '-') {
            exp.push(c[k]);
            k += 1;
        }
        let start = k;
        while k < c.len() && c[k].is_ascii_digit() {
            exp.push(c[k]);
            k += 1;
        }
        if k > start {
            out.push_str(&exp);
            i = k;
        }
    }
    while i < c.len() && is_number_blank(c[i]) {
        i += 1;
    }
    if i != c.len() {
        return None;
    }
    out.parse::<f64>().ok()
}

/// Reads an integer: blanks, an optional sign, decimal digits, blanks; the value
/// must fit 32 bits.
pub fn parse_int(text: &str) -> Option<i32> {
    let t = text.trim_matches(is_number_blank);
    let digits = t.strip_prefix(['+', '-']).unwrap_or(t);
    if digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    t.parse::<i32>().ok()
}

/// Reads a length with unit and returns millimetres.
pub fn parse_length_mm(text: &str) -> Option<f64> {
    let t = text.trim();
    let split = t
        .char_indices()
        .find(|&(_, c)| {
            !(c.is_ascii_digit()
                || c == '.'
                || c == ','
                || c == '-'
                || c == '+'
                || c == 'e'
                || c == 'E')
        })
        .map(|(i, _)| i)?;
    // An exponent marker directly followed by a unit letter belongs to the unit.
    let (mut num, mut unit) = (&t[..split], t[split..].trim());
    if num.ends_with(['e', 'E']) {
        num = &num[..num.len() - 1];
        unit = t[num.len()..].trim();
    }
    let v = parse_double(num)?;
    let per_mm = match unit {
        "mm" => 1.0,
        "cm" => 10.0,
        "dm" => 100.0,
        "m" => 1000.0,
        "hm" => 100_000.0,
        "km" => 1_000_000.0,
        "µm" | "μm" => 0.001,
        "nm" => 1e-6,
        "in" | "\"" => 25.4,
        "ft" | "'" => 304.8,
        "yd" => 914.4,
        "mi" => 1_609_344.0,
        "mil" => 0.0254,
        "µin" | "μin" => 0.0000254,
        "twip" => 25.4 / 1440.0,
        "pt" => 25.4 / 72.0,
        "nmi" => 1_852_000.0,
        _ => return None,
    };
    Some(v * per_mm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn general_format() {
        assert_eq!(format_double(0.1), "0.1");
        assert_eq!(format_double(0.1 + 0.2), "0.3");
        assert_eq!(format_double(58_000_000.0), "58000000");
        assert_eq!(format_double(1e-5), "1E-05");
        assert_eq!(format_double(0.0001), "0.0001");
        assert_eq!(format_double(1e15), "1E+15");
        assert_eq!(format_double(-0.0), "0");
        assert_eq!(format_double(-2.54), "-2.54");
        assert_eq!(format_double(123_456_789_012_345.0), "123456789012345");
        assert_eq!(format_double(1.0 / 3.0), "0.333333333333333");
    }

    #[test]
    fn lengths() {
        assert_eq!(parse_length_mm("0.035mm"), Some(0.035));
        assert!((parse_length_mm("8mil").unwrap() - 0.2032).abs() < 1e-12);
        assert_eq!(parse_length_mm("0.035"), None);
        assert_eq!(parse_length_mm("10mic"), None);
        assert_eq!(parse_double(" 1,000.5 "), Some(1000.5));
    }
}

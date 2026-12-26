//! Value strings of MaterialX documents: numbers are written like a default C++ output stream
//! (six significant digits, `%g` style) and vectors and colours as components joined by
//! `", "`.

/// A 32-bit float as the document writes it: `%g` with six significant digits.
#[must_use]
pub fn format_float(v: f32) -> String {
    format_g(f64::from(v), 6)
}

/// A number in `%g` style with `precision` significant digits.
#[must_use]
pub fn format_g(v: f64, precision: usize) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() { "-nan" } else { "nan" }.into();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf" } else { "inf" }.into();
    }
    let p = precision.max(1);
    if v == 0.0 {
        return if v.is_sign_negative() { "-0" } else { "0" }.into();
    }
    let sci = format!("{:.*e}", p - 1, v);
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let x: i32 = exp.parse().unwrap_or(0);
    if x < -4 || x >= p as i32 {
        let m = strip_zeros(mantissa);
        let sign = if x < 0 { '-' } else { '+' };
        format!("{m}e{sign}{:02}", x.abs())
    } else {
        let decimals = (p as i32 - 1 - x).max(0) as usize;
        strip_zeros(&format!("{v:.decimals$}"))
    }
}

fn strip_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s.to_string()
    }
}

/// Floats joined by `", "` (vector and colour values).
#[must_use]
pub fn format_floats(values: &[f32]) -> String {
    values
        .iter()
        .map(|&v| format_float(v))
        .collect::<Vec<_>>()
        .join(", ")
}

/// A boolean value string.
#[must_use]
pub const fn format_bool(v: bool) -> &'static str {
    if v { "true" } else { "false" }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g_formatting() {
        assert_eq!(format_float(0.0), "0");
        assert_eq!(format_float(2.0), "2");
        assert_eq!(format_float(0.8), "0.8");
        assert_eq!(format_float(1.0 / 3.0), "0.333333");
        assert_eq!(format_float(1_234_567.0), "1.23457e+06");
        assert_eq!(format_float(0.000_012_5), "1.25e-05");
        assert_eq!(format_float(100_000.0), "100000");
        assert_eq!(format_float(-0.5), "-0.5");
        assert_eq!(format_floats(&[1.0, 0.5, 0.25]), "1, 0.5, 0.25");
    }
}

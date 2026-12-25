//! Shortest round-trip text of a double in the general format: the decimal
//! form when it is not longer than the exponent form (`1e-07`, two exponent
//! digits at least), as the library index's results print numbers.

/// The shortest round-trip digits of `v` (no sign, no leading zeros) and the
/// decimal point position: `v = 0.digits × 10^decpt`.
fn shortest_digits(v: f64) -> (String, i32) {
    let s = format!("{:e}", v.abs());
    let (mant, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let digits: String = mant.chars().filter(|c| *c != '.').collect();
    let exp: i32 = exp.parse().unwrap_or(0);
    (digits, exp + 1)
}

/// Formats `v` in the general format with the shortest exact digits.
pub fn format_shortest(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    let (digits, decpt) = shortest_digits(v);
    let digit_count = digits.len() as i32;
    let min_exponent_digits = 2;
    let mut bias = 2 + min_exponent_digits;
    if decpt > 10 && min_exponent_digits == 1 {
        bias += 1;
    }
    if digit_count <= decpt && digit_count > 1 {
        bias += 1;
    } else if digit_count == 1 && decpt <= 0 {
        bias -= 1;
    }
    let use_decimal = if decpt <= 0 {
        1 - decpt <= bias
    } else if decpt <= digit_count {
        0 <= bias
    } else {
        decpt <= digit_count + bias
    };
    let mut out = String::new();
    if v < 0.0 {
        out.push('-');
    }
    if use_decimal {
        if decpt <= 0 {
            out.push_str("0.");
            out.push_str(&"0".repeat((-decpt) as usize));
            out.push_str(&digits);
        } else if decpt >= digit_count {
            out.push_str(&digits);
            out.push_str(&"0".repeat((decpt - digit_count) as usize));
        } else {
            out.push_str(&digits[..decpt as usize]);
            out.push('.');
            out.push_str(&digits[decpt as usize..]);
        }
    } else {
        out.push_str(&digits[..1]);
        if digit_count > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        let e = decpt - 1;
        out.push('e');
        out.push(if e < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", e.abs()));
    }
    out
}

/// Formats `v` like `%.{precision}g`: `precision` significant digits,
/// trailing zeros dropped, exponent form (two digits at least) when the
/// exponent is below −4 or not below the precision.
pub fn format_g(v: f64, precision: usize) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    let p = precision.max(1);
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    let s = format!("{:.*e}", p - 1, v.abs());
    let (mant, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let digits: String = mant.chars().filter(char::is_ascii_digit).collect();
    let mut out = String::new();
    if v < 0.0 {
        out.push('-');
    }
    if exp < -4 || exp >= p as i32 {
        let d = digits.trim_end_matches('0');
        let d = if d.is_empty() { "0" } else { d };
        out.push_str(&d[..1]);
        if d.len() > 1 {
            out.push('.');
            out.push_str(&d[1..]);
        }
        out.push('e');
        out.push(if exp < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", exp.abs()));
    } else {
        let decimals = (p as i32 - 1 - exp).max(0) as usize;
        let fixed = format!("{:.*}", decimals, v.abs());
        let fixed = if fixed.contains('.') {
            fixed
                .trim_end_matches('0')
                .trim_end_matches('.')
                .to_string()
        } else {
            fixed
        };
        out.push_str(&fixed);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::{format_g, format_shortest};

    #[test]
    fn general_shortest() {
        assert_eq!(format_shortest(10000.0), "10000");
        assert_eq!(format_shortest(1e-7), "1e-07");
        assert_eq!(format_shortest(4700.0), "4700");
        assert_eq!(format_shortest(0.5), "0.5");
        assert_eq!(format_shortest(0.001), "0.001");
        assert_eq!(format_shortest(0.0001), "1e-04");
        assert_eq!(format_shortest(0.00001), "1e-05");
        assert_eq!(format_shortest(1.5e-5), "1.5e-05");
        assert_eq!(format_shortest(1e6), "1e+06");
        assert_eq!(format_shortest(1.2e6), "1200000");
        assert_eq!(format_shortest(-2.5), "-2.5");
        assert_eq!(format_shortest(1e5), "1e+05");
    }

    #[test]
    fn general_fixed_precision() {
        assert_eq!(format_g(10000.0, 17), "10000");
        assert_eq!(format_g(0.1, 17), "0.10000000000000001");
        assert_eq!(format_g(1e-7, 17), "9.9999999999999995e-08");
        assert_eq!(format_g(4700.0, 17), "4700");
        assert_eq!(format_g(1e-5, 17), "1.0000000000000001e-05");
        assert_eq!(format_g(1e20, 17), "1e+20");
    }
}

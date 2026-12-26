//! Length text in EAGLE files.
//!
//! Lengths are stored as whole internal units (1 mm = 320 000 units) and written
//! as decimal millimetres. The text is exact: the value is split into
//! ten-thousandths of a millimetre (`units >> 5`) and a remainder of 0..31
//! thirty-seconds of a ten-thousandth, which adds the exact decimal tail
//! (`1/32 = 0.03125`, written as the digits `03125`). Trailing zeros of the
//! four ten-thousandth digits are left out unless a tail follows; a value below
//! 1 mm keeps its leading `0`; zero is written `0`.

/// Internal units per millimetre.
pub const UNITS_PER_MM: f64 = 320_000.0;

const TAIL: [&str; 32] = [
    "", "03125", "0625", "09375", "125", "15625", "1875", "21875", "25", "28125", "3125", "34375",
    "375", "40625", "4375", "46875", "5", "53125", "5625", "59375", "625", "65625", "6875",
    "71875", "75", "78125", "8125", "84375", "875", "90625", "9375", "96875",
];

/// Formats internal units as the millimetre text the engine writes.
pub fn units_to_mm_text(units: i32) -> String {
    let neg = units < 0;
    let mag = units.unsigned_abs();
    // Digits are produced from the least significant end.
    let mut rev: Vec<u8> = Vec::with_capacity(24);
    let tail = TAIL[(mag & 0x1f) as usize];
    for b in tail.bytes().rev() {
        rev.push(b);
    }
    let mut printed = tail.len();
    if mag != 0 {
        let mut rest = mag >> 5;
        let mut pos = 0;
        while rest != 0 || pos < 5 {
            let d = (rest % 10) as u8;
            rest /= 10;
            if d != 0 || printed != 0 || pos > 3 {
                rev.push(b'0' + d);
                printed += 1;
            }
            pos += 1;
            if pos == 4 && printed != 0 {
                rev.push(b'.');
            }
        }
    }
    if printed == 0 {
        rev.push(b'0');
    }
    if neg {
        rev.push(b'-');
    }
    rev.reverse();
    String::from_utf8(rev).unwrap_or_default()
}

/// Reads a millimetre text into internal units, rounding to the nearest unit
/// (halves away from zero). `None` for text that is not a number or does not fit.
pub fn mm_text_to_units(text: &str) -> Option<i32> {
    let v: f64 = text.trim().parse().ok()?;
    if !v.is_finite() {
        return None;
    }
    let u = (v * UNITS_PER_MM).round();
    if u < i32::MIN as f64 || u > i32::MAX as f64 {
        return None;
    }
    Some(u as i32)
}

/// Formats a plain decimal number as C's `%g` would with the given significant
/// digits (used for ratios and angles that the engine prints with `%g`).
pub fn format_g(value: f64, precision: usize) -> String {
    if value == 0.0 {
        return if value.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    if !value.is_finite() {
        return if value.is_nan() {
            "nan".into()
        } else if value > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    let p = precision.max(1);
    let e = format!("{:.*e}", p - 1, value);
    let (mant, exp) = e.split_once('e').unwrap_or((&e, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    if exp < -4 || exp >= p as i32 {
        let mant = trim_fraction(mant);
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{mant}e{sign}{:02}", exp.abs())
    } else {
        let decimals = (p as i32 - 1 - exp).max(0) as usize;
        trim_fraction(&format!("{:.*}", decimals, value)).to_string()
    }
}

fn trim_fraction(s: &str) -> &str {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_exact_millimetres() {
        assert_eq!(units_to_mm_text(0), "0");
        assert_eq!(units_to_mm_text(406_400), "1.27");
        assert_eq!(units_to_mm_text(-1_259_840), "-3.937");
        assert_eq!(units_to_mm_text(32), "0.0001");
        assert_eq!(units_to_mm_text(1), "0.000003125");
        assert_eq!(units_to_mm_text(320_000 * 100), "100");
        assert_eq!(units_to_mm_text(16_000), "0.05");
        assert_eq!(units_to_mm_text(33), "0.000103125");
    }

    #[test]
    fn reads_to_the_nearest_unit() {
        assert_eq!(mm_text_to_units("1.27"), Some(406_400));
        assert_eq!(mm_text_to_units("0.0000031"), Some(1));
        assert_eq!(mm_text_to_units("x"), None);
        for u in [-7_777_777, -1, 0, 1, 31, 32, 406_400, 99_999_999] {
            assert_eq!(mm_text_to_units(&units_to_mm_text(u)), Some(u));
        }
    }

    #[test]
    fn g_format() {
        assert_eq!(format_g(0.5, 6), "0.5");
        assert_eq!(format_g(100.0, 6), "100");
        assert_eq!(format_g(1e-5, 6), "1e-05");
        assert_eq!(format_g(1234567.0, 6), "1.23457e+06");
    }
}

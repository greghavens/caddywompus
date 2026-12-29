//! Real numbers as a DXF writer prints them: a value with no fraction (that fits a 32-bit
//! integer) as its digits, with `.0` when the precision is positive; any other value by a
//! fixed-point digit generator working on a power-of-ten scaling of the value, which
//! prints the integer digits and up to sixteen significant digits (a value under one:
//! `precision` decimal places), then drops trailing zeros (one digit is kept after the
//! point). A text of 24 characters or more is printed in exponent form instead.
//!
//! The digit generator's tables (the powers of ten `10^(2^k)`, their reciprocals, and the
//! rounding increments) are computed by the same floating-point steps as the writer
//! computes them, so the digits come out identical.

use std::sync::OnceLock;

struct Tables {
    /// `10^(2^k)` for k = 0..9.
    pow: [f64; 9],
    /// The smallest double with `inv[k] * pow[k] >= 1` found by the writer's search.
    inv: [f64; 9],
    /// How many powers there are (9) and where the search starts (a third of them).
    count: usize,
    start: usize,
    /// The rounding increment for each digit position.
    round: Vec<f64>,
}

#[allow(clippy::float_cmp)]
fn tables() -> &'static Tables {
    static T: OnceLock<Tables> = OnceLock::new();
    T.get_or_init(|| {
        let mut pow = [0.0; 9];
        let mut inv = [0.0; 9];
        let mut n = 0usize;
        let mut d1 = 1.0f64;
        let mut d8 = 10.0f64;
        loop {
            if n != 0 {
                d8 *= d8;
            }
            if d8 <= 0.0 {
                break;
            }
            let mut d7 = 1.0 / d8;
            if d7 == 0.0 {
                break;
            }
            pow[n] = d8;
            while d7 * d8 < 1.0 {
                let mut d6 = d1;
                loop {
                    d1 = d6;
                    d6 = d1 * 0.5;
                    if d6 == 0.0 || d6 + d7 == d7 {
                        break;
                    }
                }
                d7 += d1;
            }
            inv[n] = d7;
            n += 1;
            if n >= 9 {
                break;
            }
        }
        let start = (n + 1) / 3;
        // the smallest steps that still change 10
        let mut d1 = 1.0f64;
        let mut d8;
        loop {
            d8 = d1 * 0.5;
            let d7 = d1 + 10.0;
            d1 = d8;
            if d7 == 10.0 {
                break;
            }
        }
        d1 = d8 + d8;
        let mut d7;
        loop {
            d7 = d1 * 0.5;
            let d6 = d1 + 10.0;
            d1 = d7;
            if d6 == 10.0 {
                break;
            }
        }
        d8 *= 3.0;
        let mut d1 = 5.0f64;
        let mut round = Vec::new();
        loop {
            let mut i = 0i32;
            let mut d6;
            loop {
                i += 1;
                d6 = f64::from(i) * d7 + d1;
                if d6 != d1 {
                    break;
                }
            }
            let mut d9 = (d6 - d1) * 10.0 + d1;
            let last = d9 + 1.0;
            if d8 < d1 {
                d9 = d8 + d1;
            }
            round.push(d9);
            if last == 1.0 {
                break;
            }
            d7 /= 10.0;
            d1 /= 10.0;
            if round.len() > 16 {
                break;
            }
        }
        Tables {
            pow,
            inv,
            count: n,
            start,
            round,
        }
    })
}

/// Scales a positive value into `[1, 10)` by the power-of-ten tables: its decimal exponent.
fn scale(v: &mut f64, t: &Tables) -> i32 {
    let mut x = *v;
    if x == 0.0 {
        return 0;
    }
    let mut e = 0i32;
    if x >= t.pow[0] {
        let mut k = if t.pow[t.start] <= x {
            t.count
        } else {
            t.start
        };
        while k != 0 {
            k -= 1;
            e *= 2;
            if t.pow[k] <= x {
                x *= t.inv[k];
                e += 1;
            }
        }
    } else if x < 1.0 {
        let mut k = if x <= t.inv[t.start] {
            t.count
        } else {
            t.start
        };
        while k != 0 {
            let i = k - 1;
            e *= 2;
            if x <= t.inv[i] {
                x *= t.pow[i];
                e += 1;
            }
            k -= 1;
        }
        if x < 1.0 {
            x *= t.pow[0];
            e += 1;
        }
        e = -e;
    }
    if x <= 0.0 || x > 10.0 {
        x = 0.0;
    }
    *v = x;
    e
}

/// Rounds the scaled value at the precision's last digit: whether it carried into a new
/// leading digit.
fn round(v: &mut f64, precision: i32, e: i32, t: &Tables) -> bool {
    let x = *v;
    let i = precision + e + 1;
    let mut y = x;
    if i >= 0 {
        let add = if (i as usize) < t.round.len() {
            Some(t.round[i as usize])
        } else if e >= 1 {
            Some(t.round[t.round.len() - 1] * 0.5)
        } else {
            None
        };
        if let Some(r) = add {
            y = x + r;
        }
    }
    let carry = y >= 10.0;
    *v = if carry { y / 10.0 } else { y };
    carry
}

/// The digits of a scaled value with `int_digits` digits before the point, written into a
/// buffer of `room` characters as the reference writer does: every loop stops two characters
/// short of the buffer's end, so a count that never reaches zero fills the buffer.
fn digits(out: &mut String, mut v: f64, mut int_digits: i32, precision: i32, room: usize) {
    let digit = |v: f64| char::from(b'0' + (v as i32) as u8);
    let limit = room.saturating_sub(2);
    let mut n = 0usize;
    let over = precision - 16 + int_digits;
    let mut frac = if over < 1 {
        precision
    } else {
        precision - over
    };
    if int_digits < 1 {
        out.push_str("0.");
        n += 2;
        let shown = frac + int_digits;
        if shown < 0 {
            int_digits = -frac;
        }
        frac = shown.max(0);
        while int_digits < 0 {
            int_digits += 1;
            if n >= limit {
                break;
            }
            out.push('0');
            n += 1;
        }
    } else {
        loop {
            out.push(digit(v));
            n += 1;
            v = (v - f64::from(v as i32)) * 10.0;
            int_digits -= 1;
            if int_digits == 0 || n >= limit {
                break;
            }
        }
        if frac == 0 {
            if out.ends_with('.') {
                out.pop();
            }
            return;
        }
        if n < limit {
            out.push('.');
            n += 1;
        }
        frac -= 1;
        if n >= limit {
            if out.ends_with('.') {
                out.pop();
            }
            return;
        }
        out.push(digit(v));
        n += 1;
        v = (v - f64::from(v as i32)) * 10.0;
    }
    while frac != 0 {
        frac -= 1;
        if n >= limit {
            break;
        }
        out.push(digit(v));
        n += 1;
        v = (v - f64::from(v as i32)) * 10.0;
    }
    if out.ends_with('.') {
        out.pop();
    }
}

/// The size of the reference writer's text buffer, in characters.
const BUFFER: usize = 0x400;

/// The fixed-point text of a value at a precision.
fn fixed(value: f64, precision: i32) -> String {
    let t = tables();
    let mut out = String::new();
    let mut v = value;
    let mut room = BUFFER;
    if v < 0.0 {
        v = -v;
        out.push('-');
        room -= 1;
    }
    let e = scale(&mut v, t);
    let carry = round(&mut v, precision, e, t);
    digits(&mut out, v, e + 1 + i32::from(carry), precision, room);
    out
}

/// The exponent form the writer falls back on, as its own `%.*e` prints it: the value scaled
/// to one digit before the point, rounded at the precision, at most 15 decimals, then `E`, the
/// exponent's sign and its last two digits, with `99` for an exponent of three digits.
fn exponent(value: f64, precision: i32) -> String {
    let t = tables();
    let precision = precision.min(17);
    let mut out = String::new();
    let mut v = value;
    if v < 0.0 {
        v = -v;
        out.push('-');
    }
    let mut e = scale(&mut v, t);
    if round(&mut v, precision, 0, t) {
        e += 1;
    }
    let digit = |v: f64| char::from(b'0' + (v as i32) as u8);
    out.push(digit(v));
    v = (v - f64::from(v as i32)) * 10.0;
    let frac = precision.min(15);
    if frac > 0 {
        out.push('.');
        for _ in 0..frac {
            out.push(digit(v));
            v = (v - f64::from(v as i32)) * 10.0;
        }
    }
    out.push('E');
    out.push(if e < 0 { '-' } else { '+' });
    let e = e.unsigned_abs();
    if e >= 100 {
        out.push_str("99");
    } else {
        out.push_str(&format!("{e:02}"));
    }
    out
}

/// The writer's fixed-point text with its trailing zeros kept, as the header's date and
/// time variables are printed: up to sixteen significant digits, or `precision` decimal
/// places for a value under one.
#[must_use]
pub fn format_fixed(value: f64, precision: i32) -> String {
    fixed(value, precision)
}

/// A real number as the DXF writer prints it at a precision (decimal places).
#[must_use]
#[allow(clippy::float_cmp)]
pub fn format(value: f64, precision: i32) -> String {
    if value <= 2_147_483_647.0 && value > -2_147_483_648.0 && f64::from(value as i32) == value {
        let mut s = (value as i32).to_string();
        if precision > 0 {
            s.push_str(".0");
        }
        return s;
    }
    let mut s = fixed(value, precision);
    if s.len() < 24 {
        // a negative value that prints as zero loses its sign
        if let Some(rest) = s.strip_prefix("-0") {
            let rest = rest.strip_prefix('.').unwrap_or(rest);
            if rest.chars().all(|c| c == '0') {
                s.remove(0);
            }
        }
    } else {
        s = exponent(value, precision);
    }
    if !s.contains('E') && s.contains('.') {
        while s.ends_with('0') && !s.ends_with(".0") {
            s.pop();
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::format;

    #[test]
    fn whole_values_print_as_integers_with_a_point_when_the_precision_is_positive() {
        assert_eq!(format(1.0, 6), "1.0");
        assert_eq!(format(-3.0, 16), "-3.0");
        assert_eq!(format(0.0, 6), "0.0");
        assert_eq!(format(-0.0, 6), "0.0");
        assert_eq!(format(7.0, 0), "7");
    }

    #[test]
    fn fractions_print_in_fixed_point() {
        assert_eq!(format(0.5, 6), "0.5");
        assert_eq!(format(0.1234567, 6), "0.123457");
        assert_eq!(format(10.0 / 25.4, 6), "0.393701");
        assert_eq!(format(-1e-9, 6), "0.0");
        assert_eq!(format(1e-9, 16), "0.000000001");
        assert_eq!(format(1e-10, 16), "0.0000000001");
        assert_eq!(format(4e-7, 16), "0.0000004");
        assert_eq!(format(0.2, 16), "0.2");
        assert_eq!(format(2.5, 16), "2.5");
    }

    /// Texts the reference's own formatter produced for these values (its fixed form, and
    /// its exponent form after the writer's exponent rewrite), recorded by calling it.
    #[test]
    fn matches_the_reference_formatter_on_recorded_values() {
        let fixed: &[(u64, i32, &str)] = &[
            (0xc0c6_8d99_5810_624e, 6, "-11547.198000"),
            (0x42a0_8843_88d2_9836, 6, "9088717318476.104"),
            (0x3da1_5637_0514_0ef4, 16, "0.0000000000078839"),
            (0x4152_719b_76db_6db7, 16, "4834925.857142857"),
            (0x3d9a_5f00_5f6f_914b, 6, "0.000000"),
            (0x3ee4_25ed_b3ae_1e51, 6, "0.000010"),
            (0x3fde_5d40_87d3_6014, 6, "0.474442"),
            (0x3c30_61d9_a8fe_b55a, 16, "0.0000000000000000"),
            (0xc0d1_e0ad_e353_f7cf, 16, "-18306.71700000000"),
            (0x4303_4333_ab43_7932, 16, "677739219152678.2"),
            (0x3f74_37df_fdac_5c14, 16, "0.0049360990185710"),
            (0x3ea9_52ac_5e39_0e9f, 16, "0.0000007546825000"),
            (0x4141_22a8_36db_6db7, 6, "2245968.428571"),
            (0xc0e6_c020_3126_e979, 16, "-46593.00599999999"),
        ];
        for &(bits, p, want) in fixed {
            assert_eq!(
                super::fixed(f64::from_bits(bits), p),
                want,
                "{bits:x} at {p}"
            );
        }
        let exponent: &[(u64, i32, &str)] = &[
            (0x4405_ce87_2155_af1b, 6, "5.028294E+19"),
            (0x44e0_ac6b_0cac_eef0, 16, "6.299073394959710E+23"),
            (0x4457_2a69_93c6_e9a5, 16, "1.709325000000000E+21"),
            (0x439d_c129_d66e_3a35, 6, "5.360102E+17"),
            (0x44a1_fa65_9be0_0259, 16, "4.244961895956563E+22"),
            (0x4341_c379_37e0_8000, 16, "1.000000000000000E+16"),
        ];
        for &(bits, p, want) in exponent {
            assert_eq!(
                super::exponent(f64::from_bits(bits), p),
                want,
                "{bits:x} at {p}"
            );
        }
    }

    /// A value whose fixed text never reaches its last decimal fills the writer's buffer and
    /// falls back on the exponent form, with a three-digit exponent written as `99`.
    #[test]
    fn huge_values_print_in_exponent_form() {
        assert_eq!(format(1e300, 6), "1.000000E+99");
        // recorded: the reference prints -9.999999999999994E+299 here
        assert_eq!(format(-1e300, 16), "-9.999999999999994E+99");
        assert_eq!(format(4e-7, 16), "0.0000004");
    }
}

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

/// A double made a whole number by truncation as the engine does it: NaN and values
/// beyond the 32-bit range give the integer minimum.
fn truncate(v: f64) -> i32 {
    if v.is_nan() || v <= f64::from(i32::MIN) - 1.0 || v >= f64::from(i32::MAX) + 1.0 {
        i32::MIN
    } else {
        v.trunc() as i32
    }
}

/// Rounds to a whole number, halves away from zero.
fn round_half_away(v: f64) -> i32 {
    if v >= 0.0 {
        truncate((v + 0.5).floor())
    } else {
        truncate((v - 0.5).ceil())
    }
}

/// Reads a plain number: surrounding white space is ignored.
fn read_double(text: &str) -> Option<f64> {
    text.trim().parse().ok()
}

/// Reads a number as the reader reads sizes and angles: first with a point for the
/// decimals and no grouping, then, failing that, with a comma for the decimals (and
/// still no grouping). Surrounding white space is ignored.
pub fn read_local_double(text: &str) -> Option<f64> {
    read_double(text).or_else(|| {
        if text.contains('.') {
            None
        } else {
            read_double(&text.replacen(',', ".", 1))
        }
    })
}

/// A size or width in millimetres read as the reader reads it ([`read_local_double`]),
/// in whole units; `None` when it is not a number or does not fit.
pub fn local_mm_text_to_units(text: &str) -> Option<i32> {
    let v = read_local_double(text)?;
    if !v.is_finite() {
        return None;
    }
    let u = (v * UNITS_PER_MM).round();
    (f64::from(i32::MIN)..=f64::from(i32::MAX))
        .contains(&u)
        .then_some(u as i32)
}

/// Whether an arc from `a` to `b` turning `micro` millionths of a degree keeps its
/// curve when read: its radius, in whole units, has to fit a 32-bit number;
/// otherwise the wire is taken as straight.
pub fn arc_radius_fits(a: (i32, i32), b: (i32, i32), micro: i32) -> bool {
    let (dx, dy) = (
        f64::from(b.0) - f64::from(a.0),
        f64::from(b.1) - f64::from(a.1),
    );
    let half = (dx * dx + dy * dy).sqrt() * 0.5;
    let r = half
        / (f64::from(micro) * 1.745_329_251_994_329_5e-8 * 0.5)
            .abs()
            .sin();
    r.is_finite() && (r + 0.5).floor() <= f64::from(i32::MAX)
}

/// Reads a whole number in base ten: surrounding white space is ignored.
pub fn read_int(text: &str) -> Option<i32> {
    text.trim().parse().ok()
}

/// Reads a rotation (`[S][M]R<degrees>`, letters in either case) the way the reader
/// takes it and gives the text it is written as: the angle is kept in 4096 steps a
/// turn, negative angles are turned up by whole turns, and it is written to a tenth
/// of a degree with every `.0` left out. `None` when the reader does not take it.
pub fn read_rotation(text: &str) -> Option<String> {
    let chars: Vec<char> = text.chars().collect();
    if chars.len() < 2 {
        return None;
    }
    let (mut mirror, mut spin) = (false, false);
    let mut i = 0;
    loop {
        match chars[i] {
            'M' | 'm' => mirror = true,
            'S' | 's' => spin = true,
            'R' | 'r' => {
                // The number is read from the text with its white space runs made single.
                // A trailing `deg`, in any case, is left out once.
                let mut simple = text.split_whitespace().collect::<Vec<_>>().join(" ");
                if simple.len() >= 3
                    && simple.is_char_boundary(simple.len() - 3)
                    && simple[simple.len() - 3..].eq_ignore_ascii_case("deg")
                {
                    simple.truncate(simple.len() - 3);
                }
                let rest: String = simple.chars().skip(i + 1).collect();
                let mut d = read_local_double(&rest)?;
                if d.is_infinite() && d < 0.0 {
                    d = 0.0;
                }
                let turns = if d < 0.0 { (-d / 360.0).ceil() } else { 0.0 };
                if turns > 1e6 {
                    d += turns * 360.0;
                }
                while d < 0.0 {
                    d += 360.0;
                }
                let steps = truncate(d * 4096.0 / 360.0 + 0.5) & 0xfff;
                let tenths = f64::from(truncate(
                    f64::from(steps) * 0.000244140625 * 360.0 * 10.0 + 0.5,
                )) * 0.1;
                let mut out = String::new();
                if spin {
                    out.push('S');
                }
                if mirror {
                    out.push('M');
                }
                out.push('R');
                out += &format!("{tenths:.1}");
                return Some(out.replace(".0", ""));
            }
            _ => return None,
        }
        let more = i + 3 <= chars.len();
        i += 1;
        if !more {
            return None;
        }
    }
}

/// Reads an arc's curve the way the reader takes it: whole turns are taken off
/// (towards zero) and the angle is kept in millionths of a degree. `None` when the
/// text is not a number.
pub fn read_curve(text: &str) -> Option<i32> {
    let c = read_double(text)?;
    let whole = truncate(c).wrapping_div(360).wrapping_mul(360);
    Some(round_half_away((c - f64::from(whole)) * 1_000_000.0))
}

/// The text a curve kept in millionths of a degree is written as: six decimals with
/// the trailing zeros left out. `None` for no curve, which is not written.
pub fn curve_text(micro: i32) -> Option<String> {
    let v = f64::from(micro) * 1e-6;
    (v != 0.0).then(|| trim_fraction(&format!("{v:.6}")).to_string())
}

/// Reads a layer span `<from>-<to>` as the reader scans it and gives the text it is
/// written as: the lower layer first, both from 1 to 64. `None` when it is not taken.
pub fn read_extent(text: &str) -> Option<String> {
    fn int(s: &str) -> Option<(i32, &str)> {
        let s = s.trim_start();
        let sign = usize::from(s.starts_with(['+', '-']));
        let digits = s[sign..]
            .find(|c: char| !c.is_ascii_digit())
            .unwrap_or(s.len() - sign);
        if digits == 0 {
            return None;
        }
        Some((s[..sign + digits].parse().ok()?, &s[sign + digits..]))
    }
    let (a, rest) = int(text)?;
    let (b, _) = int(rest.strip_prefix('-')?)?;
    let (lo, hi) = (a.min(b), a.max(b));
    ((1..=64).contains(&lo) && hi <= 64).then(|| format!("{lo}-{hi}"))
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

#[cfg(test)]
mod reading {
    use super::*;

    #[test]
    fn rotations_are_kept_in_steps_and_written_to_a_tenth() {
        let r = |t: &str| read_rotation(t);
        assert_eq!(r("R90.0").as_deref(), Some("R90"));
        assert_eq!(r("R090").as_deref(), Some("R90"));
        assert_eq!(r("r90").as_deref(), Some("R90"));
        assert_eq!(r("R-90").as_deref(), Some("R270"));
        assert_eq!(r("R450").as_deref(), Some("R90"));
        assert_eq!(r("R12.50").as_deref(), Some("R12.5"));
        assert_eq!(r("R0.05").as_deref(), Some("R0.1"));
        assert_eq!(r("R359.99").as_deref(), Some("R0"));
        assert_eq!(r("R1e1").as_deref(), Some("R10"));
        assert_eq!(r("MR180.0").as_deref(), Some("MR180"));
        assert_eq!(r("SMR270").as_deref(), Some("SMR270"));
        assert_eq!(r("MSR0").as_deref(), Some("SMR0"));
        assert_eq!(r("R100").as_deref(), Some("R100"));
        // a trailing `deg`, in any case, is left out once
        assert_eq!(r("R90deg").as_deref(), Some("R90"));
        assert_eq!(r("MR45.5DEG").as_deref(), Some("MR45.5"));
        assert_eq!(r("R-90Deg").as_deref(), Some("R270"));
        assert_eq!(r("R90degdeg"), None);
        assert_eq!(r("Rdeg"), None);
        for bad in ["90", "R", "", "MR", " R90", "XR90", "Rx"] {
            assert_eq!(r(bad), None, "{bad}");
        }
    }

    #[test]
    fn curves_lose_whole_turns_towards_zero() {
        let c = |t: &str| read_curve(t).and_then(curve_text);
        assert_eq!(c("90.0").as_deref(), Some("90"));
        assert_eq!(c("-45.50000").as_deref(), Some("-45.5"));
        assert_eq!(c("1e1").as_deref(), Some("10"));
        assert_eq!(c("400").as_deref(), Some("40"));
        assert_eq!(c("-360"), None);
        assert_eq!(c("0.0000001"), None);
        assert_eq!(c("12.3456789").as_deref(), Some("12.345679"));
        assert_eq!(read_curve("x"), None);
    }

    #[test]
    fn whole_numbers_and_spans() {
        assert_eq!(read_int(" 08 "), Some(8));
        assert_eq!(read_int("+5"), Some(5));
        assert_eq!(read_int("8.5"), None);
        assert_eq!(read_extent("01-16").as_deref(), Some("1-16"));
        assert_eq!(read_extent(" 1-+16x").as_deref(), Some("1-16"));
        assert_eq!(read_extent("1 -16"), None);
        assert_eq!(read_extent("-"), None);
        assert_eq!(read_extent("16-1").as_deref(), Some("1-16"));
        assert_eq!(read_extent("1-64").as_deref(), Some("1-64"));
        assert_eq!(read_extent("0-17"), None);
        assert_eq!(read_extent("1-65"), None);
    }

    #[test]
    fn sizes_and_angles_also_read_a_comma_for_the_decimals() {
        assert_eq!(local_mm_text_to_units("1,27"), Some(406_400));
        assert_eq!(local_mm_text_to_units("1.27"), Some(406_400));
        assert_eq!(local_mm_text_to_units("1.000,5"), None);
        assert_eq!(read_rotation("R12,5").as_deref(), Some("R12.5"));
        assert_eq!(read_rotation("R1,000").as_deref(), Some("R1"));
    }

    #[test]
    fn an_arc_wider_than_the_coordinates_reach_is_straight() {
        let ten = ((0, 0), (3_200_000, 0));
        assert!(arc_radius_fits(ten.0, ten.1, 85_500));
        assert!(!arc_radius_fits(ten.0, ten.1, 85_000));
        assert!(!arc_radius_fits(ten.0, ten.1, 360_000_000));
        assert!(arc_radius_fits(ten.0, ten.1, -85_500));
    }
}

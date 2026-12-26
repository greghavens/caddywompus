//! Decimal numbers read as the C runtime's `strtod` reads them, for the values of literal
//! text blocks in body files.

/// The longest prefix of `s` that C `strtod` converts, given that `s` holds only
/// `0-9 + - e E .`: the value and the bytes used, or `None` when nothing converts.
pub fn strtod_prefix(s: &[u8]) -> Option<(f64, usize)> {
    let mut i = 0;
    let negative = match s.first() {
        Some(b'-') => {
            i += 1;
            true
        }
        Some(b'+') => {
            i += 1;
            false
        }
        _ => false,
    };
    let int_start = i;
    while s.get(i).is_some_and(u8::is_ascii_digit) {
        i += 1;
    }
    let int_digits = &s[int_start..i];
    let mut frac_digits: &[u8] = &[];
    if s.get(i) == Some(&b'.') {
        let f = i + 1;
        let mut j = f;
        while s.get(j).is_some_and(u8::is_ascii_digit) {
            j += 1;
        }
        if !int_digits.is_empty() || j > f {
            frac_digits = &s[f..j];
            i = j;
        }
    }
    if int_digits.is_empty() && frac_digits.is_empty() {
        return None;
    }
    let mut exp = String::new();
    if let Some(b'e' | b'E') = s.get(i) {
        let mut j = i + 1;
        let mut sign = "";
        if let Some(c @ (b'+' | b'-')) = s.get(j) {
            sign = if *c == b'-' { "-" } else { "" };
            j += 1;
        }
        let d = j;
        while s.get(j).is_some_and(u8::is_ascii_digit) {
            j += 1;
        }
        if j > d {
            exp = format!("e{sign}{}", String::from_utf8_lossy(&s[d..j]));
            i = j;
        }
    }
    let text = format!(
        "{}{}.{}{exp}",
        if negative { "-" } else { "" },
        if int_digits.is_empty() {
            "0".into()
        } else {
            String::from_utf8_lossy(int_digits)
        },
        if frac_digits.is_empty() {
            "0".into()
        } else {
            String::from_utf8_lossy(frac_digits)
        },
    );
    text.parse::<f64>().ok().map(|v| (v, i))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strtod_prefixes() {
        assert_eq!(strtod_prefix(b"12"), Some((12.0, 2)));
        assert_eq!(strtod_prefix(b"1."), Some((1.0, 2)));
        assert_eq!(strtod_prefix(b"1.e5"), Some((1e5, 4)));
        assert_eq!(strtod_prefix(b"1e"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"1e+"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"-.5"), Some((-0.5, 3)));
        assert_eq!(strtod_prefix(b"01"), Some((1.0, 2)));
        assert_eq!(strtod_prefix(b"1-2"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"-"), None);
        assert_eq!(strtod_prefix(b"."), None);
    }
}

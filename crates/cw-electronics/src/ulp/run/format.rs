//! C-style field widths and precision over byte strings.
use super::Value;
type Result<T> = std::result::Result<T, &'static str>;
fn number(fmt: &[u8], i: &mut usize, args: &mut std::slice::Iter<Value>) -> Result<Option<i32>> {
    if fmt.get(*i) == Some(&b'*') {
        *i += 1;
        return Ok(Some(args.next().ok_or("missing width")?.int()));
    }
    let start = *i;
    let mut n = 0;
    while let Some(b'0'..=b'9') = fmt.get(*i) {
        n = n * 10 + i32::from(fmt[*i] - b'0');
        if n > 65536 {
            return Err("field too wide");
        }
        *i += 1
    }
    Ok((*i != start).then_some(n))
}
fn floating(r: f64, c: u8, p: usize, alt: bool) -> String {
    let mut s = if !r.is_finite() {
        r.to_string()
    } else {
        let g = matches!(c, b'g' | b'G');
        let prec = if g { p.max(1) - 1 } else { p };
        let sci = format!("{r:.prec$e}");
        let (base, exp) = sci.split_once('e').unwrap();
        let exp = exp.parse::<i32>().unwrap();
        let exponential = matches!(c, b'e' | b'E') || g && (exp < -4 || exp > prec as i32);
        let mut digits = if exponential {
            base.to_string()
        } else {
            let places = if g {
                (prec as i32 - exp).max(0) as usize
            } else {
                prec
            };
            format!("{r:.places$}")
        };
        if g && !alt && digits.contains('.') {
            digits = digits
                .trim_end_matches('0')
                .trim_end_matches('.')
                .to_string()
        }
        if alt && !digits.contains('.') {
            digits.push('.')
        }
        if exponential {
            digits.push_str(&format!("e{exp:+03}"))
        }
        digits
    };
    if c.is_ascii_uppercase() {
        s.make_ascii_uppercase()
    } else {
        s.make_ascii_lowercase()
    }
    s
}
pub(super) fn render(fmt: &[u8], values: &[Value]) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    let mut i = 0;
    let mut args = values.iter();
    while i < fmt.len() {
        let c = fmt[i];
        i += 1;
        if c != b'%' {
            out.push(c);
            continue;
        }
        if fmt.get(i) == Some(&b'%') {
            i += 1;
            out.push(b'%');
            continue;
        }
        let start = i;
        while fmt.get(i).is_some_and(|b| b"-+ 0#".contains(b)) {
            i += 1
        }
        let flags = &fmt[start..i];
        let width = number(fmt, &mut i, &mut args)?.unwrap_or(0);
        let left = width < 0 || flags.contains(&b'-');
        let width = width.unsigned_abs() as usize;
        let prec = if fmt.get(i) == Some(&b'.') {
            i += 1;
            let n = number(fmt, &mut i, &mut args)?.unwrap_or(0);
            (n >= 0).then_some(n as usize)
        } else {
            None
        };
        if width > 65536 || prec.is_some_and(|n| n > 65536) {
            return Err("field too wide");
        }
        while matches!(fmt.get(i), Some(b'l' | b'h')) {
            i += 1
        }
        let c = *fmt.get(i).ok_or("incomplete format")?;
        i += 1;
        let v = args.next().ok_or("missing format argument")?;
        let n = v.int();
        let u = n as u32;
        let alt = flags.contains(&b'#');
        let integer = b"diuoxX".contains(&c);
        let float = b"fFeEgG".contains(&c);
        let mut sign = "";
        if float || b"di".contains(&c) {
            sign = if if float {
                v.real().is_sign_negative()
            } else {
                n < 0
            } {
                "-"
            } else if flags.contains(&b'+') {
                "+"
            } else if flags.contains(&b' ') {
                " "
            } else {
                ""
            };
        } else if alt && u != 0 {
            sign = match c {
                b'x' => "0x",
                b'X' => "0X",
                _ => "",
            }
        }
        let mut data = match c {
            b's' => {
                let s = v.bytes();
                s[..prec.unwrap_or(s.len()).min(s.len())].to_vec()
            }
            b'c' => vec![n as u8],
            b'i' | b'd' => n.unsigned_abs().to_string().into_bytes(),
            b'u' => u.to_string().into_bytes(),
            b'x' => format!("{u:x}").into_bytes(),
            b'X' => format!("{u:X}").into_bytes(),
            b'o' => format!("{u:o}").into_bytes(),
            _ if float => floating(v.real().abs(), c, prec.unwrap_or(6), alt).into_bytes(),
            _ => return Err("unknown format"),
        };
        if integer && prec == Some(0) && u == 0 {
            data.clear()
        }
        let mut zeros = if integer {
            prec.unwrap_or(0).saturating_sub(data.len())
        } else {
            0
        };
        if alt && c == b'o' && data.first() != Some(&b'0') {
            zeros = zeros.max(1)
        }
        let mut spaces = width.saturating_sub(sign.len() + zeros + data.len());
        if !left && flags.contains(&b'0') && (float || integer && prec.is_none()) {
            zeros += spaces;
            spaces = 0
        }
        if out.len() + data.len() + zeros + spaces > 16_777_216 {
            return Err("formatted string too long");
        }
        if !left {
            out.extend(std::iter::repeat_n(b' ', spaces))
        }
        out.extend(sign.as_bytes());
        out.extend(std::iter::repeat_n(b'0', zeros));
        out.extend(data);
        if left {
            out.extend(std::iter::repeat_n(b' ', spaces))
        }
    }
    Ok(out)
}

//! Parameter formats.
//!
//! A command's format string is checked against its parameters before it runs:
//!
//! - an empty format checks nothing;
//! - a format that parses as a JSON object checks nothing here (structured formats are
//!   checked by the command);
//! - otherwise the format is split at every `%` (empty pieces dropped) and each piece is the
//!   type name of one parameter, in order. Fewer parameters than type names fail; more are
//!   allowed. Each declared parameter must convert to its type.
//!
//! The type names, taken verbatim (so `%s %d` declares `s ` and `d`, and `s ` is not a
//! known type):
//!
//! | Name | Accepts |
//! |---|---|
//! | `s` | any text |
//! | `c` | exactly one character |
//! | `d` | a 32-bit signed integer: an optional sign and decimal digits, nothing else |
//! | `f` | a floating-point number (`inf`, `infinity` and `nan` in any case, signed or not; `nan(…)`) |
//! | `p2` | a 2D point |
//! | `p3`, `v`, `v3` | a 3D point or vector |
//! | `m` | a 4×4 matrix |
//! | `r` | a rectangle |
//! | `uuid` | a UUID |
//!
//! Points, vectors, matrices and rectangles are written as a group `(a,b,…)` (spaces,
//! tabs and line feeds ignored, empty pieces dropped): two numbers for `p2`, three for
//! `p3`/`v`/`v3`, sixteen for `m` and four (minimum x, minimum y, maximum x, maximum y) for
//! `r`.

/// Checks `parameters` against `format`; the error is the failure message.
pub fn validate(format: &str, parameters: &[&str]) -> Result<(), String> {
    if format.is_empty() {
        return Ok(());
    }
    if serde_json::from_str::<serde_json::Value>(format).is_ok_and(|v| v.is_object()) {
        return Ok(());
    }
    let types: Vec<&str> = format
        .split('%')
        .filter(|piece| !piece.is_empty())
        .collect();
    if parameters.len() < types.len() {
        return Err(format!(
            "The command needs {} parameter(s) ({format}); {} given.",
            types.len(),
            parameters.len()
        ));
    }
    for (value, type_name) in parameters.iter().zip(&types) {
        match converts(type_name, value) {
            Some(true) => {}
            Some(false) => {
                return Err(format!(
                    "The parameter {value} is not of type %{type_name}."
                ));
            }
            None => return Err(format!("The format type %{type_name} is not known.")),
        }
    }
    Ok(())
}

/// Whether `value` converts to type `type_name`; `None` for an unknown type.
#[must_use]
pub fn converts(type_name: &str, value: &str) -> Option<bool> {
    Some(match type_name {
        "s" => true,
        "c" => value.chars().count() == 1,
        "d" => value.parse::<i32>().is_ok(),
        "f" => parse_double(value).is_some(),
        "p2" => numbers(value).is_some_and(|n| n.len() == 2),
        "p3" | "v" | "v3" => numbers(value).is_some_and(|n| n.len() == 3),
        "m" => numbers(value).is_some_and(|n| n.len() == 16),
        "r" => numbers(value).is_some_and(|n| n.len() == 4),
        "uuid" => is_uuid(value),
        _ => return None,
    })
}

/// Parses a floating-point number: decimal or exponent notation with an optional sign,
/// `inf`, `infinity` and `nan` in any case, and `nan(…)`.
#[must_use]
pub fn parse_double(value: &str) -> Option<f64> {
    let unsigned = value
        .strip_prefix(['+', '-'])
        .unwrap_or(value)
        .to_ascii_lowercase();
    if unsigned.starts_with("nan(") && unsigned.ends_with(')') {
        return Some(f64::NAN);
    }
    if value.ends_with(['+', '-', 'e', 'E']) {
        return None;
    }
    value.parse::<f64>().ok()
}

/// Reads a group `(a,b,…)`: spaces, tabs and line feeds are removed first, the text must be
/// longer than two characters and start with `(` and end with `)`; the inside splits at
/// `,` with empty pieces dropped, and every piece must be a number.
fn numbers(value: &str) -> Option<Vec<f64>> {
    let packed: String = value
        .chars()
        .filter(|c| !matches!(c, ' ' | '\t' | '\n'))
        .collect();
    if packed.chars().count() <= 2 {
        return None;
    }
    let inner = packed.strip_prefix('(')?.strip_suffix(')')?;
    inner
        .split(',')
        .filter(|piece| !piece.is_empty())
        .map(parse_double)
        .collect()
}

/// A UUID: 32 hexadecimal digits, optionally inside braces; when the ninth character is a
/// `-`, the digits are grouped 8-4-4-4-12 with dashes.
fn is_uuid(value: &str) -> bool {
    let text = match value.strip_prefix('{') {
        Some(rest) => match rest.strip_suffix('}') {
            Some(inner) => inner,
            None => return false,
        },
        None => value,
    };
    let chars: Vec<char> = text.chars().collect();
    if chars.get(8) == Some(&'-') {
        chars.len() == 36
            && chars.iter().enumerate().all(|(i, c)| {
                if matches!(i, 8 | 13 | 18 | 23) {
                    *c == '-'
                } else {
                    c.is_ascii_hexdigit()
                }
            })
    } else {
        chars.len() == 32 && chars.iter().all(char::is_ascii_hexdigit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_json_formats_check_nothing() {
        assert!(validate("", &[]).is_ok());
        assert!(validate(r#"{"type": "object"}"#, &[]).is_ok());
    }

    #[test]
    fn counts_and_types() {
        assert!(validate("%s%d", &["x"]).is_err());
        assert!(validate("%s%d", &["x", "5", "extra"]).is_ok());
        assert!(validate("%d", &["5x"]).is_err());
        assert!(validate("%d", &["+5"]).is_ok());
        assert!(validate("%d", &["2147483648"]).is_err());
        assert!(validate("%d", &["-2147483648"]).is_ok());
        assert!(validate("%c", &["ab"]).is_err());
        assert!(validate("%q", &["x"]).unwrap_err().contains("not known"));
        // Pieces are type names verbatim.
        assert!(validate("%s %d", &["a", "1"]).is_err());
    }

    #[test]
    fn doubles() {
        for good in [
            "1",
            "-1.5",
            ".5",
            "5.",
            "1e5",
            "INF",
            "-Infinity",
            "nan",
            "nan(1)",
        ] {
            assert!(parse_double(good).is_some(), "{good}");
        }
        for bad in ["", "1e", "1e+", "1-", "x", " 1"] {
            assert!(parse_double(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn geometric_types() {
        assert_eq!(converts("p2", "(1, 2)"), Some(true));
        assert_eq!(converts("p3", "(1,2,,3)"), Some(true));
        assert_eq!(converts("p3", "1,2,3"), Some(false));
        assert_eq!(converts("v", "(1,2)"), Some(false));
        assert_eq!(converts("r", "(0,0,1,1)"), Some(true));
        assert_eq!(converts("p2", "()"), Some(false));
        assert_eq!(
            converts("uuid", "123456781234123412341234567890ab"),
            Some(true)
        );
        assert_eq!(
            converts("uuid", "{12345678-1234-1234-1234-123456789abc}"),
            Some(true)
        );
        assert_eq!(converts("uuid", "1234"), Some(false));
    }
}

//! Additive print settings (`PrintSetting`, `PrintSettingItem`): naming rules and the
//! technology of a setting.

use crate::error::{CamError, CamResult};

/// Parses the leading base-10 integer of a text the way the C++ `stoi` does: leading
/// whitespace is skipped, one optional sign is accepted, then at least one digit; the rest of
/// the text is ignored.
///
/// # Errors
/// Code 1 when there are no digits or the value does not fit an `i32`.
pub fn parse_leading_int(text: &str) -> CamResult<i32> {
    let t = text.trim_start_matches([' ', '\t', '\n', '\r', '\x0b', '\x0c']);
    let (negative, rest) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let digits: &str = &rest[..rest.bytes().take_while(u8::is_ascii_digit).count()];
    if digits.is_empty() {
        return Err(CamError::unexpected(format!(
            "'{text}' does not start with a number"
        )));
    }
    let mut value: i64 = 0;
    for d in digits.bytes() {
        value = value * 10 + i64::from(d - b'0');
        if value > i64::from(i32::MAX) + 1 {
            break;
        }
    }
    let value = if negative { -value } else { value };
    i32::try_from(value).map_err(|_| CamError::unexpected(format!("'{text}' is out of range")))
}

/// The technology named by a feature-list code (`solution_feature_list`): 0 `SLM`, 1 `FFF`,
/// 7 `MJF`, 8 `SLA`, 9 `SLS`, 10 `SLA_EBPA`, 11 `SLS_EBPA`, 12 `BJ`, 13 `EBEAM`; any other
/// code gives `""`.
///
/// # Errors
/// Code 1 when the text does not start with a number in `i32` range.
pub fn technology_from_feature_list(text: &str) -> CamResult<&'static str> {
    Ok(match parse_leading_int(text)? {
        0 => "SLM",
        1 => "FFF",
        7 => "MJF",
        8 => "SLA",
        9 => "SLS",
        10 => "SLA_EBPA",
        11 => "SLS_EBPA",
        12 => "BJ",
        13 => "EBEAM",
        _ => "",
    })
}

/// A body-preset name that `is_unique` accepts.
///
/// A name that is already unique is returned unchanged. Otherwise the name is split into a
/// base and a counter: when it ends in a run of ASCII digits directly preceded by one space,
/// the base is the text before that space and counting starts at the number plus one;
/// otherwise the whole name is the base and counting starts at 1. Candidates are the base, a
/// space and the counter, which is kept as an unsigned 16-bit value (so it wraps from 65535
/// to 0), until one is unique.
///
/// # Errors
/// Code 1 when the numeric suffix does not fit an `i32`, or when every counter value is
/// taken.
pub fn unique_strategy_name(name: &str, is_unique: impl Fn(&str) -> bool) -> CamResult<String> {
    if is_unique(name) {
        return Ok(name.to_string());
    }
    let digits = name.bytes().rev().take_while(u8::is_ascii_digit).count();
    let split = name.len() - digits;
    let (base, mut counter) = if digits > 0 && name[..split].ends_with(' ') {
        let suffix = parse_leading_int(&name[split..])?;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let start = (suffix as u16).wrapping_add(1);
        (&name[..split - 1], start)
    } else {
        (name, 1_u16)
    };
    for _ in 0..=u16::MAX {
        let candidate = format!("{base} {counter}");
        if is_unique(&candidate) {
            return Ok(candidate);
        }
        counter = counter.wrapping_add(1);
    }
    Err(CamError::unexpected(format!(
        "no unique name is left for '{name}'"
    )))
}

/// Characters [`normalize_name`] deletes.
const NAME_DELETED: [char; 19] = [
    '"', '$', '&', '\'', '*', ',', '/', ':', ';', '<', '=', '>', '?', '\\', '{', '|', '}',
    '\u{c2}', '\u{c3}',
];

/// The print-setting name normalisation of the interactive editor: every `" $ & ' * , / : ;
/// < = > ? \ { | }` and every U+00C2 and U+00C3 is deleted, then leading and trailing spaces
/// (U+0020 only) are trimmed. The API stores names verbatim and never applies this.
#[must_use]
pub fn normalize_name(name: &str) -> String {
    let kept: String = name.chars().filter(|c| !NAME_DELETED.contains(c)).collect();
    kept.trim_matches(' ').to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;

    #[test]
    fn leading_int_follows_stoi() {
        assert_eq!(parse_leading_int("9").unwrap(), 9);
        assert_eq!(parse_leading_int("  -12abc").unwrap(), -12);
        assert_eq!(parse_leading_int("+7 ").unwrap(), 7);
        assert_eq!(parse_leading_int("2147483647").unwrap(), i32::MAX);
        assert_eq!(parse_leading_int("-2147483648").unwrap(), i32::MIN);
        for bad in [
            "",
            "x1",
            "- 1",
            "2147483648",
            "-2147483649",
            "99999999999999999999",
        ] {
            assert_eq!(
                parse_leading_int(bad).unwrap_err().code,
                ErrorCode::Unexpected,
                "{bad}"
            );
        }
    }

    #[test]
    fn feature_list_codes_name_technologies() {
        let cases = [
            ("0", "SLM"),
            ("1", "FFF"),
            ("2", ""),
            ("6", ""),
            ("7", "MJF"),
            ("8", "SLA"),
            ("9", "SLS"),
            ("10", "SLA_EBPA"),
            ("11", "SLS_EBPA"),
            ("12", "BJ"),
            ("13", "EBEAM"),
            ("14", ""),
            ("-1", ""),
            ("9;10", "SLS"),
        ];
        for (code, tech) in cases {
            assert_eq!(technology_from_feature_list(code).unwrap(), tech, "{code}");
        }
        assert!(technology_from_feature_list("SLS").is_err());
    }

    #[test]
    fn unique_names_count_up_from_a_space_separated_suffix() {
        let taken = [
            "Name",
            "Name 1",
            "Name 2",
            "Name2",
            "Name 65535",
            "Name 0",
            "Other 3",
        ];
        let free = |n: &str| !taken.contains(&n);
        assert_eq!(unique_strategy_name("Fresh", free).unwrap(), "Fresh");
        assert_eq!(unique_strategy_name("Name", free).unwrap(), "Name 3");
        assert_eq!(unique_strategy_name("Name 1", free).unwrap(), "Name 3");
        assert_eq!(unique_strategy_name("Name2", free).unwrap(), "Name2 1");
        assert_eq!(unique_strategy_name("Other 3", free).unwrap(), "Other 4");
        // The counter is 16-bit: 65535 + 1 wraps to 0, which is taken, so 1, 2, then 3.
        assert_eq!(unique_strategy_name("Name 65535", free).unwrap(), "Name 3");
        let only_wrap = |n: &str| n == "W 0";
        assert_eq!(unique_strategy_name("W 65535", only_wrap).unwrap(), "W 0");
        // "Name 2a" has no numeric suffix.
        let taken2 = ["Name 2a"];
        let free2 = |n: &str| !taken2.contains(&n);
        assert_eq!(unique_strategy_name("Name 2a", free2).unwrap(), "Name 2a 1");
        // Two spaces before the digits: the base keeps one of them.
        let taken3 = ["A  5"];
        let free3 = |n: &str| !taken3.contains(&n);
        assert_eq!(unique_strategy_name("A  5", free3).unwrap(), "A  6");
        assert_eq!(
            unique_strategy_name("N 99999999999", |n| n.is_empty())
                .unwrap_err()
                .code,
            ErrorCode::Unexpected
        );
        assert_eq!(
            unique_strategy_name("Full", |_| false).unwrap_err().code,
            ErrorCode::Unexpected
        );
    }

    #[test]
    fn normalisation_deletes_reserved_characters_and_trims_spaces() {
        assert_eq!(normalize_name(" a/b: c "), "ab c");
        assert_eq!(normalize_name("\tx\u{c2}y\u{c3}z\t"), "\txyz\t");
        assert_eq!(normalize_name("\"$&'*,/:;<=>?\\{|}"), "");
        assert_eq!(normalize_name("  keep  inner  "), "keep  inner");
    }
}

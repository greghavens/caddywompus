//! `ArrangeFeature.arrangeStatistics`: the solve report as JSON text.
//!
//! The report is serialized the way Qt's JSON writer does in indented mode: object keys in
//! sorted order, four spaces per level, `"key": value`, finite numbers in their shortest
//! round-trip form (non-finite numbers as `null`), and a newline after the closing brace of
//! the document. The 2D report wraps each statistic as `{"localizedName", "value"}`; the 3D
//! report is a flat object of numbers (`UNCERTAIN.md` U-ARR-10 for the area unit, the
//! per-envelope keys and the 3D wrapping).

use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::enums::ArrangeSolverType;

/// A JSON value written in Qt's indented layout.
#[derive(Clone, Debug, PartialEq)]
pub enum QtJson {
    /// `null`.
    Null,
    /// `true` / `false`.
    Bool(bool),
    /// A number; non-finite values are written as `null`.
    Number(f64),
    /// A string.
    String(String),
    /// An array.
    Array(Vec<QtJson>),
    /// An object; keys are kept sorted.
    Object(BTreeMap<String, QtJson>),
}

impl QtJson {
    /// An object from key/value pairs.
    #[must_use]
    pub fn object<I: IntoIterator<Item = (&'static str, QtJson)>>(pairs: I) -> Self {
        Self::Object(pairs.into_iter().map(|(k, v)| (k.to_owned(), v)).collect())
    }

    /// The document text: the value followed by a newline.
    #[must_use]
    pub fn to_document(&self) -> String {
        let mut out = String::new();
        self.write(&mut out, 0);
        out.push('\n');
        out
    }

    fn write(&self, out: &mut String, indent: usize) {
        match self {
            Self::Null => out.push_str("null"),
            Self::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Self::Number(v) => out.push_str(&format_number(*v)),
            Self::String(s) => write_string(out, s),
            Self::Array(items) => {
                out.push_str("[\n");
                for (i, item) in items.iter().enumerate() {
                    push_indent(out, indent + 1);
                    item.write(out, indent + 1);
                    out.push_str(if i + 1 < items.len() { ",\n" } else { "\n" });
                }
                push_indent(out, indent);
                out.push(']');
            }
            Self::Object(map) => {
                out.push_str("{\n");
                for (i, (key, value)) in map.iter().enumerate() {
                    push_indent(out, indent + 1);
                    write_string(out, key);
                    out.push_str(": ");
                    value.write(out, indent + 1);
                    out.push_str(if i + 1 < map.len() { ",\n" } else { "\n" });
                }
                push_indent(out, indent);
                out.push('}');
            }
        }
    }
}

fn push_indent(out: &mut String, level: usize) {
    out.extend(std::iter::repeat_n(' ', level * 4));
}

fn write_string(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// A number in the shortest round-trip digits, `%g` style: positional when the decimal
/// exponent is in −4..17, otherwise `d.ddde±XX` (`UNCERTAIN.md` U-ARR-10 for the switch
/// points); `null` when not finite.
#[must_use]
pub fn format_number(v: f64) -> String {
    if !v.is_finite() {
        return "null".to_owned();
    }
    if v == 0.0 {
        return if v.is_sign_negative() { "-0" } else { "0" }.to_owned();
    }
    let sci = format!("{v:e}");
    let (mantissa, exp) = sci.split_once('e').expect("exponent form");
    let exp: i32 = exp.parse().expect("exponent");
    let negative = mantissa.starts_with('-');
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let sign = if negative { "-" } else { "" };
    if (-4..17).contains(&exp) {
        let n = digits.len() as i32;
        let body = if exp < 0 {
            format!("0.{}{}", "0".repeat((-exp - 1) as usize), digits)
        } else if exp + 1 >= n {
            format!("{}{}", digits, "0".repeat((exp + 1 - n) as usize))
        } else {
            let (int, frac) = digits.split_at((exp + 1) as usize);
            format!("{int}.{frac}")
        };
        format!("{sign}{body}")
    } else {
        let (first, rest) = digits.split_at(1);
        let frac = if rest.is_empty() {
            String::new()
        } else {
            format!(".{rest}")
        };
        let esign = if exp < 0 { '-' } else { '+' };
        format!("{sign}{first}{frac}e{esign}{:02}", exp.abs())
    }
}

/// The numbers of a 2D solve.
#[derive(Clone, Debug, PartialEq)]
pub struct Stats2D {
    /// The used area over the sheet area, percent.
    pub actual_efficiency_percent: f64,
    /// Sheets or envelopes used.
    pub envelopes_used: i64,
    /// Part copies placed.
    pub components_arranged: i64,
    /// Part copies not placed.
    pub components_unarranged: i64,
    /// Part copies requested.
    pub number_of_components: i64,
    /// Area left free on the used sheets, cm².
    pub left_area: f64,
}

fn entry(label: &str, value: f64) -> QtJson {
    QtJson::object([
        ("localizedName", QtJson::String(label.to_owned())),
        ("value", QtJson::Number(value)),
    ])
}

/// The 2D report: `name`, `type`, `statistics` (each `{localizedName, value}`, the
/// efficiency as a fraction) and `envelopes` (one object per result envelope holding its
/// name).
#[must_use]
pub fn statistics_2d(
    name: &str,
    solver: ArrangeSolverType,
    stats: &Stats2D,
    envelope_names: &[String],
) -> String {
    let kind = if solver == ArrangeSolverType::Rectangular2D {
        "2D Rectangular"
    } else {
        "2D true shape"
    };
    let numbers: [(&'static str, f64); 6] = [
        ("Actual Efficiency", stats.actual_efficiency_percent * 0.01),
        ("Envelopes Used", stats.envelopes_used as f64),
        ("Components Arranged", stats.components_arranged as f64),
        ("Components Unarranged", stats.components_unarranged as f64),
        ("Number of Components", stats.number_of_components as f64),
        ("Left Area", stats.left_area),
    ];
    let statistics = QtJson::object(numbers.map(|(k, v)| (k, entry(k, v))));
    let envelopes = QtJson::Array(
        envelope_names
            .iter()
            .map(|n| QtJson::object([("name", QtJson::String(n.clone()))]))
            .collect(),
    );
    QtJson::object([
        ("name", QtJson::String(name.to_owned())),
        ("type", QtJson::String(kind.to_owned())),
        ("statistics", statistics),
        ("envelopes", envelopes),
    ])
    .to_document()
}

/// The numbers of a 3D solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stats3D {
    /// Occurrences that received a placement.
    pub part_number: i64,
    /// Height of the union of the placed boxes, cm.
    pub build_height: f64,
    /// Total volume of the arranged bodies, cm³.
    pub volume: f64,
    /// Envelope length, width and height, mm.
    pub envelope_mm: [f64; 3],
    /// Items submitted.
    pub total_items: i64,
}

/// The 3D report: `PartNumber`, `BuildHeight`, `Volume`, `ByBuildVolume` (percent of the
/// envelope volume, unguarded), `ByBuildHeight` (percent of the volume up to the build
/// height, 0 when the build height is 0) and `NumberOfUnarranged`.
#[must_use]
pub fn statistics_3d(stats: &Stats3D) -> String {
    let [l, w, h] = stats.envelope_mm;
    let by_volume = stats.volume * 100.0 / (l * w * h / 1000.0);
    let by_height = if stats.build_height == 0.0 {
        0.0
    } else {
        stats.volume * 100.0 / (l * w * stats.build_height * 10.0 / 1000.0)
    };
    QtJson::object([
        ("PartNumber", QtJson::Number(stats.part_number as f64)),
        ("BuildHeight", QtJson::Number(stats.build_height)),
        ("Volume", QtJson::Number(stats.volume)),
        ("ByBuildVolume", QtJson::Number(by_volume)),
        ("ByBuildHeight", QtJson::Number(by_height)),
        (
            "NumberOfUnarranged",
            QtJson::Number((stats.total_items - stats.part_number) as f64),
        ),
    ])
    .to_document()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_use_the_shortest_digits() {
        assert_eq!(format_number(3.0), "3");
        assert_eq!(format_number(-2.5), "-2.5");
        assert_eq!(format_number(0.1), "0.1");
        assert_eq!(format_number(0.0001), "0.0001");
        assert_eq!(format_number(0.00001), "1e-05");
        assert_eq!(format_number(1234.5678), "1234.5678");
        assert_eq!(format_number(1e16), "10000000000000000");
        assert_eq!(format_number(1e17), "1e+17");
        assert_eq!(format_number(1.5e300), "1.5e+300");
        assert_eq!(format_number(f64::NAN), "null");
        assert_eq!(format_number(f64::INFINITY), "null");
        assert_eq!(format_number(0.0), "0");
    }

    #[test]
    fn indented_layout_with_sorted_keys() {
        let doc = QtJson::object([
            (
                "b",
                QtJson::Array(vec![QtJson::Number(1.0), QtJson::Bool(true)]),
            ),
            ("a", QtJson::String("x\"y\n".to_owned())),
            ("c", QtJson::Array(Vec::new())),
            ("d", QtJson::Null),
        ])
        .to_document();
        assert_eq!(
            doc,
            "{\n    \"a\": \"x\\\"y\\n\",\n    \"b\": [\n        1,\n        true\n    ],\n    \"c\": [\n    ],\n    \"d\": null\n}\n"
        );
    }

    #[test]
    fn three_d_report() {
        let doc = statistics_3d(&Stats3D {
            part_number: 2,
            build_height: 5.0,
            volume: 200.0,
            envelope_mm: [100.0, 100.0, 100.0],
            total_items: 3,
        });
        assert_eq!(
            doc,
            "{\n    \"BuildHeight\": 5,\n    \"ByBuildHeight\": 40,\n    \"ByBuildVolume\": 20,\n    \"NumberOfUnarranged\": 1,\n    \"PartNumber\": 2,\n    \"Volume\": 200\n}\n"
        );
        let empty = statistics_3d(&Stats3D {
            part_number: 0,
            build_height: 0.0,
            volume: 0.0,
            envelope_mm: [0.0, 10.0, 10.0],
            total_items: 1,
        });
        // No guard on the envelope volume: 0/0 is written as null.
        assert!(empty.contains("\"ByBuildVolume\": null"));
        assert!(empty.contains("\"ByBuildHeight\": 0"));
    }

    #[test]
    fn two_d_report_shape() {
        let doc = statistics_2d(
            "Arrange1",
            ArrangeSolverType::Rectangular2D,
            &Stats2D {
                actual_efficiency_percent: 50.0,
                envelopes_used: 1,
                components_arranged: 2,
                components_unarranged: 0,
                number_of_components: 2,
                left_area: 12.5,
            },
            &["Envelope 1".to_owned()],
        );
        assert!(doc.starts_with("{\n    \"envelopes\": [\n        {\n            \"name\": \"Envelope 1\"\n        }\n    ],\n"));
        assert!(doc.contains("\"type\": \"2D Rectangular\""));
        assert!(doc.contains(
            "        \"Actual Efficiency\": {\n            \"localizedName\": \"Actual Efficiency\",\n            \"value\": 0.5\n        },\n"
        ));
        assert!(doc.ends_with("}\n"));
    }
}

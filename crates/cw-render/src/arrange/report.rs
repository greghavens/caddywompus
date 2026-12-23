//! `ArrangeFeature.arrangeStatistics`: the solve report as JSON text.
//!
//! The report is serialized the way Qt's JSON writer does in indented mode: object keys in
//! sorted order, four spaces per level, `"key": value`, finite numbers in their shortest
//! round-trip form (non-finite numbers as `null`), and a newline after the closing brace of
//! the document. The 2D report wraps each statistic as `{"localizedName", "value"}`; the 3D
//! report wraps its statistics the same way; areas are cm² and efficiencies fractions in
//! 2D, densities percent in 3D.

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
/// exponent is in −4..17, otherwise `d.ddde±XX`;
/// `null` when not finite.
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

/// The remnant numbers of a rectangular envelope: remnant area (cm², negatives written as
/// 0), remnants created, and the remnant efficiency (a fraction).
pub type Remnants = (f64, i64, f64);

/// The numbers of a 2D solve, over every used envelope.
#[derive(Clone, Debug, PartialEq)]
pub struct Stats2D {
    /// The placed area over the used sheet area, a fraction.
    pub actual_efficiency: f64,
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
    /// Filler copies placed (written for the true-shape solver only).
    pub filler_components_arranged: i64,
    /// Present when every envelope that received parts is rectangular.
    pub remnants: Option<Remnants>,
}

/// The numbers of one 2D result envelope.
#[derive(Clone, Debug, PartialEq)]
pub struct Envelope2DStats {
    /// The envelope's name, e.g. `Envelope1(Qty: 1)`.
    pub name: String,
    /// The envelope's area, cm².
    pub envelope_area: f64,
    /// Sheets that share this layout.
    pub quantity: i64,
    /// The placed area over the envelope area, a fraction.
    pub actual_efficiency: f64,
    /// Part copies placed on it.
    pub components_arranged: i64,
    /// Filler copies placed on it.
    pub filler_components_arranged: i64,
    /// Present when this envelope is rectangular.
    pub remnants: Option<Remnants>,
}

fn entry(label: &'static str, value: f64) -> (&'static str, QtJson) {
    (
        label,
        QtJson::object([
            ("localizedName", QtJson::String(label.to_owned())),
            ("value", QtJson::Number(value)),
        ]),
    )
}

fn remnant_entries(entries: &mut Vec<(&'static str, QtJson)>, remnants: Option<Remnants>) {
    if let Some((area, created, efficiency)) = remnants {
        entries.push(entry("Actual Remnant Efficiency", efficiency));
        entries.push(entry("Remnant Area", area.max(0.0)));
        entries.push(entry("Remnants Created", created as f64));
    }
}

/// The 2D report: `envelopes` (one `{name, statistics}` object per result envelope),
/// `name`, `statistics` and `type`. Each statistic is `{"localizedName", "value"}` with the
/// label equal to its key; efficiencies are fractions and areas cm².
#[must_use]
pub fn statistics_2d(
    name: &str,
    solver: ArrangeSolverType,
    stats: &Stats2D,
    envelopes: &[Envelope2DStats],
) -> String {
    let true_shape = solver == ArrangeSolverType::TrueShape2D;
    let kind = if true_shape {
        "2D true shape"
    } else {
        "2D Rectangular"
    };
    let mut top = vec![
        entry("Actual Efficiency", stats.actual_efficiency),
        entry("Components Arranged", stats.components_arranged as f64),
        entry("Components Unarranged", stats.components_unarranged as f64),
        entry("Envelopes Used", stats.envelopes_used as f64),
        entry("Left Area", stats.left_area),
        entry("Number of Components", stats.number_of_components as f64),
    ];
    if true_shape {
        top.push(entry(
            "Filler Components Arranged",
            stats.filler_components_arranged as f64,
        ));
    }
    remnant_entries(&mut top, stats.remnants);
    let envelopes = QtJson::Array(
        envelopes
            .iter()
            .map(|e| {
                let mut s = vec![
                    entry("Actual Efficiency", e.actual_efficiency),
                    entry("Components Arranged", e.components_arranged as f64),
                    entry("Envelope Area", e.envelope_area),
                    entry("Envelopes Quantity", e.quantity as f64),
                    entry(
                        "Filler Components Arranged",
                        e.filler_components_arranged as f64,
                    ),
                ];
                remnant_entries(&mut s, e.remnants);
                QtJson::object([
                    ("name", QtJson::String(e.name.clone())),
                    ("statistics", QtJson::object(s)),
                ])
            })
            .collect(),
    );
    QtJson::object([
        ("envelopes", envelopes),
        ("name", QtJson::String(name.to_owned())),
        ("statistics", QtJson::object(top)),
        ("type", QtJson::String(kind.to_owned())),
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

/// The 3D report: `name`, `statistics` and `type` (`3D`). The statistics are Arrangement
/// Height (cm), Components Arranged, Components Unarranged, Components Volume (cm³),
/// Density by Height and Density by Volume (percent), each `{"localizedName", "value"}`; a
/// value that is not finite is written as 0.
#[must_use]
pub fn statistics_3d(name: &str, stats: &Stats3D) -> String {
    let [l, w, h] = stats.envelope_mm;
    let finite = |v: f64| if v.is_finite() { v } else { 0.0 };
    let by_volume = stats.volume * 100.0 / (l * w * h / 1000.0);
    let by_height = if stats.build_height == 0.0 {
        0.0
    } else {
        stats.volume * 100.0 / (l * w * stats.build_height * 10.0 / 1000.0)
    };
    let statistics = QtJson::object([
        entry("Arrangement Height", finite(stats.build_height)),
        entry("Components Arranged", stats.part_number as f64),
        entry(
            "Components Unarranged",
            (stats.total_items - stats.part_number) as f64,
        ),
        entry("Components Volume", finite(stats.volume)),
        entry("Density by Height", finite(by_height)),
        entry("Density by Volume", finite(by_volume)),
    ]);
    QtJson::object([
        ("name", QtJson::String(name.to_owned())),
        ("statistics", statistics),
        ("type", QtJson::String("3D".to_owned())),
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
        let doc = statistics_3d(
            "Arrange1",
            &Stats3D {
                part_number: 2,
                build_height: 5.0,
                volume: 200.0,
                envelope_mm: [100.0, 100.0, 100.0],
                total_items: 3,
            },
        );
        let stat = |k: &str, v: &str| {
            format!(
                "        \"{k}\": {{\n            \"localizedName\": \"{k}\",\n            \"value\": {v}\n        }}"
            )
        };
        let expected = format!(
            "{{\n    \"name\": \"Arrange1\",\n    \"statistics\": {{\n{},\n{},\n{},\n{},\n{},\n{}\n    }},\n    \"type\": \"3D\"\n}}\n",
            stat("Arrangement Height", "5"),
            stat("Components Arranged", "2"),
            stat("Components Unarranged", "1"),
            stat("Components Volume", "200"),
            stat("Density by Height", "40"),
            stat("Density by Volume", "20"),
        );
        assert_eq!(doc, expected);
        let empty = statistics_3d(
            "Arrange2",
            &Stats3D {
                part_number: 0,
                build_height: 0.0,
                volume: 0.0,
                envelope_mm: [0.0, 10.0, 10.0],
                total_items: 1,
            },
        );
        // 0/0 is not finite and is written as 0.
        assert!(empty.contains(&stat("Density by Volume", "0")));
        assert!(empty.contains(&stat("Density by Height", "0")));
        assert!(!empty.contains("envelopes"));
    }

    #[test]
    fn two_d_report_shape() {
        let envelope = Envelope2DStats {
            name: "Envelope1(Qty: 1)".to_owned(),
            envelope_area: 100.0,
            quantity: 1,
            actual_efficiency: 0.5,
            components_arranged: 2,
            filler_components_arranged: 0,
            remnants: Some((-3.0, 0, 0.0)),
        };
        let stats = Stats2D {
            actual_efficiency: 0.5,
            envelopes_used: 1,
            components_arranged: 2,
            components_unarranged: 0,
            number_of_components: 2,
            left_area: 12.5,
            filler_components_arranged: 0,
            remnants: Some((0.0, 0, 0.0)),
        };
        let doc = statistics_2d(
            "Arrange1",
            ArrangeSolverType::Rectangular2D,
            &stats,
            std::slice::from_ref(&envelope),
        );
        assert!(doc.starts_with(
            "{\n    \"envelopes\": [\n        {\n            \"name\": \"Envelope1(Qty: 1)\",\n            \"statistics\": {\n                \"Actual Efficiency\": {\n                    \"localizedName\": \"Actual Efficiency\",\n                    \"value\": 0.5\n                },\n"
        ));
        assert!(doc.contains("\"type\": \"2D Rectangular\""));
        assert!(doc.contains("    \"name\": \"Arrange1\",\n"));
        assert!(doc.contains(
            "        \"Actual Efficiency\": {\n            \"localizedName\": \"Actual Efficiency\",\n            \"value\": 0.5\n        },\n"
        ));
        // A negative remnant area is written as 0.
        assert!(doc.contains(
            "                \"Remnant Area\": {\n                    \"localizedName\": \"Remnant Area\",\n                    \"value\": 0\n"
        ));
        // Filler count at the top level only for the true-shape solver; per envelope always.
        assert_eq!(doc.matches("\"Filler Components Arranged\": {").count(), 1);
        let true_shape = statistics_2d(
            "Arrange1",
            ArrangeSolverType::TrueShape2D,
            &Stats2D {
                remnants: None,
                ..stats
            },
            &[Envelope2DStats {
                remnants: None,
                ..envelope
            }],
        );
        assert!(true_shape.contains("\"type\": \"2D true shape\""));
        assert_eq!(
            true_shape
                .matches("\"Filler Components Arranged\": {")
                .count(),
            2
        );
        assert!(!true_shape.contains("Remnant"));
        assert!(doc.ends_with("}\n"));
    }
}

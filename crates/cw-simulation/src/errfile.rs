//! The error file and error codes (ext §6.4).
//!
//! `feacsErrors.xml` has root `Errors` with child `error` elements carrying
//! `code`, `type` (`error` or `warning`) and `description`. When a progress
//! pipe exists, an error is also sent over the pipe as a short XML fragment:
//! a single self-closing `error` element with a decimal `code` attribute and
//! `type` fixed to `error` (no description), formatted into a 100-character
//! buffer.
//!
//! A description is built as: a stage prefix chosen by the stage number
//! (0 = brep, 1 = mesh, 2 = result; the prefix is the stage name followed by
//! a space, a hyphen and a space; any other stage number gives no prefix),
//! then the code's fixed English text when the code is in the table (other
//! codes append a number — which value is formatted is open spec question
//! U-15; the settled reading appends the code itself), then the
//! caller-supplied text, if any. Numbers in messages are formatted with
//! `%.7g`, reproduced by [`format_g7`].

/// A solver error code and its fixed English text (the §6.4 table, our
/// wording). Codes outside this table fall to the default branch.
pub const CODE_TEXT: [(u32, &str); 14] = [
    (5000, "result file could not be opened"),
    (5003, "result file has a bad format"),
    (5015, "SAT to Parasolid (XT) conversion failed"),
    (5016, "geometry kernel failed to start"),
    (5018, "geometry wizard read error"),
    (5026, "geometry wizard extended error"),
    (5027, "regularisation failed"),
    (5028, "mesh settings could not be parsed"),
    (5030, "simulation attributes could not be parsed"),
    (5031, "convergence settings could not be parsed"),
    (5032, "h-refinement failed"),
    (5033, "refinement target undefined"),
    (5034, "solver error"),
    (5035, "contact settings could not be parsed"),
];

/// The fixed English text for a code, or `None` when the code is outside the
/// table (the default branch).
#[must_use]
pub fn code_text(code: u32) -> Option<&'static str> {
    CODE_TEXT
        .iter()
        .find(|(c, _)| *c == code)
        .map(|(_, text)| *text)
}

/// The stage prefix for a stage number (ext §6.4): the stage name followed by
/// a space, a hyphen and a space. Stages 0, 1, 2 are brep, mesh and result;
/// any other stage number gives no prefix.
#[must_use]
pub fn stage_prefix(stage: i32) -> &'static str {
    match stage {
        0 => "brep - ",
        1 => "mesh - ",
        2 => "result - ",
        _ => "",
    }
}

/// The error kind of an `error` element's `type` attribute.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErrorKind {
    /// `type="error"`.
    Error,
    /// `type="warning"`.
    Warning,
}

impl ErrorKind {
    /// The `type` attribute value.
    #[must_use]
    pub const fn as_str(&self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
        }
    }
}

/// One `error` element of `feacsErrors.xml`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ErrorEntry {
    /// The decimal `code` attribute.
    pub code: u32,
    /// The `type` attribute.
    pub kind: ErrorKind,
    /// The `description` attribute (already assembled with [`build_description`]).
    pub description: String,
}

impl ErrorEntry {
    /// A new entry.
    #[must_use]
    pub fn new(code: u32, kind: ErrorKind, description: impl Into<String>) -> Self {
        Self {
            code,
            kind,
            description: description.into(),
        }
    }
}

/// XML-escape an attribute value (`&`, `<`, `>`, `"`).
#[must_use]
pub fn escape_attr(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for c in value.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            _ => out.push(c),
        }
    }
    out
}

/// Assemble the `description` attribute (ext §6.4): the stage prefix, then
/// the code's fixed text when known (otherwise the code number, U-15), then
/// the caller-supplied text.
#[must_use]
pub fn build_description(stage: i32, code: u32, caller_text: Option<&str>) -> String {
    let mut description = String::new();
    description.push_str(stage_prefix(stage));
    match code_text(code) {
        Some(text) => description.push_str(text),
        None => {
            // The default branch appends a number (U-15: which value; the
            // settled reading appends the code itself).
            description.push_str(&format_g7(code as f64));
        }
    }
    if let Some(text) = caller_text {
        description.push_str(text);
    }
    description
}

/// The `feacsErrors.xml` document: root `Errors` with one child `error`
/// element per entry, attributes in the order `code`, `type`, `description`.
/// The exact tag order, attribute omission, escaping and encoding of the file
/// writer are open spec question U-15; this is the settled reading.
#[must_use]
pub fn write_errors_xml(entries: &[ErrorEntry]) -> String {
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Errors>\n");
    for entry in entries {
        out.push_str(&format!(
            "  <error code=\"{}\" type=\"{}\" description=\"{}\"/>\n",
            entry.code,
            entry.kind.as_str(),
            escape_attr(&entry.description)
        ));
    }
    out.push_str("</Errors>\n");
    out
}

/// The pipe error fragment (ext §6.4): a single self-closing `error` element
/// with a decimal `code` attribute and `type` fixed to `error` (no
/// description). The writer formats it into a 100-character buffer; every
/// code in the table fits well inside that budget.
#[must_use]
pub fn pipe_error_fragment(code: u32) -> String {
    format!("<error code=\"{code}\" type=\"error\"/>")
}

/// The capacity of the pipe error writer's buffer (ext §6.4).
pub const PIPE_ERROR_BUFFER: usize = 100;

/// Trim the trailing fractional zeros of a fixed-notation rendering, then a
/// trailing decimal point (the `%g` trailing-zero removal).
fn strip_fixed_trailing(s: &str) -> String {
    if s.contains('.') {
        let mut trimmed = s.trim_end_matches('0');
        if trimmed.ends_with('.') {
            trimmed = trimmed.trim_end_matches('.');
        }
        trimmed.to_string()
    } else {
        s.to_string()
    }
}

/// C's `%.7g` for one `f64`: seven significant digits, style `e` or `f`
/// chosen by the decimal exponent, trailing zeros removed, the exponential
/// exponent signed with at least two digits.
#[must_use]
pub fn format_g7(value: f64) -> String {
    if value.is_nan() {
        return "nan".to_string();
    }
    if value.is_infinite() {
        return if value > 0.0 { "inf" } else { "-inf" }.to_string();
    }
    if value == 0.0 {
        return if value.is_sign_negative() { "-0" } else { "0" }.to_string();
    }
    const PRECISION: i32 = 7;
    // The true decimal exponent from a high-precision e-notation rendering
    // (the mantissa is in [1, 10), so its exponent is the decimal exponent).
    let rendered = format!("{:.12e}", value.abs());
    let exp: i32 = rendered
        .split('e')
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    if (-4..PRECISION).contains(&exp) {
        // Fixed notation with PRECISION - 1 - exp fractional digits.
        let decimals = (PRECISION - 1 - exp).max(0) as usize;
        strip_fixed_trailing(&format!("{:.*}", decimals, value))
    } else {
        // Exponential notation with PRECISION - 1 fractional digits and a
        // C-style signed exponent of at least two digits.
        let rendered = format!("{:.*e}", (PRECISION - 1) as usize, value);
        let (mantissa, exp_part) = rendered.split_once('e').unwrap_or(("0", "0"));
        let e: i32 = exp_part.parse().unwrap_or(0);
        let sign = if e < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", strip_fixed_trailing(mantissa), e.abs())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn code_table_texts() {
        assert_eq!(code_text(5000), Some("result file could not be opened"));
        assert_eq!(code_text(5034), Some("solver error"));
        assert_eq!(
            code_text(5035),
            Some("contact settings could not be parsed")
        );
        // A code outside the table has no fixed text.
        assert_eq!(code_text(9999), None);
        assert_eq!(CODE_TEXT.len(), 14);
    }

    #[test]
    fn stage_prefixes() {
        assert_eq!(stage_prefix(0), "brep - ");
        assert_eq!(stage_prefix(1), "mesh - ");
        assert_eq!(stage_prefix(2), "result - ");
        // Any other stage number gives no prefix.
        assert_eq!(stage_prefix(3), "");
        assert_eq!(stage_prefix(-1), "");
    }

    #[test]
    fn description_construction() {
        // Prefix + fixed text + caller text.
        assert_eq!(
            build_description(1, 5034, Some(" at step 3")),
            "mesh - solver error at step 3"
        );
        // No caller text.
        assert_eq!(
            build_description(0, 5000, None),
            "brep - result file could not be opened"
        );
        // Unknown stage gives no prefix.
        assert_eq!(
            build_description(7, 5016, None),
            "geometry kernel failed to start"
        );
        // Unknown code appends the code number (U-15 settled reading).
        assert_eq!(build_description(2, 5099, None), "result - 5099");
    }

    #[test]
    fn xml_document_shape() {
        let entries = vec![
            ErrorEntry::new(5034, ErrorKind::Error, build_description(2, 5034, None)),
            ErrorEntry::new(5000, ErrorKind::Warning, "could not open"),
        ];
        let xml = write_errors_xml(&entries);
        assert!(xml.starts_with("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Errors>\n"));
        assert!(xml.contains(
            "<error code=\"5034\" type=\"error\" description=\"result - solver error\"/>"
        ));
        assert!(
            xml.contains("<error code=\"5000\" type=\"warning\" description=\"could not open\"/>")
        );
        assert!(xml.ends_with("</Errors>\n"));
    }

    #[test]
    fn xml_escapes_descriptions() {
        let entries = vec![ErrorEntry::new(1, ErrorKind::Error, "a < b & c > d \"e\"")];
        let xml = write_errors_xml(&entries);
        assert!(xml.contains("description=\"a &lt; b &amp; c &gt; d &quot;e&quot;\""));
    }

    #[test]
    fn pipe_error_fragment_is_self_closing() {
        let fragment = pipe_error_fragment(5034);
        assert_eq!(fragment, "<error code=\"5034\" type=\"error\"/>");
        // Self-closing, decimal code, type fixed to error, no description.
        assert!(fragment.starts_with("<error code=\""));
        assert!(fragment.contains("type=\"error\""));
        assert!(!fragment.contains("description"));
        assert!(fragment.ends_with("/>"));
        // Every table code fits the 100-character buffer.
        for (code, _) in CODE_TEXT {
            assert!(pipe_error_fragment(code).len() <= PIPE_ERROR_BUFFER);
        }
    }

    #[test]
    fn format_g7_matches_c() {
        // Hand-computed %.7g values.
        assert_eq!(format_g7(1.5), "1.5");
        assert_eq!(format_g7(-2.5), "-2.5");
        assert_eq!(format_g7(100.0), "100");
        assert_eq!(format_g7(0.0001), "0.0001");
        assert_eq!(format_g7(0.00001), "1e-05");
        assert_eq!(format_g7(1234567.0), "1234567");
        assert_eq!(format_g7(12345678.0), "1.234568e+07");
        assert_eq!(format_g7(10000000.0), "1e+07");
        assert_eq!(format_g7(0.0), "0");
        assert_eq!(format_g7(-0.0), "-0");
        // Seven significant digits.
        assert_eq!(format_g7(1.23456789), "1.234568");
        assert_eq!(format_g7(0.123456789), "0.1234568");
    }
}

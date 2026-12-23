//! The solver error file and its error codes (ext §6.4).
//!
//! The solver writes `solverErrors.xml` into the solve folder only when it has at least
//! one record and the folder exists. An existing file is read first and the new
//! records are appended to it. The document has the root `Errors` with one `error`
//! child per record; the attributes are written in the order `code` (decimal),
//! `description` (always written, also when empty) and `warning` (`0` or `1`). The file
//! is UTF-16 little-endian with a byte-order mark, starts with an XML declaration for
//! version 1.0, encoding UTF-16 and `standalone="no"`, and is pretty-printed with LF line
//! breaks, two-space indentation and self-closed empty elements. Attribute values escape
//! `&`, `<` and `"` as entities and tab, line feed and carriage return as numeric
//! character references.
//!
//! When a progress pipe exists, an error is also sent over the pipe as a single
//! self-closing `error` element with a decimal `code` and `type="error"` (no
//! description), formatted into a 100-character buffer.
//!
//! A description is built as: a stage prefix chosen by the stage number (0 brep,
//! 1 mesh, 2 result: the capitalised stage name followed by a space, a hyphen and a
//! space; any other stage gives no prefix), then the code's fixed text when the code
//! is in the table — for any other code the code itself, converted to a double and
//! formatted with `%.7g` ([`format_g7`]) — then the caller's text with no separator.

use crate::error::{ErrorCode, SimError};

/// The error file name inside the solve folder.
pub const ERROR_FILE: &str = "solverErrors.xml";

/// The fixed texts of the known solver error codes (in our own words).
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
/// The fixed text of a known code.
#[must_use]
pub fn code_text(code: i32) -> Option<&'static str> {
    CODE_TEXT
        .iter()
        .find(|(c, _)| *c as i32 == code)
        .map(|(_, text)| *text)
}

/// The stage prefix of a description: stage 0 brep, 1 mesh, 2 result.
#[must_use]
pub fn stage_prefix(stage: i32) -> &'static str {
    match stage {
        0 => "Brep - ",
        1 => "Mesh - ",
        2 => "Result - ",
        _ => "",
    }
}

/// One record of the error file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ErrorEntry {
    /// The solver error code.
    pub code: i32,
    /// The description text.
    pub description: String,
    /// `true` for a warning record, `false` for an error record.
    pub warning: bool,
}

impl ErrorEntry {
    /// A record.
    #[must_use]
    pub fn new(code: i32, description: impl Into<String>, warning: bool) -> Self {
        Self {
            code,
            description: description.into(),
            warning,
        }
    }
}

/// Builds a description: stage prefix, code text (or the code formatted with
/// `%.7g`), then the caller's text.
#[must_use]
pub fn build_description(stage: i32, code: i32, caller_text: Option<&str>) -> String {
    let mut description = String::from(stage_prefix(stage));
    match code_text(code) {
        Some(text) => description.push_str(text),
        None => description.push_str(&format_g7(f64::from(code))),
    }
    if let Some(text) = caller_text {
        description.push_str(text);
    }
    description
}

/// Escapes an attribute value the way the solver's XML writer does.
#[must_use]
pub fn escape_attr(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for c in value.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '"' => out.push_str("&quot;"),
            '\t' => out.push_str("&#x9;"),
            '\n' => out.push_str("&#xA;"),
            '\r' => out.push_str("&#xD;"),
            _ => out.push(c),
        }
    }
    out
}

/// The error document as text, before encoding.
#[must_use]
pub fn errors_document_text(entries: &[ErrorEntry]) -> String {
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-16\" standalone=\"no\" ?>\n");
    if entries.is_empty() {
        out.push_str("<Errors/>\n");
        return out;
    }
    out.push_str("<Errors>\n");
    for entry in entries {
        out.push_str(&format!(
            "  <error code=\"{}\" description=\"{}\" warning=\"{}\"/>\n",
            entry.code,
            escape_attr(&entry.description),
            u8::from(entry.warning)
        ));
    }
    out.push_str("</Errors>\n");
    out
}

/// Encodes the error document as the solver saves it: UTF-16LE with a BOM.
#[must_use]
pub fn write_errors_file(entries: &[ErrorEntry]) -> Vec<u8> {
    let text = errors_document_text(entries);
    let mut out = vec![0xFF, 0xFE];
    for unit in text.encode_utf16() {
        out.extend_from_slice(&unit.to_le_bytes());
    }
    out
}

/// Writes the records into `folder`'s error file the way the solver does: nothing
/// when there are no records or the folder does not exist; an existing file's
/// records come first and the new ones are appended.
///
/// # Errors
/// The I/O error of reading or writing the file.
pub fn append_errors_file(folder: &std::path::Path, entries: &[ErrorEntry]) -> std::io::Result<()> {
    if entries.is_empty() || !folder.is_dir() {
        return Ok(());
    }
    let path = folder.join(ERROR_FILE);
    let mut all = match std::fs::read(&path) {
        Ok(bytes) => read_errors_file(&bytes).unwrap_or_default(),
        Err(_) => Vec::new(),
    };
    all.extend_from_slice(entries);
    std::fs::write(path, write_errors_file(&all))
}

/// Decodes an error file: UTF-16LE or UTF-16BE with a BOM, or UTF-8 (BOM optional).
fn decode_text(bytes: &[u8]) -> Result<String, SimError> {
    let bad = || SimError::new(ErrorCode::BadApiCall, "the error file is not valid text");
    if let Some(rest) = bytes.strip_prefix(&[0xFF, 0xFE]) {
        if rest.len() % 2 != 0 {
            return Err(bad());
        }
        let units: Vec<u16> = rest
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes(*c))
            .collect();
        return String::from_utf16(&units).map_err(|_| bad());
    }
    if let Some(rest) = bytes.strip_prefix(&[0xFE, 0xFF]) {
        if rest.len() % 2 != 0 {
            return Err(bad());
        }
        let units: Vec<u16> = rest
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_be_bytes(*c))
            .collect();
        return String::from_utf16(&units).map_err(|_| bad());
    }
    let rest = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    String::from_utf8(rest.to_vec()).map_err(|_| bad())
}

/// Reverses [`escape_attr`] and the standard XML entities and character references.
fn unescape_attr(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    let mut rest = value;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        let Some(semi) = after.find(';') else {
            out.push('&');
            rest = after;
            continue;
        };
        let name = &after[..semi];
        let decoded = match name {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => name
                .strip_prefix("#x")
                .and_then(|h| u32::from_str_radix(h, 16).ok())
                .or_else(|| name.strip_prefix('#').and_then(|d| d.parse().ok()))
                .and_then(char::from_u32),
        };
        match decoded {
            Some(c) => {
                out.push(c);
                rest = &after[semi + 1..];
            }
            None => {
                out.push('&');
                rest = after;
            }
        }
    }
    out.push_str(rest);
    out
}

/// Reads the records of an error file. A record without a parsable `code` is
/// skipped; a missing `warning` reads as an error record.
///
/// # Errors
/// Code 3 when the bytes are not valid text in one of the accepted encodings.
pub fn read_errors_file(bytes: &[u8]) -> Result<Vec<ErrorEntry>, SimError> {
    let text = decode_text(bytes)?;
    let mut entries = Vec::new();
    let mut rest = text.as_str();
    while let Some(start) = rest.find("<error") {
        let body = &rest[start + "<error".len()..];
        let mut quote = None;
        let Some(end) = body.char_indices().find_map(|(i, c)| {
            match (quote, c) {
                (None, '"' | '\'') => quote = Some(c),
                (Some(q), c) if c == q => quote = None,
                (None, '>') => return Some(i),
                _ => {}
            }
            None
        }) else {
            break;
        };
        let element = &body[..end];
        rest = &body[end + 1..];
        if !element.starts_with(|c: char| c.is_whitespace() || c == '/') {
            continue;
        }
        let (mut code, mut description, mut warning) = (None, String::new(), false);
        let mut attrs = element;
        while let Some(eq) = attrs.find('=') {
            let name = attrs[..eq].trim();
            let after = attrs[eq + 1..].trim_start();
            let Some(quote) = after.chars().next().filter(|c| *c == '"' || *c == '\'') else {
                break;
            };
            let value = &after[1..];
            let Some(close) = value.find(quote) else {
                break;
            };
            let raw = &value[..close];
            match name {
                "code" => code = raw.trim().parse::<i32>().ok(),
                "description" => description = unescape_attr(raw),
                "warning" => warning = raw.trim() == "1",
                _ => {}
            }
            attrs = &value[close + 1..];
        }
        if let Some(code) = code {
            entries.push(ErrorEntry::new(code, description, warning));
        }
    }
    Ok(entries)
}

/// The error fragment sent over the progress pipe.
#[must_use]
pub fn pipe_error_fragment(code: i32) -> String {
    format!("<error code=\"{code}\" type=\"error\"/>")
}

/// The size of the buffer the pipe fragment is formatted into.
pub const PIPE_ERROR_BUFFER: usize = 100;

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
    fn descriptions() {
        assert_eq!(
            build_description(1, 5028, None),
            "Mesh - mesh settings could not be parsed"
        );
        assert_eq!(
            build_description(0, 5034, Some(": detail")),
            "Brep - solver error: detail"
        );
        assert_eq!(build_description(7, 4242, None), "4242");
        assert_eq!(
            build_description(2, 12345678, None),
            "Result - 1.234568e+07"
        );
    }

    #[test]
    fn file_layout_and_round_trip() {
        let entries = [
            ErrorEntry::new(5034, "Mesh - a \"b\" & <c>\n", false),
            ErrorEntry::new(5016, "", true),
        ];
        assert_eq!(
            errors_document_text(&entries),
            "<?xml version=\"1.0\" encoding=\"UTF-16\" standalone=\"no\" ?>\n<Errors>\n  \
             <error code=\"5034\" description=\"Mesh - a &quot;b&quot; &amp; &lt;c>&#xA;\" warning=\"0\"/>\n  \
             <error code=\"5016\" description=\"\" warning=\"1\"/>\n</Errors>\n"
        );
        let bytes = write_errors_file(&entries);
        assert_eq!(&bytes[..4], &[0xFF, 0xFE, b'<', 0]);
        assert_eq!(read_errors_file(&bytes).unwrap(), entries);
    }

    #[test]
    fn append_keeps_earlier_records() {
        let dir = std::env::temp_dir().join(format!("cw-sim-errfile-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let _ = std::fs::remove_file(dir.join(ERROR_FILE));
        append_errors_file(&dir, &[]).unwrap();
        assert!(!dir.join(ERROR_FILE).exists());
        append_errors_file(&dir, &[ErrorEntry::new(5000, "x", false)]).unwrap();
        append_errors_file(&dir, &[ErrorEntry::new(5003, "y", true)]).unwrap();
        let read = read_errors_file(&std::fs::read(dir.join(ERROR_FILE)).unwrap()).unwrap();
        assert_eq!(
            read,
            [
                ErrorEntry::new(5000, "x", false),
                ErrorEntry::new(5003, "y", true)
            ]
        );
        append_errors_file(&dir.join("missing"), &[ErrorEntry::new(1, "", false)]).unwrap();
        assert!(!dir.join("missing").exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn g7_format() {
        assert_eq!(format_g7(5034.0), "5034");
        assert_eq!(format_g7(0.1), "0.1");
        assert_eq!(format_g7(1e-5), "1e-05");
        assert_eq!(format_g7(9999999.0), "9999999");
        assert_eq!(format_g7(12345678.0), "1.234568e+07");
    }
}

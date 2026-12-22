//! The TypeScript runtime contract the host implements around the engine.
//!
//! These are the host-defined pieces a TypeScript program observes, independent of the
//! JavaScript engine embedded: the `cw.btoa`/`cw.atob` helpers, the built-in module
//! specifiers, the timer delay rule, the `fs` encoding rule, the `parameters`/`result`
//! checks, the runtime error codes and the Node-compatibility `process` shim.

use std::fmt;

const STANDARD: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
const URL_SAFE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

/// A JavaScript-side exception the runtime throws.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ScriptException {
    /// `TypeError` with a message.
    Type(String),
    /// A runtime error carrying one of the [`RuntimeErrorCode`]s.
    Runtime(RuntimeErrorCode, String),
    /// A plain `Error` whose `name` property is set.
    Named {
        /// The `name` property.
        name: String,
        /// The message.
        message: String,
    },
}

impl fmt::Display for ScriptException {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Type(message) => write!(f, "TypeError: {message}"),
            Self::Runtime(code, message) => f.write_str(&code.exception_text(message)),
            Self::Named { name, message } => write!(f, "{name}: {message}"),
        }
    }
}

impl std::error::Error for ScriptException {}

/// The error code names the runtime uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RuntimeErrorCode {
    /// `CANCELLED`.
    Cancelled,
    /// `NOTIMPLEMENTED`.
    NotImplemented,
    /// `INVALIDPARAM`.
    InvalidParam,
    /// `INVALIDCAST`.
    InvalidCast,
    /// `BUFFERTOOSMALL`.
    BufferTooSmall,
    /// `GENERICEXCEPTION`.
    GenericException,
    /// `COULDNOTLOADLIBRARY`.
    CouldNotLoadLibrary,
    /// `COULDNOTFINDLIBRARYEXPORT`.
    CouldNotFindLibraryExport,
    /// `INCOMPATIBLEBINARYVERSION`.
    IncompatibleBinaryVersion,
    /// `JAVASCRIPTNUMBEROVERFLOW`.
    JavaScriptNumberOverflow,
    /// `PLUGINERROR`.
    PluginError,
    /// `INVALIDPARAMETERS`: `cw.parameters` is not a JSON object.
    InvalidParameters,
    /// `INVALIDRESULT`: `cw.result` is not a JSON object.
    InvalidResult,
    /// `GETLASTERROR`: an API call failed (the last error's text follows).
    GetLastError,
    /// `SUCCESS`.
    Success,
    /// `UNKNOWN`.
    Unknown,
}

impl RuntimeErrorCode {
    /// The code name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Cancelled => "CANCELLED",
            Self::NotImplemented => "NOTIMPLEMENTED",
            Self::InvalidParam => "INVALIDPARAM",
            Self::InvalidCast => "INVALIDCAST",
            Self::BufferTooSmall => "BUFFERTOOSMALL",
            Self::GenericException => "GENERICEXCEPTION",
            Self::CouldNotLoadLibrary => "COULDNOTLOADLIBRARY",
            Self::CouldNotFindLibraryExport => "COULDNOTFINDLIBRARYEXPORT",
            Self::IncompatibleBinaryVersion => "INCOMPATIBLEBINARYVERSION",
            Self::JavaScriptNumberOverflow => "JAVASCRIPTNUMBEROVERFLOW",
            Self::PluginError => "PLUGINERROR",
            Self::InvalidParameters => "INVALIDPARAMETERS",
            Self::InvalidResult => "INVALIDRESULT",
            Self::GetLastError => "GETLASTERROR",
            Self::Success => "SUCCESS",
            Self::Unknown => "UNKNOWN",
        }
    }

    /// The exception text: `<NAME>: <description>`.
    #[must_use]
    pub fn exception_text(self, description: &str) -> String {
        format!("{}: {description}", self.name())
    }
}

fn encode_with(bytes: &[u8], alphabet: &[u8; 64], pad: bool) -> String {
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b0 = chunk[0];
        let b1 = chunk.get(1).copied().unwrap_or(0);
        let b2 = chunk.get(2).copied().unwrap_or(0);
        let indices = [
            b0 >> 2,
            ((b0 & 0x03) << 4) | (b1 >> 4),
            ((b1 & 0x0f) << 2) | (b2 >> 6),
            b2 & 0x3f,
        ];
        let produced = chunk.len() + 1;
        for (position, &index) in indices.iter().enumerate() {
            if position < produced {
                out.push(char::from(alphabet[usize::from(index)]));
            } else if pad {
                out.push('=');
            }
        }
    }
    out
}

/// The data `cw.btoa` accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BtoaInput<'a> {
    /// A string (encoded from its UTF-8 bytes).
    Text(&'a str),
    /// A `Uint8Array`.
    Bytes(&'a [u8]),
}

/// `cw.btoa(data, urlSafe)`: the standard alphabet pads with `=` to a multiple of four;
/// the URL-safe alphabet (`-`, `_`) never pads. `url_safe` is the JavaScript truthiness of
/// the second argument.
#[must_use]
pub fn namespace_btoa(data: BtoaInput<'_>, url_safe: bool) -> String {
    let bytes = match data {
        BtoaInput::Text(text) => text.as_bytes(),
        BtoaInput::Bytes(bytes) => bytes,
    };
    if url_safe {
        encode_with(bytes, URL_SAFE, false)
    } else {
        encode_with(bytes, STANDARD, true)
    }
}

/// An argument as `cw.atob` sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JsArgument<'a> {
    /// A string.
    Str(&'a str),
    /// A boolean.
    Bool(bool),
    /// Anything else.
    Other,
}

/// The lenient decoder: in standard mode trailing `=` are dropped first (in URL-safe mode a
/// `=` is an invalid character); decoding stops silently at the first character outside
/// the alphabet; a final group of two or three characters yields one or two bytes; a lone
/// trailing character is ignored.
#[must_use]
pub fn decode_lenient(text: &str, url_safe: bool) -> Vec<u8> {
    let alphabet = if url_safe { URL_SAFE } else { STANDARD };
    let body = if url_safe {
        text
    } else {
        text.trim_end_matches('=')
    };
    let mut values = Vec::with_capacity(body.len());
    for byte in body.bytes() {
        match alphabet.iter().position(|&symbol| symbol == byte) {
            Some(value) => values.push(u8::try_from(value).unwrap_or(0)),
            None => break,
        }
    }
    let mut out = Vec::with_capacity(values.len() * 3 / 4);
    for group in values.chunks(4) {
        match group.len() {
            4 => {
                out.push((group[0] << 2) | (group[1] >> 4));
                out.push((group[1] << 4) | (group[2] >> 2));
                out.push((group[2] << 6) | group[3]);
            }
            3 => {
                out.push((group[0] << 2) | (group[1] >> 4));
                out.push((group[1] << 4) | (group[2] >> 2));
            }
            2 => out.push((group[0] << 2) | (group[1] >> 4)),
            _ => {}
        }
    }
    out
}

/// `cw.atob(data, urlSafe)`: at least one argument; the first must be a string; a second
/// argument, when given, must be a boolean. The decoded bytes are returned read as UTF-8.
pub fn namespace_atob(arguments: &[JsArgument<'_>]) -> Result<String, ScriptException> {
    let Some(first) = arguments.first() else {
        return Err(ScriptException::Type(
            "atob needs the text to decode".to_owned(),
        ));
    };
    let JsArgument::Str(text) = first else {
        return Err(ScriptException::Type(
            "atob decodes a string argument only".to_owned(),
        ));
    };
    let url_safe = match arguments.get(1) {
        None => false,
        Some(JsArgument::Bool(flag)) => *flag,
        Some(_) => {
            return Err(ScriptException::Type(
                "the url-safe flag of atob must be a boolean".to_owned(),
            ));
        }
    };
    Ok(String::from_utf8_lossy(&decode_lenient(text, url_safe)).into_owned())
}

/// The `name` of the error the global `atob` throws for text that is not valid base64.
pub const INVALID_CHARACTER_ERROR: &str = "InvalidCharacterError";

/// The global `atob`: a strict standard-alphabet decoder. No argument, or an argument that
/// is not a string (there is no conversion), is a `TypeError`. The text's UTF-8 bytes must
/// number a multiple of four, every byte must be in the standard alphabet (white space and
/// non-ASCII bytes are invalid), and `=` may only end the last group as `xx==` or `xxx=`.
/// The unused low bits of a padded group are not checked. The result has one Latin-1
/// character per decoded byte. Invalid text throws a plain error named
/// [`INVALID_CHARACTER_ERROR`].
pub fn global_atob(argument: Option<JsArgument<'_>>) -> Result<String, ScriptException> {
    let Some(argument) = argument else {
        return Err(ScriptException::Type("atob needs one argument".to_owned()));
    };
    let JsArgument::Str(text) = argument else {
        return Err(ScriptException::Type(
            "the argument of atob must be a string".to_owned(),
        ));
    };
    let invalid = || ScriptException::Named {
        name: INVALID_CHARACTER_ERROR.to_owned(),
        message: "the text to decode is not valid base64".to_owned(),
    };
    let bytes = text.as_bytes();
    if bytes.len() % 4 != 0 {
        return Err(invalid());
    }
    let groups = bytes.len() / 4;
    let mut out = Vec::with_capacity(groups * 3);
    for (index, group) in bytes.chunks(4).enumerate() {
        let last = index + 1 == groups;
        let padding = match (group[2], group[3]) {
            (b'=', b'=') if last => 2,
            (_, b'=') if last => 1,
            _ => 0,
        };
        let mut values = [0u8; 4];
        for (position, &byte) in group.iter().enumerate().take(4 - padding) {
            values[position] = STANDARD
                .iter()
                .position(|&symbol| symbol == byte)
                .and_then(|value| u8::try_from(value).ok())
                .ok_or_else(invalid)?;
        }
        out.push((values[0] << 2) | (values[1] >> 4));
        if padding < 2 {
            out.push((values[1] << 4) | (values[2] >> 2));
        }
        if padding == 0 {
            out.push((values[2] << 6) | values[3]);
        }
    }
    Ok(out.into_iter().map(char::from).collect())
}

/// The global `btoa`: Latin-1 characters only (a character above U+00FF, or no argument,
/// is a `TypeError`); always the padded standard alphabet.
pub fn global_btoa(data: Option<&str>) -> Result<String, ScriptException> {
    let Some(data) = data else {
        return Err(ScriptException::Type("btoa needs one argument".to_owned()));
    };
    let mut bytes = Vec::with_capacity(data.len());
    for character in data.chars() {
        let code = u32::from(character);
        let Ok(byte) = u8::try_from(code) else {
            return Err(ScriptException::Type(
                "btoa accepts only characters up to U+00FF".to_owned(),
            ));
        };
        bytes.push(byte);
    }
    Ok(encode_with(&bytes, STANDARD, true))
}

/// The timer delay rule shared by `setTimeout` and `setInterval`: the delay is used only
/// when it is a number that is not negative (NaN fails that test), converted to an integer
/// by truncation; otherwise it is 0. A callback that is not a function is a `TypeError`.
pub fn timer_delay(callback_is_function: bool, delay: Option<f64>) -> Result<u64, ScriptException> {
    if !callback_is_function {
        return Err(ScriptException::Type(
            "a timer callback must be a function".to_owned(),
        ));
    }
    Ok(match delay {
        Some(value) if value >= 0.0 => {
            if value >= 18_446_744_073_709_551_615.0 {
                u64::MAX
            } else {
                // Truncation toward zero; the value is finite and in range here.
                value.trunc() as u64
            }
        }
        _ => 0,
    })
}

/// The second argument of `fs.readFile*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncodingArgument<'a> {
    /// No second argument.
    Missing,
    /// A string.
    Str(&'a str),
    /// Anything else (a number, an options object).
    Other,
}

/// Whether `fs.readFile*` returns text: only for exactly `utf8` or `utf-8`
/// (case-sensitive); any other value returns the raw bytes without an error.
#[must_use]
pub fn read_file_returns_text(encoding: EncodingArgument<'_>) -> bool {
    matches!(encoding, EncodingArgument::Str("utf8" | "utf-8"))
}

/// What a built-in module specifier resolves to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BuiltinModule {
    /// The global `cw` object, or one namespace of it.
    Api {
        /// The namespace (`None` for the whole object).
        namespace: Option<String>,
        /// Whether the specifier is the deprecated `@cw/fas` family.
        deprecated: bool,
    },
    /// The `fs` module.
    Fs,
    /// The `fs/promises` module.
    FsPromises,
}

const API_NAMESPACES: [&str; 7] = [
    "core", "fusion", "cam", "volume", "sim", "electron", "drawing",
];

/// Resolves a built-in specifier; `None` for anything that is not built in.
#[must_use]
pub fn builtin_module(specifier: &str) -> Option<BuiltinModule> {
    match specifier {
        "fs" => return Some(BuiltinModule::Fs),
        "fs/promises" => return Some(BuiltinModule::FsPromises),
        _ => {}
    }
    let (rest, deprecated) = if let Some(rest) = specifier.strip_prefix("@cw/fusion/automation") {
        (rest, false)
    } else if let Some(rest) = specifier.strip_prefix("@cw/fusion") {
        (rest, false)
    } else {
        (specifier.strip_prefix("@cw/fas")?, true)
    };
    if rest.is_empty() {
        return Some(BuiltinModule::Api {
            namespace: None,
            deprecated,
        });
    }
    let namespace = rest.strip_prefix('/')?;
    API_NAMESPACES
        .contains(&namespace)
        .then(|| BuiltinModule::Api {
            namespace: Some(namespace.to_owned()),
            deprecated,
        })
}

/// The outcome of checking a program's imports.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImportCheck {
    /// Whether a deprecation warning is due (`@cw/fas` imported).
    pub deprecation_warning: bool,
    /// Whether the combination is refused (`@cw/fas` together with `@cw/fusion`).
    pub conflict: bool,
}

/// Checks a program's import specifiers for the `@cw/fas` rules.
#[must_use]
pub fn check_imports<'a>(specifiers: impl IntoIterator<Item = &'a str>) -> ImportCheck {
    let mut fas = false;
    let mut fusion = false;
    for specifier in specifiers {
        if let Some(BuiltinModule::Api { deprecated, .. }) = builtin_module(specifier) {
            if deprecated {
                fas = true;
            } else {
                fusion = true;
            }
        }
    }
    ImportCheck {
        deprecation_warning: fas,
        conflict: fas && fusion,
    }
}

/// Checks `cw.parameters` or `cw.result` text: it must be a JSON object.
pub fn check_json_object(text: &str, code: RuntimeErrorCode) -> Result<(), ScriptException> {
    match serde_json::from_str::<serde_json::Value>(text) {
        Ok(serde_json::Value::Object(_)) => Ok(()),
        _ => Err(ScriptException::Runtime(
            code,
            "the value must be a JSON object".to_owned(),
        )),
    }
}

/// The Node-compatibility `process` object: title, platform and reported version.
pub const PROCESS_TITLE: &str = "caddywompus TypeScript";
/// `process.platform`.
pub const PROCESS_PLATFORM: &str = "win32";
/// `process.versions.node`.
pub const PROCESS_NODE_VERSION: &str = "18.0.0";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn namespace_btoa_pads_only_the_standard_alphabet() {
        assert_eq!(namespace_btoa(BtoaInput::Text(""), false), "");
        assert_eq!(namespace_btoa(BtoaInput::Text("f"), false), "Zg==");
        assert_eq!(namespace_btoa(BtoaInput::Text("fo"), false), "Zm8=");
        assert_eq!(namespace_btoa(BtoaInput::Text("foo"), false), "Zm9v");
        assert_eq!(namespace_btoa(BtoaInput::Text("f"), true), "Zg");
        assert_eq!(
            namespace_btoa(BtoaInput::Bytes(&[0xfb, 0xff]), false),
            "+/8="
        );
        assert_eq!(namespace_btoa(BtoaInput::Bytes(&[0xfb, 0xff]), true), "-_8");
        assert_eq!(namespace_btoa(BtoaInput::Text("é"), false), "w6k=");
    }

    #[test]
    fn namespace_atob_is_lenient() {
        let decode = |text: &str| namespace_atob(&[JsArgument::Str(text)]).unwrap();
        assert_eq!(decode("Zm9v"), "foo");
        assert_eq!(decode("Zg=="), "f");
        assert_eq!(decode("Zm8"), "fo");
        assert_eq!(decode("Zm9vY"), "foo");
        assert_eq!(decode("Zm9v!Zm9v"), "foo");
        assert_eq!(
            namespace_atob(&[JsArgument::Str("Zg=="), JsArgument::Bool(true)]).unwrap(),
            "f"
        );
        assert_eq!(decode_lenient("-_8", true), [0xfb, 0xff]);
        assert_eq!(decode_lenient("-_8", false), Vec::<u8>::new());
        assert_eq!(decode_lenient("Zg=x", true), [b'f']);
        assert!(matches!(namespace_atob(&[]), Err(ScriptException::Type(_))));
        assert!(matches!(
            namespace_atob(&[JsArgument::Other]),
            Err(ScriptException::Type(_))
        ));
        assert!(matches!(
            namespace_atob(&[JsArgument::Str("Zg"), JsArgument::Str("yes")]),
            Err(ScriptException::Type(_))
        ));
    }

    #[test]
    fn global_atob_is_strict() {
        let decode = |text: &str| global_atob(Some(JsArgument::Str(text)));
        assert_eq!(decode(""), Ok(String::new()));
        assert_eq!(decode("Zm9v"), Ok("foo".to_owned()));
        assert_eq!(decode("Zg=="), Ok("f".to_owned()));
        assert_eq!(decode("Zm8="), Ok("fo".to_owned()));
        // Unused low bits are not checked; bytes come back as Latin-1 characters.
        assert_eq!(decode("QR=="), Ok("A".to_owned()));
        assert_eq!(decode("/w=="), Ok("\u{ff}".to_owned()));
        for bad in [
            "Zg", "Zm9", "Zm 9", "Zm9v\n", "Zg==Zm9v", "Z===", "=Zm9", "Zm=v", "x=x=", "-_8=",
            "Zm9é",
        ] {
            let error = decode(bad).unwrap_err();
            assert!(
                matches!(&error, ScriptException::Named { name, .. } if name == INVALID_CHARACTER_ERROR),
                "{bad}: {error}"
            );
        }
        assert!(matches!(global_atob(None), Err(ScriptException::Type(_))));
        assert!(matches!(
            global_atob(Some(JsArgument::Other)),
            Err(ScriptException::Type(_))
        ));
        assert!(matches!(
            global_atob(Some(JsArgument::Bool(true))),
            Err(ScriptException::Type(_))
        ));
    }

    #[test]
    fn global_btoa_takes_latin1_only() {
        assert_eq!(global_btoa(Some("\u{ff}")).unwrap(), "/w==");
        assert!(matches!(
            global_btoa(Some("\u{100}")),
            Err(ScriptException::Type(_))
        ));
        assert!(matches!(global_btoa(None), Err(ScriptException::Type(_))));
    }

    #[test]
    fn timer_delays() {
        assert_eq!(timer_delay(true, Some(15.9)), Ok(15));
        assert_eq!(timer_delay(true, Some(-1.0)), Ok(0));
        assert_eq!(timer_delay(true, Some(f64::NAN)), Ok(0));
        assert_eq!(timer_delay(true, None), Ok(0));
        assert!(timer_delay(false, Some(1.0)).is_err());
    }

    #[test]
    fn read_file_encoding() {
        assert!(read_file_returns_text(EncodingArgument::Str("utf8")));
        assert!(read_file_returns_text(EncodingArgument::Str("utf-8")));
        for raw in [
            EncodingArgument::Str("UTF8"),
            EncodingArgument::Str("latin1"),
            EncodingArgument::Other,
            EncodingArgument::Missing,
        ] {
            assert!(!read_file_returns_text(raw));
        }
    }

    #[test]
    fn builtin_specifiers() {
        assert_eq!(
            builtin_module("@cw/fusion"),
            Some(BuiltinModule::Api {
                namespace: None,
                deprecated: false
            })
        );
        assert_eq!(
            builtin_module("@cw/fusion/automation/cam"),
            Some(BuiltinModule::Api {
                namespace: Some("cam".into()),
                deprecated: false
            })
        );
        assert_eq!(
            builtin_module("@cw/fas/core"),
            Some(BuiltinModule::Api {
                namespace: Some("core".into()),
                deprecated: true
            })
        );
        assert_eq!(
            builtin_module("fs/promises"),
            Some(BuiltinModule::FsPromises)
        );
        assert_eq!(builtin_module("@cw/fusion/other"), None);
        assert_eq!(builtin_module("./local"), None);
        assert_eq!(
            check_imports(["@cw/fas", "fs"]),
            ImportCheck {
                deprecation_warning: true,
                conflict: false
            }
        );
        assert!(check_imports(["@cw/fas/core", "@cw/fusion/automation"]).conflict);
        assert_eq!(
            check_imports(["@cw/fusion"]),
            ImportCheck {
                deprecation_warning: false,
                conflict: false
            }
        );
    }

    #[test]
    fn parameters_and_result_must_be_objects() {
        assert!(check_json_object("{}", RuntimeErrorCode::InvalidResult).is_ok());
        let error = check_json_object("[1]", RuntimeErrorCode::InvalidResult).unwrap_err();
        assert!(error.to_string().starts_with("INVALIDRESULT: "));
        assert!(check_json_object("nope", RuntimeErrorCode::InvalidParameters).is_err());
        assert_eq!(
            RuntimeErrorCode::GetLastError.exception_text("3 : bad"),
            "GETLASTERROR: 3 : bad"
        );
    }
}

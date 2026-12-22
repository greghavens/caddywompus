//! The failure protocol (§2.3) and the engine status table (§24.1.1).
//!
//! A failing call returns an error and changes nothing. Errors carry a code and a
//! text:
//!
//! - code **1** — engine failure: the text reads `Error: <SYMBOL>: <message>`, where
//!   `<SYMBOL>` is the status symbol of the failure (`UNKNOWN` for numbers outside
//!   0–23) and `<message>` the specific message, or the symbol's fixed description
//!   when there is none;
//! - code **2** — internal validation failure (missing document, object id 0, a query
//!   that could not be built, an operation that produced no result);
//! - code **3** — caller error (argument out of range, empty required string,
//!   permission denied).
//!
//! In script bindings the raised error message is the decimal code, a space, `: `,
//! then the text — e.g. `3 : <text>` or `1 : Error: <SYMBOL>: …`.
//!
//! Batch creators name the failing item as `name[i]` with a zero-based index
//! (`centers[3]`, `values[0]`, `positions[2]`, `vertices[1]`); a problem with an
//! argument common to all items carries no index.

/// The API error code of an [`EcadError`].
pub mod code {
    /// Engine failure: an engine call returned a non-zero status (§2.3).
    pub const ENGINE: i32 = 1;
    /// Internal validation failure: missing document, object id 0, query could not be
    /// created, null engine result (§2.3).
    pub const VALIDATION: i32 = 2;
    /// Caller error: argument out of range, empty required string, permission denied
    /// (§2.3).
    pub const CALLER: i32 = 3;
}

/// The §24.1.1 engine status table: the 24 symbols in their API numeric order.
///
/// An engine failure maps any number outside 0–23 to the symbol `UNKNOWN` (see
/// [`EngineStatus::symbol`]). `DESIGNCHANGETRANSACIONREQUIRED` and
/// `INVALIADAPTERTYPE` are spelled exactly as the API spells them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum EngineStatus {
    /// 0.
    Success = 0,
    /// 1.
    NotImpl = 1,
    /// 2.
    InvalidParam = 2,
    /// 3.
    InvalidCast = 3,
    /// 4.
    InvalidImpObject = 4,
    /// 5. (spelled `INVALIADAPTERTYPE` in the API)
    InvalidAdapterType = 5,
    /// 6.
    BufferTooSmall = 6,
    /// 7.
    GenericException = 7,
    /// 8.
    CouldNotLoadLibrary = 8,
    /// 9.
    CouldNotFindLibraryExport = 9,
    /// 10.
    NoResultAvailable = 10,
    /// 11.
    IncompatibleBinaryVersion = 11,
    /// 12.
    AppInstanceAlreadyExists = 12,
    /// 13.
    EmptyNameNotAllowed = 13,
    /// 14.
    PartDeviceNotFound = 14,
    /// 15.
    PartDeviceSetNotFound = 15,
    /// 16.
    GateNameNotFound = 16,
    /// 17.
    InvalidArgumentType = 17,
    /// 18.
    OutOfRange = 18,
    /// 19.
    ArgumentOutOfRange = 19,
    /// 20.
    InvalidRotationAngle = 20,
    /// 21.
    NoParentDocument = 21,
    /// 22.
    ParentDocumentMismatch = 22,
    /// 23. (spelled `DESIGNCHANGETRANSACIONREQUIRED` in the API)
    DesignChangeTransacionRequired = 23,
}

impl EngineStatus {
    /// The member for an API numeric value; `None` for numbers outside 0–23, which
    /// reads as `UNKNOWN` (§24.1.1).
    #[must_use]
    pub fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Success),
            1 => Some(Self::NotImpl),
            2 => Some(Self::InvalidParam),
            3 => Some(Self::InvalidCast),
            4 => Some(Self::InvalidImpObject),
            5 => Some(Self::InvalidAdapterType),
            6 => Some(Self::BufferTooSmall),
            7 => Some(Self::GenericException),
            8 => Some(Self::CouldNotLoadLibrary),
            9 => Some(Self::CouldNotFindLibraryExport),
            10 => Some(Self::NoResultAvailable),
            11 => Some(Self::IncompatibleBinaryVersion),
            12 => Some(Self::AppInstanceAlreadyExists),
            13 => Some(Self::EmptyNameNotAllowed),
            14 => Some(Self::PartDeviceNotFound),
            15 => Some(Self::PartDeviceSetNotFound),
            16 => Some(Self::GateNameNotFound),
            17 => Some(Self::InvalidArgumentType),
            18 => Some(Self::OutOfRange),
            19 => Some(Self::ArgumentOutOfRange),
            20 => Some(Self::InvalidRotationAngle),
            21 => Some(Self::NoParentDocument),
            22 => Some(Self::ParentDocumentMismatch),
            23 => Some(Self::DesignChangeTransacionRequired),
            _ => None,
        }
    }

    /// The symbol shown for an API numeric value: the §24.1.1 symbol
    /// for 0–23, `UNKNOWN` otherwise.
    #[must_use]
    pub fn symbol(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(Self::Success) => "SUCCESS",
            Some(Self::NotImpl) => "NOTIMPLEMENTED",
            Some(Self::InvalidParam) => "INVALIDPARAM",
            Some(Self::InvalidCast) => "INVALIDCAST",
            Some(Self::InvalidImpObject) => "INVALIDIMPOBJECT",
            Some(Self::InvalidAdapterType) => "INVALIADAPTERTYPE",
            Some(Self::BufferTooSmall) => "BUFFERTOOSMALL",
            Some(Self::GenericException) => "GENERICEXCEPTION",
            Some(Self::CouldNotLoadLibrary) => "COULDNOTLOADLIBRARY",
            Some(Self::CouldNotFindLibraryExport) => "COULDNOTFINDLIBRARYEXPORT",
            Some(Self::NoResultAvailable) => "NORESULTAVAILABLE",
            Some(Self::IncompatibleBinaryVersion) => "INCOMPATIBLEBINARYVERSION",
            Some(Self::AppInstanceAlreadyExists) => "APPINSTANCEALREADYEXISTS",
            Some(Self::EmptyNameNotAllowed) => "EMPTYNAMENOTALLOWED",
            Some(Self::PartDeviceNotFound) => "PARTDEVICENOTFOUND",
            Some(Self::PartDeviceSetNotFound) => "PARTDEVICESETNOTFOUND",
            Some(Self::GateNameNotFound) => "GATENAMENOTFOUND",
            Some(Self::InvalidArgumentType) => "INVALIDARGUMENTTYPE",
            Some(Self::OutOfRange) => "OUTOFRANGE",
            Some(Self::ArgumentOutOfRange) => "ARGUMENTOUTOFRANGE",
            Some(Self::InvalidRotationAngle) => "INVALIDROTATIONANGLE",
            Some(Self::NoParentDocument) => "NOPARENTDOCUMENT",
            Some(Self::ParentDocumentMismatch) => "PARENTDOCUMENTMISMATCH",
            Some(Self::DesignChangeTransacionRequired) => "DESIGNCHANGETRANSACIONREQUIRED",
            None => "UNKNOWN",
        }
    }

    /// The fixed description of a status, used when a failure carries no specific
    /// message: one per numbered symbol; numbers outside 0–23 (`UNKNOWN`) get the
    /// unknown-error text.
    #[must_use]
    pub fn default_message(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(Self::Success) => "the operation succeeded",
            Some(Self::NotImpl) => "the operation is not implemented",
            Some(Self::InvalidParam) => "an invalid parameter was passed",
            Some(Self::InvalidCast) => "an invalid cast was attempted",
            Some(Self::InvalidImpObject) => "an invalid import object was passed",
            Some(Self::InvalidAdapterType) => "an invalid adapter type was passed",
            Some(Self::BufferTooSmall) => "the buffer is too small",
            Some(Self::GenericException) => "a generic exception occurred",
            Some(Self::CouldNotLoadLibrary) => "the library could not be loaded",
            Some(Self::CouldNotFindLibraryExport) => "the library export could not be found",
            Some(Self::NoResultAvailable) => "no result is available",
            Some(Self::IncompatibleBinaryVersion) => "the binary version is incompatible",
            Some(Self::AppInstanceAlreadyExists) => "the application instance already exists",
            Some(Self::EmptyNameNotAllowed) => "an object name must not be empty",
            Some(Self::PartDeviceNotFound) => "the part device was not found",
            Some(Self::PartDeviceSetNotFound) => "the part device set was not found",
            Some(Self::GateNameNotFound) => "the gate name was not found",
            Some(Self::InvalidArgumentType) => "an invalid argument type was passed",
            Some(Self::OutOfRange) => "the value is out of range",
            Some(Self::ArgumentOutOfRange) => "the argument is out of range",
            Some(Self::InvalidRotationAngle) => "the angle must be 0, 90, 180 or 270 degrees",
            Some(Self::NoParentDocument) => "there is no parent document",
            Some(Self::ParentDocumentMismatch) => "the parent document does not match",
            Some(Self::DesignChangeTransacionRequired) => {
                "changing a design document needs an open design-change transaction"
            }
            None => "an unknown error occurred",
        }
    }
}

/// The API last-error of a failing call (§2.3): a numeric code (1 engine, 2 internal
/// validation, 3 caller error), the failure text and, for failures that have one, a
/// machine-readable identity such as `net.point_twice` or `name.forbidden_char`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadError {
    code: i32,
    text: String,
    kind: Option<&'static str>,
}

impl EcadError {
    /// Builds an error with an explicit code and text.
    #[must_use]
    pub fn new(code: i32, text: impl Into<String>) -> Self {
        Self {
            code,
            text: text.into(),
            kind: None,
        }
    }

    /// A caller error (code 3) carrying the machine-readable identity `kind`
    /// (e.g. `net.no_route`) next to its text.
    #[must_use]
    pub fn caller_kind(kind: &'static str, text: impl Into<String>) -> Self {
        Self {
            kind: Some(kind),
            ..Self::caller(text)
        }
    }

    /// The machine-readable identity of the failure, when it has one.
    #[must_use]
    pub fn kind(&self) -> Option<&'static str> {
        self.kind
    }

    /// A caller error (code 3): argument out of range, empty required string,
    /// permission denied (§2.3).
    #[must_use]
    pub fn caller(text: impl Into<String>) -> Self {
        Self::new(code::CALLER, text)
    }

    /// An internal validation failure (code 2): missing document, object id 0, query
    /// could not be created, null engine result (§2.3).
    #[must_use]
    pub fn validation(text: impl Into<String>) -> Self {
        Self::new(code::VALIDATION, text)
    }

    /// An engine failure (code 1) with the text `Error: <SYMBOL>: <message>`
    /// (§2.3): the specific message when there is one, otherwise the fixed
    /// per-status description of §24.1.1.
    #[must_use]
    pub fn engine(status: i32, engine_message: Option<&str>) -> Self {
        let message = engine_message
            .map(str::to_owned)
            .unwrap_or_else(|| EngineStatus::default_message(status).to_owned());
        Self::new(
            code::ENGINE,
            format!("Error: {}: {}", EngineStatus::symbol(status), message),
        )
    }

    /// The catastrophic-failure error: code 1 with the fixed text (§2.3).
    #[must_use]
    pub fn catastrophic() -> Self {
        Self::new(code::ENGINE, "catastrophic error")
    }

    /// The numeric API error code (§2.3).
    #[must_use]
    pub fn code(&self) -> i32 {
        self.code
    }

    /// The failure text (§2.3).
    #[must_use]
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The Python mapping of §2.3: the decimal code, a space, `: `, then the text
    /// (e.g. `3 : <text>`, `1 : Error: <SYMBOL>: …`).
    #[must_use]
    pub fn python_message(&self) -> String {
        format!("{} : {}", self.code, self.text)
    }

    /// The `name[i]` label a batch creator puts in its error message (§2.3), e.g.
    /// `centers[3]`, `values[0]`, `positions[2]`, `vertices[1]` — zero-based.
    #[must_use]
    pub fn item_label(name: &str, index: usize) -> String {
        format!("{name}[{index}]")
    }
}

impl std::fmt::Display for EcadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.text)
    }
}

impl std::error::Error for EcadError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_follow_the_protocol() {
        assert_eq!(EcadError::caller("bad argument").code(), 3);
        assert_eq!(EcadError::validation("missing document").code(), 2);
        assert_eq!(EcadError::engine(2, None).code(), 1);
        assert_eq!(EcadError::catastrophic().code(), 1);
    }

    #[test]
    fn engine_text_is_symbol_colon_message() {
        // No specific message: the fixed description.
        assert_eq!(
            EcadError::engine(20, None).text(),
            "Error: INVALIDROTATIONANGLE: the angle must be 0, 90, 180 or 270 degrees"
        );
        // Engine-supplied message wins.
        assert_eq!(
            EcadError::engine(18, Some("value 99 not allowed")).text(),
            "Error: OUTOFRANGE: value 99 not allowed"
        );
        // Unknown symbol for numbers outside 0-23.
        assert_eq!(
            EcadError::engine(24, None).text(),
            "Error: UNKNOWN: an unknown error occurred"
        );
        assert_eq!(
            EcadError::engine(-1, None).text(),
            "Error: UNKNOWN: an unknown error occurred"
        );
    }

    #[test]
    fn symbol_table_covers_0_to_23_and_maps_out_of_range_to_unknown() {
        assert_eq!(EngineStatus::symbol(0), "SUCCESS");
        assert_eq!(EngineStatus::symbol(5), "INVALIADAPTERTYPE");
        assert_eq!(EngineStatus::symbol(13), "EMPTYNAMENOTALLOWED");
        assert_eq!(EngineStatus::symbol(20), "INVALIDROTATIONANGLE");
        assert_eq!(EngineStatus::symbol(23), "DESIGNCHANGETRANSACIONREQUIRED");
        assert_eq!(EngineStatus::symbol(24), "UNKNOWN");
        assert_eq!(EngineStatus::from_i32(24), None);
        assert_eq!(
            EngineStatus::from_i32(23),
            Some(EngineStatus::DesignChangeTransacionRequired)
        );
    }

    #[test]
    fn python_message_leads_with_the_decimal_code() {
        assert_eq!(
            EcadError::caller("empty required string").python_message(),
            "3 : empty required string"
        );
        assert_eq!(
            EcadError::engine(20, None).python_message(),
            "1 : Error: INVALIDROTATIONANGLE: the angle must be 0, 90, 180 or 270 degrees"
        );
    }

    #[test]
    fn batch_item_labels_are_zero_based() {
        assert_eq!(EcadError::item_label("centers", 3), "centers[3]");
        assert_eq!(EcadError::item_label("values", 0), "values[0]");
        assert_eq!(EcadError::item_label("positions", 2), "positions[2]");
        assert_eq!(EcadError::item_label("vertices", 1), "vertices[1]");
    }

    #[test]
    fn caller_kind_keeps_code_3_and_exposes_the_identity() {
        let err = EcadError::caller_kind("net.no_route", "no path joins the pins");
        assert_eq!(err.code(), 3);
        assert_eq!(err.kind(), Some("net.no_route"));
        assert_eq!(err.text(), "no path joins the pins");
        assert_eq!(EcadError::caller("plain").kind(), None);
        assert_eq!(EcadError::engine(2, None).kind(), None);
    }

    #[test]
    fn display_is_the_text() {
        let err = EcadError::validation("object id 0");
        assert_eq!(err.to_string(), "object id 0");
    }
}

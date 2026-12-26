//! Error model of the feature layer: the `getLastError` record, the failure enum and the
//! call-scope lock that clears the record.
//!
//! A failed call returns false/null/empty string AND records a last error carrying a numeric
//! generic error code, an English message and the failure site's source location
//! (§1.2, §24.7). Codes: **2** (`InternalValidationError`) for failed internal sanity checks
//! and **3** (`BadApiCallError`) for caller mistakes; the rest of the generic-error set is
//! modelled for completeness. The sink is thread-local (one record per thread):
//! an outermost call clears it before the member runs, nested calls do not, and reading it
//! does not clear it.
//!
//! Logging an error replaces the record with the new code and text, except that when the current
//! record has code 3 and the new code is not 3, the code-3 record is kept — so an inner
//! setter's code-3 failure survives an outer member's own internal code-2 error.
//!
//! The stored description is the failure's message verbatim (no code prefix, no source
//! location). Code-2 sites use the `InternalValidationError : <condition>` shape; code-3
//! sites carry a short sentence naming the bad argument or state. The wording is our own.

use std::cell::{Cell, RefCell};

/// The generic error codes the feature layer reports
/// them through `getLastError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FeatureErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — the code logged for any C++ exception other than the API's
    /// own error exception (its `what()` text) and for any other exception (a fixed
    /// generic text).
    UnexpectedError = 1,
    /// An internal sanity check failed: a stored member is unexpectedly empty, a cast to the
    /// implementation object fails, a request object cannot be made, an internal setter
    /// fails while `createInput` fills a new input.
    InternalValidationError = 2,
    /// A caller mistake: null or wrong-kind argument, index out of range, invalid enum
    /// value, wrong state. The dominant user-facing failure of the layer.
    BadApiCallError = 3,
    /// The underlying object no longer exists.
    UnderlyingObjectDeletedError = 4,
    /// The operation failed.
    OperationFailed = 5,
    /// An expression error.
    ExpressionError = 6,
    /// Invalid geometry.
    InvalidGeometryError = 7,
    /// A failure specific to the class.
    ClassSpecificError = 100,
    /// A failure specific to the function.
    FunctionSpecificError = 200,
}

/// One recorded failure: the code, the English message and the source location carried by
/// the raised API error. The description `getLastError` fills is the message alone;
/// the source file and line are kept alongside it and are not part of the description.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LastErrorRecord {
    code: FeatureErrorCode,
    message: String,
    source_file: Option<&'static str>,
    source_line: Option<u32>,
}

impl LastErrorRecord {
    /// The shared "no error" record (code 0, empty description).
    #[must_use]
    pub const fn none() -> Self {
        Self {
            code: FeatureErrorCode::Ok,
            message: String::new(),
            source_file: None,
            source_line: None,
        }
    }

    /// The numeric code.
    #[must_use]
    pub const fn code(&self) -> FeatureErrorCode {
        self.code
    }

    /// The English message; this is what `getLastError` fills into the description string.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The failure site's source file, when the failure modelled a source location.
    #[must_use]
    pub const fn source_file(&self) -> Option<&'static str> {
        self.source_file
    }

    /// The failure site's source line, when known.
    #[must_use]
    pub const fn source_line(&self) -> Option<u32> {
        self.source_line
    }
}

thread_local! {
    static LAST_ERROR: RefCell<LastErrorRecord> = const { RefCell::new(LastErrorRecord::none()) };
    static CALL_DEPTH: Cell<u32> = const { Cell::new(0) };
}

/// Resets the thread's last-error record to the shared "no error" record (code 0, empty
/// description). `ClientCallScopedLock` runs this at the outermost API call of a thread.
pub fn clear_last_error() {
    LAST_ERROR.with(|record| *record.borrow_mut() = LastErrorRecord::none());
}

/// Reads the thread's last-error record. The read does not clear it (the original opens
/// `getLastError`'s lock with "clear on entry" off), so two reads in a row return the same
/// code and text.
#[must_use]
pub fn get_last_error() -> LastErrorRecord {
    LAST_ERROR.with(|record| record.borrow().clone())
}

/// Logs an error: replaces the record with the new code and text, except that when the current
/// record has code 3 and the new code is not 3, the code-3 record is kept.
pub fn log_error(message: impl Into<String>, code: FeatureErrorCode) {
    log_error_at(message, code, None, None);
}

/// [`log_error`] with the failure site's source location. The stored description stays the
/// message alone — the source file and line are not stored in it.
pub fn log_error_at(
    message: impl Into<String>,
    code: FeatureErrorCode,
    source_file: Option<&'static str>,
    source_line: Option<u32>,
) {
    let message = message.into();
    LAST_ERROR.with(|record| {
        let mut record = record.borrow_mut();
        let keeps_inner = record.code() == FeatureErrorCode::BadApiCallError
            && code != FeatureErrorCode::BadApiCallError;
        if !keeps_inner {
            *record = LastErrorRecord {
                code,
                message,
                source_file,
                source_line,
            };
        }
    });
}

/// Records a [`FeatureError`] into the sink (message, code and the modelled source
/// location).
pub fn record_feature_error(error: &FeatureError) {
    let (file, line) = error.source();
    log_error_at(error.message(), error.code(), file.map(|file| file.0), line);
}

/// One API call's `ClientCallScopedLock`: at the outermost call of a thread (no API call
/// already on the thread's call stack) it resets the last-error record before the member
/// runs; nested API calls made by the implementation itself do not reset it. A successful
/// outermost call therefore clears an earlier error.
///
/// The guard is thread-bound (finding 11): the `CALL_DEPTH` counter it maintains on drop
/// is a thread local, so a guard moved to another thread would decrement the wrong
/// thread's depth and leave the entering thread's depth stuck above zero — every later
/// call on that thread would then look "nested" and never reset the last error. The
/// `PhantomData<*const ()>` marker makes the guard `!Send` and `!Sync`, so the borrow
/// checker refuses the move; the probe in the test module turns a regression (the marker
/// removed, or a manual `Send` impl added) into a compile error.
#[derive(Debug)]
pub struct CallScope(std::marker::PhantomData<*const ()>);

impl CallScope {
    /// Opens a call scope. The returned guard must be kept alive for the duration of the
    /// member call, on the thread that entered.
    #[must_use]
    pub fn enter() -> Self {
        let outermost = CALL_DEPTH.with(|depth| {
            let value = depth.get();
            depth.set(value + 1);
            value == 0
        });
        if outermost {
            clear_last_error();
        }
        Self(std::marker::PhantomData)
    }
}

impl Drop for CallScope {
    fn drop(&mut self) {
        CALL_DEPTH.with(|depth| depth.set(depth.get().saturating_sub(1)));
    }
}

/// Runs program code a host hands control to (a script's entry point, an event handler)
/// with no member call open on this thread: the program's own API calls are then outermost
/// calls that clear the last error, even when the host itself was reached through a member
/// call (a script started by another script). The open calls are restored afterwards.
pub fn outside_member_calls<R>(body: impl FnOnce() -> R) -> R {
    struct Restore(u32);
    impl Drop for Restore {
        fn drop(&mut self) {
            CALL_DEPTH.with(|depth| depth.set(self.0));
        }
    }
    let saved = CALL_DEPTH.with(|depth| depth.replace(0));
    let _restore = Restore(saved);
    body()
}

/// The API boundary of a public member call (finding 12): owns the call-scope entry and
/// the error recording. The member runs inside a [`CallScope`] — an outermost call clears
/// the last-error record before the member runs, nested calls do not — and a failed member
/// records its error into the sink, so [`get_last_error`] reflects the failure without the
/// caller bridging the returned `Err`. A successful outermost call clears an earlier error
/// (the scope's entry reset), leaving the sink empty.
pub fn call_member<R, F>(member: F) -> Result<R, FeatureError>
where
    F: FnOnce() -> Result<R, FeatureError>,
{
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        record_feature_error(error);
    }
    result
}

/// Failure of a feature-layer member, as the failure sites of §24.7 raise
/// it: `code()` gives the Fusion error code, `message()` the English diagnostic, `source()`
/// the modelled failure-site file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FeatureError {
    /// `item(index)` at or above `count`: the index is compared as unsigned, so `SIZE_MAX`
    /// behaves like any other out-of-range value. Code 3.
    BadIndex,
    /// A list slot that holds no live feature. Code 2.
    EmptySlot,
    /// `itemByName` with a null name pointer. Code 3.
    NullName,
    /// The roll-back gate: the feature has no timeline object (direct design) or the
    /// timeline marker is not immediately before the feature. Code 3.
    NotRolledBack,
    /// The roll-back gate: the feature is rolled back but suppressed. Code 3 (the message
    /// asks to unsuppress it).
    Suppressed,
    /// A null object argument (ValueInput, entity, collection, input object, occurrence).
    /// Code 3.
    NullArgument(&'static str),
    /// A rejected argument value. Code 3.
    InvalidArgument(&'static str),
    /// An enum value outside its stated numeric range. Code 3.
    EnumOutOfRange(&'static str),
    /// An extent member reached through a feature of a kind the member does not handle
    /// ("not supported"). Code 3.
    ExtentNotSupported,
    /// An extent object whose feature's current extent is no longer this kind (the object
    /// is stale for that extrude, hole, draft or revolve feature). Code 3.
    StaleExtent,
    /// A failed creation/edit request: code 3 carrying the request's status text where the
    /// builder passes it through (circular pattern, extrude, hole, delete/dissolve/
    /// suppress, form, custom-feature dependencies, derive break-link).
    RequestFailed(&'static str),
    /// A failed creation/edit request whose status text was produced at runtime — the
    /// builder's status string at execution time (a failed compute, a dependency check, a
    /// health key built from the request's result). Code 3 carrying the runtime text.
    RequestFailedRuntime(String),
    /// A zero-length vector tested for perpendicularity: the settled class-specific
    /// failure (code 100) — Fusion refuses the test with a class-specific error instead of
    /// returning a result.
    ZeroLengthPerpendicular,
    /// A class-specific error raised by a member outside the zero-length test: the settled
    /// code-100 `ClassSpecificError` carry, e.g. the string `ValueInput` comparison in the
    /// variable-radius sorted-insert helper (reading a string `ValueInput` as a real
    /// raises code 100 and leaves the result at its initial `-1.0`, m-z §16.4). The payload
    /// is the modelled diagnostic.
    ClassSpecificError(&'static str),
    /// An expression failed to parse, type-check or evaluate: code 6 (`ExpressionError`).
    Expression(String),
    /// An internal sanity check failed. Code 2.
    InternalValidation(&'static str),
    /// A null pointer argument on the static-factory argument-map path (null distance,
    /// null entity or null offset in a factory). Code 2.
    FactoryNullArgument(&'static str),
    /// Any other C++ exception: code 1 with the exception's text.
    Unexpected(&'static str),
}

impl FeatureError {
    /// The Fusion error code this failure maps to.
    #[must_use]
    pub const fn code(&self) -> FeatureErrorCode {
        match self {
            Self::BadIndex
            | Self::NullName
            | Self::NotRolledBack
            | Self::Suppressed
            | Self::NullArgument(_)
            | Self::InvalidArgument(_)
            | Self::EnumOutOfRange(_)
            | Self::ExtentNotSupported
            | Self::StaleExtent
            | Self::RequestFailed(_)
            | Self::RequestFailedRuntime(_) => FeatureErrorCode::BadApiCallError,
            Self::ZeroLengthPerpendicular | Self::ClassSpecificError(_) => {
                FeatureErrorCode::ClassSpecificError
            }
            Self::EmptySlot | Self::InternalValidation(_) | Self::FactoryNullArgument(_) => {
                FeatureErrorCode::InternalValidationError
            }
            Self::Expression(_) => FeatureErrorCode::ExpressionError,
            Self::Unexpected(_) => FeatureErrorCode::UnexpectedError,
        }
    }

    /// The English diagnostic, in our own wording. Code-2 failures carry the
    /// `InternalValidationError : <condition>` shape.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::BadIndex => "Index is outside the collection".to_owned(),
            Self::EmptySlot => {
                "InternalValidationError : list slot holds no live feature".to_owned()
            }
            Self::NullName => "Invalid parameter name".to_owned(),
            Self::NotRolledBack => "Feature is not rolled back".to_owned(),
            Self::Suppressed => "Feature is suppressed; unsuppress it first".to_owned(),
            Self::NullArgument(name) => format!("Invalid parameter {name}"),
            Self::InvalidArgument(name) => format!("Invalid argument {name}"),
            Self::EnumOutOfRange(name) => format!("Enum value out of range: {name}"),
            Self::ExtentNotSupported => {
                "Extent member is not supported for this feature".to_owned()
            }
            Self::StaleExtent => "Extent definition is stale for this feature".to_owned(),
            Self::RequestFailed(text) => (*text).to_owned(),
            Self::RequestFailedRuntime(text) => text.clone(),
            Self::ZeroLengthPerpendicular => {
                "zero-length vectors cannot be tested for perpendicularity".to_owned()
            }
            Self::ClassSpecificError(text) => (*text).to_owned(),
            Self::Expression(cond) => format!("Expression error: {cond}"),
            Self::InternalValidation(cond) => format!("InternalValidationError : {cond}"),
            Self::FactoryNullArgument(name) => {
                format!("InternalValidationError : {name} is null")
            }
            Self::Unexpected(text) => (*text).to_owned(),
        }
    }

    /// The failure-site file of this crate that owns the check (the collection lookup in
    /// `collections.rs`, the rollback and suppression gate in `feature.rs`); line 0 means unset.
    #[must_use]
    pub const fn source(&self) -> (Option<(&'static str, u32)>, Option<u32>) {
        match self {
            Self::BadIndex | Self::EmptySlot | Self::NullName => {
                (Some(("collections.rs", 0)), None)
            }
            Self::NotRolledBack | Self::Suppressed => (Some(("feature.rs", 0)), None),
            _ => (None, None),
        }
    }
}

impl std::fmt::Display for FeatureError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} (code {})", self.message(), self.code() as i32)
    }
}

impl std::error::Error for FeatureError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_settled_split() {
        assert_eq!(
            FeatureError::BadIndex.code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::EmptySlot.code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            FeatureError::NullName.code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::NotRolledBack.code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::Suppressed.code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::NullArgument("occurrence").code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::RequestFailed("status").code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            FeatureError::InternalValidation("mFeature").code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            FeatureError::FactoryNullArgument("distance").code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            FeatureError::Unexpected("boom").code(),
            FeatureErrorCode::UnexpectedError
        );
    }

    #[test]
    fn sink_records_code_message_and_source() {
        clear_last_error();
        log_error_at(
            "Index is outside the collection",
            FeatureErrorCode::BadApiCallError,
            Some("collections.rs"),
            Some(42),
        );
        let record = get_last_error();
        assert_eq!(record.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(record.message(), "Index is outside the collection");
        assert_eq!(record.source_file(), Some("collections.rs"));
        assert_eq!(record.source_line(), Some(42));
        // A second read returns the same record (the read does not clear it).
        assert_eq!(get_last_error(), record);
    }

    #[test]
    fn log_error_keeps_an_inner_code_3_record() {
        clear_last_error();
        log_error("inner failure", FeatureErrorCode::BadApiCallError);
        // An outer member raising its own internal code-2 error keeps the inner code-3 record.
        log_error("outer failure", FeatureErrorCode::InternalValidationError);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), "inner failure");
        // A later code-3 replacement still replaces.
        log_error("another code 3", FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), "another code 3");
    }

    #[test]
    fn outermost_call_clears_and_nested_calls_do_not() {
        clear_last_error();
        log_error("earlier error", FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), "earlier error");
        {
            // An outermost call clears the record before the member runs.
            let _outer = CallScope::enter();
            assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
            assert_eq!(get_last_error().message(), "");
            {
                // A nested call does not clear.
                log_error("inner", FeatureErrorCode::BadApiCallError);
                let _inner = CallScope::enter();
                assert_eq!(get_last_error().message(), "inner");
            }
            assert_eq!(get_last_error().message(), "inner");
        }
        // After the scope the record survives (nothing re-cleared it).
        assert_eq!(get_last_error().message(), "inner");
    }

    #[test]
    fn the_guard_is_thread_bound() {
        // Finding 11: the depth counter is thread-local, so a guard's drop must only
        // ever touch the depth of the thread that entered. A guard entered here and
        // dropped on another thread (what the pre-marker design allowed) would leave
        // this thread's depth stuck above zero; the `*const ()` marker now makes that
        // move a compile error (probed below). The runtime half: a guard's enter and
        // drop move only this thread's counter.
        let scope = CallScope::enter();
        assert_eq!(CALL_DEPTH.with(|depth| depth.get()), 1);
        std::thread::spawn(|| {
            // The spawned thread's own guard moves only its own depth (0 -> 1 -> 0).
            let inner = CallScope::enter();
            assert_eq!(CALL_DEPTH.with(|depth| depth.get()), 1);
            drop(inner);
            assert_eq!(CALL_DEPTH.with(|depth| depth.get()), 0);
        })
        .join()
        .unwrap();
        // The spawned thread's enter/drop left this thread's depth untouched.
        assert_eq!(CALL_DEPTH.with(|depth| depth.get()), 1);
        drop(scope);
        assert_eq!(CALL_DEPTH.with(|depth| depth.get()), 0);
    }

    /// Compile-time probe (finding 11): `CallScope` must stay `!Send`. The trait has
    /// two impls — a blanket one over `()` and one over `SendToken` for every `Send`
    /// type — so the `_` in the qualified path below resolves to `()` only while
    /// `CallScope: !Send`. If the marker is ever removed (or a manual `Send` impl
    /// added), both impls apply, `_` becomes ambiguous, and this fails to compile.
    /// Never called: its only job is to be type-checked.
    #[allow(dead_code)]
    const CALL_SCOPE_IS_NOT_SEND: fn() = || {
        trait AmbiguousIfSend<A> {
            fn probe() {}
        }
        impl<T: ?Sized> AmbiguousIfSend<()> for T {}
        #[allow(dead_code)]
        struct SendToken;
        impl<T: ?Sized + Send> AmbiguousIfSend<SendToken> for T {}
        let _ = <CallScope as AmbiguousIfSend<_>>::probe;
    };

    #[test]
    fn record_feature_error_round_trips() {
        clear_last_error();
        record_feature_error(&FeatureError::BadIndex);
        let record = get_last_error();
        assert_eq!(record.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(record.source_file(), Some("collections.rs"));
    }

    #[test]
    fn the_new_failure_representations_carry_their_codes() {
        // Finding 12: the settled code-100 zero-length perpendicularity failure and the
        // runtime-produced request status text are expressible.
        assert_eq!(
            FeatureError::ZeroLengthPerpendicular.code(),
            FeatureErrorCode::ClassSpecificError
        );
        assert_eq!(
            FeatureError::ZeroLengthPerpendicular.message(),
            "zero-length vectors cannot be tested for perpendicularity"
        );
        let runtime =
            FeatureError::RequestFailedRuntime("the request failed: empty body".to_owned());
        assert_eq!(runtime.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(runtime.message(), "the request failed: empty body");
    }

    #[test]
    fn the_boundary_records_a_failed_call_and_a_success_clears() {
        // Finding 12: a failed public call leaves the last error set without the caller
        // bridging the returned Err; a following successful outermost call clears it.
        clear_last_error();
        log_error("earlier error", FeatureErrorCode::BadApiCallError);
        let failed = call_member(|| -> Result<(), FeatureError> { Err(FeatureError::BadIndex) });
        assert!(failed.is_err());
        // The failure is recorded (the scope's entry cleared the earlier error first).
        let record = get_last_error();
        assert_eq!(record.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(record.message(), "Index is outside the collection");
        // A successful call clears the record.
        let ok = call_member(|| -> Result<(), FeatureError> { Ok(()) });
        assert!(ok.is_ok());
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
        assert_eq!(get_last_error().message(), "");
    }
}

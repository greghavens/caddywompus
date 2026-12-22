//! The embedded CPython interpreter the Python host runs programs in.
//!
//! The interpreter is the pinned CPython built by `scripts/build-cpython.sh`. It is started
//! once per process, on first use, and lives until the process ends.

use std::sync::Once;

use pyo3::prelude::*;

/// The interpreter version the host embeds.
pub const PYTHON_VERSION: (u8, u8, u8) = (3, 14, 7);

static START: Once = Once::new();

/// Starts the interpreter if it is not running yet.
pub fn ensure_started() {
    START.call_once(Python::initialize);
}

/// The running interpreter's version as (major, minor, micro).
#[must_use]
pub fn running_version() -> (u8, u8, u8) {
    ensure_started();
    Python::attach(|py| {
        let info = py.version_info();
        (info.major, info.minor, info.patch)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_embedded_interpreter_is_the_pinned_version() {
        assert_eq!(running_version(), PYTHON_VERSION);
    }
}

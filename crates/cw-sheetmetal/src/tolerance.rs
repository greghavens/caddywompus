//! The sheet-metal tolerance guard window.
//!
//! While sheet-metal face geometry is built, the global point and vector
//! tolerances (the pair used for vector normalisation and zero-length tests)
//! are both narrowed to the kernel `resabs`, and restored afterwards:
//!
//! - entering the window saves the current pair, then sets **both** tolerances
//!   to the current `resabs`, so the window is point = vector = `resabs`;
//! - leaving the window writes the saved pair back;
//! - copying a guard copies its saved pair (no global interaction).
//!
//! The defaults the guard starts from (`1e-10` point, `1e-12` vector) match
//! [`cw_math::tolerance::Tolerance::GLOBAL`] and are replaced by the saved pair
//! before any read, so they are unobservable.
//!
//! Modeling: `cw-math` models the global tolerance as a compile-time constant
//! ([`cw_math::tolerance::Tolerance::GLOBAL`]) with no runtime store, so the
//! guard models the window as a value pair rather than a live global swap —
//! [`SheetMetalTol::saved`] is the restore pair leaving the window writes back
//! (UNCERTAIN SM-7: no predicate inside a sheet-metal callback is measured to
//! observe a changed global). The installed window reads the per-thread kernel
//! `resabs` at construction.

use cw_math::tolerance::{Tolerance, kernel};

/// The sheet-metal tolerance scope guard: a value pair holding the
/// window installed at construction (point = vector = the current `resabs`)
/// and the pair the destructor restores.
///
/// [`Clone`] is a plain copy of the saved
/// pair — the copy carries the same restore pair and observes the same window;
/// there is no additional global interaction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheetMetalTol {
    /// The pair the constructor saved (the destructor writes it back).
    saved: Tolerance,
    /// The pair installed for the window (point = vector = `resabs`).
    installed: Tolerance,
}

impl SheetMetalTol {
    /// Constructs the guard: saves the current global pair and
    /// installs point = vector = `resabs` (both fields read `resabs`
    /// here, once each).
    ///
    /// The saved pair is [`Tolerance::GLOBAL`]: `cw-math` has no runtime store
    /// for the global tolerance (UNCERTAIN SM-7).
    #[must_use]
    pub fn new() -> Self {
        Self {
            saved: Tolerance::GLOBAL,
            installed: Tolerance::new(kernel::resabs(), kernel::resabs()),
        }
    }

    /// The installed window pair — what the predicates inside the window
    /// observe (point = vector = the `resabs` at construction).
    #[must_use]
    pub const fn installed(&self) -> Tolerance {
        self.installed
    }

    /// The saved restore pair — what leaving the window writes back
    /// into the global.
    #[must_use]
    pub const fn saved(&self) -> Tolerance {
        self.saved
    }
}

impl Default for SheetMetalTol {
    fn default() -> Self {
        Self::new()
    }
}

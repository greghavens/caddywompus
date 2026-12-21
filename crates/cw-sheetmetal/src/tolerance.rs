//! §21.6 the SMTK `SheetMetalTol` guard window.
//!
//! `ST::SheetMetalTol` (`1800bb110` ctor, `1800bb170` dtor, `1800b6dd0`
//! `operator=`) is a 16-byte scope guard over the global tolerance struct
//! (`gTol`: point tolerance at +0, vector tolerance at +8 — the `AcGeTol`
//! handed to `AcGeVector3d::normalize` and `isZeroLength`):
//!
//! - the constructor saves the current pair into the object, then sets **both**
//!   fields to a fresh `ASM::get_resabs()` read — one read per field, so the
//!   window is point = vector = `resabs`;
//! - the destructor writes the saved pair back;
//! - `operator=` is a plain 16-byte copy of the saved pair (no global
//!   interaction).
//!
//! The constructor's first two stores are the class's member initializers —
//! `0x3ddb7cdfd9d7bdbb` (`1e-10`, the point default) and `0x3d719799812dea11`
//! (`1e-12`, the vector default) — overwritten by the save before any read;
//! they match [`cw_math::tolerance::Tolerance::GLOBAL`]'s values exactly and
//! are unobservable through the constructor.
//!
//! Two SMTK call sites use the guard: the `SheetMetalFace` constructors
//! (`1800b6aa0`, `1800b6b80`), each wrapping its impl build (`FUN_1800b6f80`)
//! in the window.
//!
//! Modeling: `cw-math` models the global tolerance as a compile-time constant
//! ([`cw_math::tolerance::Tolerance::GLOBAL`]) with no runtime store, so the
//! guard models the window as a value pair rather than a live global swap —
//! [`SheetMetalTol::saved`] is the restore pair the destructor writes back
//! (UNCERTAIN SM-7: no predicate inside a sheet-metal callback is measured to
//! observe a changed global). The installed window reads the per-thread kernel
//! `resabs` at construction.

use cw_math::tolerance::{Tolerance, kernel};

/// The SMTK `SheetMetalTol` scope guard (§21.6): a value pair holding the
/// window installed at construction (point = vector = the current `resabs`)
/// and the pair the destructor restores.
///
/// [`Clone`] mirrors `operator=` (`1800b6dd0`): a plain copy of the saved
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
    /// Constructs the guard (`1800bb110`): saves the current global pair and
    /// installs point = vector = `resabs` (the decompile calls
    /// `ASM::get_resabs()` once per field, so both reads happen here).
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

    /// The saved restore pair — what the destructor (`1800bb170`) writes back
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

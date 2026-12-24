//! The state a body keeps while the closed-form solvers place it.
//!
//! The state records how far the body is still free: its translation is fixed, held to a
//! line through its origin, or free, and its rotation is fixed or free about its origin.
//! The origin `o` (body-local, or world when it is fixed) and the direction `d` of the
//! line are set as constraints are met one after another. The body's transform is its
//! pose.
//!
//! A new state is free in both translation and rotation, with its origin at the body
//! origin. A reset sets the translation and rotation freedom again and clears the
//! state's flag, but keeps the origin.

use crate::geom::V2;

/// The translation freedom: fixed.
pub(super) const TRANSLATION_FIXED: u32 = 0x10;
/// The translation freedom: along a line (set by the point-on-line form, not ported yet).
#[allow(dead_code)]
pub(super) const TRANSLATION_LINE: u32 = 0x20;
/// The translation freedom: free.
pub(super) const TRANSLATION_FREE: u32 = 0x30;
/// The rotation freedom: fixed.
pub(super) const ROTATION_FIXED: u32 = 1;
/// The rotation freedom: free about the origin.
pub(super) const ROTATION_FREE: u32 = 2;

/// A body's placement state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct BodyState {
    /// Set when a solver step leaves the state undecided; the closed-form rotation runs
    /// only while it is clear.
    pub flag: u32,
    /// The translation freedom ([`TRANSLATION_FIXED`], [`TRANSLATION_LINE`] or
    /// [`TRANSLATION_FREE`]).
    pub translation: u32,
    /// The rotation freedom ([`ROTATION_FIXED`] or [`ROTATION_FREE`]).
    pub rotation: u32,
    /// The line direction is fixed in world coordinates.
    pub d_fixed: bool,
    /// The origin is fixed in world coordinates.
    pub o_fixed: bool,
    /// The origin: body-local, or world when [`Self::o_fixed`].
    pub o: V2<f64>,
    /// The line direction.
    pub d: V2<f64>,
}

impl Default for BodyState {
    fn default() -> Self {
        Self {
            flag: 0,
            translation: TRANSLATION_FREE,
            rotation: ROTATION_FREE,
            d_fixed: true,
            o_fixed: false,
            o: V2::new(0.0, 0.0),
            d: V2::new(0.0, 0.0),
        }
    }
}

impl BodyState {
    /// Sets the freedom again: translation fixed when `translation_fixed` or `fixed`,
    /// rotation fixed when `rotation_fixed` or `fixed`. Clears the flag and fixes the
    /// line direction; the origin is kept.
    pub(super) fn reset(&mut self, rotation_fixed: bool, translation_fixed: bool, fixed: bool) {
        self.flag = 0;
        self.d_fixed = true;
        self.translation = if translation_fixed || fixed {
            TRANSLATION_FIXED
        } else {
            TRANSLATION_FREE
        };
        self.rotation = if !rotation_fixed && !fixed {
            ROTATION_FREE
        } else {
            ROTATION_FIXED
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reset_keeps_the_origin() {
        let mut s = BodyState {
            o: V2::new(2.0, 3.0),
            o_fixed: true,
            translation: TRANSLATION_LINE,
            rotation: ROTATION_FIXED,
            flag: 1,
            ..BodyState::default()
        };
        s.reset(false, false, false);
        assert_eq!(s.translation, TRANSLATION_FREE);
        assert_eq!(s.rotation, ROTATION_FREE);
        assert_eq!(s.flag, 0);
        assert_eq!(s.o, V2::new(2.0, 3.0));
        assert!(s.o_fixed);
        s.reset(false, false, true);
        assert_eq!(s.translation, TRANSLATION_FIXED);
        assert_eq!(s.rotation, ROTATION_FIXED);
    }
}

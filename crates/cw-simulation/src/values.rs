//! The core value types of §3: `OptionalDouble`, `AxisMaskDefinition` and
//! `AxisSelectionDefinition`.

use crate::error::{ErrorCode, SimError};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// An immutable value that either holds a double or is empty (§3.1).
///
/// `createByReal` performs no finiteness check: NaN and the infinities are stored
/// as given, and are caught only where a consumer checks finiteness. The server
/// factory builds an empty instance instead when the `value` argument is missing
/// or not of argument type double; that argument-shape rule lives in the binding
/// layer and the typed constructor here has the set shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OptionalDouble {
    pub(crate) value: Option<f64>,
}

impl OptionalDouble {
    /// `create()`: an empty instance.
    #[must_use]
    pub const fn create() -> Self {
        Self { value: None }
    }

    /// `createByReal(value)`: a set instance; no finiteness check.
    #[must_use]
    pub const fn create_by_real(value: f64) -> Self {
        Self { value: Some(value) }
    }

    /// `hasValue`: true if a value is held.
    #[must_use]
    pub const fn has_value(&self) -> bool {
        self.value.is_some()
    }

    /// `value`: the held value.
    ///
    /// # Errors
    /// Code 3 on an empty instance; the message tells the caller to check
    /// `hasValue` first.
    pub fn value(&self) -> Result<f64, SimError> {
        self.value.ok_or_else(|| {
            bad_api("the OptionalDouble is empty; check hasValue before reading value")
        })
    }
}

/// Three independent restriction flags, one each for the X, Y and Z axes (§3.2).
///
/// No combination is documented as invalid at creation time, so all-false is a
/// legal mask; the consumers (constraints, rigid connectors) impose their own
/// "at least one" rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AxisMaskDefinition {
    pub(crate) x: bool,
    pub(crate) y: bool,
    pub(crate) z: bool,
}

impl AxisMaskDefinition {
    /// `create(isConstrainedX, isConstrainedY, isConstrainedZ)`.
    #[must_use]
    pub const fn create(x: bool, y: bool, z: bool) -> Self {
        Self { x, y, z }
    }

    /// `isConstrainedX`.
    #[must_use]
    pub const fn is_constrained_x(&self) -> bool {
        self.x
    }

    /// `isConstrainedY`.
    #[must_use]
    pub const fn is_constrained_y(&self) -> bool {
        self.y
    }

    /// `isConstrainedZ`.
    #[must_use]
    pub const fn is_constrained_z(&self) -> bool {
        self.z
    }

    /// Whether at least one axis is constrained (the consumers' rule).
    #[must_use]
    pub const fn any(&self) -> bool {
        self.x || self.y || self.z
    }

    /// The three flags in X, Y, Z order.
    #[must_use]
    pub const fn flags(self) -> [bool; 3] {
        [self.x, self.y, self.z]
    }
}

/// Three enable flags, one per model axis (X, Y, Z), any subset of which may be
/// on (§3.3). Used for settings that apply to several axes at once.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AxisSelectionDefinition {
    x: bool,
    y: bool,
    z: bool,
}

impl AxisSelectionDefinition {
    /// `create(isXEnabled, isYEnabled, isZEnabled)`.
    #[must_use]
    pub const fn create(x: bool, y: bool, z: bool) -> Self {
        Self { x, y, z }
    }

    /// `isXEnabled`.
    #[must_use]
    pub const fn is_x_enabled(&self) -> bool {
        self.x
    }

    /// `isYEnabled`.
    #[must_use]
    pub const fn is_y_enabled(&self) -> bool {
        self.y
    }

    /// `isZEnabled`.
    #[must_use]
    pub const fn is_z_enabled(&self) -> bool {
        self.z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `OptionalDouble::value` fails with code 3 on an empty instance and returns
    /// the held value otherwise; `createByReal` stores NaN as given (no
    /// finiteness check).
    #[test]
    fn optional_double_rules() {
        let empty = OptionalDouble::create();
        assert!(!empty.has_value());
        let err = empty.value().unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("hasValue"));

        let set = OptionalDouble::create_by_real(2.5);
        assert!(set.has_value());
        assert_eq!(set.value().unwrap(), 2.5);

        // No finiteness check: NaN and the infinities are stored as given.
        let nan = OptionalDouble::create_by_real(f64::NAN);
        assert!(nan.has_value());
        assert!(nan.value().unwrap().is_nan());
        assert!(
            OptionalDouble::create_by_real(f64::INFINITY)
                .value()
                .unwrap()
                .is_infinite()
        );
        assert!(
            OptionalDouble::create_by_real(f64::NEG_INFINITY)
                .value()
                .unwrap()
                .is_infinite()
        );
    }

    /// Every combination is a legal mask at creation time, all-false included;
    /// the flags round-trip.
    #[test]
    fn axis_masks_accept_every_combination() {
        let none = AxisMaskDefinition::create(false, false, false);
        assert!(!none.is_constrained_x() && !none.any());
        let all = AxisMaskDefinition::create(true, true, true);
        assert!(all.is_constrained_x() && all.any());
        let mix = AxisMaskDefinition::create(true, false, true);
        assert_eq!(mix.flags(), [true, false, true]);
        let sel = AxisSelectionDefinition::create(false, true, false);
        assert!(!sel.is_x_enabled() && sel.is_y_enabled() && !sel.is_z_enabled());
    }
}

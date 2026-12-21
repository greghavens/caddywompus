//! Error type of NURBS construction and editing.

use std::fmt;

/// Failure of a NURBS factory, setter or editing operation.
///
/// Argument validation failures carry the argument name as Fusion spells it in its message
/// (`"controlPoints"`, `"degree"`, `"knots"`, `"weights"`, `"startParam"`, `"endParam"`,
/// `"nurbsCurve"`, `"knotsU"`, `"controlPointCountV"`, `"PropertiesV"`, ...). An API layer maps
/// them to Fusion's "bad API call" error code and its `invalid argument <name>` message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NurbsError {
    /// An argument is invalid. The payload is the argument name.
    InvalidArgument(&'static str),
}

impl fmt::Display for NurbsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NurbsError::InvalidArgument(name) => write!(f, "invalid argument {name}"),
        }
    }
}

impl std::error::Error for NurbsError {}

/// Shorthand for an [`NurbsError::InvalidArgument`] result.
#[inline]
pub(crate) fn invalid<T>(name: &'static str) -> Result<T, NurbsError> {
    Err(NurbsError::InvalidArgument(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn message() {
        assert_eq!(
            NurbsError::InvalidArgument("knots").to_string(),
            "invalid argument knots"
        );
    }
}

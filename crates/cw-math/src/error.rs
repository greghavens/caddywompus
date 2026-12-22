//! Error type for the value-type operations of this crate.

use std::fmt;

/// Failure of a point, vector, matrix or bounding-box operation.
///
/// - [`MathError::InvalidArgument`] corresponds to Fusion's argument-validation failure — a
///   message naming the offending argument, reported with Fusion's generic error code.
/// - [`MathError::ZeroLengthParallelTest`] and [`MathError::ZeroLengthPerpendicularTest`]
///   correspond to the class-specific failure Fusion reports when a zero-length vector is
///   tested for parallelism or perpendicularity.
/// - [`MathError::IndexOutOfRange`] is reported for a matrix cell whose flat row-major offset
///   lies outside the matrix. Fusion reaches such cells through unchecked memory access, so it
///   has no defined result there; this crate refuses the access instead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MathError {
    /// An argument is invalid. The payload is the failing argument's name in this crate's API
    /// (for example `"from"`, `"to"`, `"cells"`, `"coordinates"`, `"length_direction"`);
    /// the API layer translates it to the reference's own spelling when reporting.
    InvalidArgument(&'static str),
    /// A parallelism test was asked for with a zero-length vector (this vector or the
    /// argument), which Fusion refuses with a class-specific error.
    ZeroLengthParallelTest,
    /// A perpendicularity test was asked for with a zero-length vector (this vector or the
    /// argument), which Fusion refuses with a class-specific error.
    ZeroLengthPerpendicularTest,
    /// A matrix cell's flat row-major offset (`row · width + column`) is outside the matrix.
    IndexOutOfRange {
        /// Requested row.
        row: usize,
        /// Requested column.
        column: usize,
    },
}

impl fmt::Display for MathError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MathError::InvalidArgument(name) => write!(f, "argument '{name}' is invalid"),
            MathError::ZeroLengthParallelTest => {
                f.write_str("zero-length vectors cannot be tested for parallelism")
            }
            MathError::ZeroLengthPerpendicularTest => {
                f.write_str("zero-length vectors cannot be tested for perpendicularity")
            }
            MathError::IndexOutOfRange { row, column } => {
                write!(f, "matrix cell ({row}, {column}) is out of range")
            }
        }
    }
}

impl std::error::Error for MathError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages() {
        assert_eq!(
            MathError::InvalidArgument("from").to_string(),
            "argument 'from' is invalid"
        );
        assert_eq!(
            MathError::IndexOutOfRange { row: 4, column: 0 }.to_string(),
            "matrix cell (4, 0) is out of range"
        );
    }
}

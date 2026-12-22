//! Error type for the value-type operations of this crate.

use std::fmt;

/// Failure of a point, vector, matrix or bounding-box operation.
///
/// The variants cover this crate's failure classes; the two documented below mirror the
/// documented shared failure classes Fusion reports for its transient geometry, so an API
/// layer can map them to Fusion's error codes and messages. The remaining variants
/// (`SingularMatrix`, `IndexOutOfRange`) are cw-math's own rejections — the reference reports
/// no error for singular affine 3D inversion or the recorded 3D cell operations (`UNCERTAIN.md`
/// items 7 and 9):
///
/// - [`MathError::InvalidArgument`] corresponds to Fusion's argument-validation failure — a
///   message naming the offending argument, reported with Fusion's generic error code (details
///   in the review registry).
/// - [`MathError::ZeroLengthParallelTest`] and [`MathError::ZeroLengthPerpendicularTest`]
///   correspond to the class-specific failure Fusion reports when a zero-length vector is
///   tested for parallelism or perpendicularity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MathError {
    /// An argument is invalid. The payload is the failing argument's name in this crate's API
    /// (for example `"from"`, `"axis"`, `"cells"`, `"coordinates"`, `"length_direction"`);
    /// the API layer translates it to the reference's own spelling when reporting.
    InvalidArgument(&'static str),
    /// A parallelism test was asked for with a zero-length vector (this vector or the
    /// argument), which Fusion refuses with a class-specific error.
    ZeroLengthParallelTest,
    /// A perpendicularity test was asked for with a zero-length vector (this vector or the
    /// argument), which Fusion refuses with a class-specific error.
    ZeroLengthPerpendicularTest,
    /// The matrix is singular and cannot be inverted.
    SingularMatrix,
    /// A matrix cell index is outside the matrix.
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
            MathError::InvalidArgument(name) => write!(f, "invalid argument '{name}'"),
            MathError::ZeroLengthParallelTest => {
                f.write_str("zero-length vectors cannot be tested for parallelism")
            }
            MathError::ZeroLengthPerpendicularTest => {
                f.write_str("zero-length vectors cannot be tested for perpendicularity")
            }
            MathError::SingularMatrix => f.write_str("the matrix is singular"),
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
            "invalid argument 'from'"
        );
        assert_eq!(
            MathError::IndexOutOfRange { row: 4, column: 0 }.to_string(),
            "matrix cell (4, 0) is out of range"
        );
    }
}

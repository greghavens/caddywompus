//! Geometric math foundation for caddywompus.
//!
//! This crate provides the transient geometry value types that every other geometry crate
//! builds on, with the conventions of the public transient-geometry API:
//!
//! - [`Point2`], [`Point3`], [`Vector2`], [`Vector3`]: coordinates in centimetres, angles in
//!   radians.
//! - [`Matrix3`] (2D homogeneous, 3×3) and [`Matrix4`] (3D homogeneous, 4×4). Both use the
//!   column-vector convention (`p' = M · p`) and keep the translation in the last column;
//!   the array export is row-major, with the translation at cells 3/7/11 for [`Matrix4`] and
//!   at cells 2/5 for [`Matrix3`]; the storage is row-major too (`m[row][column]`).
//! - [`BoundingBox2`], [`BoundingBox3`] and [`OrientedBoundingBox3`].
//! - [`tolerance`]: the fixed global geometric tolerance the predicates share (equal point
//!   `1e-10`, equal vector `1e-12`), and the modelling-kernel tolerances (`resabs`, `resnor`,
//!   `resfit`, `resmch`) with their settings, accessors and storage lifetimes.
//! - [`eval`]: the curve and surface evaluator traits ([`CurveEvaluator`],
//!   [`SurfaceEvaluator`]) that the NURBS and analytic-geometry crates implement, with
//!   allocation-free batch evaluation over slices.

#![warn(missing_docs)]

pub mod bbox;
pub mod error;
pub mod eval;
pub mod interval;
pub mod libm;
mod libm_pow;
pub mod matrix3;
pub mod matrix4;
pub mod obb;
pub mod point;
pub mod tolerance;
pub mod vector;

pub use bbox::{BoundingBox2, BoundingBox3};
pub use error::MathError;
pub use eval::{
    CurveDerivatives, CurveEvaluator, CurveEvaluator2, CurveEvaluator3, EvalError,
    SurfaceDerivatives, SurfaceEvaluator,
};
pub use interval::Interval;
pub use matrix3::Matrix3;
pub use matrix4::Matrix4;
pub use obb::OrientedBoundingBox3;
pub use point::{EuclideanPoint, Point2, Point3};
pub use tolerance::Tolerance;
pub use vector::{EuclideanVector, Vector2, Vector3};

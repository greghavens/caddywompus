//! NURBS curves and surfaces for caddywompus.
//!
//! The types match Fusion's transient NURBS geometry:
//!
//! - [`NurbsCurve2`] / [`NurbsCurve3`] (Fusion's `NurbsCurve2D` / `NurbsCurve3D`):
//!   `create_non_rational`, `create_rational`, `get_data`, `set`, the read-only queries
//!   (control-point count, degree, knot count, rational, closed, periodic), `extract`,
//!   `merge`, `reverse` and `copy` (`Clone`). Fusion's argument validation is reproduced with
//!   the same argument names in [`NurbsError`].
//! - [`NurbsSurface`] (Fusion's `NurbsSurface`): `create`, `get_data`, `set`, the per-direction
//!   queries and [`NurbsSurfaceProperties`].
//! - Both implement the evaluator traits of `cw-math`
//!   ([`CurveEvaluator`](cw_math::eval::CurveEvaluator),
//!   [`SurfaceEvaluator`](cw_math::eval::SurfaceEvaluator)): points and derivatives up to the
//!   third order (all mixed partials for surfaces), closest-point parameters, arc length,
//!   parameter at length and stroking, with Fusion's arithmetic.
//! - Surface editing beyond Fusion's API: knot insertion, degree elevation, extraction,
//!   reversal, iso curves and transposition.
//! - [`convert`]: NURBS forms of lines, polylines, circular and elliptical arcs.
//! - [`basis`]: B-spline basis functions and their derivatives and knot spans.
//!
//! Units are centimetres, as everywhere in caddywompus.

#![warn(missing_docs)]
// Comparisons such as `!(a < b)` are written so that a NaN operand takes the reference
// product's branch; rewriting them through `partial_cmp` would hide that.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod basis;
pub mod convert;
pub mod curve;
pub mod curve_eval;
mod curve_length;
pub mod error;
pub mod eval;
pub mod point;
mod power;
pub mod properties;
pub(crate) mod spline;
pub mod surface;
mod surface_eval;
mod surface_project;

pub use curve::{NurbsCurve, NurbsCurve2, NurbsCurve3, NurbsCurveData};
pub use error::NurbsError;
pub use eval::MAX_DERIVATIVE_ORDER;
pub use point::{ControlPoint, Homogeneous};
pub use properties::NurbsSurfaceProperties;
pub use surface::{Direction, NurbsSurface, NurbsSurfaceData, surface_point_index};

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
//!   third order (all mixed partials for surfaces), rational quotient rule, periodic
//!   wrapping, closest-point projection, span-wise arc length, and batch evaluation with span
//!   caching that never allocates.
//! - Editing beyond Fusion's API: knot insertion, refinement and removal, degree elevation,
//!   splitting, clamping, iso curves, transposition and transformation.
//! - [`convert`]: exact NURBS forms of lines, polylines, circular and elliptical arcs.
//! - [`basis`]: B-spline basis functions and their derivatives (allocation-free, stack
//!   buffers), knot spans and knot-vector validation.
//! - [`policy`]: every behaviour choice not yet confirmed against Fusion, one named item each
//!   (listed in the crate's `UNCERTAIN.md`).
//!
//! Evaluation uses fixed-size stack buffers: small ones for degrees up to
//! [`basis::SMALL_DEGREE_LIMIT`], larger ones up to [`policy::MAX_DEGREE`].
//!
//! Units are centimetres, as everywhere in caddywompus.

#![warn(missing_docs)]

pub mod basis;
mod candidates;
pub mod convert;
pub mod curve;
pub mod curve_eval;
mod curve_length;
pub mod error;
pub mod eval;
pub mod point;
pub mod policy;
pub mod properties;
pub(crate) mod spline;
pub mod surface;
mod surface_eval;

pub(crate) mod routing;

pub use curve::{NurbsCurve, NurbsCurve2, NurbsCurve3, NurbsCurveData};
pub use error::NurbsError;
pub use eval::MAX_DERIVATIVE_ORDER;
pub use point::{ControlPoint, Homogeneous};
pub use properties::NurbsSurfaceProperties;
pub use routing::routed_batch_count;
pub use surface::{Direction, NurbsSurface, NurbsSurfaceData};

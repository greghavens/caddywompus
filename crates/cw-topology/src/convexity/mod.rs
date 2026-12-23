//! Edge convexity: how the two faces of an edge meet along it (convex,
//! concave, tangent, knife), from the sign of the triple product of the
//! edge tangent and the faces' normals, split into stretches of one class.

pub mod analyzer;
mod cvty;
mod discontinuities;
pub mod function;
mod point;
mod triple;

pub use analyzer::{CvtySegment, calc_cvty_segments};
pub use cvty::{Cvty, EdgeConvexity};
pub use point::{CURVATURE_TOL, PointCvty, USE_DEFAULT};
pub use triple::{FunctionValue, NULL, TripleProduct};

/// The default tangent tolerance: faces whose normals differ by less than
/// this (the sine of one degree) meet tangentially.
pub const TANGENT_TOL: f64 = 0.017_452_406_437_283_51;

/// The tolerance for checking an edge class before trusting it (the sine of
/// five degrees).
pub const SANITY_TANGENT_TOL: f64 = 0.087_155_742_747_658_18;

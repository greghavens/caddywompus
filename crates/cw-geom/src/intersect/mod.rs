//! Intersections of lines and planes with curves and surfaces.
//!
//! These eight methods are the whole intersection surface of the transient geometry API: no
//! other curve or surface type has an intersection method, and the only surface/surface
//! intersection is a plane's with another surface. (The solid booleans need every pair of
//! surfaces: [`Surface::intersect_with_surface`] and [`curve_meets_surface`] serve them and
//! are no part of that API.) Containment of a parameter and the other
//! evaluation queries are the `cw-math` evaluator traits; the API has no distance,
//! closest-point or projection query. No path caps or truncates its results: every crossing
//! is returned, in the documented order.
//!
//! The functions are methods of the geometry types: [`Line3D::intersect_with_curve`],
//! [`Line3D::intersect_with_surface`], the same pair on [`InfiniteLine3D`], and
//! [`Plane::intersect_with_curve`] / [`Plane::intersect_with_surface`] (plus
//! [`Plane::intersect_with_plane`] and [`Plane::intersect_with_line`]). Results come back in
//! result lists ([`PointHits`], [`SurfaceHits`]) that hold up to [`MAX_HITS`] results inline
//! and spill to a heap vector beyond that.
//!
//! [`Surface::intersect_with_surface`]: crate::Surface::intersect_with_surface
//! [`Line3D::intersect_with_curve`]: crate::Line3D::intersect_with_curve
//! [`Line3D::intersect_with_surface`]: crate::Line3D::intersect_with_surface
//! [`InfiniteLine3D`]: crate::InfiniteLine3D
//! [`Plane::intersect_with_curve`]: crate::Plane::intersect_with_curve
//! [`Plane::intersect_with_surface`]: crate::Plane::intersect_with_surface
//! [`Plane::intersect_with_plane`]: crate::Plane::intersect_with_plane
//! [`Plane::intersect_with_line`]: crate::Plane::intersect_with_line

mod hits;
mod kernel_cone;
mod line;
mod nurbs;
mod plane;
mod seek;
mod solve;
mod surface;
mod tracer;

pub use hits::{Hits, MAX_HITS, PointHits, SurfaceHits, SurfaceIntersection};
pub use surface::{CurveMeets, SurfaceOffset, curve_meets_surface, even_samples};

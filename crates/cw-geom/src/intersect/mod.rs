//! Intersections of lines and planes with curves and surfaces.
//!
//! The functions are methods of the geometry types: [`Line3D::intersect_with_curve`],
//! [`Line3D::intersect_with_surface`], the same pair on [`InfiniteLine3D`], and
//! [`Plane::intersect_with_curve`] / [`Plane::intersect_with_surface`] (plus
//! [`Plane::intersect_with_plane`] and [`Plane::intersect_with_line`]). Results come back in
//! result lists ([`PointHits`], [`SurfaceHits`]) that hold up to [`MAX_HITS`] results inline
//! and spill to a heap vector beyond that.
//!
//! [`Line3D::intersect_with_curve`]: crate::Line3D::intersect_with_curve
//! [`Line3D::intersect_with_surface`]: crate::Line3D::intersect_with_surface
//! [`InfiniteLine3D`]: crate::InfiniteLine3D
//! [`Plane::intersect_with_curve`]: crate::Plane::intersect_with_curve
//! [`Plane::intersect_with_surface`]: crate::Plane::intersect_with_surface
//! [`Plane::intersect_with_plane`]: crate::Plane::intersect_with_plane
//! [`Plane::intersect_with_line`]: crate::Plane::intersect_with_line

mod hits;
mod line;
mod nurbs;
mod plane;
mod solve;
mod tracer;

pub use hits::{Hits, MAX_HITS, PointHits, SurfaceHits, SurfaceIntersection};

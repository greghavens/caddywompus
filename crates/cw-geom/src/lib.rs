//! Analytic and NURBS curves and surfaces with evaluators and intersections.
//!
//! The analytic types (lines, polylines, circles, arcs, ellipses, planes, cylinders, cones,
//! spheres, tori, elliptical cylinders and cones) are implemented here; NURBS curves and
//! surfaces come from `cw-nurbs` and take part in the [`Curve2D`], [`Curve3D`] and [`Surface`]
//! enums, the `asNurbsCurve` conversions and the intersections.

#![warn(missing_docs)]

mod conic;
mod conic_eval;
pub mod conventions;
pub mod curve2d;
pub mod curve3d;
mod dispatch;
pub mod error;
pub mod intersect;
mod nurbs_form;
mod polyline_common;
mod segment;
pub mod surface;
pub mod types;
mod util;

pub use curve2d::{Arc2D, Circle2D, Curve2D, Ellipse2D, EllipticalArc2D, Line2D, Polyline2D};
pub use curve3d::{
    Arc3D, Circle3D, Curve3D, Ellipse3D, EllipticalArc3D, InfiniteLine3D, Line3D, Polyline3D,
};
pub use cw_nurbs::{NurbsCurve2, NurbsCurve3, NurbsError, NurbsSurface, NurbsSurfaceProperties};
pub use error::{ErrorCode, GeomError};
pub use intersect::{PointHits, SurfaceHits, SurfaceIntersection};
pub use surface::{
    Cone, Cylinder, EllipticalCone, EllipticalCylinder, Plane, Sphere, Surface, Torus,
};
pub use types::{Curve2DType, Curve3DType, SurfaceType};

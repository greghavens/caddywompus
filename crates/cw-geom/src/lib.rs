//! Analytic and NURBS curves and surfaces with evaluators and intersections.
//!
//! The analytic types (lines, polylines, circles, arcs, ellipses, planes, cylinders, cones,
//! spheres, tori, elliptical cylinders and cones) are implemented here; NURBS curves and
//! surfaces come from `cw-nurbs` and take part in the [`Curve2D`], [`Curve3D`] and [`Surface`]
//! enums, the `asNurbsCurve` conversions and the intersections.
//!
//! # Scope
//!
//! This crate is the transient geometry API: free-standing curves and surfaces, their
//! factories, setters, transforms and `asNurbsCurve` conversions, and the intersection methods
//! of lines and planes. It holds no bodies. Operations on bodies (construction, booleans,
//! blends, sweeps and lofts, shelling and thickening, healing and stitching, faceting, mass
//! properties) belong to the modelling kernel crates, `cw-brep` and the feature crates built on
//! it, not here. Evaluation queries (points, derivatives, curvature, length, parameter at
//! point, containment of a parameter, closedness, area, iso and model curves) are the
//! evaluator traits of `cw-math`, implemented here for every type. NURBS editing (extract,
//! merge, reverse) is in `cw-nurbs`.

#![warn(missing_docs)]

pub mod arc_spline;
pub mod blend;
pub mod bound_block;
mod conic;
mod conic_eval;
pub mod conventions;
pub mod curve2d;
pub mod curve3d;
mod dispatch;
pub mod error;
pub mod intersect;
pub mod kernel;
mod nurbs_form;
mod polyline_common;
mod proper;
mod segment;
pub mod span_eval;
pub mod spline_data;
pub mod spline_out;
pub mod spline_polyline;
pub mod stdsort;
pub mod surface;
pub mod types;
mod util;

pub use curve2d::{Arc2D, Circle2D, Curve2D, Ellipse2D, EllipticalArc2D, Line2D, Polyline2D};
pub use curve3d::{
    Arc3D, Circle3D, Curve3D, Ellipse3D, EllipticalArc3D, InfiniteLine3D, Line3D, Polyline3D,
    ProjectedCurve3D,
};
pub use cw_nurbs::{NurbsCurve2, NurbsCurve3, NurbsError, NurbsSurface, NurbsSurfaceProperties};
pub use error::{ErrorCode, GeomError};
pub use intersect::{PointHits, SurfaceHits, SurfaceIntersection};
pub use surface::{
    Cone, Cylinder, EllipticalCone, EllipticalCylinder, Plane, Sphere, Surface, Torus,
};
pub use types::{Curve2DType, Curve3DType, SurfaceType};

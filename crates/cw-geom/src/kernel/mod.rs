//! Ports of the modelling kernel's own geometry routines, step for step, so their results come
//! out bit for bit as the kernel's.

// Wired into the intersection code as each kernel routine lands.
#[allow(dead_code)]
pub mod bbox;
#[allow(dead_code)]
pub(crate) mod bounded;
#[allow(dead_code)]
pub(crate) mod bs;
#[allow(dead_code)]
pub(crate) mod chord;
#[allow(dead_code)]
pub(crate) mod coedge_angle;
#[allow(dead_code)]
pub(crate) mod cubic;
#[allow(dead_code)]
pub mod curve;
#[allow(dead_code)]
pub mod curve_function;
/// Lengths along curves, parameters at a length and feet of perpendiculars.
pub mod curve_length;
#[allow(dead_code)]
pub mod cvec;
#[allow(dead_code)]
pub(crate) mod discontinuity;
/// The ellipse through five points, and kernel transforms.
pub mod ellipse_fit;
/// The foot of the perpendicular on an ellipse.
pub(crate) mod ellipse_perp;
/// The spline import's cubic fit of a degree-1 spline.
pub mod fit_polyline;
/// The repair of a spline at its knots: cuts at corners, cusps and vanishing tangents.
pub mod fix_at_knots;
pub mod fix_non_g1;
#[allow(dead_code)]
pub mod function;
#[allow(dead_code)]
pub mod fval;
#[allow(dead_code)]
pub(crate) mod hull;
#[allow(dead_code)]
pub mod interval;
/// The removal of knots a spline does not need.
pub mod knot_removal;
#[allow(dead_code)]
pub(crate) mod nmin;
pub mod par_curve;
#[allow(dead_code)]
pub(crate) mod para_span;
#[allow(dead_code)]
pub(crate) mod pcurve;
#[allow(dead_code)]
pub mod periodic;
#[allow(dead_code)]
pub mod polygon;
#[allow(dead_code)]
pub(crate) mod span;
#[allow(dead_code)]
pub mod spline_curve;
#[doc = "The starting parameter of a spline foot of perpendicular without a guess."]
pub(crate) mod spline_foot;
#[doc = "The length of a spline curve between two parameters."]
pub(crate) mod spline_length;
#[allow(dead_code)]
pub(crate) mod spline_surface;
pub(crate) mod spline_surface_foot;

/// The spline surface the kernel holds for `s`: clamped as the kernel builds every spline
/// surface (a direction given unclamped knots gets knots inserted at its range ends), or `s`
/// itself when already clamped.
#[must_use]
pub fn kernel_spline_surface(
    s: &cw_nurbs::NurbsSurface,
) -> std::borrow::Cow<'_, cw_nurbs::NurbsSurface> {
    spline_surface::kernel_clamped(s).map_or(std::borrow::Cow::Borrowed(s), std::borrow::Cow::Owned)
}
#[allow(dead_code)]
pub mod surface;
#[allow(dead_code)]
pub(crate) mod svec;

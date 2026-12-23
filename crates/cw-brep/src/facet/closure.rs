//! How the faceter sees a surface close up: closed and periodic in each direction (over
//! the surface's whole range, as a face's surface always is here), and the points where
//! it collapses.
//!
//! These are the faceter's own tests, which differ from the surface's reported closure:
//! a sphere, cone or cylinder is closed only around its axis, and a torus is closed
//! across its tube only when the tube does not pass through the axis.

use cw_geom::Surface;
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point2, Point3};

use super::boundary::RESABS;

/// The faceter's closure of a surface in both directions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Closure {
    /// Closed along u.
    pub closed_u: bool,
    /// Closed along v.
    pub closed_v: bool,
    /// Periodic along u.
    pub periodic_u: bool,
    /// Periodic along v.
    pub periodic_v: bool,
}

/// A torus that is a ring with room in the middle (the major radius at least the minor
/// radius plus the absolute resolution).
pub fn doughnut(major: f64, minor: f64) -> bool {
    RESABS + minor.abs() <= major
}

/// A torus whose tube just touches its axis.
pub fn vortex(major: f64, minor: f64) -> bool {
    (major - minor.abs()).abs() < RESABS
}

/// A spline's form along one direction: 2 periodic, 1 closed, 0 open.
fn spline_form(periodic: bool, closed: bool) -> i32 {
    if periodic {
        2
    } else if closed {
        1
    } else {
        0
    }
}

/// The faceter's closure of `surface`.
pub fn closure(surface: &Surface) -> Closure {
    match surface {
        Surface::Plane(_) => Closure::default(),
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::EllipticalCylinder(_)
        | Surface::EllipticalCone(_)
        | Surface::Sphere(_) => Closure {
            closed_u: false,
            closed_v: true,
            periodic_u: false,
            periodic_v: true,
        },
        Surface::Torus(t) => {
            let (big, r) = (t.major_radius(), t.minor_radius());
            let across = doughnut(big, r) || vortex(big, r);
            Closure {
                closed_u: across,
                closed_v: true,
                periodic_u: doughnut(big, r),
                periodic_v: true,
            }
        }
        Surface::Nurbs(n) => {
            let fu = spline_form(n.is_periodic_u(), n.is_closed_u());
            let fv = spline_form(n.is_periodic_v(), n.is_closed_v());
            Closure {
                closed_u: fu == 1 || fu == 2,
                closed_v: fv == 1 || fv == 2,
                periodic_u: fu == 2,
                periodic_v: fv == 2,
            }
        }
        // Every surface kind is listed above.
        _ => Closure::default(),
    }
}

/// Whether the surface collapses at u.
fn singular_u(surface: &Surface, u: f64) -> bool {
    surface
        .singularities_u()
        .as_slice()
        .iter()
        .any(|s| (u - s).abs() <= super::boundary::RESNOR)
}

/// Whether the surface collapses at v.
fn singular_v(surface: &Surface, v: f64) -> bool {
    surface
        .singularities_v()
        .as_slice()
        .iter()
        .any(|s| (v - s).abs() <= super::boundary::RESNOR)
}

/// How far a torus's apexes lie from its centre along the axis.
fn apex_dist(major: f64, minor: f64) -> f64 {
    let r = minor.abs();
    if r - RESABS < major {
        return 0.0;
    }
    let d = minor * minor - major * major;
    if 1e-11 <= d { d.sqrt() } else { 0.0 }
}

/// The points where the surface collapses (at most two): along v's ends first (each at
/// the middle of u), or when there are none there, along u's ends (each at the middle of
/// v). A torus whose tube touches its axis has its apexes there instead.
pub fn singular_positions(surface: &Surface) -> Vec<Point3> {
    let mut out = Vec::new();
    if let Surface::Torus(t) = surface {
        let (big, r) = (t.major_radius(), t.minor_radius());
        if vortex(big, r) {
            let d = apex_dist(big, r);
            let (c, a) = (t.origin(), t.axis());
            let ur = surface.u_range();
            if singular_u(surface, ur.start) {
                out.push(c - a * d);
            }
            if singular_u(surface, ur.end) {
                out.push(c + a * d);
            }
            return out;
        }
    }
    let (ur, vr) = (surface.u_range(), surface.v_range());
    let mid = |a: f64, b: f64| (a + b) * 0.5;
    for v in [vr.start, vr.end] {
        if v.is_finite()
            && singular_v(surface, v)
            && let Ok(p) = surface.point_at(Point2::new(mid(ur.start, ur.end), v))
        {
            out.push(p);
        }
    }
    if out.is_empty() {
        for u in [ur.start, ur.end] {
            if u.is_finite()
                && singular_u(surface, u)
                && let Ok(p) = surface.point_at(Point2::new(u, mid(vr.start, vr.end)))
            {
                out.push(p);
            }
        }
    }
    out
}

/// Whether two points coincide to within `tol` in every coordinate and in distance.
pub fn same_point(p: Point3, q: Point3, tol: f64) -> bool {
    let (dx, dy, dz) = (p.x - q.x, p.y - q.y, p.z - q.z);
    dx <= tol
        && -tol <= dx
        && dy <= tol
        && -tol <= dy
        && dz <= tol
        && -tol <= dz
        && dy * dy + dx * dx + dz * dz <= tol * tol
}

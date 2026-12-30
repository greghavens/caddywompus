//! The kernel's surfaces and their evaluation.
//!
//! The kernel's surface point cache ([`svec`](super::svec)) evaluates a surface through one
//! interface: a parameter pair, the number of derivatives wanted and the quadrant the point is
//! looked at from. Each surface type evaluates in its own arithmetic, followed here operation for
//! operation so the results agree with the kernel's to the last bit:
//!
//! - **Plane:** `P = u·U + R + v·V` per component, with `U` the stored u direction and
//!   `V = N × U` (negated on a plane whose v direction is reversed).
//! - **Cone** (also the cylinder and the elliptical types): with the base ellipse's centre `C`,
//!   unit normal `N`, major vector `M` and radius ratio `r`, the minor vector is
//!   `m = (N × M)·r`. With `s = sin v`, `c = cos v`, the radial vector is `R = m·s + M·c` and its
//!   tangent `T = M·(−s) + m·c`. With `k = scale / |M|` and the sine and cosine of the
//!   half-angle made to have a non-negative cosine (then both negated, with the scale, on a
//!   reflected cone), `f = u·sin·k + 1` and `P = R·f + C + (u·scale·cos)·N`.
//! - **Sphere:** with the radius `ρ`, `w = Z × X` (negated when reversed), `E = X·cos v + w·sin v`
//!   and `P = E·(ρ cos u) + (ρ sin u)·Z + C`.
//! - **Torus:** with the major radius `A` and minor radius `ρ`, `w = N × X` (negated when
//!   reversed), `E = w·sin v + X·cos v`, `Q = (ρ sin u)·N + E·(ρ cos u)` and `P = E·A + C + Q`.
//! - **Spline:** the kernel's power-form evaluation of
//!   [`spline_surface`](super::spline_surface).
//!
//! Derivatives are stored as the kernel stores them: order by order, and within an order from
//! the pure u derivative to the pure v derivative.

use cw_nurbs::NurbsSurface;
use std::borrow::Cow;

use std::f64::consts::{FRAC_PI_2, FRAC_PI_8, PI, TAU};

use super::curve::{ellipse_point_curvature, ellipse_point_direction};
use super::cvec::{NULL_VALUE, RESABS, RESNOR, len_sq, normalise};
use super::function::{Finder, RootFunction, find_roots};
use super::fval::Fval;
use super::interval::{Bounds, Interval};
use super::periodic::{MapSetting, map_into_range};
use crate::surface::Surface;

/// The kernel's tolerance for an angle at the end of its range.
const ANGLE_END_TOLERANCE: f64 = 1e-11;
/// The kernel's tolerance for a parameter at a cone's apex.
const APEX_TOLERANCE: f64 = 2e-11;

/// The kernel's interval mapping: `x` moved by whole periods `p` into `[lo, hi]` when outside
/// it. Moved up past `hi` by more than it was below `lo` (or down likewise), it goes back one
/// period (to where it was, after a single period) and the mapping reports `false`.
pub(crate) fn map_into_interval(lo: f64, hi: f64, x: &mut f64, p: f64) -> bool {
    let x0 = *x;
    if lo <= x0 && x0 <= hi {
        return true;
    }
    // Below `lo` it moves up, above `hi` down.
    let moved = map_into_range(lo, hi, x, p, MapSetting::Outside).unwrap_or(0.0);
    if moved == 0.0 {
        *x = x0;
    }
    if moved > 0.0 {
        let x1 = *x;
        if x1 - hi <= (lo - x1) + p {
            return x1 <= hi;
        }
        *x = if moved != 1.0 { x1 - p } else { x0 };
        return false;
    }
    if moved >= 0.0 {
        return true;
    }
    let x1 = *x;
    if lo - x1 <= (x1 + p) - hi {
        return lo <= x1;
    }
    *x = if moved != -1.0 { x1 + p } else { x0 };
    false
}

/// `atan2(y, x)`, 0 when both are zero (the kernel reports that as an error and goes on with 0).
fn atan2_or_zero(y: f64, x: f64) -> f64 {
    if y == 0.0 && x == 0.0 {
        0.0
    } else {
        cw_math::libm::atan2(y, x)
    }
}

/// Whether every component of `a` is within `tol` of zero and `|a|² ≤ tol²`.
fn is_zero(a: V, tol: f64) -> bool {
    super::cvec::is_zero(a, tol)
}

/// `|a|` from the squares summed `x, y, z`.
fn len(a: V) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// An interval bounded on one side at `t`: below when `below`, else above.
fn half_line(t: f64, below: bool) -> Interval {
    Interval {
        lo: t,
        hi: t,
        bounds: if below { Bounds::Below } else { Bounds::Above },
    }
}

/// A vector of three components.
type V = [f64; 3];

/// A surface as the kernel holds it.
#[derive(Clone, Debug)]
pub enum KernelSurface<'a> {
    /// A plane.
    Plane {
        /// A point of the plane, at parameters `(0, 0)`.
        root: V,
        /// The unit normal.
        normal: V,
        /// The u derivative.
        u_deriv: V,
        /// Whether v runs along `u × normal` rather than `normal × u`.
        reverse_v: bool,
    },
    /// A cone, cylinder or one of their elliptical forms.
    Cone {
        /// The centre of the base ellipse.
        centre: V,
        /// The unit axis.
        normal: V,
        /// The base ellipse's major axis, its length the major radius.
        major: V,
        /// The ratio of the base ellipse's minor radius to its major.
        ratio: f64,
        /// The sine of the half-angle.
        sine: f64,
        /// The cosine of the half-angle.
        cosine: f64,
        /// The u parameter scale.
        scale: f64,
        /// Whether u runs the other way.
        reverse_u: bool,
    },
    /// A sphere.
    Sphere {
        /// The centre.
        centre: V,
        /// The radius, negative for a sphere facing inwards.
        radius: f64,
        /// The direction of the point at parameters `(0, 0)`.
        uv_oridir: V,
        /// The direction of the pole at `u = π/2`.
        pole_dir: V,
        /// Whether v runs the other way.
        reverse_v: bool,
    },
    /// A torus.
    Torus {
        /// The centre.
        centre: V,
        /// The unit axis.
        normal: V,
        /// The radius of the core circle.
        major_radius: f64,
        /// The tube radius, negative for a torus facing inwards.
        minor_radius: f64,
        /// The direction of the point at parameters `(0, 0)`.
        uv_oridir: V,
        /// Whether v runs the other way.
        reverse_v: bool,
    },
    /// A spline surface, held clamped as the kernel builds it (see
    /// [`kernel_clamped`](super::spline_surface::kernel_clamped)).
    Spline {
        /// The spline.
        surface: Cow<'a, NurbsSurface>,
    },
}

/// A point and its derivatives: `derivs[n - 1]` holds the `n + 1` derivatives of order `n`,
/// from `∂ⁿ/∂uⁿ` to `∂ⁿ/∂vⁿ`.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceDerivs {
    /// The point.
    pub point: V,
    /// The derivatives, order by order.
    pub derivs: Vec<Vec<V>>,
}

/// The principal curvatures at a point of a surface: two unit directions and the curvature
/// of the surface along each.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PrincipalCurvatures {
    /// The first principal direction.
    pub dir1: V,
    /// The curvature along the first direction.
    pub cur1: f64,
    /// The second principal direction.
    pub dir2: V,
    /// The curvature along the second direction.
    pub cur2: f64,
}

impl PrincipalCurvatures {
    /// What the kernel gives where it cannot work the curvatures out: zero directions and
    /// zero curvatures.
    pub const NONE: Self = Self {
        dir1: [0.0; 3],
        cur1: 0.0,
        dir2: [0.0; 3],
        cur2: 0.0,
    };
}

fn v3(p: cw_math::Point3) -> V {
    [p.x, p.y, p.z]
}

fn w3(p: cw_math::Vector3) -> V {
    [p.x, p.y, p.z]
}

fn neg(a: V) -> V {
    [-a[0], -a[1], -a[2]]
}

/// `a · s` component by component.
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}

impl<'a> KernelSurface<'a> {
    /// The kernel's form of `surface`.
    pub fn from_surface(surface: &'a Surface) -> Self {
        match surface {
            Surface::Plane(p) => {
                let (u, v) = p.param_axes();
                let n = p.unit_normal();
                let nu = n.cross(u);
                Self::Plane {
                    root: v3(p.origin()),
                    normal: w3(n),
                    u_deriv: w3(u),
                    reverse_v: nu.dot(v) < 0.0,
                }
            }
            Surface::Cylinder(s) => Self::cone_form(s.core()),
            Surface::Cone(s) => Self::cone_form(s.core()),
            Surface::EllipticalCylinder(s) => Self::cone_form(s.core()),
            Surface::EllipticalCone(s) => Self::cone_form(s.core()),
            Surface::Sphere(s) => {
                let f = s.frame();
                Self::Sphere {
                    centre: v3(f.origin),
                    radius: s.radius(),
                    uv_oridir: w3(f.x),
                    pole_dir: w3(f.z),
                    reverse_v: f.handedness() < 0.0,
                }
            }
            Surface::Torus(t) => {
                let f = t.frame();
                Self::Torus {
                    centre: v3(f.origin),
                    normal: w3(f.z),
                    major_radius: t.major_radius(),
                    minor_radius: t.minor_radius(),
                    uv_oridir: w3(f.x),
                    reverse_v: f.handedness() < 0.0,
                }
            }
            Surface::Nurbs(s) => Self::Spline {
                surface: super::kernel_spline_surface(s),
            },
        }
    }

    fn cone_form(core: &crate::surface::ruled::RuledCore) -> Self {
        let k = core.kernel_form();
        Self::Cone {
            centre: v3(k.centre),
            normal: w3(k.normal),
            major: w3(k.major),
            ratio: k.ratio,
            sine: k.sin,
            cosine: k.cos,
            scale: k.scale,
            reverse_u: k.reflected,
        }
    }

    /// The kernel's type number: 1 plane, 2 cone, 3 sphere, 4 torus, 5 spline.
    pub fn type_id(&self) -> i32 {
        match self {
            Self::Plane { .. } => 1,
            Self::Cone { .. } => 2,
            Self::Sphere { .. } => 3,
            Self::Torus { .. } => 4,
            Self::Spline { .. } => 5,
        }
    }

    /// Whether the surface is parametric (only the spline); analytic surfaces are implicit.
    pub(crate) fn parametric(&self) -> bool {
        matches!(self, Self::Spline { .. })
    }

    /// Whether the surface's u and v directions form a left-handed pair with its normal.
    pub(crate) fn left_handed_uv(&self) -> bool {
        match self {
            Self::Plane { reverse_v, .. } => *reverse_v,
            Self::Cone {
                cosine, reverse_u, ..
            } => (*cosine < 0.0) == *reverse_u,
            Self::Sphere {
                radius, reverse_v, ..
            } => (*radius < 0.0) == *reverse_v,
            Self::Torus {
                minor_radius,
                reverse_v,
                ..
            } => (*minor_radius < 0.0) == *reverse_v,
            Self::Spline { .. } => false,
        }
    }

    /// The distance from a lemon or apple torus's axis to its apexes; 0 on a doughnut or
    /// vortex torus.
    fn torus_apex_dist(major: f64, minor: f64) -> f64 {
        if minor.abs() - RESABS < major {
            return 0.0;
        }
        let d2 = minor * minor - major * major;
        if d2 >= 1e-11 { d2.sqrt() } else { 0.0 }
    }

    /// Whether the torus is closed around its tube with no subset (doughnut and vortex).
    fn torus_closed_u_unsubsetted(major: f64, minor: f64) -> bool {
        !(major < RESABS + minor.abs() && (major - minor.abs()).abs() >= RESABS)
    }

    /// Whether `u` is periodic.
    pub fn periodic_u(&self) -> bool {
        match self {
            Self::Torus {
                major_radius,
                minor_radius,
                ..
            } => RESABS + minor_radius.abs() <= *major_radius,
            Self::Spline { surface } => surface.kernel_forms()[0] == 2,
            _ => false,
        }
    }

    /// Whether `v` is periodic.
    pub fn periodic_v(&self) -> bool {
        match self {
            Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. } => true,
            Self::Spline { surface } => surface.kernel_forms()[1] == 2,
            Self::Plane { .. } => false,
        }
    }

    /// The period in `u`, 0 when not periodic.
    pub fn param_period_u(&self) -> f64 {
        match self {
            Self::Torus { .. } => {
                if self.periodic_u() {
                    TAU
                } else {
                    0.0
                }
            }
            Self::Spline { surface } if surface.kernel_forms()[0] == 2 => {
                let r = surface.u_range();
                r.end - r.start
            }
            _ => 0.0,
        }
    }

    /// The period in `v`, 0 when not periodic.
    pub fn param_period_v(&self) -> f64 {
        match self {
            Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. } => TAU,
            Self::Spline { surface } if surface.kernel_forms()[1] == 2 => {
                let r = surface.v_range();
                r.end - r.start
            }
            Self::Spline { .. } | Self::Plane { .. } => 0.0,
        }
    }

    /// Whether `u` is closed.
    pub fn closed_u(&self) -> bool {
        match self {
            Self::Torus {
                major_radius,
                minor_radius,
                ..
            } => Self::torus_closed_u_unsubsetted(*major_radius, *minor_radius),
            Self::Spline { surface } => surface.kernel_forms()[0] != 0,
            _ => false,
        }
    }

    /// Whether `v` is closed.
    pub fn closed_v(&self) -> bool {
        match self {
            Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. } => true,
            Self::Spline { surface } => surface.kernel_forms()[1] != 0,
            Self::Plane { .. } => false,
        }
    }

    /// The `u` range (with no bounding box).
    pub fn param_range_u(&self) -> Interval {
        match self {
            Self::Plane { .. } => Interval::unbounded(),
            Self::Cone {
                major,
                sine,
                cosine,
                scale,
                reverse_u,
                ..
            } => {
                if sine.abs() < RESNOR {
                    return Interval::unbounded();
                }
                let sp = if *cosine < 0.0 { -sine } else { *sine };
                let mut apex = -len(*major) / (sp * scale);
                if *reverse_u {
                    apex = -apex;
                }
                let above = ((0.0 <= *cosine) != (*sine < 0.0)) == *reverse_u;
                half_line(apex, !above)
            }
            Self::Sphere { .. } => Interval::new(-FRAC_PI_2, FRAC_PI_2),
            Self::Torus {
                major_radius,
                minor_radius,
                ..
            } => {
                let a = atan2_or_zero(
                    Self::torus_apex_dist(*major_radius, *minor_radius),
                    -major_radius,
                );
                Interval::new(-a, a)
            }
            Self::Spline { surface } => {
                let r = surface.u_range();
                Interval::new(r.start, r.end)
            }
        }
    }

    /// The `v` range (with no bounding box).
    pub fn param_range_v(&self) -> Interval {
        match self {
            Self::Plane { .. } => Interval::unbounded(),
            Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. } => Interval::new(-PI, PI),
            Self::Spline { surface } => {
                let r = surface.v_range();
                Interval::new(r.start, r.end)
            }
        }
    }

    /// Whether the surface degenerates to a point along the whole `u = t` line.
    pub(crate) fn singular_u(&self, t: f64) -> bool {
        match self {
            Self::Cone {
                major,
                sine,
                cosine,
                scale,
                reverse_u,
                ..
            } => {
                if sine.abs() < RESNOR {
                    return false;
                }
                let mut apex = -len(*major) / (scale * sine);
                if *reverse_u != (*cosine < 0.0) {
                    apex = -apex;
                }
                (t - apex).abs() < APEX_TOLERANCE
            }
            Self::Sphere { .. } => {
                (t - FRAC_PI_2).abs() < ANGLE_END_TOLERANCE
                    || (t + FRAC_PI_2).abs() < ANGLE_END_TOLERANCE
            }
            Self::Torus {
                major_radius,
                minor_radius,
                ..
            } => {
                let (big, r) = (*major_radius, *minor_radius);
                if RESABS + r.abs() <= big {
                    return false;
                }
                let d = if (big - r.abs()).abs() >= RESABS {
                    let a = atan2_or_zero(Self::torus_apex_dist(big, r), -big);
                    a.abs() - t.abs()
                } else {
                    PI - t.abs()
                };
                d.abs() < ANGLE_END_TOLERANCE
            }
            Self::Spline { surface } => {
                let r = surface.u_range();
                super::spline_surface_foot::edge_singular(
                    surface.singularity()[0],
                    r.start,
                    r.end,
                    t,
                )
            }
            _ => false,
        }
    }

    /// Whether the surface degenerates along the whole `v = t` line: only a spline whose
    /// recorded singularity marks that end.
    pub(crate) fn singular_v(&self, t: f64) -> bool {
        match self {
            Self::Spline { surface } => {
                let r = surface.v_range();
                super::spline_surface_foot::edge_singular(
                    surface.singularity()[1],
                    r.start,
                    r.end,
                    t,
                )
            }
            _ => false,
        }
    }

    /// The parameters of `pos` (a point on or near the surface), near `guess` when given.
    pub fn param(&self, pos: V, guess: Option<[f64; 2]>) -> [f64; 2] {
        match self {
            Self::Plane {
                root,
                normal: n,
                u_deriv: u,
                reverse_v,
            } => {
                let mut v = [
                    n[1] * u[2] - n[2] * u[1],
                    n[2] * u[0] - n[0] * u[2],
                    n[0] * u[1] - n[1] * u[0],
                ];
                if *reverse_v {
                    v = neg(v);
                }
                let d = [pos[0] - root[0], pos[1] - root[1], pos[2] - root[2]];
                let l2 = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
                [
                    (d[1] * u[1] + d[0] * u[0] + d[2] * u[2]) / l2,
                    (d[1] * v[1] + d[0] * v[0] + d[2] * v[2]) / l2,
                ]
            }
            Self::Cone {
                centre,
                normal: n,
                major,
                ratio,
                sine,
                cosine,
                scale,
                reverse_u,
            } => {
                let mh = normalise(*major);
                let dy = pos[1] - centre[1];
                let dx = pos[0] - centre[0];
                let dz = pos[2] - centre[2];
                let x = dy * mh[1] + dx * mh[0] + dz * mh[2];
                let y = ((n[2] * mh[0] - n[0] * mh[2]) * dy
                    + (n[1] * mh[2] - n[2] * mh[1]) * dx
                    + (n[0] * mh[1] - n[1] * mh[0]) * dz)
                    / ratio;
                let rho = (y * y + x * x).sqrt();
                let mut v = if RESABS <= rho {
                    atan2_or_zero(y, x)
                } else if let Some(g) = guess {
                    g[1]
                } else if rho < RESNOR {
                    -PI
                } else {
                    atan2_or_zero(y, x)
                };
                if let Some(g) = guess {
                    map_into_interval(g[1] - PI, g[1] + PI, &mut v, TAU);
                } else if (v - PI).abs() < ANGLE_END_TOLERANCE {
                    v = -PI;
                }
                let mut u =
                    cosine * (dx * n[0] + dy * n[1] + dz * n[2]) - (len(*major) - rho) * sine;
                if (*cosine < 0.0) != *reverse_u {
                    u = -u;
                }
                [u / scale, v]
            }
            Self::Sphere {
                centre,
                uv_oridir: o,
                pole_dir: p,
                reverse_v,
                ..
            } => {
                let mut d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                if is_zero(d, RESABS) {
                    return guess.unwrap_or([0.0, 0.0]);
                }
                let h = p[0] * d[0] + p[1] * d[1] + p[2] * d[2];
                d = [d[0] - p[0] * h, d[1] - p[1] * h, d[2] - h * p[2]];
                let l = len(d);
                let u = atan2_or_zero(h, l);
                let mut v = if RESABS <= l {
                    let x = o[0] * d[0] + o[1] * d[1] + o[2] * d[2];
                    let mut y = (p[2] * o[0] - p[0] * o[2]) * d[1]
                        + (p[1] * o[2] - p[2] * o[1]) * d[0]
                        + (p[0] * o[1] - p[1] * o[0]) * d[2];
                    if *reverse_v {
                        y = -y;
                    }
                    atan2_or_zero(y, x)
                } else if let Some(g) = guess {
                    g[1]
                } else {
                    -PI
                };
                if let Some(g) = guess {
                    let _ = map_into_range(g[1] - PI, g[1] + PI, &mut v, TAU, MapSetting::Closed);
                } else if (v - PI).abs() < ANGLE_END_TOLERANCE {
                    v = -PI;
                }
                [u, v]
            }
            Self::Torus {
                centre,
                normal: n,
                major_radius,
                minor_radius,
                uv_oridir,
                reverse_v,
            } => {
                let mut d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                let h = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
                let f = [n[0] * h, n[1] * h, n[2] * h];
                d = [d[0] - f[0], d[1] - f[1], d[2] - f[2]];
                let r = len(d) - major_radius;
                let o = normalise(*uv_oridir);
                let x = o[1] * d[1] + o[0] * d[0] + o[2] * d[2];
                let mut y = (o[0] * n[2] - o[2] * n[0]) * d[1]
                    + (o[2] * n[1] - o[1] * n[2]) * d[0]
                    + (o[1] * n[0] - o[0] * n[1]) * d[2];
                if *reverse_v {
                    y = -y;
                }
                let tol2 = RESABS * RESABS;
                let mut u = if tol2 <= r * r + h * h {
                    atan2_or_zero(h, r)
                } else if let Some(g) = guess {
                    g[0]
                } else {
                    -PI
                };
                let mut v = if tol2 <= y * y + x * x || guess.is_none() {
                    if y == 0.0 && x == 0.0 {
                        -PI
                    } else {
                        cw_math::libm::atan2(y, x)
                    }
                } else {
                    guess.map_or(0.0, |g| g[1])
                };
                let cu = Self::torus_closed_u_unsubsetted(*major_radius, *minor_radius);
                if let Some(g) = guess {
                    if cu {
                        let _ =
                            map_into_range(g[0] - PI, g[0] + PI, &mut u, TAU, MapSetting::Closed);
                    }
                    let _ = map_into_range(g[1] - PI, g[1] + PI, &mut v, TAU, MapSetting::Closed);
                } else {
                    if cu && (u - PI).abs() < ANGLE_END_TOLERANCE {
                        u = -PI;
                    }
                    if (v - PI).abs() < ANGLE_END_TOLERANCE {
                        v = -PI;
                    }
                }
                [u, v]
            }
            // Where the start search has no answer the kernel raises an error; the origin
            // stands in for it.
            Self::Spline { surface } => {
                super::spline_surface_foot::spline_param(surface, surface.singularity(), pos, guess)
                    .unwrap_or([0.0, 0.0])
            }
        }
    }

    /// The unit normal at `pos`, a point on the surface; zero where it is not defined.
    pub(crate) fn point_normal(&self, pos: V) -> V {
        match self {
            Self::Plane { normal, .. } => *normal,
            Self::Cone {
                centre,
                normal: n,
                ratio,
                sine,
                cosine,
                ..
            } if *ratio == 1.0 => {
                let mut d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                let h = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
                d = [d[0] - n[0] * h, d[1] - n[1] * h, d[2] - h * n[2]];
                if sine.abs() < RESNOR {
                    if *cosine < 0.0 {
                        d = neg(d);
                    }
                    return normalise(d);
                }
                let l = len(d);
                if l < RESABS {
                    return [0.0; 3];
                }
                d = [d[0] / l, d[1] / l, d[2] / l];
                normalise([
                    cosine * d[0] - sine * n[0],
                    cosine * d[1] - sine * n[1],
                    cosine * d[2] - sine * n[2],
                ])
            }
            Self::Sphere { centre, radius, .. } => {
                let n = normalise([pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]]);
                if *radius < 0.0 { neg(n) } else { n }
            }
            Self::Torus {
                centre,
                normal: n,
                major_radius,
                minor_radius,
                ..
            } => {
                let d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                let h = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
                let mut q = [d[0] - h * n[0], d[1] - h * n[1], d[2] - h * n[2]];
                let l = len(q);
                if l < RESABS {
                    return [0.0; 3];
                }
                let k = major_radius / l;
                q = [k * q[0], k * q[1], k * q[2]];
                let nn = normalise([d[0] - q[0], d[1] - q[1], d[2] - q[2]]);
                if *minor_radius < 0.0 { neg(nn) } else { nn }
            }
            Self::Cone {
                centre: c,
                normal: n,
                major: m,
                ratio,
                sine,
                cosine,
                ..
            } => {
                let t = ellipse_direction(*c, *n, *m, *ratio, pos);
                let k = sine / len(*m);
                let a = [
                    (c[0] - pos[0]) * k - cosine * n[0],
                    (c[1] - pos[1]) * k - cosine * n[1],
                    (c[2] - pos[2]) * k - cosine * n[2],
                ];
                let x = [
                    t[2] * a[1] - t[1] * a[2],
                    t[0] * a[2] - t[2] * a[0],
                    t[1] * a[0] - t[0] * a[1],
                ];
                if is_zero(x, RESABS) {
                    return [0.0; 3];
                }
                normalise(x)
            }
            // The spline takes its normal from the derivatives.
            Self::Spline { .. } => [0.0; 3],
        }
    }

    /// The unit outward direction at `pos`, a point on the surface: the normal, except where
    /// the normal is exactly zero. `None` for a spline, whose direction goes through the
    /// surface point record.
    ///
    /// - **Cone:** where the normal is zero (the apex), the axis, reversed unless the sine of
    ///   the half-angle is negative.
    /// - **Torus:** where the normal is zero, the unit `P − C`; where that is zero within
    ///   resabs, the axis. Either is reversed when the minor radius is negative.
    pub(crate) fn point_outdir(&self, pos: V) -> Option<V> {
        let n = self.point_normal(pos);
        let exactly_zero = n == [0.0; 3];
        match self {
            Self::Spline { .. } => None,
            Self::Cone { normal, sine, .. } if exactly_zero => {
                // A NaN sine reverses, as the kernel's `0 > sine` test fails for it.
                let keep = 0.0 > *sine;
                Some(if keep { *normal } else { neg(*normal) })
            }
            Self::Torus {
                centre,
                normal,
                minor_radius,
                ..
            } if exactly_zero => {
                let mut d = normalise([pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]]);
                if is_zero(d, RESABS) {
                    d = *normal;
                }
                Some(if 0.0 > *minor_radius { neg(d) } else { d })
            }
            _ => Some(n),
        }
    }

    /// Parameters of the perpendicular foot. On splines keep the parameters
    /// from the iteration itself, including its choice of side at a seam.
    pub fn point_perp_param(&self, pos: V, guess: Option<[f64; 2]>) -> Option<[f64; 2]> {
        match self {
            Self::Spline { surface } => Some(
                super::spline_surface_foot::spline_point_perp(
                    surface,
                    surface.singularity(),
                    pos,
                    guess,
                )?
                .uv,
            ),
            Self::Plane { .. } => Some(self.param(pos, None)),
            _ => Some(self.param(self.point_perp(pos, guess)?.0, guess)),
        }
    }

    /// The foot of the perpendicular from `pos` to the surface and the unit normal there,
    /// choosing among several feet the one near `guess` when given. A spline's foot is the
    /// kernel's iteration on the spline itself, with its recorded edge singularities; `None`
    /// where its start search has no answer.
    pub fn point_perp(&self, pos: V, guess: Option<[f64; 2]>) -> Option<(V, V)> {
        match self {
            Self::Plane {
                root, normal: n, ..
            } => {
                let s = (root[1] - pos[1]) * n[1]
                    + (root[0] - pos[0]) * n[0]
                    + (root[2] - pos[2]) * n[2];
                Some((
                    [s * n[0] + pos[0], s * n[1] + pos[1], s * n[2] + pos[2]],
                    *n,
                ))
            }
            Self::Sphere { centre, radius, .. } => {
                let mut d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                if is_zero(d, RESABS) {
                    d = match guess {
                        Some(g) => {
                            let (e, _) = self.evaluate(g, 0)?;
                            let q = e.point;
                            [q[0] - centre[0], q[1] - centre[1], q[2] - centre[2]]
                        }
                        None => [1.0, 0.0, 0.0],
                    };
                }
                let mut n = normalise(d);
                if *radius < 0.0 {
                    n = neg(n);
                }
                if let Some(g) = guess {
                    let gn = self.eval_normal(g)?;
                    if n[1] * gn[1] + n[0] * gn[0] + n[2] * gn[2] < 0.0 {
                        n = neg(n);
                    }
                }
                let r = *radius;
                Some((
                    [
                        r * n[0] + centre[0],
                        r * n[1] + centre[1],
                        r * n[2] + centre[2],
                    ],
                    n,
                ))
            }
            Self::Torus {
                centre,
                normal: nn,
                major_radius,
                minor_radius,
                uv_oridir,
                reverse_v,
            } => Some(torus_point_perp(
                *centre,
                *nn,
                *major_radius,
                *minor_radius,
                *uv_oridir,
                *reverse_v,
                pos,
                guess,
            )),
            Self::Cone {
                centre,
                normal,
                major,
                ratio,
                sine,
                cosine,
                ..
            } if *ratio == 1.0 => {
                let foot = cone_foot(*centre, *normal, *major, 1.0, *sine, *cosine, pos, guess)?;
                Some((foot, self.point_normal(foot)))
            }
            Self::Cone {
                centre,
                normal,
                major,
                ratio,
                sine,
                cosine,
                ..
            } => {
                let foot = if sine.abs() < RESNOR {
                    cone_foot(*centre, *normal, *major, *ratio, *sine, *cosine, pos, None)?
                } else {
                    let g = match guess {
                        Some(g) => self.evaluate(g, 0)?.0.point,
                        None => pos,
                    };
                    let p = elliptic_cone_relax(
                        *centre, *normal, *major, *ratio, *sine, *cosine, pos, g,
                    );
                    let l = len(*major);
                    let a = (l * cosine) / sine;
                    let n = normal;
                    let apex = [
                        centre[0] - n[0] * a,
                        centre[1] - n[1] * a,
                        centre[2] - n[2] * a,
                    ];
                    let d =
                        (apex[1] - p[1]) * n[1] + (apex[0] - p[0]) * n[0] + (apex[2] - p[2]) * n[2];
                    let before = if (0.0 <= *sine) == (0.0 <= *cosine) {
                        d < 0.0
                    } else {
                        0.0 < d
                    };
                    if before { p } else { apex }
                };
                Some((foot, self.point_normal(foot)))
            }
            Self::Spline { surface } => {
                let f = super::spline_surface_foot::spline_point_perp(
                    surface,
                    surface.singularity(),
                    pos,
                    guess,
                )?;
                Some((f.foot, f.normal))
            }
        }
    }

    /// A cone's apex: `C − N·(|M|·cos/sin)`; the origin for a cylinder (sine under `1e-10`).
    /// `None` for the other surfaces.
    pub(crate) fn apex(&self) -> Option<V> {
        let Self::Cone {
            centre: c,
            normal: n,
            major: m,
            sine,
            cosine,
            ..
        } = self
        else {
            return None;
        };
        if sine.abs() < RESNOR {
            return Some([0.0, 0.0, 0.0]);
        }
        let k = (len(*m) * cosine) / sine;
        Some([c[0] - n[0] * k, c[1] - n[1] * k, c[2] - k * n[2]])
    }

    /// Whether `pos` lies on the surface within `tol` (the absolute resolution when `tol` is
    /// not positive), each test strict:
    ///
    /// - **Plane:** the distance along the normal.
    /// - **Circular cylinder** (sine under `1e-10`, ratio 1): the distance from the axis against
    ///   the radius.
    /// - **Other cones:** a point more than `tol` behind the apex plane is off. Otherwise the
    ///   distance from the axis in the major-minor frame times the cosine against the radius
    ///   at its height; past `tol`, a circular cone is off, and an elliptical one is off when
    ///   the gap times the ratio reaches `tol`, else it is measured to the foot of the
    ///   perpendicular.
    /// - **Sphere:** the distance from the centre against the radius.
    /// - **Torus:** the distance to the foot of the perpendicular, each component within `tol`
    ///   and the square at most `tol²` (not strict).
    ///
    /// `None` for a spline, which this does not take.
    pub(crate) fn test_point_tol(&self, pos: V, tol: f64) -> Option<bool> {
        let tol = if tol <= 0.0 { RESABS } else { tol };
        match self {
            Self::Plane {
                root, normal: n, ..
            } => {
                let d = ((pos[1] - root[1]) * n[1]
                    + (pos[0] - root[0]) * n[0]
                    + (pos[2] - root[2]) * n[2])
                    .abs();
                Some(d < tol)
            }
            Self::Cone {
                centre: c,
                normal: n,
                major: m,
                ratio,
                sine,
                cosine,
                ..
            } => {
                let d = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
                if sine.abs() < RESNOR && *ratio == 1.0 {
                    let h = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
                    let r = [d[0] - h * n[0], d[1] - h * n[1], d[2] - h * n[2]];
                    return Some((len(r) - len(*m)).abs() < tol);
                }
                let lm = len(*m);
                let s = cosine * lm + (d[1] * n[1] + d[0] * n[0] + d[2] * n[2]) * sine;
                let signed = if *cosine < 0.0 { -s } else { s };
                if signed < -tol {
                    return Some(false);
                }
                let mh = [m[0] / lm, m[1] / lm, m[2] / lm];
                let x = d[1] * mh[1] + d[0] * mh[0] + d[2] * mh[2];
                let y = ((n[0] * mh[1] - n[1] * mh[0]) * d[2]
                    + (n[2] * mh[0] - n[0] * mh[2]) * d[1]
                    + (n[1] * mh[2] - n[2] * mh[1]) * d[0])
                    / ratio;
                let rho = (y * y + x * x).sqrt();
                let e = (rho * cosine - s).abs();
                if e < tol {
                    return Some(true);
                }
                if *ratio == 1.0 || tol <= ratio * e {
                    return Some(false);
                }
                let f = elliptic_cone_relax(*c, *n, *m, *ratio, *sine, *cosine, pos, pos);
                Some(len([f[0] - pos[0], f[1] - pos[1], f[2] - pos[2]]) < tol)
            }
            Self::Sphere { centre, radius, .. } => {
                let d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
                Some((len(d) - radius.abs()).abs() < tol)
            }
            Self::Torus { .. } => {
                let (f, _) = self.point_perp(pos, None)?;
                let d = [pos[0] - f[0], pos[1] - f[1], pos[2] - f[2]];
                Some(
                    d.iter().all(|v| -tol <= *v && *v <= tol)
                        && d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= tol * tol,
                )
            }
            Self::Spline { .. } => None,
        }
    }

    /// The kernel's unit normal at the parameters `uv`. The plane gives its normal, the sphere
    /// its radial direction and the torus the normal at its point. The other surfaces take the
    /// cross product of the first derivatives (of the unit first derivatives where that
    /// vanishes), reversed on a left-handed surface.
    pub fn eval_normal(&self, uv: [f64; 2]) -> Option<V> {
        match self {
            Self::Plane { normal, .. } => Some(*normal),
            Self::Sphere {
                radius,
                uv_oridir: o,
                pole_dir: z,
                reverse_v,
                ..
            } => {
                let mut w = [
                    o[2] * z[1] - o[1] * z[2],
                    o[0] * z[2] - z[0] * o[2],
                    z[0] * o[1] - o[0] * z[1],
                ];
                if *reverse_v {
                    w = neg(w);
                }
                let (mut su, mut cu) = (cw_math::libm::sin(uv[0]), cw_math::libm::cos(uv[0]));
                if *radius < 0.0 {
                    su = -su;
                    cu = -cu;
                }
                let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
                Some(normalise([
                    (sv * w[0] + cv * o[0]) * cu + z[0] * su,
                    (sv * w[1] + cv * o[1]) * cu + z[1] * su,
                    (sv * w[2] + cv * o[2]) * cu + z[2] * su,
                ]))
            }
            Self::Torus { .. } => {
                let (d, _) = self.evaluate(uv, 0)?;
                Some(self.point_normal(d.point))
            }
            Self::Cone { .. } | Self::Spline { .. } => {
                let (d, _) = self.evaluate(uv, 1)?;
                let (pu, pv) = (d.derivs[0][0], d.derivs[0][1]);
                let mut c = normalise([
                    pu[1] * pv[2] - pu[2] * pv[1],
                    pu[2] * pv[0] - pu[0] * pv[2],
                    pu[0] * pv[1] - pu[1] * pv[0],
                ]);
                if c == [0.0; 3] {
                    let a = normalise(pv);
                    let b = normalise(pu);
                    c = normalise([
                        a[2] * b[1] - b[2] * a[1],
                        b[2] * a[0] - a[2] * b[0],
                        b[0] * a[1] - a[0] * b[1],
                    ]);
                }
                Some(if self.left_handed_uv() { neg(c) } else { c })
            }
        }
    }

    /// The principal curvatures at `(u, v)`.
    ///
    /// - **Plane:** the unit u direction and the unit `N × U` (negated on a plane whose v
    ///   direction is reversed), both with curvature 0.
    /// - **Cone and torus:** those at the point there, by [`Self::point_prin_curv`].
    /// - **Sphere:** the unit first derivatives in u and v (the v one negated on a sphere
    ///   whose directions are left-handed), both with curvature `1/ρ`.
    /// - **Spline:** from its first and second derivatives by [`surf_deriv_to_curv`];
    ///   [`PrincipalCurvatures::NONE`] where it cannot give two orders of derivatives.
    ///
    /// `None` where the point cannot be evaluated.
    pub fn eval_prin_curv(&self, uv: [f64; 2]) -> Option<PrincipalCurvatures> {
        match self {
            Self::Plane {
                normal: n,
                u_deriv: u,
                reverse_v,
                ..
            } => {
                let mut w = [
                    n[1] * u[2] - n[2] * u[1],
                    n[2] * u[0] - n[0] * u[2],
                    n[0] * u[1] - n[1] * u[0],
                ];
                if *reverse_v {
                    w = neg(w);
                }
                Some(PrincipalCurvatures {
                    dir1: normalise(*u),
                    cur1: 0.0,
                    dir2: normalise(w),
                    cur2: 0.0,
                })
            }
            Self::Cone { .. } | Self::Torus { .. } => {
                let pos = self.eval(uv, 0)?.point;
                self.point_prin_curv(pos)
            }
            Self::Sphere { radius, .. } => {
                let d = self.eval(uv, 1)?;
                let first = d.derivs.first()?;
                let dir1 = normalise(first[0]);
                let mut dir2 = normalise(first[1]);
                if self.left_handed_uv() {
                    dir2 = neg(dir2);
                }
                let k = 1.0 / radius;
                Some(PrincipalCurvatures {
                    dir1,
                    cur1: k,
                    dir2,
                    cur2: k,
                })
            }
            Self::Spline { .. } => Some(match self.evaluate(uv, 2) {
                Some((d, n)) if n >= 2 => {
                    let (a, b) = (&d.derivs[0], &d.derivs[1]);
                    surf_deriv_to_curv(a[0], a[1], b[0], b[1], b[2])
                        .unwrap_or(PrincipalCurvatures::NONE)
                }
                _ => PrincipalCurvatures::NONE,
            }),
        }
    }

    /// The principal curvatures at `pos`, a point on a cone or torus (`None` on any other
    /// surface).
    ///
    /// - **Cone:** with `d = P − C`, the first direction is the unit `d·sin + (|M|·cos)·N`
    ///   along the cone's line, curvature 0; with the unit normal `n` at the point, the second
    ///   is the unit `n × t₁`. With the base ellipse's curvature vector `k` and unit direction
    ///   `e` at the point, its curvature is `(−k·n) / (e·t₂)²`, infinite where `e·t₂ = 0`.
    /// - **Torus:** the second direction is the unit `N × (P − C)` around the axis, the first
    ///   the unit `t₂ × n` around the tube with curvature `1/ρ`. With `e` the part of `C − P`
    ///   across the axis, the second curvature is `−(e·n)/|e|²`, infinite where `|e| = 0` or
    ///   the normal is zero.
    pub(crate) fn point_prin_curv(&self, pos: V) -> Option<PrincipalCurvatures> {
        match self {
            Self::Cone {
                centre,
                normal: a,
                major,
                ratio,
                sine,
                cosine,
                ..
            } => {
                let lc = len(*major) * cosine;
                let g = [
                    (pos[0] - centre[0]) * sine + lc * a[0],
                    (pos[1] - centre[1]) * sine + lc * a[1],
                    (pos[2] - centre[2]) * sine + lc * a[2],
                ];
                let dir1 = normalise(g);
                let n = self.point_normal(pos);
                let dir2 = normalise([
                    dir1[2] * n[1] - dir1[1] * n[2],
                    dir1[0] * n[2] - dir1[2] * n[0],
                    dir1[1] * n[0] - dir1[0] * n[1],
                ]);
                let k = ellipse_point_curvature(*centre, *a, *major, *ratio, pos);
                let e = ellipse_point_direction(*centre, *a, *major, *ratio, pos);
                let num = (-k[1] * n[1] - k[0] * n[0]) - k[2] * n[2];
                let den = (e[1] * dir2[1] + e[0] * dir2[0]) + e[2] * dir2[2];
                let cur2 = if den == 0.0 {
                    f64::INFINITY
                } else {
                    num / (den * den)
                };
                Some(PrincipalCurvatures {
                    dir1,
                    cur1: 0.0,
                    dir2,
                    cur2,
                })
            }
            Self::Torus {
                centre: c,
                normal: a,
                minor_radius,
                ..
            } => {
                let n = self.point_normal(pos);
                let d = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
                let dir2 = normalise([
                    a[1] * d[2] - a[2] * d[1],
                    a[2] * d[0] - a[0] * d[2],
                    a[0] * d[1] - a[1] * d[0],
                ]);
                let dir1 = normalise([
                    dir2[1] * n[2] - dir2[2] * n[1],
                    dir2[2] * n[0] - dir2[0] * n[2],
                    dir2[0] * n[1] - dir2[1] * n[0],
                ]);
                let mut e = [c[0] - pos[0], c[1] - pos[1], c[2] - pos[2]];
                let h = (a[1] * e[1] + a[0] * e[0]) + a[2] * e[2];
                e = [e[0] - a[0] * h, e[1] - a[1] * h, e[2] - h * a[2]];
                let l2 = (e[1] * e[1] + e[0] * e[0]) + e[2] * e[2];
                let cur2 = if l2 == 0.0 || (n[0] == 0.0 && n[1] == 0.0 && n[2] == 0.0) {
                    f64::INFINITY
                } else {
                    -(((e[1] / l2) * n[1] + (e[0] / l2) * n[0]) + (e[2] / l2) * n[2])
                };
                Some(PrincipalCurvatures {
                    dir1,
                    cur1: 1.0 / minor_radius,
                    dir2,
                    cur2,
                })
            }
            _ => None,
        }
    }

    /// The point and its first `nd` (at most 2) orders of derivatives at `(u, v)` by the
    /// kernel's shorter evaluator, the one a law over a surface reads. It rounds as
    /// [`Self::evaluate`] does on every surface but the torus, which folds its radii first:
    /// with `A′ = |ρ|·cos u + A`, `P = E·A′ + C + (|ρ| sin u)·N`, `P_u = (E·(−sin u) +
    /// cos u·N)·|ρ|`, `P_v = E′·A′`, `P_uu = (E·(−cos u) − sin u·N)·|ρ|`,
    /// `P_uv = (E′·(−sin u))·|ρ|` and `P_vv = E·(−A′)`.
    pub fn eval(&self, uv: [f64; 2], nd: usize) -> Option<SurfaceDerivs> {
        let nd = nd.min(2);
        match self {
            Self::Torus {
                centre,
                normal: n,
                major_radius,
                minor_radius,
                uv_oridir,
                reverse_v,
            } => {
                let (su, cu) = (cw_math::libm::sin(uv[0]), cw_math::libm::cos(uv[0]));
                let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
                let o = super::cvec::normalise(*uv_oridir);
                let mut w = [
                    o[2] * n[1] - o[1] * n[2],
                    o[0] * n[2] - o[2] * n[0],
                    o[1] * n[0] - o[0] * n[1],
                ];
                if *reverse_v {
                    w = neg(w);
                }
                let r = minor_radius.abs();
                let e = [
                    o[0] * cv + w[0] * sv,
                    o[1] * cv + w[1] * sv,
                    o[2] * cv + w[2] * sv,
                ];
                let a = r * cu + major_radius;
                let msv = -sv;
                let ep = [
                    o[0] * msv + w[0] * cv,
                    o[1] * msv + w[1] * cv,
                    o[2] * msv + w[2] * cv,
                ];
                let h = r * su;
                let point = [
                    e[0] * a + centre[0] + h * n[0],
                    e[1] * a + centre[1] + h * n[1],
                    e[2] * a + centre[2] + h * n[2],
                ];
                let mut derivs = Vec::new();
                if nd >= 1 {
                    let msu = -su;
                    derivs.push(vec![
                        [
                            (e[0] * msu + cu * n[0]) * r,
                            (e[1] * msu + cu * n[1]) * r,
                            (e[2] * msu + cu * n[2]) * r,
                        ],
                        [ep[0] * a, ep[1] * a, ep[2] * a],
                    ]);
                }
                if nd >= 2 {
                    let (mcu, msu, ma) = (-cu, -su, -a);
                    derivs.push(vec![
                        [
                            (e[0] * mcu - su * n[0]) * r,
                            (e[1] * mcu - su * n[1]) * r,
                            (e[2] * mcu - su * n[2]) * r,
                        ],
                        [ep[0] * msu * r, ep[1] * msu * r, ep[2] * msu * r],
                        [e[0] * ma, e[1] * ma, e[2] * ma],
                    ]);
                }
                Some(SurfaceDerivs { point, derivs })
            }
            _ => self.evaluate(uv, nd).map(|(d, _)| d),
        }
    }

    /// The point and its first `nd` orders of derivatives at `(u, v)`; returns the number of
    /// orders evaluated, `None` when the surface cannot be evaluated.
    pub fn evaluate(&self, uv: [f64; 2], nd: usize) -> Option<(SurfaceDerivs, usize)> {
        match self {
            Self::Plane {
                root,
                normal,
                u_deriv,
                reverse_v,
            } => Some(plane_eval(*root, *normal, *u_deriv, *reverse_v, uv, nd)),
            Self::Cone {
                centre,
                normal,
                major,
                ratio,
                sine,
                cosine,
                scale,
                reverse_u,
            } => Some(cone_eval(
                *centre, *normal, *major, *ratio, *sine, *cosine, *scale, *reverse_u, uv, nd,
            )),
            Self::Sphere {
                centre,
                radius,
                uv_oridir,
                pole_dir,
                reverse_v,
            } => Some(sphere_eval(
                *centre, *radius, *uv_oridir, *pole_dir, *reverse_v, uv, nd,
            )),
            Self::Torus {
                centre,
                normal,
                major_radius,
                minor_radius,
                uv_oridir,
                reverse_v,
            } => Some(torus_eval(
                *centre,
                *normal,
                *major_radius,
                *minor_radius,
                *uv_oridir,
                *reverse_v,
                uv,
                nd,
            )),
            Self::Spline { surface } => {
                let nd = nd.min(2);
                let d = super::spline_surface::evaluate(surface, uv[0], uv[1], nd)?;
                let mut derivs = Vec::new();
                if nd >= 1 {
                    derivs.push(vec![d.du, d.dv]);
                }
                if nd >= 2 {
                    derivs.push(vec![d.duu, d.duv, d.dvv]);
                }
                Some((
                    SurfaceDerivs {
                        point: d.point,
                        derivs,
                    },
                    nd,
                ))
            }
        }
    }
}

/// The principal curvatures of a surface from its first derivatives `pu`, `pv` and second
/// derivatives `puu`, `puv`, `pvv`; `None` where the kernel cannot work them out (a zero first
/// derivative, parallel first derivatives, or no real principal directions).
///
/// With `E′ = |P_u|²`, `G′ = |P_v|²` and `s = √(G′E′)`, the scaled fundamental forms are
/// `E = E′/s`, `F = (P_u·P_v)/s`, `G = G′/s` and, with the unit normal `n` of `P_u × P_v`
/// (none when that is zero within 10⁻¹¹), `L = (n·P_uu)/s`, `M = (n·P_uv)/s`,
/// `N = (n·P_vv)/s`. The quadratic `a·x² + b·x + c` of the principal directions has
/// `a = N·F − M·G`, `b = N·E − L·G` and `c = M·E − L·F`; each is set to zero when under
/// `|N·F|·10⁻¹¹`, and when it is under 10⁻²⁰ of another (in the kernel's order of tests); then
/// all three are divided by the first that is not zero, and each under resnor is set to zero.
/// With the discriminant `D = b² − 4ac`:
///
/// - **`√|D|` under resnor or `D = 0`:** an umbilic point; the first direction is the unit
///   `P_u`, the second the unit `n × t₁`, both with curvature `−L/E`.
/// - **`D < 0`:** none.
/// - **Otherwise:** with `r = √|D|`, the directions' coefficients are `(−2a, r + b)` and
///   `(r + b, −2c)` when `|r + b| ≥ |b − r|`, else `(b − r, −2c)` and `(−2a, b − r)`; the
///   second pair is negated when `q₂p₁ − p₂q₁ < 0`. Each direction is the unit `p·P_u + q·P_v`
///   and its curvature `−(2pq·M + p²·L + q²·N) / (2pq·F + p²·E + q²·G)`, or where the
///   denominator is zero `+∞` for a negative numerator and `−∞` otherwise. A first direction
///   that comes out zero within resabs is replaced by the unit `t₂ × n`; failing that, a zero
///   second direction by the unit `n × t₁`.
pub(crate) fn surf_deriv_to_curv(
    pu: V,
    pv: V,
    puu: V,
    puv: V,
    pvv: V,
) -> Option<PrincipalCurvatures> {
    const NORMAL_TOL: f64 = 1e-11;
    const TINY: f64 = 1e-20;
    let e1 = (pu[0] * pu[0] + pu[1] * pu[1]) + pu[2] * pu[2];
    let g1 = (pv[0] * pv[0] + pv[1] * pv[1]) + pv[2] * pv[2];
    if e1 == 0.0 || g1 == 0.0 {
        return None;
    }
    let s = (g1 * e1).sqrt();
    let e = e1 / s;
    let f = ((pv[0] * pu[0] + pv[1] * pu[1]) + pv[2] * pu[2]) / s;
    let g = g1 / s;
    let cross = [
        pv[2] * pu[1] - pv[1] * pu[2],
        pv[0] * pu[2] - pv[2] * pu[0],
        pv[1] * pu[0] - pv[0] * pu[1],
    ];
    if is_zero(cross, NORMAL_TOL) {
        return None;
    }
    let n = normalise(cross);
    let along = |w: V| ((n[1] * w[1] + n[0] * w[0]) + n[2] * w[2]) / s;
    let (l, m, nn) = (along(puu), along(puv), along(pvv));

    let tol = (nn * f).abs() * NORMAL_TOL;
    let mut a = nn * f - m * g;
    let mut b = nn * e - l * g;
    let mut c = m * e - l * f;
    for x in [&mut a, &mut b, &mut c] {
        if tol > x.abs() {
            *x = 0.0;
        }
    }
    if b.abs() != 0.0 && TINY > (a / b).abs() {
        a = 0.0;
    }
    let a_abs = a.abs();
    if a_abs != 0.0 && TINY > (b / a).abs() {
        b = 0.0;
    }
    if b.abs() != 0.0 && TINY > (c / b).abs() {
        c = 0.0;
    }
    if c.abs() != 0.0 && TINY > (b / c).abs() {
        b = 0.0;
    }
    if a_abs != 0.0 && TINY > (c / a).abs() {
        c = 0.0;
    }
    if c.abs() != 0.0 && TINY > (a / c).abs() {
        a = 0.0;
    }
    if !(a == 0.0 && b == 0.0 && c == 0.0) {
        let d = if a.abs() != 0.0 {
            a
        } else if b.abs() != 0.0 {
            b
        } else {
            c
        };
        a /= d;
        b /= d;
        c /= d;
    }
    for x in [&mut a, &mut b, &mut c] {
        if RESNOR > x.abs() {
            *x = 0.0;
        }
    }

    let n_cross = |t: V| {
        normalise([
            n[1] * t[2] - n[2] * t[1],
            n[2] * t[0] - n[0] * t[2],
            n[0] * t[1] - n[1] * t[0],
        ])
    };
    let disc = b * b - (a * 4.0) * c;
    let r = disc.abs().sqrt();
    if RESNOR > r || disc == 0.0 {
        let dir1 = normalise(pu);
        let k = -l / e;
        return Some(PrincipalCurvatures {
            dir1,
            cur1: k,
            dir2: n_cross(dir1),
            cur2: k,
        });
    }
    if 0.0 > disc {
        return None;
    }
    let (a2, c2) = (a * -2.0, c * -2.0);
    let (bmr, bpr) = (b - r, r + b);
    let (p1, q1, mut p2, mut q2) = if bpr.abs() >= bmr.abs() {
        (a2, bpr, bpr, c2)
    } else {
        (bmr, c2, a2, bmr)
    };
    if 0.0 > q2 * p1 - p2 * q1 {
        p2 = -p2;
        q2 = -q2;
    }
    let curvature = |p: f64, q: f64| {
        let pq = q * p + q * p;
        let num = (pq * m + p * p * l) + q * q * nn;
        let den = (pq * f + p * p * e) + q * q * g;
        if den == 0.0 {
            if 0.0 > num {
                f64::INFINITY
            } else {
                f64::NEG_INFINITY
            }
        } else {
            -num / den
        }
    };
    let dir = |p: f64, q: f64| {
        normalise([
            p * pu[0] + q * pv[0],
            p * pu[1] + q * pv[1],
            p * pu[2] + q * pv[2],
        ])
    };
    let mut out = PrincipalCurvatures {
        dir1: dir(p1, q1),
        cur1: curvature(p1, q1),
        dir2: dir(p2, q2),
        cur2: curvature(p2, q2),
    };
    if is_zero(out.dir1, RESABS) {
        let t = out.dir2;
        out.dir1 = normalise([
            n[2] * t[1] - n[1] * t[2],
            n[0] * t[2] - n[2] * t[0],
            n[1] * t[0] - n[0] * t[1],
        ]);
    } else if is_zero(out.dir2, RESABS) {
        out.dir2 = n_cross(out.dir1);
    }
    Some(out)
}

/// The torus's foot of the perpendicular from `pos` and the unit normal there.
///
/// The foot lies on the tube circle through the nearest point of the core circle (the one
/// facing the guess when the guess is given). On a lemon or apple torus the tube angle is kept
/// within the surface's range, moved to its nearer end when it falls outside.
#[allow(clippy::too_many_arguments)]
/// The point of the base ellipse (centre `c`, unit normal `n`, major vector `m`, radius ratio
/// `ratio`) at the angle `t`: `M·cos t + C + (N × M)·ratio·sin t` per component.
fn ellipse_point(c: V, n: V, m: V, ratio: f64, t: f64) -> V {
    let w = [
        (m[2] * n[1] - m[1] * n[2]) * ratio,
        (m[0] * n[2] - n[0] * m[2]) * ratio,
        (n[0] * m[1] - m[0] * n[1]) * ratio,
    ];
    let (st, ct) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
    [
        m[0] * ct + c[0] + w[0] * st,
        m[1] * ct + c[1] + w[1] * st,
        m[2] * ct + c[2] + w[2] * st,
    ]
}

/// Three quarters of a turn, as the kernel stores it.
const THREE_HALF_PI: f64 = f64::from_bits(0x4012_d97c_7f33_21d2);

/// The kernel's trigonometric equation `a·sin t·cos t − (b·sin t − c·cos t) = 0`, whose roots
/// are the angles at which a point's perpendicular meets an elliptical cone's ruling.
struct TrigSolver {
    a: f64,
    b: f64,
    c: f64,
    epsilon: f64,
    state: Finder,
}

impl TrigSolver {
    fn new(a: f64, b: f64, c: f64) -> Self {
        let mut m = a.abs();
        if m < b.abs() {
            m = b.abs();
        }
        if m < c.abs() {
            m = c.abs();
        }
        let e = RESABS * m;
        Self {
            a,
            b,
            c,
            epsilon: if RESNOR <= e { e } else { RESNOR },
            state: Finder::default(),
        }
    }

    /// The quadrant `(x, y)` lies in: 0 for `x > 0, y > 0`, counting anticlockwise.
    fn quadrant(x: f64, y: f64) -> u8 {
        if y <= 0.0 {
            u8::from(0.0 < x) + 2
        } else {
            u8::from(x <= 0.0)
        }
    }

    /// Finds the roots in the quarter turn of the quadrant of `(x, y)`, then in that of
    /// `(b, c)` when it differs.
    fn solve(&mut self, x: f64, y: f64) {
        let (a, b, c) = (self.a, self.b, self.c);
        let q = Self::quadrant(x, y);
        let at0 = Fval::new(0.0, c, a - b, -c, 0);
        let at1 = Fval::new(FRAC_PI_2, -b, -a - c, b, 0);
        let at2 = Fval::new(PI, -c, a + b, c, 0);
        let at3 = Fval::new(THREE_HALF_PI, b, c - a, -b, 0);
        let at4 = Fval::new(TAU, c, a - b, -c, 0);
        let (lo, hi) = match q {
            0 => (at0, at1),
            1 => (at1, at2),
            2 => (at2, at3),
            _ => (at3, at4),
        };
        find_roots(self, &lo, &hi);
        if q != Self::quadrant(b, c) {
            self.solve(b, c);
        }
    }
}

impl RootFunction for TrigSolver {
    fn state(&mut self) -> &mut Finder {
        &mut self.state
    }
    fn epsilon(&self) -> f64 {
        self.epsilon
    }
    fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
        let (s, c) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
        let asc = self.a * s * c;
        let bc = self.b * s - self.c * c;
        Some(Fval::new(
            t,
            asc - bc,
            ((c * c - s * s) * self.a - self.b * c) - self.c * s,
            bc - asc * 4.0,
            0,
        ))
    }
    fn flat(&self, v: &Fval) -> bool {
        v.f[1] == 0.0
    }
    fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
        b.t - a.t < RESNOR
    }
}

/// The kernel's foot of the perpendicular from `pos` to an elliptical cone (base centre `c`,
/// unit axis `n`, major vector `m`, radius ratio `ratio`, half-angle sine and cosine), solved
/// as a trigonometric equation in the angle. With several roots the foot nearest `g` is kept;
/// with none the origin is returned, as in the kernel.
#[allow(clippy::too_many_arguments)]
fn elliptic_cone_relax(c: V, n: V, m: V, ratio: f64, sine: f64, cosine: f64, pos: V, g: V) -> V {
    let w = [
        (n[1] * m[2] - n[2] * m[1]) * ratio,
        (n[2] * m[0] - n[0] * m[2]) * ratio,
        (n[0] * m[1] - n[1] * m[0]) * ratio,
    ];
    let l = len(m);
    let lm = l * ratio;
    let q = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
    let x = q[0] * m[0] + q[1] * m[1] + m[2] * q[2];
    let y = q[0] * w[0] + q[1] * w[1] + q[2] * w[2];
    let (l2, lm2) = (l * l, lm * lm);
    let h = (l * cosine) / sine;
    let h2 = h * h;
    let k0 = (n[1] * q[1] + n[0] * q[0] + n[2] * q[2]) * h + h2;
    let mut f = TrigSolver::new((l2 - lm2) * k0, (h2 + lm2) * x, (h2 + l2) * y);
    let gx = (g[0] - c[0]) * m[0] + m[1] * (g[1] - c[1]) + m[2] * (g[2] - c[2]);
    let gy = w[1] * (g[1] - c[1]) + (g[0] - c[0]) * w[0] + w[2] * (g[2] - c[2]);
    f.solve(gx, gy);
    let roots = &f.state.roots;
    let mut out = [0.0; 3];
    let mut best = NULL_VALUE;
    for r in roots {
        let (s, co) = (cw_math::libm::sin(r.at.t), cw_math::libm::cos(r.at.t));
        let k = (co * x + s * y + k0) / (co * l2 * co + s * lm2 * s + h2);
        let hh = (k - 1.0) * h;
        let p = [
            (m[0] * co + w[0] * s) * k + c[0] + n[0] * hh,
            (m[1] * co + w[1] * s) * k + c[1] + n[1] * hh,
            (m[2] * co + w[2] * s) * k + c[2] + n[2] * hh,
        ];
        if roots.len() == 1 {
            return p;
        }
        let d2 = (p[0] - g[0]) * (p[0] - g[0])
            + (p[1] - g[1]) * (p[1] - g[1])
            + (p[2] - g[2]) * (p[2] - g[2]);
        if best == NULL_VALUE || d2 < best {
            out = p;
            best = d2;
        }
    }
    out
}

/// The point, first and second derivatives of an ellipse at the angle `t`, in the kernel's
/// arithmetic.
fn ellipse_eval(c: V, n: V, m: V, ratio: f64, t: f64) -> [V; 3] {
    let w = [
        (m[2] * n[1] - m[1] * n[2]) * ratio,
        (m[0] * n[2] - n[0] * m[2]) * ratio,
        (n[0] * m[1] - m[0] * n[1]) * ratio,
    ];
    let (st, ct) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
    let ws = [w[0] * st, w[1] * st, w[2] * st];
    [
        [
            m[0] * ct + c[0] + ws[0],
            m[1] * ct + c[1] + ws[1],
            m[2] * ct + c[2] + ws[2],
        ],
        [
            w[0] * ct - st * m[0],
            w[1] * ct - st * m[1],
            w[2] * ct - st * m[2],
        ],
        [-ct * m[0] - ws[0], -ct * m[1] - ws[1], -ct * m[2] - ws[2]],
    ]
}

/// `(p − P)·D` with the terms summed `y, x, z`.
fn foot_residual(p: V, e: &[V; 3]) -> f64 {
    (p[1] - e[0][1]) * e[1][1] + (p[0] - e[0][0]) * e[1][0] + (p[2] - e[0][2]) * e[1][2]
}

/// The kernel's foot of the perpendicular from `pos` to an unbounded ellipse (centre `c`, unit
/// normal `n`, major vector `m`, radius ratio `ratio`), taken without a guess. `None` where the
/// kernel reports an error.
///
/// A point on the axis falls on the quarter point. On a circle the point moves radially onto
/// it. On an ellipse the start angle blends the point's central angle with its angle across
/// the major axis (when that is defined), weighted by the squared ratio; Newton steps on the
/// tangent residual follow, with steps of 0.1 where the step would be too large. Three rounds
/// are made, the later two starting from a bracket of the residual's sign change and the last
/// without the curvature term; the foot is the last point evaluated when none converges.
fn ellipse_foot(c: V, n: V, m: V, ratio: f64, pos: V) -> Option<V> {
    let mut d = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
    let k = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
    d = [d[0] - n[0] * k, d[1] - n[1] * k, d[2] - n[2] * k];
    if is_zero(d, RESABS) {
        let mut t = FRAC_PI_2;
        map_into_range(
            -PI - RESNOR,
            PI - RESNOR,
            &mut t,
            TAU,
            MapSetting::OutsideHiOpen,
        );
        return Some(ellipse_eval(c, n, m, ratio, t)[0]);
    }
    if ratio == 1.0 {
        let f = (len_sq(m) / (d[1] * d[1] + d[0] * d[0] + d[2] * d[2])).sqrt();
        let d = [d[0] * f, d[1] * f, d[2] * f];
        return Some([d[0] + c[0], d[1] + c[1], d[2] + c[2]]);
    }
    let tol = RESABS * 0.001;
    let mut foot = [0.0; 3];
    for round in [1, 3, 5] {
        // The start angle.
        let x1 = d[0] * m[0] + d[1] * m[1] + d[2] * m[2];
        let y1 = ((n[2] * m[0] - n[0] * m[2]) * d[1]
            + (n[1] * m[2] - n[2] * m[1]) * d[0]
            + (n[0] * m[1] - n[1] * m[0]) * d[2])
            / ratio;
        if y1 == 0.0 && x1 == 0.0 {
            return None;
        }
        let t1 = cw_math::libm::atan2(y1, x1);
        let q = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
        let x2 =
            (m[1] * q[1] + m[0] * q[0] + m[2] * q[2]) / (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        let r2 = ratio * ratio;
        let mut t = if x2.abs() < 1.0 - r2 {
            let mut y2 = (1.0 - x2 * x2).sqrt();
            if (n[2] * m[0] - n[0] * m[2]) * q[1]
                + (n[1] * m[2] - n[2] * m[1]) * q[0]
                + (n[0] * m[1] - n[1] * m[0]) * q[2]
                < 0.0
            {
                y2 = -y2;
            }
            if y2 == 0.0 && x2 == 0.0 {
                return None;
            }
            (1.0 - r2) * cw_math::libm::atan2(y2, x2) + t1 * r2
        } else {
            t1
        };
        map_into_range(
            -PI - RESNOR,
            PI - RESNOR,
            &mut t,
            TAU,
            MapSetting::OutsideHiOpen,
        );
        // A bracket of the residual's sign change about the start.
        if round > 1 {
            let f0 = foot_residual(pos, &ellipse_eval(c, n, m, ratio, t));
            let (mut a, mut b, mut h) = (t, t, 0.1);
            for _ in 0..200 {
                b += h;
                let eb = ellipse_eval(c, n, m, ratio, b);
                a -= h;
                let fb = (pos[1] - eb[0][1]) * eb[1][1]
                    + (pos[0] - eb[0][0]) * eb[1][0]
                    + (pos[2] - eb[0][2]) * eb[1][2];
                let fa = foot_residual(pos, &ellipse_eval(c, n, m, ratio, a)) * f0;
                if 0.0 < fb * f0 {
                    if fa <= 0.0 {
                        t = h * 0.5 + a;
                        break;
                    }
                } else {
                    if 0.0 < fa {
                        t = b - h * 0.5;
                        break;
                    }
                    if h < 0.0001 {
                        t = h * 0.5 + a;
                        break;
                    }
                    b -= h;
                    a += h;
                    h *= 0.1;
                }
            }
        }
        // Newton steps.
        let mut small = false;
        for _ in 0..200 {
            let e = ellipse_eval(c, n, m, ratio, t);
            foot = e[0];
            let dv = [pos[0] - e[0][0], pos[1] - e[0][1], pos[2] - e[0][2]];
            let tu = normalise(e[1]);
            let r = tu[0] * dv[0] + tu[1] * dv[1] + tu[2] * dv[2];
            if small || r.abs() < tol {
                return Some(foot);
            }
            let p1 = e[1];
            let mut den = p1[1] * p1[1] + p1[0] * p1[0] + p1[2] * p1[2];
            if round < 4 {
                let p2 = e[2];
                den -= p2[1] * dv[1] + p2[0] * dv[0] + p2[2] * dv[2];
            }
            let g = p1[1] * dv[1] + p1[0] * dv[0] + p1[2] * dv[2];
            if den.abs() * FRAC_PI_8 <= g.abs() {
                t += if (g < 0.0) == (den < 0.0) { 0.1 } else { -0.1 };
            } else {
                let delta = g / den;
                t += delta;
                small = delta.abs() <= RESNOR;
            }
        }
    }
    Some(foot)
}

/// The kernel's unit tangent of an ellipse (centre `c`, unit normal `n`, major vector `m`,
/// radius ratio `ratio`) at the angle of `pos`; zero for a point within the smaller of the
/// absolute tolerance and a tenth of the major radius of the axis.
fn ellipse_direction(c: V, n: V, m: V, ratio: f64, pos: V) -> V {
    let mh = normalise(m);
    let w = [
        n[1] * mh[2] - n[2] * mh[1],
        n[2] * mh[0] - n[0] * mh[2],
        n[0] * mh[1] - n[1] * mh[0],
    ];
    let d = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
    let x = d[1] * mh[1] + d[0] * mh[0] + d[2] * mh[2];
    let y = w[1] * d[1] + w[0] * d[0] + w[2] * d[2];
    let lim = len_sq(m) * 0.01;
    let tol = if RESABS * RESABS <= lim {
        RESABS * RESABS
    } else {
        lim
    };
    if tol <= y * y + x * x {
        let y = y / ratio;
        let x = ratio * x;
        normalise([
            x * w[0] - y * mh[0],
            x * w[1] - y * mh[1],
            x * w[2] - y * mh[2],
        ])
    } else {
        [0.0; 3]
    }
}

/// The kernel's central angle of `pos` about an unbounded ellipse, near the angle `guess`
/// when given. `None` where the kernel reports an error: the point on the axis with the
/// major and minor directions both perpendicular to it.
fn ellipse_param_central(c: V, n: V, m: V, ratio: f64, pos: V, guess: Option<f64>) -> Option<f64> {
    ellipse_angle(c, n, m, ratio, pos, guess)
}

/// The kernel's central angle of `pos` about the ellipse of centre `c`, unit normal `n`,
/// major axis `m` and radius ratio `ratio`: in `[-π, π)` shifted down by the normal
/// resolution, or within half a turn of `guess` when given. `None` where the kernel
/// reports an error: the point on the axis with the major and minor directions both
/// perpendicular to it. For a ratio other than 1 the kernel's `param` first moves `pos` to
/// its foot on the ellipse; this is the angle of the point as given.
#[must_use]
pub fn ellipse_angle(c: V, n: V, m: V, ratio: f64, pos: V, guess: Option<f64>) -> Option<f64> {
    let mut d = [pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]];
    let h = n[1] * d[1] + n[0] * d[0] + n[2] * d[2];
    d = [d[0] - n[0] * h, d[1] - n[1] * h, d[2] - n[2] * h];
    if is_zero(d, ANGLE_END_TOLERANCE) {
        d = match guess {
            None => [
                m[2] * n[1] - m[1] * n[2],
                m[0] * n[2] - n[0] * m[2],
                n[0] * m[1] - m[0] * n[1],
            ],
            Some(g) => {
                let q = ellipse_point(c, n, m, ratio, g);
                [q[0] - c[0], q[1] - c[1], q[2] - c[2]]
            }
        };
    }
    let x = m[1] * d[1] + m[0] * d[0] + m[2] * d[2];
    let y = ((n[1] * m[2] - n[2] * m[1]) * d[0]
        + (n[2] * m[0] - n[0] * m[2]) * d[1]
        + (n[0] * m[1] - n[1] * m[0]) * d[2])
        / ratio;
    if y == 0.0 && x == 0.0 {
        return None;
    }
    let mut t = cw_math::libm::atan2(y, x);
    match guess {
        None => {
            map_into_range(
                -PI - RESNOR,
                PI - RESNOR,
                &mut t,
                TAU,
                MapSetting::OutsideHiOpen,
            );
        }
        Some(g) => {
            map_into_interval(g - PI, g + PI, &mut t, TAU);
        }
    }
    Some(t)
}

/// The kernel's foot of the perpendicular from `pos` to a circular cone or cylinder (base
/// centre `c`, unit axis `n`, major vector `m`, half-angle sine and cosine).
///
/// On a cylinder the point is moved radially onto the circle through its own height (onto
/// the circle's quarter point when it lies on the axis). On a cone the foot lies on the ruling
/// at the point's angle, near the guessed angle when given (turned half a turn when the angle
/// found is more than a quarter turn from it); a foot past the apex is tried again without the
/// guess and otherwise falls on the apex.
#[allow(clippy::too_many_arguments)]
fn cone_foot(
    c: V,
    n: V,
    m: V,
    ratio: f64,
    sine: f64,
    cosine: f64,
    pos: V,
    guess: Option<[f64; 2]>,
) -> Option<V> {
    if sine.abs() < RESNOR {
        let h = (pos[1] - c[1]) * n[1] + (pos[0] - c[0]) * n[0] + (pos[2] - c[2]) * n[2];
        let cc = [h * n[0] + c[0], h * n[1] + c[1], h * n[2] + c[2]];
        return ellipse_foot(cc, n, m, ratio, pos);
    }
    let l = len(m);
    let a = (l * cosine) / sine;
    let apex = [c[0] - n[0] * a, c[1] - n[1] * a, c[2] - n[2] * a];
    let ruling_foot = |g: Option<[f64; 2]>| -> Option<Option<V>> {
        let mut t = ellipse_param_central(c, n, m, 1.0, pos, g.map(|g| g[1]))?;
        if let Some(g) = g {
            let gv = g[1];
            map_into_interval(gv, gv + TAU, &mut t, TAU);
            if gv + FRAC_PI_2 < t && t < gv + 3.0 * FRAC_PI_2 {
                t += PI;
            }
        }
        let e = ellipse_point(c, n, m, 1.0, t);
        let g = normalise([
            l * n[0] * cosine + (e[0] - c[0]) * sine,
            (e[1] - c[1]) * sine + l * n[1] * cosine,
            (e[2] - c[2]) * sine + l * n[2] * cosine,
        ]);
        let s = (pos[1] - e[1]) * g[1] + (pos[0] - e[0]) * g[0] + (pos[2] - e[2]) * g[2];
        let at = (apex[1] - e[1]) * g[1] + (apex[0] - e[0]) * g[0] + (apex[2] - e[2]) * g[2];
        if (at < 0.0 && s < at) || (0.0 < at && at < s) {
            return Some(None);
        }
        Some(Some([g[0] * s + e[0], g[1] * s + e[1], g[2] * s + e[2]]))
    };
    if let Some(f) = ruling_foot(guess)? {
        return Some(f);
    }
    if guess.is_some()
        && let Some(f) = ruling_foot(None)?
    {
        return Some(f);
    }
    Some(apex)
}

#[allow(clippy::too_many_arguments)]
fn torus_point_perp(
    c: V,
    n: V,
    major: f64,
    minor: f64,
    ori: V,
    reverse_v: bool,
    pos: V,
    guess: Option<[f64; 2]>,
) -> (V, V) {
    let (dx, dy, dz) = (pos[0] - c[0], pos[1] - c[1], pos[2] - c[2]);
    let h = n[1] * dy + n[0] * dx + n[2] * dz;
    let mut ring = [dx - n[0] * h, dy - n[1] * h, dz - n[2] * h];
    let ring_len_sq = ring[0] * ring[0] + ring[1] * ring[1] + ring[2] * ring[2];
    let guess_v = |g: [f64; 2]| if reverse_v { -g[1] } else { g[1] };
    if RESABS * RESABS <= ring_len_sq {
        if let Some(g) = guess {
            let o = normalise(ori);
            let w = normalise([
                n[1] * o[2] - n[2] * o[1],
                n[2] * o[0] - n[0] * o[2],
                n[0] * o[1] - n[1] * o[0],
            ]);
            let v = atan2_or_zero(
                w[1] * ring[1] + w[0] * ring[0] + w[2] * ring[2],
                o[1] * ring[1] + o[0] * ring[0] + o[2] * ring[2],
            );
            let mut gv = guess_v(g);
            map_into_interval(v, v + TAU, &mut gv, TAU);
            if v + FRAC_PI_2 < gv && gv < v + 3.0 * FRAC_PI_2 {
                ring = neg(ring);
            }
        }
    } else if let Some(g) = guess {
        let o = normalise(ori);
        let w = normalise([
            o[2] * n[1] - n[2] * o[1],
            n[2] * o[0] - n[0] * o[2],
            n[0] * o[1] - o[0] * n[1],
        ]);
        let gv = guess_v(g);
        let (s, cs) = (cw_math::libm::sin(gv), cw_math::libm::cos(gv));
        ring = [
            o[0] * cs + w[0] * s,
            o[1] * cs + w[1] * s,
            o[2] * cs + w[2] * s,
        ];
    } else {
        ring = normalise(ori);
    }
    let k = major / len(ring);
    ring = [ring[0] * k, ring[1] * k, ring[2] * k];
    let mut dd = [dx - ring[0], dy - ring[1], dz - ring[2]];
    let mut rh = normalise(ring);
    if minor < 0.0 {
        rh = neg(rh);
    }
    let mut recompute;
    let mut a;
    if is_zero(dd, RESABS) {
        recompute = guess.is_some();
        match guess {
            Some(g) => a = g[0],
            None => {
                dd = ring;
                a = 0.0;
            }
        }
    } else {
        recompute = false;
        a = atan2_or_zero(
            n[1] * dd[1] + n[0] * dd[0] + n[2] * dd[2],
            rh[1] * dd[1] + rh[0] * dd[0] + rh[2] * dd[2],
        );
        if let (true, Some(g)) = (0.0 < major, guess) {
            let mut gu = g[0];
            map_into_interval(a, a + TAU, &mut gu, TAU);
            if a + FRAC_PI_2 < gu && gu < a + 3.0 * FRAC_PI_2 {
                a += PI;
                recompute = true;
            }
        }
    }
    if minor.abs() + RESABS > major {
        let mut lim = atan2_or_zero(KernelSurface::torus_apex_dist(major, minor), -major);
        if (major - minor.abs()).abs() < RESABS {
            lim = PI;
        }
        map_into_interval(-lim, lim, &mut a, TAU);
        let tol = RESABS / minor.abs().max(RESABS);
        if !Interval::new(-lim, lim).contains(a, tol) {
            let apple = 0.0 < major && major <= minor.abs() - RESABS;
            if apple || !map_into_interval(-lim, lim, &mut a, PI) {
                let up = 0.0 <= dd[1] * n[1] + dd[0] * n[0] + dd[2] * n[2];
                a = if up { lim } else { -lim };
            }
            recompute = true;
        }
    }
    if recompute {
        let (s, cs) = (cw_math::libm::sin(a), cw_math::libm::cos(a));
        dd = [
            rh[0] * cs + s * n[0],
            s * n[1] + rh[1] * cs,
            s * n[2] + rh[2] * cs,
        ];
    }
    let mut nrm = normalise(dd);
    if minor < 0.0 {
        nrm = neg(nrm);
    }
    (
        [
            minor * nrm[0] + ring[0] + c[0],
            ring[1] + c[1] + minor * nrm[1],
            ring[2] + c[2] + minor * nrm[2],
        ],
        nrm,
    )
}

fn plane_eval(
    root: V,
    normal: V,
    pu: V,
    reverse_v: bool,
    uv: [f64; 2],
    nd: usize,
) -> (SurfaceDerivs, usize) {
    let (n, u) = (normal, pu);
    let mut pv = [
        n[1] * u[2] - n[2] * u[1],
        n[2] * u[0] - n[0] * u[2],
        n[0] * u[1] - n[1] * u[0],
    ];
    if reverse_v {
        pv = neg(pv);
    }
    let point = [
        uv[0] * pu[0] + root[0] + uv[1] * pv[0],
        uv[0] * pu[1] + root[1] + uv[1] * pv[1],
        uv[0] * pu[2] + root[2] + uv[1] * pv[2],
    ];
    let mut derivs = Vec::new();
    for order in 1..=nd {
        if order == 1 {
            derivs.push(vec![pu, pv]);
        } else {
            derivs.push(vec![[0.0; 3]; order + 1]);
        }
    }
    (SurfaceDerivs { point, derivs }, nd)
}

#[allow(clippy::too_many_arguments)]
fn cone_eval(
    centre: V,
    n: V,
    m: V,
    ratio: f64,
    sine: f64,
    cosine: f64,
    scale_u: f64,
    reverse_u: bool,
    uv: [f64; 2],
    nd: usize,
) -> (SurfaceDerivs, usize) {
    let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
    let minor = [
        (n[1] * m[2] - n[2] * m[1]) * ratio,
        (n[2] * m[0] - n[0] * m[2]) * ratio,
        (n[0] * m[1] - n[1] * m[0]) * ratio,
    ];
    let k = scale_u / (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).sqrt();
    let (mut sp, mut cp, mut sc) = (sine, cosine, scale_u);
    if cp < 0.0 {
        sp = -sp;
        cp = -cp;
    }
    if reverse_u {
        sc = -sc;
        sp = -sp;
    }
    let r = [
        minor[0] * sv + m[0] * cv,
        minor[1] * sv + m[1] * cv,
        minor[2] * sv + m[2] * cv,
    ];
    let t = [
        m[0] * -sv + minor[0] * cv,
        m[1] * -sv + minor[1] * cv,
        m[2] * -sv + minor[2] * cv,
    ];
    let f = uv[0] * sp * k + 1.0;
    let along = uv[0] * sc * cp;
    let point = [
        r[0] * f + centre[0] + along * n[0],
        r[1] * f + centre[1] + along * n[1],
        r[2] * f + centre[2] + along * n[2],
    ];
    let mut derivs = Vec::new();
    if nd >= 1 {
        let axial = cp * sc;
        let rate = sp * k;
        derivs.push(vec![
            [
                axial * n[0] + r[0] * rate,
                axial * n[1] + r[1] * rate,
                r[2] * rate + axial * n[2],
            ],
            [t[0] * f, t[1] * f, t[2] * f],
        ]);
        // Orders from the second: only the entries with at most one u derivative are
        // non-zero; they take the radial vector and its tangent in turn, the sign changing
        // every second step.
        let vecs = [r, t];
        let mut which = 1usize;
        let mut sign = 1.0f64;
        for order in 2..=nd {
            let mut row = vec![[0.0; 3]; order + 1];
            let c = sign * sp * k;
            row[order - 1] = scale(vecs[which], c);
            which = 1 - which;
            if which == 0 {
                sign = -sign;
            }
            let c = sign * f;
            row[order] = scale(vecs[which], c);
            derivs.push(row);
        }
    }
    (SurfaceDerivs { point, derivs }, nd)
}

/// The coefficient of an entry with `a` u derivatives on a sphere or torus: `ρ cos u` for an
/// even `a`, `−ρ sin u` for an odd one, the major radius added on the torus when `a = 0`, and
/// negated when `a / 2` is odd.
fn revolved_coef(a: usize, cu: f64, su: f64, major: Option<f64>) -> f64 {
    let mut c = if a & 1 == 0 { cu } else { -su };
    if a == 0 {
        if let Some(big) = major {
            c += big;
        }
    } else if (a / 2) & 1 == 1 {
        c = -c;
    }
    c
}

/// The derivatives of a sphere or torus from the order-0 and order-1 u vectors (`q`, `pu`), the
/// circle vectors `E`, `E′` and the coefficients.
#[allow(clippy::too_many_arguments)]
fn revolved_derivs(
    q: V,
    pu: V,
    e: V,
    ep: V,
    cu: f64,
    su: f64,
    major: Option<f64>,
    nd: usize,
) -> Vec<Vec<V>> {
    let mut derivs = Vec::new();
    for n in 1..=nd {
        let mut row = Vec::with_capacity(n + 1);
        let first = if n & 1 == 1 { pu } else { q };
        row.push(if (n >> 1) & 1 == 1 { neg(first) } else { first });
        for j in 1..=n {
            let a = n - j;
            let coef = revolved_coef(a, cu, su, major);
            let mut vec = if j & 1 == 1 { ep } else { e };
            if (j / 2) & 1 == 1 {
                vec = neg(vec);
            }
            row.push(scale(vec, coef));
        }
        derivs.push(row);
    }
    derivs
}

fn sphere_eval(
    centre: V,
    radius: f64,
    ori: V,
    pole: V,
    reverse_v: bool,
    uv: [f64; 2],
    nd: usize,
) -> (SurfaceDerivs, usize) {
    let mut w = [
        ori[2] * pole[1] - ori[1] * pole[2],
        ori[0] * pole[2] - ori[2] * pole[0],
        ori[1] * pole[0] - ori[0] * pole[1],
    ];
    if reverse_v {
        w = neg(w);
    }
    let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
    let su = cw_math::libm::sin(uv[0]) * radius.abs();
    let cu = cw_math::libm::cos(uv[0]) * radius.abs();
    let e = [
        cv * ori[0] + w[0] * sv,
        cv * ori[1] + w[1] * sv,
        cv * ori[2] + w[2] * sv,
    ];
    let q = [
        e[0] * cu + su * pole[0],
        e[1] * cu + su * pole[1],
        e[2] * cu + su * pole[2],
    ];
    let point = [q[0] + centre[0], q[1] + centre[1], q[2] + centre[2]];
    let mut derivs = Vec::new();
    if nd >= 1 {
        let ep = [
            w[0] * cv + -sv * ori[0],
            w[1] * cv + -sv * ori[1],
            -sv * ori[2] + w[2] * cv,
        ];
        let pu = [
            -su * e[0] + cu * pole[0],
            e[1] * -su + cu * pole[1],
            cu * pole[2] + e[2] * -su,
        ];
        derivs = revolved_derivs(q, pu, e, ep, cu, su, None, nd);
    }
    (SurfaceDerivs { point, derivs }, nd)
}

#[allow(clippy::too_many_arguments)]
fn torus_eval(
    centre: V,
    n: V,
    major: f64,
    minor: f64,
    ori: V,
    reverse_v: bool,
    uv: [f64; 2],
    nd: usize,
) -> (SurfaceDerivs, usize) {
    let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
    let ori = super::cvec::normalise(ori);
    let mut w = [
        ori[2] * n[1] - ori[1] * n[2],
        ori[0] * n[2] - ori[2] * n[0],
        ori[1] * n[0] - ori[0] * n[1],
    ];
    if reverse_v {
        w = neg(w);
    }
    let su = cw_math::libm::sin(uv[0]) * minor.abs();
    let cu = cw_math::libm::cos(uv[0]) * minor.abs();
    let e = [
        w[0] * sv + ori[0] * cv,
        w[1] * sv + ori[1] * cv,
        w[2] * sv + ori[2] * cv,
    ];
    let q = [
        su * n[0] + e[0] * cu,
        su * n[1] + e[1] * cu,
        su * n[2] + e[2] * cu,
    ];
    let point = [
        e[0] * major + centre[0] + q[0],
        e[1] * major + centre[1] + q[1],
        e[2] * major + centre[2] + q[2],
    ];
    let mut derivs = Vec::new();
    if nd >= 1 {
        let pu = [
            cu * n[0] + -su * e[0],
            -su * e[1] + cu * n[1],
            cu * n[2] + e[2] * -su,
        ];
        let msv = -sv;
        let ep = [
            w[0] * cv + ori[0] * msv,
            w[1] * cv + ori[1] * msv,
            w[2] * cv + ori[2] * msv,
        ];
        derivs = revolved_derivs(q, pu, e, ep, cu, su, Some(major), nd);
    }
    (SurfaceDerivs { point, derivs }, nd)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::{Cone, Cylinder, Sphere, Torus};
    use cw_math::eval::SurfaceEvaluator;
    use cw_math::{Point2, Point3, Vector3};

    fn close(a: V, b: cw_math::Vector3) -> bool {
        (a[0] - b.x).abs() < 1e-12 && (a[1] - b.y).abs() < 1e-12 && (a[2] - b.z).abs() < 1e-12
    }

    fn check(s: &Surface) {
        let k = KernelSurface::from_surface(s);
        for &(u, v) in &[(0.3, 0.7), (-0.4, 2.5), (0.9, -1.2)] {
            let (d, _) = k.evaluate([u, v], 2).unwrap();
            let g = s.evaluate(Point2::new(u, v), 2).unwrap();
            let p = g.point;
            assert!(close(d.point, Vector3::new(p.x, p.y, p.z)), "{s:?} point");
            assert!(close(d.derivs[0][0], g.du), "{s:?} du");
            assert!(close(d.derivs[0][1], g.dv), "{s:?} dv");
            assert!(close(d.derivs[1][0], g.duu), "{s:?} duu");
            assert!(close(d.derivs[1][1], g.duv), "{s:?} duv");
            assert!(close(d.derivs[1][2], g.dvv), "{s:?} dvv");
        }
    }

    #[test]
    fn param_inverts_evaluation() {
        let o = Point3::new(1.0, -2.0, 0.5);
        let ax = Vector3::new(0.0, 0.6, 0.8);
        let surfaces = [
            Surface::Cylinder(Cylinder::create(o, ax, 2.0).unwrap()),
            Surface::Cone(Cone::create(o, ax, 2.0, 0.4).unwrap()),
            Surface::Sphere(Sphere::create(o, 3.0).unwrap()),
            Surface::Torus(Torus::create(o, ax, 5.0, 1.5).unwrap()),
            Surface::Plane(crate::surface::Plane::create(o, Vector3::new(0.0, 1.0, 1.0)).unwrap()),
        ];
        for s in &surfaces {
            let k = KernelSurface::from_surface(s);
            for &uv in &[[0.3, 0.7], [-0.4, 2.5], [0.9, -1.2]] {
                let (d, _) = k.evaluate(uv, 0).unwrap();
                let back = k.param(d.point, None);
                assert!(
                    (back[0] - uv[0]).abs() < 1e-12 && (back[1] - uv[1]).abs() < 1e-12,
                    "{s:?}: {uv:?} -> {back:?}"
                );
                let n = k.point_normal(d.point);
                let (d1, _) = k.evaluate(uv, 1).unwrap();
                let (pu, pv) = (d1.derivs[0][0], d1.derivs[0][1]);
                let c = [
                    pu[1] * pv[2] - pu[2] * pv[1],
                    pu[2] * pv[0] - pu[0] * pv[2],
                    pu[0] * pv[1] - pu[1] * pv[0],
                ];
                let mut c = normalise(c);
                if k.left_handed_uv() {
                    c = neg(c);
                }
                assert!(
                    (n[0] - c[0]).abs() < 1e-12
                        && (n[1] - c[1]).abs() < 1e-12
                        && (n[2] - c[2]).abs() < 1e-12,
                    "{s:?}: normal {n:?} vs {c:?}"
                );
            }
        }
    }

    #[test]
    fn perpendicular_feet_lie_on_the_surface_along_the_normal() {
        let o = Point3::new(1.0, -2.0, 0.5);
        let ax = Vector3::new(0.0, 0.6, 0.8);
        let surfaces = [
            Surface::Sphere(Sphere::create(o, 3.0).unwrap()),
            Surface::Torus(Torus::create(o, ax, 5.0, 1.5).unwrap()),
            Surface::Plane(crate::surface::Plane::create(o, Vector3::new(0.0, 1.0, 1.0)).unwrap()),
        ];
        for s in &surfaces {
            let k = KernelSurface::from_surface(s);
            for &uv in &[[0.3, 0.7], [-0.4, 2.5], [0.9, -1.2]] {
                let (d, _) = k.evaluate(uv, 0).unwrap();
                let nrm = k.point_normal(d.point);
                let off = [
                    d.point[0] + 0.25 * nrm[0],
                    d.point[1] + 0.25 * nrm[1],
                    d.point[2] + 0.25 * nrm[2],
                ];
                for g in [None, Some(uv)] {
                    let (foot, n) = k.point_perp(off, g).unwrap();
                    assert!(
                        (0..3).all(|i| (foot[i] - d.point[i]).abs() < 1e-12),
                        "{s:?} {uv:?} {g:?}: {foot:?} vs {:?}",
                        d.point
                    );
                    assert!((0..3).all(|i| (n[i] - nrm[i]).abs() < 1e-12));
                }
            }
        }
    }

    #[test]
    fn perpendicular_feet_on_cones_and_cylinders() {
        use crate::surface::{EllipticalCone, EllipticalCylinder};
        let o = Point3::new(1.0, -2.0, 0.5);
        let ax = Vector3::new(0.0, 0.6, 0.8);
        let maj = Vector3::new(1.0, 0.0, 0.0);
        let surfaces = [
            Surface::Cylinder(Cylinder::create(o, ax, 2.0).unwrap()),
            Surface::Cone(Cone::create(o, ax, 2.0, 0.4).unwrap()),
            Surface::EllipticalCylinder(EllipticalCylinder::create(o, ax, maj, 3.0, 2.0).unwrap()),
            Surface::EllipticalCone(EllipticalCone::create(o, ax, maj, 3.0, 2.0, 0.3).unwrap()),
        ];
        for s in &surfaces {
            let k = KernelSurface::from_surface(s);
            for &uv in &[[0.3, 0.7], [-0.4, 2.5], [0.9, -1.2]] {
                let (d, _) = k.evaluate(uv, 0).unwrap();
                let nrm = k.point_normal(d.point);
                let len = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]).sqrt();
                assert!((len - 1.0).abs() < 1e-12, "{s:?}: normal {nrm:?}");
                let off = [
                    d.point[0] + 0.1 * nrm[0],
                    d.point[1] + 0.1 * nrm[1],
                    d.point[2] + 0.1 * nrm[2],
                ];
                for g in [None, Some(uv)] {
                    let (foot, n) = k.point_perp(off, g).unwrap();
                    assert!(
                        (0..3).all(|i| (foot[i] - d.point[i]).abs() < 1e-8),
                        "{s:?} {uv:?} {g:?}: {foot:?} vs {:?}",
                        d.point
                    );
                    assert!((0..3).all(|i| (n[i] - nrm[i]).abs() < 1e-8));
                }
            }
        }
    }

    #[test]
    fn analytic_forms_evaluate_as_the_geometry() {
        let o = Point3::new(1.0, -2.0, 0.5);
        let ax = Vector3::new(0.0, 0.6, 0.8);
        check(&Surface::Cylinder(Cylinder::create(o, ax, 2.0).unwrap()));
        check(&Surface::Cone(Cone::create(o, ax, 2.0, 0.4).unwrap()));
        check(&Surface::Sphere(Sphere::create(o, 3.0).unwrap()));
        check(&Surface::Torus(Torus::create(o, ax, 5.0, 1.5).unwrap()));
        check(&Surface::Plane(
            crate::surface::Plane::create(o, Vector3::new(0.0, 1.0, 1.0)).unwrap(),
        ));
    }

    fn sorted_abs(p: &PrincipalCurvatures) -> [f64; 2] {
        let (a, b) = (p.cur1.abs(), p.cur2.abs());
        if a <= b { [a, b] } else { [b, a] }
    }

    fn dot(a: V, b: V) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }

    #[test]
    fn principal_curvatures_of_the_analytic_surfaces() {
        let o = Point3::new(1.0, -2.0, 0.5);
        let ax = Vector3::new(0.0, 0.6, 0.8);
        let sphere = Surface::Sphere(Sphere::create(o, 3.0).unwrap());
        let k = KernelSurface::from_surface(&sphere);
        for &uv in &[[0.3, 0.7], [-0.4, 2.5]] {
            let p = k.eval_prin_curv(uv).unwrap();
            assert!((p.cur1 - 1.0 / 3.0).abs() < 1e-15 && p.cur1 == p.cur2);
            assert!(dot(p.dir1, p.dir2).abs() < 1e-12);
        }
        let plane =
            Surface::Plane(crate::surface::Plane::create(o, Vector3::new(0.0, 1.0, 1.0)).unwrap());
        let p = KernelSurface::from_surface(&plane)
            .eval_prin_curv([0.2, 0.4])
            .unwrap();
        assert_eq!((p.cur1, p.cur2), (0.0, 0.0));
        assert!(dot(p.dir1, p.dir2).abs() < 1e-15);

        // The analytic forms agree with the general formula on the surface's derivatives.
        let surfaces = [
            Surface::Cylinder(Cylinder::create(o, ax, 2.0).unwrap()),
            Surface::Cone(Cone::create(o, ax, 2.0, 0.4).unwrap()),
            Surface::Torus(Torus::create(o, ax, 5.0, 1.5).unwrap()),
            sphere,
        ];
        for s in &surfaces {
            let k = KernelSurface::from_surface(s);
            for &uv in &[[0.3, 0.7], [-0.4, 2.5], [0.9, -1.2]] {
                let p = k.eval_prin_curv(uv).unwrap();
                let (d, _) = k.evaluate(uv, 2).unwrap();
                let (a, b) = (&d.derivs[0], &d.derivs[1]);
                let g = surf_deriv_to_curv(a[0], a[1], b[0], b[1], b[2]).unwrap();
                let (x, y) = (sorted_abs(&p), sorted_abs(&g));
                assert!(
                    (x[0] - y[0]).abs() < 1e-9 && (x[1] - y[1]).abs() < 1e-9,
                    "{s:?} at {uv:?}: {p:?} vs {g:?}"
                );
                let n = k.point_normal(d.point);
                assert!(dot(p.dir1, n).abs() < 1e-12 && dot(p.dir2, n).abs() < 1e-12);
                assert!(dot(p.dir1, p.dir2).abs() < 1e-9, "{s:?}: {p:?}");
            }
        }
        let cyl = KernelSurface::from_surface(&surfaces[0])
            .eval_prin_curv([0.3, 0.7])
            .unwrap();
        assert_eq!(sorted_abs(&cyl)[0], 0.0);
        assert!((sorted_abs(&cyl)[1] - 0.5).abs() < 1e-15);
        let tor = KernelSurface::from_surface(&surfaces[2])
            .eval_prin_curv([0.3, 0.7])
            .unwrap();
        assert!((tor.cur1.abs() - 1.0 / 1.5).abs() < 1e-15);
    }

    /// The paraboloid `z = x² + y²` over `[−1, 1]²` as a biquadratic patch.
    fn paraboloid() -> NurbsSurface {
        let c = [-1.0, 0.0, 1.0];
        let z = [1.0, -1.0, 1.0];
        let mut cps = Vec::new();
        for i in 0..3 {
            for j in 0..3 {
                cps.push(Point3::new(c[j], c[i], z[i] + z[j]));
            }
        }
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let open = cw_nurbs::NurbsSurfaceProperties::OPEN;
        NurbsSurface::create(2, 2, 3, 3, &cps, &knots, &knots, &[], open, open).unwrap()
    }

    #[test]
    fn principal_curvatures_of_a_spline() {
        let s = paraboloid();
        let k = KernelSurface::Spline {
            surface: Cow::Borrowed(&s),
        };
        // The vertex is an umbilic point with curvature 2.
        let p = k.eval_prin_curv([0.5, 0.5]).unwrap();
        assert!((p.cur1.abs() - 2.0).abs() < 1e-12 && p.cur1 == p.cur2);
        // Elsewhere the Gaussian curvature is 4 / (1 + 4x² + 4y²)².
        for &uv in &[[0.2, 0.7], [0.9, 0.35]] {
            let p = k.eval_prin_curv(uv).unwrap();
            let pt = k.evaluate(uv, 0).unwrap().0.point;
            let w = 1.0 + 4.0 * pt[0] * pt[0] + 4.0 * pt[1] * pt[1];
            assert!((p.cur1 * p.cur2 - 4.0 / (w * w)).abs() < 1e-12, "{p:?}");
            assert!(dot(p.dir1, p.dir2).abs() < 1e-12);
        }
    }
}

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

use crate::surface::Surface;

/// A vector of three components.
type V = [f64; 3];

/// A surface as the kernel holds it.
#[derive(Clone, Debug)]
pub(crate) enum KernelSurface<'a> {
    Plane {
        root: V,
        normal: V,
        u_deriv: V,
        reverse_v: bool,
    },
    Cone {
        centre: V,
        normal: V,
        major: V,
        ratio: f64,
        sine: f64,
        cosine: f64,
        scale: f64,
        reverse_u: bool,
    },
    Sphere {
        centre: V,
        radius: f64,
        uv_oridir: V,
        pole_dir: V,
        reverse_v: bool,
    },
    Torus {
        centre: V,
        normal: V,
        major_radius: f64,
        minor_radius: f64,
        uv_oridir: V,
        reverse_v: bool,
    },
    Spline {
        surface: &'a NurbsSurface,
    },
}

/// A point and its derivatives: `derivs[n - 1]` holds the `n + 1` derivatives of order `n`,
/// from `∂ⁿ/∂uⁿ` to `∂ⁿ/∂vⁿ`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SurfaceDerivs {
    pub point: V,
    pub derivs: Vec<Vec<V>>,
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
    pub(crate) fn from_surface(surface: &'a Surface) -> Self {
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
            Surface::Nurbs(s) => Self::Spline { surface: s },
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
    pub(crate) fn type_id(&self) -> i32 {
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

    /// The point and its first `nd` orders of derivatives at `(u, v)`; returns the number of
    /// orders evaluated, `None` when the surface cannot be evaluated.
    pub(crate) fn evaluate(&self, uv: [f64; 2], nd: usize) -> Option<(SurfaceDerivs, usize)> {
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
    let (sv, cv) = (uv[1].sin(), uv[1].cos());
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
    let (sv, cv) = (uv[1].sin(), uv[1].cos());
    let su = uv[0].sin() * radius.abs();
    let cu = uv[0].cos() * radius.abs();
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
    let (sv, cv) = (uv[1].sin(), uv[1].cos());
    let ori = super::cvec::normalise(ori);
    let mut w = [
        ori[2] * n[1] - ori[1] * n[2],
        ori[0] * n[2] - ori[2] * n[0],
        ori[1] * n[0] - ori[0] * n[1],
    ];
    if reverse_v {
        w = neg(w);
    }
    let su = uv[0].sin() * minor.abs();
    let cu = uv[0].cos() * minor.abs();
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
}

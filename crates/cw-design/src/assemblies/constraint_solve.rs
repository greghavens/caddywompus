//! The geometry of assembly constraints and their residual rows in the assembly solve
//! (design-structure.md §13).
//!
//! Each constraint entity is classified into a primitive: a point, an axis (a line, a
//! construction axis, the axis of a cylinder or cone), a plane (a planar face, a
//! construction plane, a profile), a circle (a circular edge or arc, the axis circle of a
//! torus) or, for tangency, a surface. A relation compares the primitives of its two
//! sides, each placed by its occurrence's current placement in the solve, and writes rows
//! that are zero when the constraint holds.
//!
//! Align: the natural state of two planes is opposed normals at the offset along entity
//! two's normal; flipped aligns them. Angle: the angle between the two directions, signed
//! by the reference axis when there is one. Centered: the other side lies in, or
//! coincides with, the midplane. Tangent: the two sides touch, the first outside the
//! second (inside when flipped).

use crate::construction::compute::Geo;
use crate::construction::{CurveGeometry, SurfaceGeometry};
use crate::matrix::apply_point;
use crate::properties::solid::{add, cross, dot, norm, scale, sub, unit};
use crate::types::Transform;

/// A classified constraint entity.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Prim {
    /// A point.
    Point([f64; 3]),
    /// A line through `origin` along unit `dir`.
    Axis { origin: [f64; 3], dir: [f64; 3] },
    /// A plane through `origin` with unit `normal`.
    Plane { origin: [f64; 3], normal: [f64; 3] },
    /// A circle: centre, unit normal and radius.
    Circle {
        center: [f64; 3],
        normal: [f64; 3],
        radius: f64,
    },
    /// A sphere.
    Sphere { center: [f64; 3], radius: f64 },
    /// A cylinder about an axis.
    Cylinder {
        origin: [f64; 3],
        dir: [f64; 3],
        radius: f64,
    },
    /// A cone: apex, unit axis (opening direction) and half angle.
    Cone {
        apex: [f64; 3],
        dir: [f64; 3],
        half_angle: f64,
    },
    /// Any other surface, measured through its closest points.
    Surface {
        surface: SurfaceGeometry,
        reversed: bool,
        seed: [f64; 3],
    },
}

fn vector(m: &Transform, v: [f64; 3]) -> [f64; 3] {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
        m[8] * v[0] + m[9] * v[1] + m[10] * v[2],
    ]
}

impl Prim {
    /// The primitive moved by a placement.
    pub fn transformed(&self, m: &Transform) -> Self {
        let p = |x: [f64; 3]| apply_point(m, x);
        let v = |x: [f64; 3]| vector(m, x);
        match self {
            Self::Point(x) => Self::Point(p(*x)),
            Self::Axis { origin, dir } => Self::Axis {
                origin: p(*origin),
                dir: v(*dir),
            },
            Self::Plane { origin, normal } => Self::Plane {
                origin: p(*origin),
                normal: v(*normal),
            },
            Self::Circle {
                center,
                normal,
                radius,
            } => Self::Circle {
                center: p(*center),
                normal: v(*normal),
                radius: *radius,
            },
            Self::Sphere { center, radius } => Self::Sphere {
                center: p(*center),
                radius: *radius,
            },
            Self::Cylinder {
                origin,
                dir,
                radius,
            } => Self::Cylinder {
                origin: p(*origin),
                dir: v(*dir),
                radius: *radius,
            },
            Self::Cone {
                apex,
                dir,
                half_angle,
            } => Self::Cone {
                apex: p(*apex),
                dir: v(*dir),
                half_angle: *half_angle,
            },
            Self::Surface {
                surface,
                reversed,
                seed,
            } => Self::Surface {
                surface: surface.transformed(m),
                reversed: *reversed,
                seed: p(*seed),
            },
        }
    }

    /// The direction an angle constraint measures: a plane's normal, a line's direction
    /// or a circle's normal.
    pub(crate) fn direction(&self) -> Option<[f64; 3]> {
        match self {
            Self::Plane { normal, .. } | Self::Circle { normal, .. } => Some(*normal),
            Self::Axis { dir, .. } => Some(*dir),
            _ => None,
        }
    }
}

fn curve_prim(c: &CurveGeometry) -> Option<Prim> {
    match c {
        CurveGeometry::Line { start, end } => Some(Prim::Axis {
            origin: *start,
            dir: unit(sub(*end, *start))?,
        }),
        CurveGeometry::Arc {
            center,
            normal,
            radius,
            ..
        }
        | CurveGeometry::Circle {
            center,
            normal,
            radius,
            ..
        } => Some(Prim::Circle {
            center: *center,
            normal: unit(*normal)?,
            radius: *radius,
        }),
        _ => None,
    }
}

fn plane_prim(g: &Geo) -> Option<Prim> {
    let p = g.plane()?;
    Some(Prim::Plane {
        origin: p.origin,
        normal: unit(p.normal())?,
    })
}

/// The primitive of an align, angle or centered entity.
pub(crate) fn align_prim(g: &Geo) -> Option<Prim> {
    match g {
        Geo::Point(p) => Some(Prim::Point(*p)),
        Geo::Axis(a) => Some(Prim::Axis {
            origin: a.origin,
            dir: unit(a.direction)?,
        }),
        Geo::Plane(_) | Geo::Profile { .. } => plane_prim(g),
        Geo::Face { surface, .. } => match surface {
            SurfaceGeometry::Plane(_) => plane_prim(g),
            SurfaceGeometry::Cylinder { origin, axis, .. }
            | SurfaceGeometry::Cone { origin, axis, .. } => Some(Prim::Axis {
                origin: *origin,
                dir: unit(*axis)?,
            }),
            SurfaceGeometry::Sphere { center, .. } => Some(Prim::Point(*center)),
            SurfaceGeometry::Torus {
                center,
                axis,
                major_radius,
                ..
            } => Some(Prim::Circle {
                center: *center,
                normal: unit(*axis)?,
                radius: *major_radius,
            }),
            SurfaceGeometry::Nurbs { .. } => None,
        },
        Geo::Curve(c) => curve_prim(c),
        _ => None,
    }
}

/// The primitive of a centered entity that is not a midplane: as for align, and an
/// ellipse counts as a curve lying in a plane.
pub(crate) fn centered_prim(g: &Geo) -> Option<Prim> {
    if let Geo::Curve(CurveGeometry::Ellipse {
        center,
        normal,
        major_radius,
        ..
    }) = g
    {
        return Some(Prim::Circle {
            center: *center,
            normal: unit(*normal)?,
            radius: *major_radius,
        });
    }
    match g {
        Geo::Face { surface, .. } if !matches!(surface, SurfaceGeometry::Plane(_)) => None,
        _ => align_prim(g),
    }
}

/// The primitive of a tangent entity: a face's surface or a linear or circular edge.
pub(crate) fn tangent_prim(g: &Geo) -> Option<Prim> {
    match g {
        Geo::Face {
            surface,
            reversed,
            centroid,
            ..
        } => Some(match surface {
            SurfaceGeometry::Plane(_) => plane_prim(g)?,
            SurfaceGeometry::Cylinder {
                origin,
                axis,
                radius,
            } => Prim::Cylinder {
                origin: *origin,
                dir: unit(*axis)?,
                radius: *radius,
            },
            SurfaceGeometry::Sphere { center, radius } => Prim::Sphere {
                center: *center,
                radius: *radius,
            },
            SurfaceGeometry::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } => {
                let d = unit(*axis)?;
                let t = half_angle.tan();
                if t.abs() < 1e-12 {
                    return None;
                }
                Prim::Cone {
                    apex: sub(*origin, scale(d, radius / t)),
                    dir: d,
                    half_angle: *half_angle,
                }
            }
            _ => Prim::Surface {
                surface: surface.clone(),
                reversed: *reversed,
                seed: *centroid,
            },
        }),
        Geo::Curve(c) => curve_prim(c),
        _ => None,
    }
}

/// The kind of a primitive for the pair tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Class {
    Point,
    Axis,
    Plane,
    Circle,
    Sphere,
    Cylinder,
    Cone,
    Surface,
}

const fn class(p: &Prim) -> Class {
    match p {
        Prim::Point(_) => Class::Point,
        Prim::Axis { .. } => Class::Axis,
        Prim::Plane { .. } => Class::Plane,
        Prim::Circle { .. } => Class::Circle,
        Prim::Sphere { .. } => Class::Sphere,
        Prim::Cylinder { .. } => Class::Cylinder,
        Prim::Cone { .. } => Class::Cone,
        Prim::Surface { .. } => Class::Surface,
    }
}

/// Whether an align pair is supported.
pub(crate) fn align_supported(a: &Prim, b: &Prim) -> bool {
    use Class::{Axis, Circle, Plane, Point};
    let pair = |x, y| {
        let (ca, cb) = (class(a), class(b));
        (ca == x && cb == y) || (ca == y && cb == x)
    };
    pair(Point, Point)
        || pair(Point, Axis)
        || pair(Point, Plane)
        || pair(Axis, Axis)
        || pair(Axis, Plane)
        || pair(Axis, Circle)
        || pair(Plane, Plane)
        || pair(Plane, Circle)
        || pair(Circle, Circle)
}

/// Whether an align pair may be flipped: two planes, two axes, or a circle on either side.
pub(crate) fn align_flippable(a: &Prim, b: &Prim) -> bool {
    let (ca, cb) = (class(a), class(b));
    (ca == Class::Plane && cb == Class::Plane)
        || (ca == Class::Axis && cb == Class::Axis)
        || ca == Class::Circle
        || cb == Class::Circle
}

/// Whether a tangent pair is supported (plane–plane is not, nor any point).
pub(crate) fn tangent_supported(a: &Prim, b: &Prim) -> bool {
    use Class::{Axis, Circle, Cylinder, Plane};
    let (ca, cb) = (class(a), class(b));
    let pair = |x, y| (ca == x && cb == y) || (ca == y && cb == x);
    let face = |c: Class| {
        matches!(
            c,
            Class::Plane | Class::Sphere | Class::Cylinder | Class::Cone | Class::Surface
        )
    };
    if face(ca) && face(cb) {
        return !(ca == Plane && cb == Plane);
    }
    pair(Plane, Circle)
        || pair(Circle, Cylinder)
        || pair(Axis, Cylinder)
        || pair(Circle, Circle)
        || pair(Axis, Circle)
}

/// The number of rows an align pair writes.
pub(crate) fn align_rows(a: &Prim, b: &Prim) -> usize {
    use Class::{Axis, Circle, Plane, Point};
    match (class(a), class(b)) {
        (Point, Point) | (Point, Axis) | (Axis, Point) => 3,
        (Point, Plane) | (Plane, Point) => 1,
        (Axis, Plane) | (Plane, Axis) => 2,
        (Plane, Plane) | (Plane, Circle) | (Circle, Plane) => 4,
        _ => 6,
    }
}

/// The part of `v` across the unit direction `d`.
fn across(v: [f64; 3], d: [f64; 3]) -> [f64; 3] {
    sub(v, scale(d, dot(v, d)))
}

fn put(out: &mut [f64], at: usize, v: [f64; 3]) {
    out[at..at + 3].copy_from_slice(&v);
}

/// Writes the align rows of entities `a` (one) and `b` (two) at `offset`.
pub(crate) fn align_residual(a: &Prim, b: &Prim, offset: f64, flipped: bool, out: &mut [f64]) {
    // Natural: opposed normals (n_a + n_b = 0); flipped: aligned.
    let s = if flipped { -1.0 } else { 1.0 };
    match (a, b) {
        (Prim::Point(p), Prim::Point(q)) => put(out, 0, sub(*p, *q)),
        (Prim::Point(p), Prim::Axis { origin, dir })
        | (Prim::Axis { origin, dir }, Prim::Point(p)) => {
            put(out, 0, across(sub(*p, *origin), *dir));
        }
        (Prim::Point(p), Prim::Plane { origin, normal })
        | (Prim::Plane { origin, normal }, Prim::Point(p)) => {
            out[0] = dot(sub(*p, *origin), *normal) - offset;
        }
        (Prim::Axis { origin: o, dir: d }, Prim::Plane { origin, normal })
        | (Prim::Plane { origin, normal }, Prim::Axis { origin: o, dir: d }) => {
            out[0] = dot(*d, *normal);
            out[1] = dot(sub(*o, *origin), *normal) - offset;
        }
        (
            Prim::Plane {
                origin: o1,
                normal: n1,
            },
            Prim::Plane {
                origin: o2,
                normal: n2,
            },
        ) => {
            put(out, 0, add(*n1, scale(*n2, s)));
            out[3] = dot(sub(*o1, *o2), *n2) - offset;
        }
        (
            Prim::Axis {
                origin: o1,
                dir: d1,
            },
            Prim::Axis {
                origin: o2,
                dir: d2,
            },
        ) => {
            put(out, 0, across(sub(*o1, *o2), *d2));
            put(out, 3, add(*d1, scale(*d2, s)));
        }
        (
            Prim::Circle {
                center: c1,
                normal: n1,
                ..
            },
            Prim::Circle {
                center: c2,
                normal: n2,
                ..
            },
        ) => {
            put(out, 0, sub(*c1, add(*c2, scale(*n2, offset))));
            put(out, 3, add(*n1, scale(*n2, s)));
        }
        (
            Prim::Circle {
                center, normal: nc, ..
            },
            Prim::Plane { origin, normal },
        )
        | (
            Prim::Plane { origin, normal },
            Prim::Circle {
                center, normal: nc, ..
            },
        ) => {
            put(out, 0, add(*nc, scale(*normal, s)));
            out[3] = dot(sub(*center, *origin), *normal) - offset;
        }
        (
            Prim::Circle {
                center, normal: nc, ..
            },
            Prim::Axis { origin, dir },
        )
        | (
            Prim::Axis { origin, dir },
            Prim::Circle {
                center, normal: nc, ..
            },
        ) => {
            put(out, 0, across(sub(*center, *origin), *dir));
            put(out, 3, add(*nc, scale(*dir, s)));
        }
        _ => out.iter_mut().for_each(|x| *x = 0.0),
    }
}

/// The number of rows of an angle relation.
pub(crate) const fn angle_rows(reference: bool) -> usize {
    if reference { 2 } else { 1 }
}

/// Writes the angle rows: without a reference, `cos` of the unsigned angle between the
/// directions (the second turned over when flipped); with one, the cosine and sine of the
/// angle about the reference axis (reversed when flipped).
pub(crate) fn angle_residual(
    a: &Prim,
    b: &Prim,
    reference: Option<&Prim>,
    angle: f64,
    flipped: bool,
    out: &mut [f64],
) {
    let (Some(u), Some(v)) = (a.direction(), b.direction()) else {
        out.iter_mut().for_each(|x| *x = 0.0);
        return;
    };
    match reference.and_then(Prim::direction) {
        None => {
            let s = if flipped { -1.0 } else { 1.0 };
            out[0] = dot(u, scale(v, s)) - angle.cos();
        }
        Some(r) => {
            let r = if flipped { scale(r, -1.0) } else { r };
            let (pu, pv) = (unit(across(u, r)), unit(across(v, r)));
            let (Some(pu), Some(pv)) = (pu, pv) else {
                out[0] = 0.0;
                out[1] = 0.0;
                return;
            };
            let c = dot(pu, pv);
            let s = dot(cross(pu, pv), r);
            out[0] = c - angle.cos();
            out[1] = s - angle.sin();
        }
    }
}

/// The number of rows of a centered relation with the midplane `m` and other side `o`.
pub(crate) fn centered_rows(o: &Prim) -> usize {
    match o {
        Prim::Point(_) => 1,
        Prim::Axis { .. } => 2,
        Prim::Plane { .. } => 4,
        _ => 4,
    }
}

/// Writes the centered rows: the other side lies in (or coincides with) the midplane.
pub(crate) fn centered_residual(mid: &Prim, other: &Prim, out: &mut [f64]) {
    let Prim::Plane { origin, normal } = mid else {
        out.iter_mut().for_each(|x| *x = 0.0);
        return;
    };
    match other {
        Prim::Point(p) => out[0] = dot(sub(*p, *origin), *normal),
        Prim::Axis { origin: o, dir } => {
            out[0] = dot(*dir, *normal);
            out[1] = dot(sub(*o, *origin), *normal);
        }
        Prim::Plane {
            origin: o,
            normal: n,
        } => {
            put(out, 0, cross(*n, *normal));
            out[3] = dot(sub(*o, *origin), *normal);
        }
        Prim::Circle {
            center, normal: n, ..
        } => {
            // A curve in the midplane: its normal along the midplane's normal.
            put(out, 0, cross(*n, *normal));
            out[3] = dot(sub(*center, *origin), *normal);
        }
        _ => out.iter_mut().for_each(|x| *x = 0.0),
    }
}

/// The number of rows of a tangent pair.
pub(crate) fn tangent_rows(a: &Prim, b: &Prim) -> usize {
    use Class::{Axis, Circle, Cone, Cylinder, Plane};
    match (class(a), class(b)) {
        (Plane, Cylinder)
        | (Cylinder, Plane)
        | (Plane, Cone)
        | (Cone, Plane)
        | (Plane, Circle)
        | (Circle, Plane) => 2,
        (Cylinder, Cylinder) | (Axis, Cylinder) | (Cylinder, Axis) => 4,
        (Circle, Circle) => 5,
        (Axis, Circle) | (Circle, Axis) => 3,
        _ => 1,
    }
}

/// The distance from a point to a line.
fn line_distance(p: [f64; 3], origin: [f64; 3], dir: [f64; 3]) -> f64 {
    norm(across(sub(p, origin), dir))
}

/// The signed distance from a point to a cone's surface (positive outside).
fn cone_distance(p: [f64; 3], apex: [f64; 3], dir: [f64; 3], half_angle: f64) -> f64 {
    let v = sub(p, apex);
    let h = dot(v, dir);
    let rho = norm(across(v, dir));
    rho * half_angle.cos() - h * half_angle.sin()
}

/// The closest point of a primitive surface to `p`, with its outward normal.
fn surface_point(s: &Prim, p: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
    match s {
        Prim::Plane { origin, normal } => Some((
            sub(p, scale(*normal, dot(sub(p, *origin), *normal))),
            *normal,
        )),
        Prim::Sphere { center, radius } => {
            let n = unit(sub(p, *center))?;
            Some((add(*center, scale(n, *radius)), n))
        }
        Prim::Cylinder {
            origin,
            dir,
            radius,
        } => {
            let v = sub(p, *origin);
            let n = unit(across(v, *dir))?;
            let foot = add(*origin, scale(*dir, dot(v, *dir)));
            Some((add(foot, scale(n, *radius)), n))
        }
        Prim::Cone {
            apex,
            dir,
            half_angle,
        } => {
            let v = sub(p, *apex);
            let radial = unit(across(v, *dir))?;
            let (s, c) = half_angle.sin_cos();
            let generator = add(scale(*dir, c), scale(radial, s));
            let along = dot(v, generator).max(0.0);
            let n = sub(scale(radial, c), scale(*dir, s));
            Some((add(*apex, scale(generator, along)), n))
        }
        Prim::Surface {
            surface, reversed, ..
        } => {
            let (q, n) = surface.closest_point(p)?;
            Some((q, if *reversed { scale(n, -1.0) } else { n }))
        }
        _ => None,
    }
}

/// The gap between two surfaces along the second one's normal at their closest points,
/// found by alternating projection from a seed point.
fn surface_gap(a: &Prim, b: &Prim) -> Option<f64> {
    let seed = match (a, b) {
        (Prim::Surface { seed, .. }, _) | (_, Prim::Surface { seed, .. }) => *seed,
        (Prim::Sphere { center, .. }, _) | (Prim::Cylinder { origin: center, .. }, _) => *center,
        (Prim::Cone { apex, .. }, _) => *apex,
        _ => [0.0; 3],
    };
    let mut p = surface_point(a, seed)?.0;
    let mut gap = 0.0;
    for _ in 0..64 {
        let (q, n) = surface_point(b, p)?;
        let (next, _) = surface_point(a, q)?;
        gap = dot(sub(next, q), n);
        if norm(sub(next, p)) < 1e-12 {
            break;
        }
        p = next;
    }
    Some(gap)
}

/// The smallest distance from the points of a circle to an axis.
fn circle_axis_distance(
    center: [f64; 3],
    normal: [f64; 3],
    radius: f64,
    origin: [f64; 3],
    dir: [f64; 3],
) -> f64 {
    let e1 = crate::assemblies::frame::secondary_axis(normal, None);
    let e2 = cross(normal, e1);
    let at = |t: f64| {
        add(
            center,
            scale(add(scale(e1, t.cos()), scale(e2, t.sin())), radius),
        )
    };
    let f = |t: f64| line_distance(at(t), origin, dir);
    let n = 360;
    let step = std::f64::consts::TAU / f64::from(n);
    let mut best = (0.0, f64::INFINITY);
    for k in 0..n {
        let t = f64::from(k) * step;
        let v = f(t);
        if v < best.1 {
            best = (t, v);
        }
    }
    // Golden-section refinement around the best sample.
    let (mut lo, mut hi) = (best.0 - step, best.0 + step);
    let g = 0.618_033_988_749_894_9;
    for _ in 0..60 {
        let (x1, x2) = (hi - g * (hi - lo), lo + g * (hi - lo));
        if f(x1) < f(x2) {
            hi = x2;
        } else {
            lo = x1;
        }
    }
    f(0.5 * (lo + hi)).min(best.1)
}

/// Writes the tangent rows of entities `a` and `b`: `a` touches `b` from outside (from
/// inside when flipped).
pub(crate) fn tangent_residual(a: &Prim, b: &Prim, flipped: bool, out: &mut [f64]) {
    let s = if flipped { -1.0 } else { 1.0 };
    let both = |r1: f64, r2: f64| if flipped { (r1 - r2).abs() } else { r1 + r2 };
    match (a, b) {
        (
            Prim::Plane { origin, normal },
            Prim::Cylinder {
                origin: o,
                dir,
                radius,
            },
        )
        | (
            Prim::Cylinder {
                origin: o,
                dir,
                radius,
            },
            Prim::Plane { origin, normal },
        ) => {
            out[0] = dot(*dir, *normal);
            out[1] = dot(sub(*o, *origin), *normal) - s * radius;
        }
        (Prim::Plane { origin, normal }, Prim::Sphere { center, radius })
        | (Prim::Sphere { center, radius }, Prim::Plane { origin, normal }) => {
            out[0] = dot(sub(*center, *origin), *normal) - s * radius;
        }
        (
            Prim::Plane { origin, normal },
            Prim::Cone {
                apex,
                dir,
                half_angle,
            },
        )
        | (
            Prim::Cone {
                apex,
                dir,
                half_angle,
            },
            Prim::Plane { origin, normal },
        ) => {
            out[0] = dot(sub(*apex, *origin), *normal);
            out[1] = dot(*dir, *normal) - s * half_angle.sin();
        }
        (
            Prim::Plane { origin, normal },
            Prim::Circle {
                center,
                normal: nc,
                radius,
            },
        )
        | (
            Prim::Circle {
                center,
                normal: nc,
                radius,
            },
            Prim::Plane { origin, normal },
        ) => {
            out[0] = dot(*nc, *normal);
            out[1] = dot(sub(*center, *origin), *normal) - s * radius;
        }
        (
            Prim::Cylinder {
                origin: o1,
                dir: d1,
                radius: r1,
            },
            Prim::Cylinder {
                origin: o2,
                dir: d2,
                radius: r2,
            },
        ) => {
            put(out, 0, cross(*d1, *d2));
            out[3] = line_distance(*o1, *o2, *d2) - both(*r1, *r2);
        }
        (
            Prim::Axis {
                origin: o1,
                dir: d1,
            },
            Prim::Cylinder {
                origin: o2,
                dir: d2,
                radius,
            },
        )
        | (
            Prim::Cylinder {
                origin: o2,
                dir: d2,
                radius,
            },
            Prim::Axis {
                origin: o1,
                dir: d1,
            },
        ) => {
            put(out, 0, cross(*d1, *d2));
            out[3] = line_distance(*o1, *o2, *d2) - radius;
        }
        (
            Prim::Cylinder {
                origin,
                dir,
                radius: r1,
            },
            Prim::Sphere { center, radius: r2 },
        )
        | (
            Prim::Sphere { center, radius: r2 },
            Prim::Cylinder {
                origin,
                dir,
                radius: r1,
            },
        ) => {
            out[0] = line_distance(*center, *origin, *dir) - both(*r1, *r2);
        }
        (
            Prim::Sphere {
                center: c1,
                radius: r1,
            },
            Prim::Sphere {
                center: c2,
                radius: r2,
            },
        ) => {
            out[0] = norm(sub(*c1, *c2)) - both(*r1, *r2);
        }
        (
            Prim::Sphere { center, radius },
            Prim::Cone {
                apex,
                dir,
                half_angle,
            },
        )
        | (
            Prim::Cone {
                apex,
                dir,
                half_angle,
            },
            Prim::Sphere { center, radius },
        ) => {
            out[0] = cone_distance(*center, *apex, *dir, *half_angle) - s * radius;
        }
        (
            Prim::Circle {
                center: c1,
                normal: n1,
                radius: r1,
            },
            Prim::Circle {
                center: c2,
                normal: n2,
                radius: r2,
            },
        ) => {
            put(out, 0, cross(*n1, *n2));
            out[3] = dot(sub(*c2, *c1), *n1);
            out[4] = norm(sub(*c1, *c2)) - both(*r1, *r2);
        }
        (
            Prim::Axis { origin, dir },
            Prim::Circle {
                center,
                normal,
                radius,
            },
        )
        | (
            Prim::Circle {
                center,
                normal,
                radius,
            },
            Prim::Axis { origin, dir },
        ) => {
            out[0] = dot(*dir, *normal);
            out[1] = dot(sub(*origin, *center), *normal);
            out[2] = line_distance(*center, *origin, *dir) - radius;
        }
        (
            Prim::Circle {
                center,
                normal,
                radius,
            },
            Prim::Cylinder {
                origin,
                dir,
                radius: rc,
            },
        )
        | (
            Prim::Cylinder {
                origin,
                dir,
                radius: rc,
            },
            Prim::Circle {
                center,
                normal,
                radius,
            },
        ) => {
            let d = circle_axis_distance(*center, *normal, *radius, *origin, *dir);
            out[0] = d - rc;
        }
        _ => out[0] = surface_gap(a, b).map_or(0.0, |g| g * s),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const Z: [f64; 3] = [0.0, 0.0, 1.0];

    fn plane(z: f64, n: [f64; 3]) -> Prim {
        Prim::Plane {
            origin: [0.0, 0.0, z],
            normal: n,
        }
    }

    #[test]
    fn two_planes_align_opposed_at_the_offset_unless_flipped() {
        let a = plane(1.0, [0.0, 0.0, -1.0]);
        let b = plane(0.0, Z);
        let mut out = [9.0; 4];
        align_residual(&a, &b, 1.0, false, &mut out);
        assert_eq!(out, [0.0; 4]);
        align_residual(&a, &b, 1.0, true, &mut out);
        assert_eq!(out[2], -2.0);
        assert!(align_supported(&a, &b) && align_flippable(&a, &b));
        assert!(!align_flippable(&Prim::Point([0.0; 3]), &b));
        assert!(!align_supported(
            &Prim::Point([0.0; 3]),
            &Prim::Circle {
                center: [0.0; 3],
                normal: Z,
                radius: 1.0
            }
        ));
    }

    #[test]
    fn a_signed_angle_follows_the_reference_axis() {
        let a = Prim::Axis {
            origin: [0.0; 3],
            dir: [1.0, 0.0, 0.0],
        };
        let b = Prim::Axis {
            origin: [0.0; 3],
            dir: [0.0, 1.0, 0.0],
        };
        let r = Prim::Axis {
            origin: [0.0; 3],
            dir: Z,
        };
        let mut out = [9.0; 2];
        angle_residual(
            &a,
            &b,
            Some(&r),
            std::f64::consts::FRAC_PI_2,
            false,
            &mut out,
        );
        assert!(out.iter().all(|x| x.abs() < 1e-15));
        angle_residual(
            &a,
            &b,
            Some(&r),
            std::f64::consts::FRAC_PI_2,
            true,
            &mut out,
        );
        assert!((out[1] + 2.0).abs() < 1e-15);
        let mut one = [9.0; 1];
        angle_residual(&a, &b, None, std::f64::consts::FRAC_PI_2, false, &mut one);
        assert!(one[0].abs() < 1e-15);
    }

    #[test]
    fn tangent_pairs_measure_their_contact() {
        let p = plane(0.0, Z);
        let cyl = Prim::Cylinder {
            origin: [0.0, 0.0, 2.0],
            dir: [1.0, 0.0, 0.0],
            radius: 2.0,
        };
        let mut out = [9.0; 2];
        tangent_residual(&p, &cyl, false, &mut out);
        assert_eq!(out, [0.0, 0.0]);
        assert!(!tangent_supported(&p, &p));
        let s1 = Prim::Sphere {
            center: [0.0; 3],
            radius: 1.0,
        };
        let s2 = Prim::Sphere {
            center: [3.0, 0.0, 0.0],
            radius: 2.0,
        };
        let mut one = [9.0];
        tangent_residual(&s1, &s2, false, &mut one);
        assert_eq!(one[0], 0.0);
        tangent_residual(&s1, &s2, true, &mut one);
        assert_eq!(one[0], 2.0);
        // A sphere resting in a cone's opening touches its wall.
        let cone = Prim::Cone {
            apex: [0.0; 3],
            dir: Z,
            half_angle: std::f64::consts::FRAC_PI_4,
        };
        let inside = Prim::Sphere {
            center: [0.0, 0.0, 2f64.sqrt()],
            radius: 1.0,
        };
        tangent_residual(&inside, &cone, true, &mut one);
        assert!(one[0].abs() < 1e-12, "{one:?}");
        // A circle of radius 1 whose centre is 4 from the Y axis touches a cylinder of radius 3.
        let circle = Prim::Circle {
            center: [0.0, 0.0, 4.0],
            normal: [0.0, 1.0, 0.0],
            radius: 1.0,
        };
        let c2 = Prim::Cylinder {
            origin: [0.0; 3],
            dir: [0.0, 1.0, 0.0],
            radius: 3.0,
        };
        tangent_residual(&circle, &c2, false, &mut one);
        assert!(one[0].abs() < 1e-9, "{one:?}");
    }

    #[test]
    fn the_centered_other_side_lies_in_the_midplane() {
        let mid = plane(1.0, Z);
        let mut out = [9.0; 2];
        centered_residual(
            &mid,
            &Prim::Axis {
                origin: [5.0, 0.0, 1.0],
                dir: [1.0, 0.0, 0.0],
            },
            &mut out,
        );
        assert_eq!(out, [0.0, 0.0]);
    }
}

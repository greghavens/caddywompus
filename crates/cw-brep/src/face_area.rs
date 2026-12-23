//! Face areas the way the kernel's area routine computes them: a boundary integral over
//! the model-space curve of every co-edge of the face, with one integrand per surface
//! family, evaluated in closed form where the kernel has one and otherwise by the
//! kernel's iterated Simpson rule.
//!
//! The API asks for an accuracy of 0.01. The tolerance handed to each co-edge integral
//! is that accuracy times 0.9 times the sum of the face box's pairwise side products
//! (`dx·dy + dy·dz + dz·dx`). Nothing is made positive: a loop running the wrong way adds
//! its area with the opposite sign, and a face without loops on a plane, cylinder or
//! cone adds nothing.

use cw_geom::{Curve3D, Plane, Surface};
use cw_math::eval::{CurveEvaluator, EvalError};
use cw_math::{Point3, Vector3};
use cw_topology::{FaceId, Topology};

use crate::extent::face_extent;

/// The kernel's normal (angle and parameter) tolerance.
pub(crate) const RESNOR: f64 = 1e-10;

/// The accuracy the API asks of the area routine.
pub(crate) const REQUESTED_ACCURACY: f64 = 0.01;

/// The most panels the Simpson rule doubles to before handing over to Gauss–Kronrod.
const SIMPSON_MAX_PANELS: usize = 4096;

/// The fewest panels whose Simpson value may be accepted.
const SIMPSON_MIN_PANELS: usize = 8;

/// The most integrand evaluations of the Gauss–Kronrod fallback.
const KRONROD_MAX_EVALUATIONS: usize = 1921;

/// One co-edge's curve run in the loop's direction: a parameter `s` in `[lo, hi]`, the
/// curve at `s` when the co-edge runs with its edge and at `−s` when it runs against it.
pub(crate) struct Traversal<'a> {
    curve: &'a Curve3D,
    lo: f64,
    hi: f64,
    forward: bool,
}

impl Traversal<'_> {
    /// The point and the derivative with respect to the traversal parameter at `s`.
    fn at(&self, s: f64) -> Result<(Point3, Vector3), EvalError> {
        if self.forward {
            let c = self.curve.evaluate(s, 1)?;
            Ok((c.point, c.d1))
        } else {
            let c = self.curve.evaluate(-s, 1)?;
            Ok((c.point, -c.d1))
        }
    }
}

/// The co-edges of every loop of the face, in loop order, degenerate edges left out.
pub(crate) fn face_traversals(topo: &Topology, face: FaceId) -> Vec<Traversal<'_>> {
    let mut out = Vec::new();
    for &loop_id in topo.face_loops(face) {
        for &c in topo.loop_coedges(loop_id) {
            let Some(coedge) = topo.coedge(c) else {
                continue;
            };
            let Some(edge) = topo.edge(coedge.edge) else {
                continue;
            };
            if edge.is_degenerate() {
                continue;
            }
            let range = edge.curve.parameter_range();
            let (lo, hi) = if coedge.forward {
                (range.start, range.end)
            } else {
                (-range.end, -range.start)
            };
            out.push(Traversal {
                curve: &edge.curve,
                lo,
                hi,
                forward: coedge.forward,
            });
        }
    }
    out
}

/// The kernel's iterated Simpson rule: the panel count doubles from 2, and the value is
/// accepted once there are at least 8 panels and it moved by less than `tol` from the
/// previous one. Past 4096 panels the adaptive Gauss–Kronrod rule takes over, and its
/// value is used when its error estimate is within `tol`; otherwise the last Simpson
/// value stands.
pub(crate) fn simpson(
    lo: f64,
    hi: f64,
    tol: f64,
    f: &mut dyn FnMut(f64) -> Result<f64, EvalError>,
) -> Result<f64, EvalError> {
    let mut h = hi - lo;
    if h < RESNOR {
        return Ok(0.0);
    }
    let mut ends = f(lo)? + f(hi)?;
    let mut panels = 2usize;
    let mut previous = 0.0;
    loop {
        h *= 0.5;
        let mut odd = 0.0;
        let mut i = 1;
        while i < panels {
            odd += f(i as f64 * h + lo)?;
            i += 2;
        }
        let value = (ends + odd * 4.0) * (h / 3.0);
        if panels >= SIMPSON_MIN_PANELS && (value - previous).abs() < tol {
            return Ok(value);
        }
        ends += odd * 4.0 * 0.5;
        previous = value;
        panels *= 2;
        if panels > SIMPSON_MAX_PANELS {
            let (k, err) = gauss_kronrod(lo, hi, tol, f)?;
            return Ok(if err <= tol { k } else { value });
        }
    }
}

/// Seven-point Gauss nodes (positive half) and weights, and the fifteen-point Kronrod
/// extension.
const G7_WEIGHTS: [f64; 4] = [
    0.417_959_183_673_469_4,
    0.381_830_050_505_118_94,
    0.279_705_391_489_276_7,
    0.129_484_966_168_869_7,
];
const K15_NODES: [f64; 8] = [
    0.0,
    0.207_784_955_007_898_47,
    0.405_845_151_377_397_17,
    0.586_087_235_467_691_1,
    0.741_531_185_599_394_4,
    0.864_864_423_359_769_1,
    0.949_107_912_342_758_5,
    0.991_455_371_120_812_6,
];
const K15_WEIGHTS: [f64; 8] = [
    0.209_482_141_084_727_83,
    0.204_432_940_075_298_9,
    0.190_350_578_064_785_4,
    0.169_004_726_639_267_9,
    0.140_653_259_715_525_92,
    0.104_790_010_322_250_18,
    0.063_092_092_629_978_55,
    0.022_935_322_010_529_224,
];

/// One fifteen-point Kronrod panel on `[a, b]`: its value and `|K15 − G7|`.
fn kronrod_panel(
    a: f64,
    b: f64,
    f: &mut dyn FnMut(f64) -> Result<f64, EvalError>,
) -> Result<(f64, f64), EvalError> {
    let mid = 0.5 * (a + b);
    let half = 0.5 * (b - a);
    let centre = f(mid)?;
    let mut k = centre * K15_WEIGHTS[0];
    let mut g = centre * G7_WEIGHTS[0];
    for j in 1..8 {
        let x = half * K15_NODES[j];
        let pair = f(mid - x)? + f(mid + x)?;
        k += K15_WEIGHTS[j] * pair;
        // The Gauss nodes are the even Kronrod nodes.
        if j % 2 == 0 {
            g += G7_WEIGHTS[j / 2] * pair;
        }
    }
    Ok((k * half, (k - g).abs() * half))
}

/// Adaptive fifteen-point Gauss–Kronrod on `[lo, hi]` with tolerance `tol` spread over
/// the interval by length, panels halved until each meets its share or the evaluation
/// budget is spent: the value and the summed error estimate.
fn gauss_kronrod(
    lo: f64,
    hi: f64,
    tol: f64,
    f: &mut dyn FnMut(f64) -> Result<f64, EvalError>,
) -> Result<(f64, f64), EvalError> {
    if (lo - hi).abs() <= RESNOR {
        return Ok((0.0, 0.0));
    }
    let density = tol / (hi - lo);
    let mut evaluations = 15;
    let (v, e) = kronrod_panel(lo, hi, f)?;
    let mut pending = vec![(lo, hi, v, e)];
    let (mut value, mut error) = (0.0, 0.0);
    while let Some((a, b, v, e)) = pending.pop() {
        if e <= density * (b - a) || evaluations + 30 > KRONROD_MAX_EVALUATIONS {
            value += v;
            error += e;
            continue;
        }
        let m = 0.5 * (a + b);
        let (v1, e1) = kronrod_panel(a, m, f)?;
        let (v2, e2) = kronrod_panel(m, b, f)?;
        evaluations += 30;
        pending.push((m, b, v2, e2));
        pending.push((a, m, v1, e1));
    }
    Ok((value, error))
}

/// The tolerance of each co-edge integral of a face whose box spans `d`.
fn face_tolerance(d: Vector3) -> f64 {
    REQUESTED_ACCURACY * 0.9 * (d.x * d.y + d.y * d.z + d.x * d.z)
}

/// The face's box centre and its co-edge tolerance; the origin and zero for a face
/// without extent.
fn face_box(topo: &Topology, face: FaceId, reversed: bool) -> (Point3, f64) {
    match face_extent(topo, face, reversed) {
        Some(b) => (b.center(), face_tolerance(b.max - b.min)),
        None => (Point3::ORIGIN, 0.0),
    }
}

/// The centre, the major-axis vector and the minor-axis vector of a conic curve: the
/// curve is `centre + major·cos t + minor·sin t`.
fn conic_axes(curve: &Curve3D) -> Result<(Point3, Vector3, Vector3), EvalError> {
    let p0 = curve.evaluate(0.0, 0)?.point;
    let pq = curve.evaluate(std::f64::consts::FRAC_PI_2, 0)?.point;
    let ph = curve.evaluate(std::f64::consts::PI, 0)?.point;
    let centre = p0 + (ph - p0) * 0.5;
    Ok((centre, p0 - centre, pq - centre))
}

/// The area of a plane face: −∮ y dx in the frame at the face box centre projected onto
/// the plane, x along the plane's u direction and y along normal × u, the normal taken
/// on the face's side.
pub(crate) fn plane_area(
    topo: &Topology,
    face: FaceId,
    plane: &Plane,
    reversed: bool,
) -> Result<f64, EvalError> {
    let (mid, tol) = face_box(topo, face, reversed);
    let normal = if reversed {
        -plane.normal().normalized()
    } else {
        plane.normal().normalized()
    };
    let origin = mid - normal * (mid - plane.origin()).dot(normal);
    let u = plane.u_direction().normalized();
    let v = normal.cross(u).normalized();
    let mut area = 0.0;
    for tr in face_traversals(topo, face) {
        area += match tr.curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
                let (s, _) = tr.at(tr.lo)?;
                let (e, _) = tr.at(tr.hi)?;
                let dx = u.dot(e - s);
                let y_mid = ((s.x * 0.5 + e.x * 0.5) - origin.x) * v.x
                    + ((s.y * 0.5 + e.y * 0.5) - origin.y) * v.y
                    + ((s.z * 0.5 + e.z * 0.5) - origin.z) * v.z;
                -y_mid * dx
            }
            Curve3D::Arc(_)
            | Curve3D::Circle(_)
            | Curve3D::Ellipse(_)
            | Curve3D::EllipticalArc(_) => {
                let (centre, major, minor) = conic_axes(tr.curve)?;
                // Against the edge the curve runs at −s: the minor axis turns over.
                let minor = if tr.forward { minor } else { -minor };
                plane_conic_area(origin, u, v, centre, major, minor, tr.lo, tr.hi)
            }
            _ => simpson(tr.lo, tr.hi, tol, &mut |s| {
                let (p, d) = tr.at(s)?;
                Ok(-(p - origin).dot(v) * d.dot(u))
            })?,
        };
    }
    Ok(area)
}

/// −∫ y dx over the conic `centre + major·cos t + minor·sin t` for t in `[t0, t1]`, in the
/// plane frame (`origin`, x along `u`, y along `v`), in closed form.
#[allow(clippy::too_many_arguments)]
fn plane_conic_area(
    origin: Point3,
    u: Vector3,
    v: Vector3,
    centre: Point3,
    major: Vector3,
    minor: Vector3,
    t0: f64,
    t1: f64,
) -> f64 {
    let y0 = v.dot(centre - origin);
    let a = u.dot(major);
    let c = v.dot(major);
    let b = u.dot(minor);
    let d = v.dot(minor);
    let (s0, c0) = t0.sin_cos();
    let (s1, c1) = t1.sin_cos();
    let d_sin = s1 - s0;
    let d_cos = c1 - c0;
    let d_sin_cos = s1 * c1 - s0 * c0;
    let d_sin_sq = s1 * s1 - s0 * s0;
    let cross = b * c - d * a;
    let sum = b * c + d * a;
    let diff = d * b - c * a;
    ((t1 - t0) * cross + d_sin_cos * sum + d_sin_sq * diff) * -0.5 - (b * d_sin + a * d_cos) * y0
}

/// The kernel's form of a cylinder or cone: root point, unit axis, unit major
/// direction, major radius at the root, minor-to-major ratio, and the sine and cosine of
/// the half angle (sine zero for a cylinder; the radius grows along the axis when the
/// sine is positive).
struct ConeForm {
    root: Point3,
    axis: Vector3,
    major: Vector3,
    radius: f64,
    ratio: f64,
    sine: f64,
    cosine: f64,
}

impl ConeForm {
    fn of(surface: &Surface) -> Option<Self> {
        let cone = |root: Point3,
                    axis: Vector3,
                    major: Vector3,
                    radius: f64,
                    ratio: f64,
                    half: f64,
                    apex: Point3| {
            let axis = axis.normalized();
            // The apex lies at root − (radius·cos/sin)·axis.
            let towards_apex = (apex - root).dot(axis);
            let (s, c) = half.sin_cos();
            let sine = if towards_apex <= 0.0 { s } else { -s };
            Self {
                root,
                axis,
                major: major.normalized(),
                radius,
                ratio,
                sine,
                cosine: c,
            }
        };
        match surface {
            Surface::Cylinder(c) => Some(Self {
                root: c.origin(),
                axis: c.axis().normalized(),
                major: c.reference_direction().normalized(),
                radius: c.radius(),
                ratio: 1.0,
                sine: 0.0,
                cosine: 1.0,
            }),
            Surface::EllipticalCylinder(c) => Some(Self {
                root: c.origin(),
                axis: c.axis().normalized(),
                major: c.major_axis().normalized(),
                radius: c.major_radius(),
                ratio: c.minor_radius() / c.major_radius(),
                sine: 0.0,
                cosine: 1.0,
            }),
            Surface::Cone(c) => Some(cone(
                c.origin(),
                c.axis(),
                c.reference_direction(),
                c.radius(),
                1.0,
                c.half_angle(),
                c.apex(),
            )),
            Surface::EllipticalCone(c) => Some(cone(
                c.origin(),
                c.get_axes().0,
                c.get_axes().1,
                c.major_radius(),
                c.minor_radius() / c.major_radius(),
                c.half_angle(),
                c.apex(),
            )),
            _ => None,
        }
    }
}

/// The area of a cylinder or cone face. A cylinder adds h·(±|t⊥|) along every co-edge,
/// h the height along the axis above the plane through the face box centre and |t⊥| the
/// rate across the axis, negative when running anticlockwise about it. A cone adds the
/// fan between each point and the generator's point on the reference circle, the
/// circle through the face box centre's height, or the apex when the face box holds the
/// apex.
pub(crate) fn cone_area(
    topo: &Topology,
    face: FaceId,
    surface: &Surface,
    reversed: bool,
) -> Result<f64, EvalError> {
    let Some(form) = ConeForm::of(surface) else {
        return Err(EvalError::NotSupported);
    };
    let extent = face_extent(topo, face, reversed);
    let (mid, tol) = match &extent {
        Some(b) => (b.center(), face_tolerance(b.max - b.min)),
        None => (Point3::ORIGIN, 0.0),
    };
    let z = form.axis;
    let x = form.major;
    let y = z.cross(x).normalized();
    let is_cone = form.sine.abs() >= RESNOR;
    let mut origin = form.root;
    let mut reference_radius = form.radius;
    let mut at_apex = false;
    if is_cone {
        let offset = (form.radius / form.sine) * form.cosine;
        let apex = form.root - z * offset;
        if extent.is_some_and(|b| {
            apex.x >= b.min.x
                && apex.x <= b.max.x
                && apex.y >= b.min.y
                && apex.y <= b.max.y
                && apex.z >= b.min.z
                && apex.z <= b.max.z
        }) {
            origin = apex;
            reference_radius = 0.0;
            at_apex = true;
        }
    }
    if !at_apex {
        let h = (mid - form.root).dot(z);
        origin += z * h;
        reference_radius += (h * form.sine) / form.cosine;
    }
    let mut area = 0.0;
    for tr in face_traversals(topo, face) {
        area += simpson(tr.lo, tr.hi, tol, &mut |s| {
            let (p, t) = tr.at(s)?;
            let d = p - origin;
            if !is_cone {
                let h = d.dot(z);
                let across = t - z * t.dot(z);
                let mut rate = across.length();
                if z.cross(d).dot(t) > 0.0 {
                    rate = -rate;
                }
                return Ok(rate * h);
            }
            let n = surface_normal(surface, p)?;
            if n.length() == 0.0 {
                return Ok(0.0);
            }
            let (to_reference, generator, k) = if at_apex {
                let to_apex = origin - p;
                (to_apex, to_apex.normalized(), 0.0)
            } else {
                let h = d.dot(z);
                let flat = d - z * h;
                let gx = x.dot(flat);
                let gy = y.dot(flat) / form.ratio;
                let rho = (gy * gy + gx * gx).sqrt();
                let along_x = (gx / rho) * form.sine;
                let along_y = (gy / rho) * form.ratio * form.sine;
                let generator = (x * along_x + y * along_y + z * form.cosine).normalized();
                let k = reference_radius / rho;
                (flat * k - d, generator, k)
            };
            let binormal = generator.cross(n).normalized();
            let slant = generator.dot(to_reference);
            Ok(binormal.dot(t) * (k + 1.0) * 0.5 * slant)
        })?;
    }
    Ok(if reversed { -area } else { area })
}

/// The surface normal at a point on the surface (the surface's own side).
fn surface_normal(surface: &Surface, p: Point3) -> Result<Vector3, EvalError> {
    use cw_math::eval::SurfaceEvaluator;
    surface.normal_at_point(p)
}

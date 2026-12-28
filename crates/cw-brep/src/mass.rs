//! Volume, centroid and moments of inertia of a body, computed the way the kernel's
//! mass-property routine does.
//!
//! A projection plane is chosen for the body. Every face then adds the solid between
//! itself and that plane: the volume of the columns standing on the plane under the face,
//! with their first and second moments, signed by the side the face's outward normal
//! faces. Summed over the faces of every lump these give the solid's volume and moments;
//! a void lump subtracts itself because its faces face inwards.
//!
//! Each face integral is a boundary integral in the surface's parameter plane: an inner
//! integral across the surface from a reference line to the boundary, integrated along
//! every co-edge. When the inner direction is periodic, the stretch of the seam inside
//! the face adds the integral over a whole period, as the parameter plane is cut there.
//! Both integrals use the kernel's adaptive Gauss–Kronrod rule (7 and 15 points, at most
//! 1921 evaluations).
//!
//! The moments are taken about the projection plane's origin and moved to the model
//! origin. The inertia diagonal is `Ixx = ∫(y² + z²)`, `Iyy = ∫(x² + z²)`,
//! `Izz = ∫(x² + y²)`; the products are `Ixy = −∫xy`, `Ixz = −∫xz`, `Iyz = −∫yz`, all
//! per unit density about the model origin.

use cw_geom::Surface;
use cw_math::eval::{EvalError, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_topology::{FaceId, ShellId, Topology};

use crate::body::BRepBody;
use crate::error::BRepError;
use crate::extent::{body_extent, face_extent, finite_mid};
use crate::face_area::{RESNOR, face_traversals};

/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;

/// The most loops a cylindrical face may have before its axis sets the projection
/// direction.
const CYLINDER_LOOP_LIMIT: usize = 300;

/// The most integrand evaluations of one adaptive Gauss–Kronrod integral.
const KRONROD_MAX_EVALUATIONS: usize = 1921;

/// Samples per co-edge when following the boundary in the parameter plane.
const TRACE_SAMPLES: usize = 64;

/// Bisection steps locating a seam crossing.
const CROSSING_STEPS: usize = 60;

/// The volume, the first moment (x, y, z) and the second moment (xx, yy, zz, xy, xz,
/// yz) of a solid, about some origin.
type Moments = [f64; 10];

const ZERO: Moments = [0.0; 10];

fn add_into(acc: &mut Moments, m: &Moments, scale: f64) {
    for (a, b) in acc.iter_mut().zip(m) {
        *a += b * scale;
    }
}

/// The mass properties of a body per unit density.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    /// The volume (cm³).
    pub volume: f64,
    /// The centroid (cm); the model origin when the volume is 0.
    pub centroid: Point3,
    /// The moments of inertia about the model origin: `Ixx`, `Iyy`, `Izz` (cm⁵).
    pub moments: [f64; 3],
    /// The products of inertia about the model origin: `Ixy`, `Ixz`, `Iyz` (cm⁵), each
    /// the negated product integral.
    pub products: [f64; 3],
    /// The relative error the integration achieved.
    pub relative_error: f64,
}

impl MassProperties {
    const EMPTY: Self = Self {
        volume: 0.0,
        centroid: Point3::ORIGIN,
        moments: [0.0; 3],
        products: [0.0; 3],
        relative_error: 0.0,
    };
}

/// The kernel's adaptive Gauss–Kronrod rule over `[lo, hi]` for a moment-valued
/// integrand: panels are split in half, worst error first, until the volume error is
/// within `tol` or the evaluation budget is spent. Returns the integral and its volume
/// error estimate.
fn gauss_kronrod(
    lo: f64,
    hi: f64,
    tol: f64,
    f: &mut dyn FnMut(f64) -> Result<Moments, EvalError>,
) -> Result<(Moments, f64), EvalError> {
    if (hi - lo).abs() < RESNOR {
        return Ok((ZERO, 0.0));
    }
    let mut panels = vec![kronrod_panel(lo, hi, f)?];
    let mut evaluations = 15;
    loop {
        let error: f64 = panels.iter().map(|p| p.2).sum();
        if error <= tol || evaluations + 30 > KRONROD_MAX_EVALUATIONS {
            let mut total = ZERO;
            for p in &panels {
                add_into(&mut total, &p.1, 1.0);
            }
            return Ok((total, error));
        }
        let worst = panels
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.2.total_cmp(&b.1.2))
            .map_or(0, |(i, _)| i);
        let ((a, b), _, _) = panels.swap_remove(worst);
        let mid = 0.5 * (a + b);
        panels.push(kronrod_panel(a, mid, f)?);
        panels.push(kronrod_panel(mid, b, f)?);
        evaluations += 30;
    }
}

type Panel = ((f64, f64), Moments, f64);

const G7_WEIGHTS: [f64; 4] = [
    0.417_959_183_673_469_4,
    0.381_830_050_505_118_9,
    0.279_705_391_489_276_7,
    0.129_484_966_168_869_7,
];

const K15_NODES: [f64; 8] = [
    0.0,
    0.207_784_955_007_898_47,
    0.405_845_151_377_397_2,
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
    0.140_653_259_715_525_9,
    0.104_790_010_322_250_18,
    0.063_092_092_629_978_55,
    0.022_935_322_010_529_225,
];

fn kronrod_panel(
    a: f64,
    b: f64,
    f: &mut dyn FnMut(f64) -> Result<Moments, EvalError>,
) -> Result<Panel, EvalError> {
    let c = 0.5 * (a + b);
    let h = 0.5 * (b - a);
    let mut k = ZERO;
    let mut g = ZERO;
    let centre = f(c)?;
    add_into(&mut k, &centre, K15_WEIGHTS[0]);
    add_into(&mut g, &centre, G7_WEIGHTS[0]);
    for j in 1..8 {
        let x = h * K15_NODES[j];
        let lo = f(c - x)?;
        let hi = f(c + x)?;
        add_into(&mut k, &lo, K15_WEIGHTS[j]);
        add_into(&mut k, &hi, K15_WEIGHTS[j]);
        if j % 2 == 0 {
            add_into(&mut g, &lo, G7_WEIGHTS[j / 2]);
            add_into(&mut g, &hi, G7_WEIGHTS[j / 2]);
        }
    }
    for v in k.iter_mut().chain(g.iter_mut()) {
        *v *= h;
    }
    Ok(((a, b), k, (k[0] - g[0]).abs()))
}

/// The projection plane: its origin and unit normal.
#[derive(Clone, Copy, Debug)]
struct Projection {
    origin: Point3,
    normal: Vector3,
}

impl Projection {
    /// The column moments at a surface point per unit of `n·N`, `N` the area vector:
    /// the column runs from the foot of the point on the plane up to the point.
    fn column(&self, point: Point3, area: Vector3) -> Moments {
        let n = self.normal;
        let p = point - self.origin;
        let h = p.dot(n);
        let w = n.dot(area);
        let q = p - n * h;
        let (a, b, c) = (h, h * h * 0.5, h * h * h / 3.0);
        let first = (p * h - n * b) * w;
        let second = |i: f64, j: f64, ni: f64, nj: f64| {
            (a * i * j + b * (i * nj + ni * j) + c * ni * nj) * w
        };
        [
            h * w,
            first.x,
            first.y,
            first.z,
            second(q.x, q.x, n.x, n.x),
            second(q.y, q.y, n.y, n.y),
            second(q.z, q.z, n.z, n.z),
            second(q.x, q.y, n.x, n.y),
            second(q.x, q.z, n.x, n.z),
            second(q.y, q.z, n.y, n.z),
        ]
    }
}

/// The surface seen with the inner parameter first: `(inner, outer)` is `(u, v)` or,
/// when swapped, `(v, u)`.
struct Param<'a> {
    surface: &'a Surface,
    swap: bool,
}

impl Param<'_> {
    fn uv(&self, inner: f64, outer: f64) -> Point2 {
        if self.swap {
            Point2::new(outer, inner)
        } else {
            Point2::new(inner, outer)
        }
    }

    /// The point and the derivatives along the inner and the outer parameter.
    fn eval(&self, inner: f64, outer: f64) -> Result<(Point3, Vector3, Vector3), EvalError> {
        let d = self.surface.evaluate(self.uv(inner, outer), 1)?;
        Ok(if self.swap {
            (d.point, d.dv, d.du)
        } else {
            (d.point, d.du, d.dv)
        })
    }

    /// The `(inner, outer)` parameters of a point on the surface.
    fn params(&self, p: Point3) -> Result<(f64, f64), EvalError> {
        let q = self.surface.parameter_at_point(p)?;
        Ok(if self.swap { (q.y, q.x) } else { (q.x, q.y) })
    }

    fn inner_period(&self) -> Option<f64> {
        if self.swap {
            self.surface.period_v()
        } else {
            self.surface.period_u()
        }
    }

    fn outer_period(&self) -> Option<f64> {
        if self.swap {
            self.surface.period_u()
        } else {
            self.surface.period_v()
        }
    }

    fn inner_range(&self) -> (f64, f64) {
        let r = if self.swap {
            self.surface.v_range()
        } else {
            self.surface.u_range()
        };
        (r.start, r.end)
    }

    fn outer_range(&self) -> (f64, f64) {
        let r = if self.swap {
            self.surface.u_range()
        } else {
            self.surface.v_range()
        };
        (r.start, r.end)
    }
}

/// One face's contribution.
struct FaceIntegral<'a> {
    param: Param<'a>,
    projection: Projection,
    /// `+1` when the loops run counter-clockwise in the `(inner, outer)` plane.
    orientation: f64,
    tol: f64,
}

impl FaceIntegral<'_> {
    /// ∫ from `from` to `to` across the surface at a fixed outer parameter.
    fn across(&self, from: f64, to: f64, outer: f64) -> Result<(Moments, f64), EvalError> {
        let (sign, lo, hi) = if to < from {
            (-1.0, to, from)
        } else {
            (1.0, from, to)
        };
        let (mut m, err) = gauss_kronrod(lo, hi, self.tol, &mut |inner| {
            let (p, si, so) = self.param.eval(inner, outer)?;
            Ok(self.projection.column(p, si.cross(so)))
        })?;
        for v in &mut m {
            *v *= sign;
        }
        Ok((m, err))
    }

    /// The rate of the outer parameter along a model tangent at `(inner, outer)`.
    fn outer_rate(&self, inner: f64, outer: f64, tangent: Vector3) -> Result<f64, EvalError> {
        let (_, si, so) = self.param.eval(inner, outer)?;
        let (e, f, g) = (si.dot(si), si.dot(so), so.dot(so));
        let det = e * g - f * f;
        if det <= f64::EPSILON * (e * g).max(f64::MIN_POSITIVE) {
            return Ok(0.0);
        }
        Ok((e * so.dot(tangent) - f * si.dot(tangent)) / det)
    }
}

/// Where the inner integral starts, and the seam of a periodic inner direction.
struct Reference {
    start: f64,
    period: Option<f64>,
}

/// `+1` when the face's outward normal lies along `∂inner × ∂outer`, so that its loops
/// run counter-clockwise in the `(inner, outer)` plane; `−1` otherwise. Taken at the
/// first regular point of the face's boundary, or of the parameter box for a face
/// without loops.
fn loop_orientation(
    param: &Param<'_>,
    evaluator: &crate::face_eval::FaceEvaluator<'_>,
    topo: &Topology,
    slot: FaceId,
) -> Result<f64, EvalError> {
    let mut candidates = Vec::new();
    for tr in face_traversals(topo, slot) {
        for k in 1..TRACE_SAMPLES {
            let s = tr.lo + (tr.hi - tr.lo) * k as f64 / TRACE_SAMPLES as f64;
            candidates.push(param.params(tr.at(s)?.0)?);
        }
    }
    let (ilo, ihi) = param.inner_range();
    let (olo, ohi) = param.outer_range();
    candidates.push((finite_mid(ilo, ihi), finite_mid(olo, ohi)));
    for (i, o) in candidates {
        let (_, si, so) = param.eval(i, o)?;
        let cross = si.cross(so);
        let Ok(normal) = evaluator.normal_at_parameter(param.uv(i, o)) else {
            continue;
        };
        let along = cross.dot(normal);
        if along.abs() > 1e-9 * cross.length().max(f64::MIN_POSITIVE) && cross.length() > 1e-12 {
            return Ok(along.signum());
        }
    }
    Err(EvalError::NoSolution)
}

/// An untrimmed Bézier patch has just four exact boundary isocurves. Verify
/// all the control points, not just corners: a different trim can share the
/// same endpoints. The integral can then use the parameter rectangle directly.
fn full_bezier_domain(topo: &Topology, slot: FaceId) -> bool {
    let Some(face) = topo.face(slot) else {
        return false;
    };
    let Surface::Nurbs(net) = &face.surface else {
        return false;
    };
    if net.is_rational()
        || net.control_point_count_u() != net.degree_u() + 1
        || net.control_point_count_v() != net.degree_v() + 1
        || face.loops.len() != 1
    {
        return false;
    }
    let sides = topo.loop_coedges(face.loops[0]);
    if sides.len() != 4 {
        return false;
    }
    let u = net.degree_u();
    let v = net.degree_v();
    let mut used = [false; 4];
    for &co in sides {
        let Some(edge) = topo.coedge(co).and_then(|c| topo.edge(c.edge)) else {
            return false;
        };
        let Some(cw_geom::Curve3D::Nurbs(spline)) = &edge.curve else {
            return false;
        };
        if edge.range.is_some()
            || spline.is_rational()
            || spline.control_point_count() != spline.degree() + 1
        {
            return false;
        }
        let points = spline.control_points();
        let Some(side) = (0..4).find(|&i| {
            let degree = if i % 2 == 0 { u } else { v };
            if used[i] || spline.degree() != degree {
                return false;
            }
            let point = |j| match i {
                0 => net.control_point(j, 0),
                1 => net.control_point(u, j),
                2 => net.control_point(j, v),
                _ => net.control_point(0, j),
            };
            [false, true].into_iter().any(|reverse| {
                points.iter().enumerate().all(|(i, p)| {
                    p.distance_to(point(if reverse { degree - i } else { i })) <= 1e-12
                })
            })
        }) else {
            return false;
        };
        used[side] = true;
    }
    true
}

/// The contribution of one face: its moments about the projection origin and the
/// volume error estimate.
fn face_moments(
    body: &BRepBody,
    topo: &Topology,
    slot: FaceId,
    projection: Projection,
    tol: f64,
) -> Result<(Moments, f64), EvalError> {
    let surface = &topo.face(slot).ok_or(EvalError::NoSolution)?.surface;
    let handle = body.handle_of(slot).ok_or(EvalError::NoSolution)?;
    let evaluator = body.face_evaluator(handle).ok_or(EvalError::NoSolution)?;
    let sing_u = !surface.singularities_u().as_slice().is_empty();
    let sing_v = !surface.singularities_v().as_slice().is_empty();
    let swap = (surface.period_v().is_some() || sing_u) && !sing_v;
    let param = Param { surface, swap };
    if !swap && full_bezier_domain(topo, slot) {
        let (lo, hi) = param.inner_range();
        let (a, b) = param.outer_range();
        let (i, o) = (finite_mid(lo, hi), finite_mid(a, b));
        let (_, u, v) = param.eval(i, o)?;
        let normal = evaluator.normal_at_parameter(param.uv(i, o))?;
        let facing = u.cross(v).dot(normal);
        if facing.abs() > 1e-20 {
            let fi = FaceIntegral {
                param,
                projection,
                orientation: facing.signum(),
                tol,
            };
            return gauss_kronrod(a, b, tol, &mut |outer| {
                let mut column = fi.across(lo, hi, outer)?.0;
                for m in &mut column {
                    *m *= fi.orientation;
                }
                Ok(column)
            });
        }
    }
    let orientation = loop_orientation(&param, &evaluator, topo, slot)?;
    let fi = FaceIntegral {
        param,
        projection,
        orientation,
        tol,
    };
    let (ilo, ihi) = fi.param.inner_range();
    let reference = match fi.param.inner_period() {
        Some(p) => Reference {
            start: ilo,
            period: Some(p),
        },
        None => Reference {
            start: finite_mid(ilo, ihi),
            period: None,
        },
    };

    let mut total = ZERO;
    let mut error = 0.0;
    // The seam (inner = start) positions along the outer direction that may bound a
    // stretch of the seam inside the face.
    let mut seam_marks: Vec<f64> = Vec::new();
    for tr in face_traversals(topo, slot) {
        let span = tr.hi - tr.lo;
        if span <= 0.0 {
            continue;
        }
        // The co-edge's inner parameter at evenly spaced samples, continuous along it.
        let mut trace = Vec::with_capacity(TRACE_SAMPLES + 1);
        for k in 0..=TRACE_SAMPLES {
            let s = tr.lo + span * k as f64 / TRACE_SAMPLES as f64;
            let (p, _) = tr.at(s)?;
            let (mut i, o) = fi.param.params(p)?;
            if let (Some(per), Some(&(prev, _, _))) = (reference.period, trace.last()) {
                i = crate::extent::unwrap_near(i, prev, Some(per));
            }
            trace.push((i, o, s));
        }
        let lift = |s: f64, i: f64| -> f64 {
            match reference.period {
                None => i,
                Some(per) => {
                    let k = (((s - tr.lo) / span) * TRACE_SAMPLES as f64)
                        .round()
                        .clamp(0.0, TRACE_SAMPLES as f64) as usize;
                    crate::extent::unwrap_near(i, trace[k].0, Some(per))
                }
            }
        };
        // The pieces between seam crossings, each with its count of whole periods.
        let mut pieces: Vec<(f64, f64, f64)> = Vec::new();
        match reference.period {
            None => pieces.push((tr.lo, tr.hi, 0.0)),
            Some(per) => {
                let branch = |i: f64| ((i - reference.start) / per).floor();
                let mut start = tr.lo;
                let mut current = branch(trace[0].0);
                for w in trace.windows(2) {
                    let (b0, b1) = (branch(w[0].0), branch(w[1].0));
                    if b0 == b1 {
                        continue;
                    }
                    let seam = reference.start + b0.max(b1) * per;
                    let (mut a, mut b) = (w[0].2, w[1].2);
                    for _ in 0..CROSSING_STEPS {
                        let m = 0.5 * (a + b);
                        let (p, _) = tr.at(m)?;
                        let (i, _) = fi.param.params(p)?;
                        let i = crate::extent::unwrap_near(i, w[0].0, Some(per));
                        if (i - seam).signum() == (w[0].0 - seam).signum() {
                            a = m;
                        } else {
                            b = m;
                        }
                    }
                    let c = 0.5 * (a + b);
                    let (p, _) = tr.at(c)?;
                    seam_marks.push(fi.param.params(p)?.1);
                    pieces.push((start, c, current * per));
                    start = c;
                    current = b1;
                }
                pieces.push((start, tr.hi, current * per));
                // Co-edge ends on the seam bound stretches too.
                for &(i, o, _) in [trace[0], trace[TRACE_SAMPLES]].iter() {
                    let off = (i - reference.start).rem_euclid(per);
                    if off.min(per - off) <= RESABS {
                        seam_marks.push(o);
                    }
                }
            }
        }
        for (a, b, shift) in pieces {
            let (m, err) = gauss_kronrod(a, b, tol, &mut |s| {
                let (p, t) = tr.at(s)?;
                let (i, o) = fi.param.params(p)?;
                let i = lift(s, i) - shift;
                let rate = fi.outer_rate(i, o, t)?;
                if rate == 0.0 {
                    return Ok(ZERO);
                }
                let (mut across, _) = fi.across(reference.start, i, o)?;
                for v in &mut across {
                    *v *= rate;
                }
                Ok(across)
            })?;
            add_into(&mut total, &m, 1.0);
            error += err;
        }
    }

    if let Some(per) = reference.period {
        let (seam_m, seam_err) = seam_term(&evaluator, &fi, &reference, per, &mut seam_marks)?;
        add_into(&mut total, &seam_m, fi.orientation);
        error += seam_err;
    }
    Ok((total, error))
}

/// The seam stretches inside the face, each adding the integral over a whole inner
/// period along it. A stretch is inside when the face covers the point just short of
/// the seam's far side at its middle.
fn seam_term(
    evaluator: &crate::face_eval::FaceEvaluator<'_>,
    fi: &FaceIntegral<'_>,
    reference: &Reference,
    per: f64,
    marks: &mut Vec<f64>,
) -> Result<(Moments, f64), EvalError> {
    let probe_inner = reference.start + per * (1.0 - 1e-7);
    let inside = |outer: f64| evaluator.is_parameter_on_face(fi.param.uv(probe_inner, outer));
    let (olo, ohi) = fi.param.outer_range();
    let mut stretches: Vec<(f64, f64)> = Vec::new();
    match fi.param.outer_period() {
        Some(op) => {
            for m in marks.iter_mut() {
                *m = olo + (*m - olo).rem_euclid(op);
            }
            marks.sort_by(f64::total_cmp);
            marks.dedup_by(|a, b| (*a - *b).abs() <= RESNOR);
            if marks.is_empty() {
                stretches.push((olo, olo + op));
            } else {
                for w in marks.windows(2) {
                    stretches.push((w[0], w[1]));
                }
                stretches.push((marks[marks.len() - 1], marks[0] + op));
            }
        }
        None => {
            marks.sort_by(f64::total_cmp);
            marks.dedup_by(|a, b| (*a - *b).abs() <= RESNOR);
            let mut bounds = vec![olo];
            bounds.extend(marks.iter().copied().filter(|&m| m > olo && m < ohi));
            bounds.push(ohi);
            for w in bounds.windows(2) {
                stretches.push((w[0], w[1]));
            }
        }
    }
    let mut total = ZERO;
    let mut error = 0.0;
    for (a, b) in stretches {
        if b - a <= RESNOR {
            continue;
        }
        let mid = if a.is_finite() && b.is_finite() {
            0.5 * (a + b)
        } else if a.is_finite() {
            a + a.abs().max(1.0)
        } else if b.is_finite() {
            b - b.abs().max(1.0)
        } else {
            0.0
        };
        if !inside(mid) {
            continue;
        }
        if !(a.is_finite() && b.is_finite()) {
            return Err(EvalError::NoSolution);
        }
        let (m, err) = gauss_kronrod(a, b, fi.tol, &mut |outer| {
            Ok(fi.across(reference.start, reference.start + per, outer)?.0)
        })?;
        add_into(&mut total, &m, 1.0);
        error += err;
    }
    Ok((total, error))
}

/// Whether every face of the body's lumps is double-sided.
fn all_double_sided(body: &BRepBody, faces: &[FaceId]) -> bool {
    faces.iter().all(|&f| body.slot_is_double_sided(f))
}

/// The faces of the body's lumps, lump by lump.
fn lump_faces(topo: &Topology) -> Vec<Vec<FaceId>> {
    topo.parts()
        .lumps
        .iter()
        .map(|lump| {
            lump.shells
                .iter()
                .flat_map(|&s: &ShellId| topo.shell_faces(s).iter().copied())
                .collect()
        })
        .collect()
}

/// Whether the face has a free boundary. A pole (such as the apex
/// of a cone) has only one co-edge but spans no open boundary.
fn has_free_edge(topo: &Topology, face: FaceId) -> bool {
    topo.face_loops(face).iter().any(|&l| {
        topo.loop_coedges(l).iter().any(|&c| {
            topo.coedge(c).is_some_and(|ce| {
                !topo.edge(ce.edge).is_some_and(|e| e.is_degenerate())
                    && topo.edge_coedges(ce.edge).len() < 2
            })
        })
    })
}

/// The kernel's projection plane for a body: through the low corner of the body box
/// (its middle when every face is toroidal) normal to +Z, unless a cylindrical face
/// with more than 300 loops sets its axis, or a conical face with its apex in its face
/// box sets its axis and apex. Otherwise the box picks X when its X side is no longer
/// than its Z side, then Y when its Y side is no longer than the one picked.
fn projection_plane(body: &BRepBody, topo: &Topology, faces: &[FaceId]) -> Projection {
    let b = body_extent(body);
    let (lo, hi) = (b.min, b.max);
    let all_toroidal = !faces.is_empty()
        && faces.iter().all(|&f| {
            topo.face(f)
                .is_some_and(|face| matches!(face.surface, Surface::Torus(_)))
        });
    let origin = if all_toroidal {
        Point3::new(
            0.5 * (lo.x + hi.x),
            0.5 * (lo.y + hi.y),
            0.5 * (lo.z + hi.z),
        )
    } else {
        lo
    };
    for &f in faces {
        let Some(face) = topo.face(f) else { continue };
        match &face.surface {
            Surface::Cylinder(c) if face.loops.len() > CYLINDER_LOOP_LIMIT => {
                return Projection {
                    origin,
                    normal: c.get_data().1.normalized(),
                };
            }
            Surface::Cone(c) => {
                let (_, axis, _, half) = c.get_data();
                if half.sin().abs() >= RESNOR {
                    let apex = c.apex();
                    let reversed = body.slot_is_param_reversed(f);
                    if face_extent(topo, f, reversed).is_some_and(|fb| fb.contains(apex)) {
                        return Projection {
                            origin: apex,
                            normal: axis.normalized(),
                        };
                    }
                }
            }
            _ => {}
        }
    }
    let (dx, dy, dz) = (hi.x - lo.x, hi.y - lo.y, hi.z - lo.z);
    let mut normal = Vector3::new(0.0, 0.0, 1.0);
    let mut picked = dz;
    if dx - dz < RESABS {
        normal = Vector3::new(1.0, 0.0, 0.0);
        picked = dx;
    }
    if dy - picked < RESABS {
        normal = Vector3::new(0.0, 1.0, 0.0);
    }
    Projection { origin, normal }
}

impl BRepBody {
    /// The body's volume, centroid and moments of inertia per unit density, to the
    /// requested relative accuracy, as the kernel's mass-property routine gives them. A
    /// body whose faces are all double-sided has no volume. Faces are taken natively (an
    /// occurrence transform does not apply).
    ///
    /// # Errors
    /// Internal failure (code 2) when a single-sided face has an edge used by only one
    /// co-edge (the body is open), when the volume is negative, or when the integration
    /// fails.
    pub fn mass_properties(&self, accuracy: f64) -> Result<MassProperties, BRepError> {
        let topo = self.topology();
        let lumps = lump_faces(topo);
        let faces: Vec<FaceId> = lumps.iter().flatten().copied().collect();
        if faces.is_empty() || all_double_sided(self, &faces) {
            return Ok(MassProperties::EMPTY);
        }
        if faces
            .iter()
            .any(|&f| has_free_edge(topo, f) && !self.slot_is_double_sided(f))
        {
            return Err(BRepError::internal("the body is not closed"));
        }
        let projection = projection_plane(self, topo, &faces);
        let b = body_extent(self);
        let size = (b.max - b.min).length().max(RESABS);
        let tol = accuracy.abs().max(f64::EPSILON) * 1e-6 * size * size * size;
        let mut raw = ZERO;
        let mut weighted_error = 0.0;
        for lump in &lumps {
            for &f in lump {
                if self.slot_is_double_sided(f) {
                    continue;
                }
                if let Some(Surface::Plane(p)) = topo.face(f).map(|face| &face.surface)
                    && p.normal().normalized().dot(projection.normal).abs() < RESNOR
                {
                    continue;
                }
                let (m, err) = face_moments(self, topo, f, projection, tol).map_err(|_| {
                    BRepError::internal("the mass properties could not be computed")
                })?;
                add_into(&mut raw, &m, 1.0);
                weighted_error += err;
            }
        }
        if weighted_error > 0.0 && raw[0] < 0.0 {
            for v in &mut raw {
                *v = -*v;
            }
        }
        if raw[0] < 0.0 {
            return Err(BRepError::internal("the volume is negative"));
        }
        Ok(about_model_origin(&raw, projection.origin, weighted_error))
    }

    /// The body's surface area in cm²: the sum of its face areas as the kernel's area
    /// routine gives them, each face once whether single- or double-sided, on the native
    /// faces. A body without faces has no area; a total just below zero (above
    /// −1e-12 cm²) is zero.
    ///
    /// # Errors
    /// Internal failure (code 2) when a face area cannot be computed or the total is at
    /// or below −1e-12 cm².
    pub fn area(&self) -> Result<f64, BRepError> {
        let fail = || BRepError::internal("the area could not be computed");
        let mut total = 0.0;
        for face in self.faces() {
            let evaluator = self.face_evaluator(face).ok_or_else(fail)?;
            total += evaluator.raw_area().map_err(|_| fail())?;
        }
        if total <= -1e-12 {
            return Err(fail());
        }
        Ok(total.max(0.0))
    }

    /// The body's volume per [`Self::mass_properties`].
    ///
    /// # Errors
    /// As [`Self::mass_properties`].
    pub fn volume(&self, accuracy: f64) -> Result<f64, BRepError> {
        Ok(self.mass_properties(accuracy)?.volume)
    }
}

/// Moves moments taken about `o` to the model origin and forms the inertia.
fn about_model_origin(raw: &Moments, o: Point3, error: f64) -> MassProperties {
    let v = raw[0];
    if v.abs() <= RESABS * RESABS * RESABS {
        return MassProperties::EMPTY;
    }
    let m1 = Vector3::new(raw[1], raw[2], raw[3]);
    let ov = o - Point3::ORIGIN;
    // ∫x xᵀ = S + o m1ᵀ + m1 oᵀ + V o oᵀ.
    let s = |k: usize, oi: f64, oj: f64, mi: f64, mj: f64| raw[k] + oi * mj + mi * oj + v * oi * oj;
    let sxx = s(4, ov.x, ov.x, m1.x, m1.x);
    let syy = s(5, ov.y, ov.y, m1.y, m1.y);
    let szz = s(6, ov.z, ov.z, m1.z, m1.z);
    let sxy = s(7, ov.x, ov.y, m1.x, m1.y);
    let sxz = s(8, ov.x, ov.z, m1.x, m1.z);
    let syz = s(9, ov.y, ov.z, m1.y, m1.z);
    let first = m1 + ov * v;
    MassProperties {
        volume: v,
        centroid: Point3::ORIGIN + first * (1.0 / v),
        moments: [syy + szz, sxx + szz, sxx + syy],
        products: [-sxy, -sxz, -syz],
        relative_error: error / v.abs(),
    }
}

/// The principal moments of inertia about the centroid and their axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PrincipalMoments {
    /// The principal moments, in the order the eigen solver leaves them (unsorted).
    pub moments: [f64; 3],
    /// The unit axis of each moment.
    pub axes: [Vector3; 3],
}

/// The value a principal moment just at or below zero (above −1e-5) is replaced by.
const NEAR_ZERO_MOMENT: f64 = 7.7777e-06;

/// The principal moments and axes of a solid of the given mass, centroid and inertia
/// about the model origin, as the kernel computes them: the inertia is moved to the
/// centroid, the cyclic Jacobi rotation diagonalises it, and each eigenvector column
/// becomes an axis (+X when it vanishes). A moment in (−1e-5, 0] becomes 7.7777e-6.
///
/// # Errors
/// Internal failure (code 2) when the rotation does not converge in 50 sweeps, a moment
/// is at or below −1e-5, or the first axis is not perpendicular to the other two.
pub fn principal_moments_of_inertia(
    mass: f64,
    centroid: Point3,
    moments: [f64; 3],
    products: [f64; 3],
) -> Result<PrincipalMoments, BRepError> {
    let fail = || BRepError::internal("the principal moments could not be computed");
    let (x, y, z) = (centroid.x, centroid.y, centroid.z);
    let r2 = x * x + y * y + z * z;
    let shift_diag = [r2 - x * x, r2 - y * y, r2 - z * z];
    let shift_off = [-x * y, -x * z, -y * z];
    let d: [f64; 3] = std::array::from_fn(|k| moments[k] - mass * shift_diag[k]);
    let o: [f64; 3] = std::array::from_fn(|k| products[k] - mass * shift_off[k]);
    let mut a = [d[0], o[0], o[1], o[0], d[1], o[2], o[1], o[2], d[2]];
    let (mut values, v) = jacobi(&mut a).ok_or_else(fail)?;
    let axes: [Vector3; 3] = std::array::from_fn(|j| {
        let c = Vector3::new(v[j], v[3 + j], v[6 + j]);
        if c.x.abs() <= RESNOR && c.y.abs() <= RESNOR && c.z.abs() <= RESNOR {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            c.normalized()
        }
    });
    let mut ok = true;
    for m in &mut values {
        if *m <= 0.0 {
            if *m <= -1e-5 {
                ok = false;
            } else {
                *m = NEAR_ZERO_MOMENT;
            }
        }
    }
    let d01 = axes[0].dot(axes[1]);
    let d02 = axes[0].dot(axes[2]);
    if !ok || d01 * d01 >= RESNOR * RESNOR || d02 * d02 >= RESNOR * RESNOR {
        return Err(fail());
    }
    Ok(PrincipalMoments {
        moments: values,
        axes,
    })
}

/// The cyclic Jacobi rotation of a symmetric 3 × 3 matrix (row-major, upper triangle
/// used): the eigenvalues and the row-major eigenvector matrix (eigenvectors in its
/// columns), or `None` after 50 sweeps without convergence.
fn jacobi(a: &mut [f64; 9]) -> Option<([f64; 3], [f64; 9])> {
    let mut v = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let mut b = [a[0], a[4], a[8]];
    let mut d = b;
    let mut sweep = 0;
    loop {
        let mut z = [0.0; 3];
        let sm: f64 = a[1].abs() + a[2].abs() + a[5].abs();
        if sm == 0.0 {
            return Some((d, v));
        }
        let tresh = if sweep < 4 { sm * 0.2 / 9.0 } else { 0.0 };
        for p in 0..2 {
            for q in p + 1..3 {
                let apq = a[3 * p + q];
                let g = apq.abs() * 100.0;
                if sweep >= 5 && d[p].abs() + g == d[p].abs() && d[q].abs() + g == d[q].abs() {
                    a[3 * p + q] = 0.0;
                } else if apq.abs() > tresh {
                    let h = d[q] - d[p];
                    let t = if h.abs() + g == h.abs() {
                        apq / h
                    } else {
                        let theta = h * 0.5 / apq;
                        let t = 1.0 / (theta.abs() + (theta * theta + 1.0).sqrt());
                        if theta < 0.0 { -t } else { t }
                    };
                    let c = 1.0 / (t * t + 1.0).sqrt();
                    let s = t * c;
                    let tau = s / (c + 1.0);
                    let h = t * apq;
                    z[p] -= h;
                    z[q] += h;
                    d[p] -= h;
                    d[q] += h;
                    a[3 * p + q] = 0.0;
                    let rotate = |a: &mut [f64; 9], i: usize, j: usize| {
                        let (g, h) = (a[i], a[j]);
                        a[i] = g - s * (h + g * tau);
                        a[j] = h + s * (g - h * tau);
                    };
                    for j in 0..p {
                        rotate(a, 3 * j + p, 3 * j + q);
                    }
                    for j in p + 1..q {
                        rotate(a, 3 * p + j, 3 * j + q);
                    }
                    for j in q + 1..3 {
                        rotate(a, 3 * p + j, 3 * q + j);
                    }
                    for j in 0..3 {
                        rotate(&mut v, 3 * j + p, 3 * j + q);
                    }
                }
            }
        }
        for (bk, zk) in b.iter_mut().zip(z) {
            *bk += zk;
        }
        d = b;
        sweep += 1;
        if sweep > 49 {
            return None;
        }
    }
}

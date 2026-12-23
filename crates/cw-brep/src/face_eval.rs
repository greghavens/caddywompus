//! The face surface evaluator (§5.8, `BRepFace.evaluator`): the surface of one face,
//! bounded by the face's loops.
//!
//! Only three things depend on the face's boundary: [`area`](SurfaceEvaluator::area),
//! [`is_parameter_on_face`](SurfaceEvaluator::is_parameter_on_face) and the trimmed
//! pieces of iso curves and mapped parameter curves; the face's own parameter box is
//! reported as its [`parametric_range`](SurfaceEvaluator::parametric_range). Every point,
//! derivative, normal, curvature and parameter call evaluates the untrimmed surface at
//! any parameter, inside the face or not. Normals are flipped on a reversed face;
//! curvatures are not. Through an occurrence, outputs move into assembly space and a
//! point given to the batch parameter lookup or a normal lookup moves back first (the
//! single-point parameter lookup moves it forward, as the product does); the area and
//! the membership test are the native face's.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_geom::Surface;
use cw_math::eval::{
    CurveEvaluator, CurveEvaluator2, EvalError, IsoDirection, PrincipalCurvatures, Singularities,
    SurfaceDerivatives, SurfaceEvaluator, parametric_range_box, principal_curvatures,
};
use cw_math::{BoundingBox2, Interval, Matrix4, Point2, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, Topology};

use crate::body::BRepBody;
use crate::conventions::KERNEL_POINT_TOL;
use crate::extent::{FaceRegion, ParamLoop, finite_mid, unwrap_near};
use crate::face_area;

/// Eight-point Gauss–Legendre nodes on `[-1, 1]`.
const GL8_NODES: [f64; 8] = [
    -0.960_289_856_497_536_3,
    -0.796_666_477_413_626_7,
    -0.525_532_409_916_329,
    -0.183_434_642_495_649_8,
    0.183_434_642_495_649_8,
    0.525_532_409_916_329,
    0.796_666_477_413_626_7,
    0.960_289_856_497_536_3,
];

/// Eight-point Gauss–Legendre weights.
const GL8_WEIGHTS: [f64; 8] = [
    0.101_228_536_290_376_26,
    0.222_381_034_453_374_47,
    0.313_706_645_877_887_3,
    0.362_683_783_378_362,
    0.362_683_783_378_362,
    0.313_706_645_877_887_3,
    0.222_381_034_453_374_47,
    0.101_228_536_290_376_26,
];

/// Panels per co-edge in the boundary integral of the area.
const EDGE_PANELS: usize = 16;

/// Panels per direction when integrating a whole surface.
const SURFACE_PANELS: usize = 24;

/// Samples per co-edge when finding the face's parameter box.
const BOX_SAMPLES: usize = 64;

/// Samples along a curve when splitting it into the pieces inside the face.
const TRIM_SAMPLES: usize = 512;

/// The most negative computed area that still counts as zero (cm²): the square of the
/// kernel point tolerance.
const NEGATIVE_AREA_FLOOR: f64 = -1e-12;

/// The evaluator of one face of a body (§5.8 `FaceSurfaceEvaluator`).
pub struct FaceEvaluator<'a> {
    topo: &'a Topology,
    slot: FaceId,
    surface: &'a Surface,
    reversed: bool,
    transform: Option<Matrix4>,
    inverse: Option<Matrix4>,
    /// The face's trimmed region; `None` for a face without (non-degenerate) loops,
    /// which is its whole surface.
    region: Option<FaceRegion<'a>>,
}

impl std::fmt::Debug for FaceEvaluator<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FaceEvaluator")
            .field("face", &self.slot)
            .field("reversed", &self.reversed)
            .finish_non_exhaustive()
    }
}

impl BRepBody {
    /// `BRepFace.evaluator` (§5.8): the evaluator bounded by the face, or `None` when the
    /// handle does not resolve.
    #[must_use]
    pub fn face_evaluator(&self, face: FaceId) -> Option<FaceEvaluator<'_>> {
        let slot = self.face_slot(face)?;
        let topo = self.topology();
        let surface = &topo.face(slot)?.surface;
        let reversed = self.slot_is_param_reversed(slot);
        let assembly = self.assembly_transform();
        let (transform, inverse) = if assembly == Matrix4::IDENTITY {
            (None, None)
        } else {
            let det = assembly.determinant();
            let inverse = (det.is_finite() && det != 0.0).then(|| assembly.inverse());
            (Some(assembly), inverse)
        };
        Some(FaceEvaluator {
            topo,
            slot,
            surface,
            reversed,
            transform,
            inverse,
            region: FaceRegion::new(topo, slot, reversed),
        })
    }
}

/// Moves every vector of `d` by the linear part of `m` and its point by `m`.
fn transform_derivatives(d: &mut SurfaceDerivatives, m: &Matrix4) {
    d.point = m.transform_point(d.point);
    for v in [
        &mut d.du,
        &mut d.dv,
        &mut d.duu,
        &mut d.duv,
        &mut d.dvv,
        &mut d.duuu,
        &mut d.duuv,
        &mut d.duvv,
        &mut d.dvvv,
    ] {
        *v = m.transform_vector(*v);
    }
}

/// `|S_u × S_v|` at `uv`: the area element of the surface.
fn area_element(surface: &Surface, uv: Point2) -> Result<f64, EvalError> {
    let d = surface.evaluate(uv, 1)?;
    Ok(d.du.cross(d.dv).length())
}

/// Composite Gauss–Legendre integral of `f` from `a` to `b` over `panels` panels.
fn integrate(
    a: f64,
    b: f64,
    panels: usize,
    f: &mut dyn FnMut(f64) -> Result<f64, EvalError>,
) -> Result<f64, EvalError> {
    let step = (b - a) / panels as f64;
    let mut sum = 0.0;
    for p in 0..panels {
        let lo = a + step * p as f64;
        let half = 0.5 * step;
        let mid = lo + half;
        for (x, w) in GL8_NODES.iter().zip(GL8_WEIGHTS) {
            sum += w * half * f(mid + half * x)?;
        }
    }
    Ok(sum)
}

/// True when a loop's net change `wrap` is about one whole `period`.
fn wraps(wrap: f64, period: Option<f64>) -> bool {
    period.is_some_and(|p| (wrap.abs() - p).abs() < 0.25 * p)
}

/// Signed area of a closed polygon.
fn polygon_area(points: &[Point2]) -> f64 {
    let n = points.len();
    let mut twice = 0.0;
    for k in 0..n {
        let a = points[k];
        let b = points[(k + 1) % n];
        twice += a.x * b.y - b.x * a.y;
    }
    0.5 * twice
}

/// The boundary integral's form: which parameter the area element is integrated along
/// first.
#[derive(Clone, Copy)]
enum Form {
    /// `F(u, v) = ∫ J du` from `base`; the area is `∮ F dv`.
    AlongU { base: f64 },
    /// `G(u, v) = ∫ J dv` from `base + slope·u`; the area is `−∮ G du`. The sloped base
    /// follows loops that wrap both periodic directions (a band winding around a torus
    /// both ways): `G` then repeats with the loops' period, so the region between them
    /// integrates like a strip.
    AlongV { base: f64, slope: f64 },
}

impl<'a> FaceEvaluator<'a> {
    /// The parameters of a point given in assembly space: moved back by the inverse of
    /// the occurrence transform, then projected onto the native surface.
    fn native_parameter(&self, point: Point3) -> Result<Point2, EvalError> {
        let native = match (&self.transform, &self.inverse) {
            (None, _) => point,
            (Some(_), Some(inv)) => inv.transform_point(point),
            (Some(_), None) => return Err(EvalError::Degenerate),
        };
        self.surface.parameter_at_point(native)
    }

    /// The co-edges of the face's loops, loop by loop: `(edge, forward)`.
    fn loop_coedges(&self) -> Vec<Vec<(EdgeId, bool)>> {
        let mut out = Vec::new();
        for &loop_id in self.topo.face_loops(self.slot) {
            let mut coedges = Vec::new();
            for &c in self.topo.loop_coedges(loop_id) {
                if let Some(coedge) = self.topo.coedge(c) {
                    coedges.push((coedge.edge, coedge.forward));
                }
            }
            out.push(coedges);
        }
        out
    }

    /// The edges the face uses twice (its seams).
    fn seam_edges(&self) -> Vec<EdgeId> {
        let mut seen: Vec<EdgeId> = Vec::new();
        let mut seams: Vec<EdgeId> = Vec::new();
        for l in self.loop_coedges() {
            for (edge, _) in l {
                if seen.contains(&edge) {
                    if !seams.contains(&edge) {
                        seams.push(edge);
                    }
                } else {
                    seen.push(edge);
                }
            }
        }
        seams
    }

    /// True when `p` lies within the kernel point tolerance of an edge of the face
    /// (seams left out); vertices count as edge ends.
    fn on_boundary(&self, p: Point3) -> bool {
        let seams = self.seam_edges();
        for l in self.loop_coedges() {
            for (edge_id, _) in l {
                if seams.contains(&edge_id) {
                    continue;
                }
                let Some(edge) = self.topo.edge(edge_id) else {
                    continue;
                };
                for v in [edge.start, edge.end] {
                    if let Some(vertex) = self.topo.vertex(v)
                        && vertex.point.distance_to(p) <= KERNEL_POINT_TOL
                    {
                        return true;
                    }
                }
                if edge.is_degenerate() {
                    continue;
                }
                let range = edge.curve.parameter_range();
                if let Ok(t) = edge.curve.parameter_at_point(p) {
                    let t = t.clamp(range.start.min(range.end), range.start.max(range.end));
                    if let Ok(d) = edge.curve.evaluate(t, 0)
                        && d.point.distance_to(p) <= KERNEL_POINT_TOL
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Inside the face's loops, without the boundary band of `is_parameter_on_face`: the
    /// rule that trims iso and mapped curves, whose pieces end exactly on the boundary.
    fn strictly_inside(&self, uv: Point2) -> bool {
        if !uv.x.is_finite() || !uv.y.is_finite() {
            return false;
        }
        let Ok(d) = self.surface.evaluate(self.canonical(uv), 0) else {
            return false;
        };
        self.region.as_ref().is_none_or(|r| r.contains(d.point))
    }

    /// The parameters of the same model point as `uv`, inside the surface's own range
    /// where the surface folds (a sphere latitude past a pole is the point on the far
    /// meridian).
    fn canonical(&self, uv: Point2) -> Point2 {
        if !matches!(self.surface, Surface::Sphere(_)) {
            return uv;
        }
        // Latitude is the first parameter, longitude the second.
        let mut lat = uv.x - TAU * (uv.x / TAU).round();
        let mut lon = uv.y;
        if lat > FRAC_PI_2 {
            lat = PI - lat;
            lon += PI;
        } else if lat < -FRAC_PI_2 {
            lat = -PI - lat;
            lon += PI;
        }
        Point2::new(lat, lon)
    }

    /// The surface's area over its whole parameter range (a face without loops).
    fn whole_area(&self) -> Result<f64, EvalError> {
        let (ur, vr) = (self.surface.u_range(), self.surface.v_range());
        if !ur.is_bounded() || !vr.is_bounded() {
            return Err(EvalError::Unbounded);
        }
        let surface = self.surface;
        integrate(ur.start, ur.end, SURFACE_PANELS, &mut |u| {
            integrate(vr.start, vr.end, SURFACE_PANELS, &mut |v| {
                area_element(surface, Point2::new(u, v))
            })
        })
    }

    /// The integration base along the running direction of the wrapping loops: the
    /// singular end on the material side of the first wrapping loop when there is one (so
    /// the degenerate boundary there adds nothing), the middle of the range otherwise. The
    /// singular ends are the surface's singular parameter values and the parameter, along
    /// this direction, of every degenerate (pole) edge of the face: a surface such as the
    /// circular cone reports no singularity of its own, yet its apex is a pole of the face.
    fn base(&self, region: &FaceRegion<'_>, along_u: bool) -> f64 {
        let (range, singular) = if along_u {
            (self.surface.u_range(), self.surface.singularities_u())
        } else {
            (self.surface.v_range(), self.surface.singularities_v())
        };
        let mut singular = singular.as_slice().to_vec();
        for coedges in self.loop_coedges() {
            for (edge_id, _) in coedges {
                let Some(edge) = self.topo.edge(edge_id) else {
                    continue;
                };
                if !edge.is_degenerate() {
                    continue;
                }
                let Some(vertex) = self.topo.vertex(edge.start) else {
                    continue;
                };
                if let Ok(q) = self.surface.parameter_at_point(vertex.point) {
                    singular.push(if along_u { q.x } else { q.y });
                }
            }
        }
        // A finite end of the range where the surface collapses to a point (the apex of a
        // circular cone, whose range is bounded there) is singular too.
        let other = if along_u {
            self.surface.v_range()
        } else {
            self.surface.u_range()
        };
        let across = finite_mid(other.start, other.end);
        for end in [range.start, range.end] {
            if !end.is_finite() || end.abs() == f64::MAX {
                continue;
            }
            let uv = if along_u {
                Point2::new(end, across)
            } else {
                Point2::new(across, end)
            };
            if area_element(self.surface, uv).is_ok_and(|a| a <= f64::EPSILON) {
                singular.push(end);
            }
        }
        let mid = finite_mid(range.start, range.end);
        // A loop wrapping the other direction: its material lies on one side along this one.
        let wrapping = region.loops.iter().find(|l| {
            if along_u {
                wraps(l.wrap_v, self.surface.period_v())
            } else {
                wraps(l.wrap_u, self.surface.period_u())
            }
        });
        let Some(l) = wrapping else {
            return mid;
        };
        let Some(first) = l.points.first() else {
            return mid;
        };
        let (on, toward_high) = if along_u {
            // Around v: the material is on the −u side when the loop runs towards +v.
            (first.x, l.wrap_v * region.orientation < 0.0)
        } else {
            // Around u: the material is on the +v side when the loop runs towards +u.
            (first.y, l.wrap_u * region.orientation > 0.0)
        };
        nearest_singular(&singular, on, toward_high).unwrap_or(mid)
    }

    /// The boundary integral of the area over every loop of the face (Green's theorem in
    /// the parameter plane), signed by the face orientation.
    fn boundary_integral(&self, region: &FaceRegion<'_>, form: Form) -> Result<f64, EvalError> {
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        let surface = self.surface;
        let potential = |q: Point2| -> Result<f64, EvalError> {
            let (from, to, along_u) = match form {
                Form::AlongU { base } => (base, q.x, true),
                Form::AlongV { base, slope } => (base + slope * q.x, q.y, false),
            };
            if from == to {
                return Ok(0.0);
            }
            let panels = ((to - from).abs() / (PI / 8.0)).ceil().max(8.0) as usize;
            integrate(from, to, panels, &mut |s| {
                let uv = if along_u {
                    Point2::new(s, q.y)
                } else {
                    Point2::new(q.x, s)
                };
                area_element(surface, uv)
            })
        };
        let mut total = 0.0;
        for coedges in self.loop_coedges() {
            let mut prev: Option<Point2> = None;
            for (edge_id, forward) in coedges {
                let Some(edge) = self.topo.edge(edge_id) else {
                    continue;
                };
                if edge.is_degenerate() {
                    continue;
                }
                let range = edge.curve.parameter_range();
                let (t0, t1) = (range.start, range.end);
                let dt_ds = if forward { t1 - t0 } else { t0 - t1 };
                let step = 1.0 / EDGE_PANELS as f64;
                for panel in 0..EDGE_PANELS {
                    let half = 0.5 * step;
                    let mid = step * panel as f64 + half;
                    for (x, w) in GL8_NODES.iter().zip(GL8_WEIGHTS) {
                        let s = mid + half * x;
                        let t = if forward {
                            t0 + (t1 - t0) * s
                        } else {
                            t1 - (t1 - t0) * s
                        };
                        let c = edge.curve.evaluate(t, 1)?;
                        let mut q = self.surface.parameter_at_point(c.point)?;
                        if let Some(p) = prev {
                            q = Point2::new(unwrap_near(q.x, p.x, pu), unwrap_near(q.y, p.y, pv));
                        }
                        prev = Some(q);
                        let d = self.surface.evaluate(q, 2)?;
                        let tangent = c.d1 * dt_ds;
                        // The rates of the closest-point parameters of the edge point: the
                        // first fundamental form less the offset from the surface times the
                        // second (exact for an edge off the surface, the first form alone on
                        // it).
                        let n = self.surface.normal_at_parameter(q)?;
                        let off = (c.point - d.point).dot(n);
                        let e = d.du.dot(d.du) - off * n.dot(d.duu);
                        let f = d.du.dot(d.dv) - off * n.dot(d.duv);
                        let g = d.dv.dot(d.dv) - off * n.dot(d.dvv);
                        let det = e * g - f * f;
                        if det <= f64::EPSILON * (e * g).max(f64::MIN_POSITIVE) {
                            // A singular point of the parameterisation adds nothing.
                            continue;
                        }
                        let (a, b) = (d.du.dot(tangent), d.dv.dot(tangent));
                        let du_ds = (g * a - f * b) / det;
                        let dv_ds = (e * b - f * a) / det;
                        let integrand = match form {
                            Form::AlongU { .. } => potential(q)? * dv_ds,
                            Form::AlongV { .. } => -potential(q)? * du_ds,
                        };
                        total += w * half * integrand;
                    }
                }
            }
        }
        Ok(total * region.orientation)
    }

    /// True when the surface closes on itself (periodic both ways, or periodic one way
    /// and pinched at both ends of the other).
    fn surface_is_closed(&self) -> bool {
        let s = self.surface;
        (s.period_u().is_some()
            && (s.period_v().is_some() || s.singularities_v().as_slice().len() >= 2))
            || (s.period_v().is_some() && s.singularities_u().as_slice().len() >= 2)
    }

    /// True when every loop of the region is a hole closed in the parameter plane: the
    /// material is everything outside them.
    fn only_holes(region: &FaceRegion<'_>, pu: Option<f64>, pv: Option<f64>) -> bool {
        region.loops.iter().all(|l| {
            !wraps(l.wrap_u, pu)
                && !wraps(l.wrap_v, pv)
                && polygon_area(&l.points) * region.orientation < 0.0
        })
    }

    /// The area of a torus or sphere face with loops, whichever way they wrap and whether
    /// or not they bound a valid face: the boundary integral of θ·dF(φ) with the angle θ
    /// about the axis taken in [0, 2π) at every point, where F(φ) is the area between
    /// φ = 0 and φ per unit of θ (r·(R·φ + r·sin φ) on a torus with φ the tube angle,
    /// R²·sin φ on a sphere with φ the latitude), plus a seam term for the
    /// meridian at θ = 0 where θ jumps. A boundary edge lying on that meridian counts at
    /// θ = 2π when the face runs towards increasing φ along it and at θ = 0 otherwise.
    /// Each crossing of the seam is classed from the face side of the crossing co-edge
    /// alone; every stretch of the seam over φ in [`lower`, `upper`] inside the face
    /// adds 2π·(F(upper) − F(lower)). With no crossing, the seam is inside the face when
    /// the point at φ = 0 and θ = 0 is, adding the whole surface. Nothing is
    /// reduced or made positive here: loops that bound no face give whatever the sum is.
    fn seam_area(
        &self,
        region: &FaceRegion<'_>,
        f: &dyn Fn(f64) -> f64,
        df: &dyn Fn(f64) -> f64,
        lower: f64,
        upper: f64,
    ) -> Result<f64, EvalError> {
        /// Samples per co-edge when tracing the loops across the seam.
        const SAMPLES: usize = 64;
        /// Angular distance from the seam within which a point lies on it.
        const SEAM_EPS: f64 = 1e-9;
        // The region's orientation is that of the (u, v) = (φ, θ) parameter plane; the
        // integral below runs in the (θ, φ) plane, whose orientation is the opposite.
        let orientation = -region.orientation;
        let seam_distance = |theta: f64| {
            let w = theta.rem_euclid(TAU);
            w.min(TAU - w)
        };
        let surface = self.surface;
        // (φ, θ): the tube angle and the major angle measured from the seam meridian, which
        // lies at the end of the angle range about the axis (θ = v + π).
        let angles = |p: Point3| -> Result<Point2, EvalError> {
            let q = surface.parameter_at_point(p)?;
            Ok(Point2::new(q.x, q.y + PI))
        };

        let mut total = 0.0;
        // Seam crossings over all loops: the minor angle in (−π, π] and whether the face
        // lies on the +φ side of the crossing.
        let mut crossings: Vec<(f64, bool)> = Vec::new();
        for coedges in self.loop_coedges() {
            // The loop's edges in traversal order, each with its curve parameters from
            // start to end.
            let mut edges = Vec::new();
            for (edge_id, forward) in coedges {
                let Some(edge) = self.topo.edge(edge_id) else {
                    continue;
                };
                if edge.is_degenerate() {
                    continue;
                }
                let range = edge.curve.parameter_range();
                let (t0, t1) = if forward {
                    (range.start, range.end)
                } else {
                    (range.end, range.start)
                };
                edges.push((edge, t0, t1));
            }
            // Samples along each edge, ends included: (edge, t, raw angles).
            let mut samples: Vec<(usize, f64, Point2)> = Vec::new();
            let mut on_seam = vec![true; edges.len()];
            for (i, (edge, t0, t1)) in edges.iter().enumerate() {
                for k in 0..=SAMPLES {
                    let t = t0 + (t1 - t0) * k as f64 / SAMPLES as f64;
                    let q = angles(edge.curve.evaluate(t, 0)?.point)?;
                    if seam_distance(q.y) > SEAM_EPS {
                        on_seam[i] = false;
                    }
                    samples.push((i, t, q));
                }
            }
            // Edges on the seam meridian: θ = 2π running towards +φ, 0 otherwise.
            for (i, _) in edges.iter().enumerate().filter(|(i, _)| on_seam[*i]) {
                let mut phi = None::<f64>;
                let (mut first, mut last) = (0.0, 0.0);
                for (_, _, q) in samples.iter().filter(|s| s.0 == i) {
                    let lifted = match phi {
                        None => {
                            first = q.x;
                            q.x
                        }
                        Some(p) => unwrap_near(q.x, p, Some(TAU)),
                    };
                    phi = Some(lifted);
                    last = lifted;
                }
                let rise = (f(last) - f(first)) * orientation;
                if rise > 0.0 {
                    total += TAU * rise;
                }
            }
            if on_seam.iter().all(|&s| s) {
                continue;
            }

            // Trace the loop from the sample farthest from the seam with the major angle
            // lifted continuously; it crosses the seam where it passes a multiple of 2π.
            let n = samples.len();
            let start = (0..n)
                .max_by(|&a, &b| {
                    seam_distance(samples[a].2.y).total_cmp(&seam_distance(samples[b].2.y))
                })
                .unwrap_or(0);
            let mut cuts: Vec<Vec<f64>> = vec![Vec::new(); edges.len()];
            let mut band = 0.0_f64;
            let mut prev = samples[start].2.y.rem_euclid(TAU);
            for step in 1..=n {
                let j = (start + step) % n;
                let i_prev = (start + step - 1) % n;
                let theta = unwrap_near(samples[j].2.y, prev, Some(TAU));
                loop {
                    let (boundary, up) = if theta > TAU * (band + 1.0) + SEAM_EPS {
                        (TAU * (band + 1.0), true)
                    } else if theta < TAU * band - SEAM_EPS {
                        (TAU * band, false)
                    } else {
                        break;
                    };
                    // The crossing lies on the edge of the earlier sample (consecutive
                    // samples on different edges are the same vertex).
                    let (edge_ix, ta, _) = samples[i_prev];
                    let (_, tb, _) = samples[j];
                    let edge = edges[edge_ix].0;
                    let (mut lo, mut hi) = (ta, tb);
                    let mut lo_theta = prev;
                    for _ in 0..80 {
                        let mid = 0.5 * (lo + hi);
                        let q = angles(edge.curve.evaluate(mid, 0)?.point)?;
                        let m = unwrap_near(q.y, lo_theta, Some(TAU));
                        if (m > boundary) == up {
                            hi = mid;
                        } else {
                            lo = mid;
                            lo_theta = m;
                        }
                    }
                    let t_cross = 0.5 * (lo + hi);
                    let q = angles(edge.curve.evaluate(t_cross, 0)?.point)?;
                    let mut phi = q.x.rem_euclid(TAU);
                    if phi > PI {
                        phi -= TAU;
                    }
                    // Moving towards +θ the face is on the +φ side of a forward face.
                    crossings.push((phi, up == (orientation > 0.0)));
                    cuts[edge_ix].push(t_cross);
                    band += if up { 1.0 } else { -1.0 };
                }
                prev = theta;
            }

            // ∫ θ dF over the edges off the seam, θ in [0, 2π), split at the crossings.
            for (i, (edge, t0, t1)) in edges.iter().enumerate() {
                if on_seam[i] {
                    continue;
                }
                let mut stops = vec![*t0];
                let mut inner = cuts[i].clone();
                inner.sort_by(|a, b| {
                    if t1 >= t0 {
                        a.total_cmp(b)
                    } else {
                        b.total_cmp(a)
                    }
                });
                stops.extend(inner);
                stops.push(*t1);
                for w in stops.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    if a == b {
                        continue;
                    }
                    // The wrapped θ is continuous inside a piece: lift every node near
                    // the piece's middle.
                    let mid_q = angles(edge.curve.evaluate(0.5 * (a + b), 0)?.point)?;
                    let mid_theta = mid_q.y.rem_euclid(TAU);
                    total += orientation
                        * integrate(a, b, EDGE_PANELS, &mut |t| {
                            let c = edge.curve.evaluate(t, 1)?;
                            let q = surface.parameter_at_point(c.point)?;
                            let theta = unwrap_near(q.y + PI, mid_theta, Some(TAU));
                            let d = surface.evaluate(q, 1)?;
                            let (e, fm, g) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
                            let det = e * g - fm * fm;
                            if det <= f64::EPSILON * (e * g).max(f64::MIN_POSITIVE) {
                                return Ok(0.0);
                            }
                            let (pa, pb) = (d.du.dot(c.d1), d.dv.dot(c.d1));
                            // The minor angle is the first parameter: its rate from the E/F/G solve.
                            let dphi_dt = (g * pa - fm * pb) / det;
                            Ok(theta * df(q.x) * dphi_dt)
                        })?;
                }
            }
        }

        // The seam term.
        if crossings.is_empty() {
            // A point on the boundary is not inside: a seam meridian that is itself a
            // boundary edge has already counted through its θ rule.
            let seam_point = Point2::new(0.0, -PI);
            let on_edge = surface
                .evaluate(seam_point, 0)
                .is_ok_and(|d| self.on_boundary(d.point));
            if !on_edge && self.strictly_inside(seam_point) {
                total += TAU * (f(upper) - f(lower));
            }
            return Ok(total);
        }
        crossings.sort_by(|a, b| a.0.total_cmp(&b.0));
        let stretch = |lo: f64, hi: f64| TAU * (f(hi) - f(lo));
        let (first, last) = (crossings[0], crossings[crossings.len() - 1]);
        if !first.1 {
            total += stretch(lower, first.0);
        }
        for w in crossings.windows(2) {
            if w[0].1 {
                total += stretch(w[0].0, w[1].0);
            }
        }
        if last.1 {
            total += stretch(last.0, upper);
        }
        Ok(total)
    }

    /// The trimmed area of a face with loops.
    fn trimmed_area(&self, region: &FaceRegion<'_>) -> Result<f64, EvalError> {
        if let Surface::Sphere(s) = self.surface {
            let r = s.radius();
            let f = |lat: f64| r * r * lat.sin();
            let df = |lat: f64| r * r * lat.cos();
            return self.seam_area(region, &f, &df, -FRAC_PI_2, FRAC_PI_2);
        }
        if let Surface::Torus(t) = self.surface {
            let (big, r) = (t.major_radius(), t.minor_radius());
            // Tori this lopsided or large are areas of their spline form: the general path.
            if big / r <= 150.0 && big <= 1000.0 && r <= 1000.0 && big * r <= 1000.0 {
                let f = |phi: f64| r * (big * phi + r * phi.sin());
                let df = |phi: f64| r * (big + r * phi.cos());
                return self.seam_area(region, &f, &df, -PI, PI);
            }
        }
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        let wraps_u = region.loops.iter().any(|l| wraps(l.wrap_u, pu));
        let wraps_v = region.loops.iter().any(|l| wraps(l.wrap_v, pv));
        let slope = if wraps_u && wraps_v {
            // Loops winding both ways bound a band only when every wrapping loop winds
            // along the same direction of the period lattice; loops wrapping different
            // directions cross each other and bound no face.
            let winding = |l: &&ParamLoop| wraps(l.wrap_u, pu) || wraps(l.wrap_v, pv);
            let mut ratio: Option<f64> = None;
            for l in region.loops.iter().filter(winding) {
                if !(wraps(l.wrap_u, pu) && wraps(l.wrap_v, pv)) {
                    return Err(EvalError::NotSupported);
                }
                let r = l.wrap_v / l.wrap_u;
                match ratio {
                    None => ratio = Some(r),
                    Some(first) if (first - r).abs() <= 1e-6 * first.abs().max(1.0) => {}
                    Some(_) => return Err(EvalError::NotSupported),
                }
            }
            ratio.unwrap_or(0.0)
        } else {
            0.0
        };
        let form = if wraps_u {
            Form::AlongV {
                base: self.base(region, false),
                slope,
            }
        } else {
            Form::AlongU {
                base: self.base(region, true),
            }
        };
        let mut inside = self.boundary_integral(region, form)?;
        let integrated_direction_periodic = match form {
            Form::AlongU { .. } => pu.is_some(),
            Form::AlongV { .. } => pv.is_some(),
        };
        if integrated_direction_periodic && (wraps_u || wraps_v) {
            // Each wrapping loop's parameters are unwrapped on their own, so a loop may sit
            // a whole period away from the others along the integrated direction; every
            // such shift changes the integral by one whole surface area. The band the
            // loops bound is the representative in (0, whole].
            let whole = self.whole_area()?;
            let tol = 1e-9 * whole;
            if inside <= tol || inside > whole + tol {
                inside = inside.rem_euclid(whole);
                if inside <= tol {
                    inside += whole;
                }
            }
        }
        if Self::only_holes(region, pu, pv) {
            // Everything outside the holes: the whole surface less the holes.
            if !self.surface_is_closed() {
                return Err(EvalError::Unbounded);
            }
            return Ok(self.whole_area()? + inside);
        }
        Ok(inside)
    }

    /// The parameters along one co-edge at `n + 1` evenly spaced points, continuous with
    /// `prev` across the periods, with the curve parameter of each.
    fn coedge_samples(
        &self,
        edge_id: EdgeId,
        forward: bool,
        n: usize,
        prev: &mut Option<Point2>,
    ) -> Vec<(f64, Point2)> {
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        let mut out = Vec::new();
        let Some(edge) = self.topo.edge(edge_id) else {
            return out;
        };
        if edge.is_degenerate() {
            if let Some(v) = self.topo.vertex(edge.start)
                && let Ok(q) = self.surface.parameter_at_point(v.point)
            {
                out.push((0.0, q));
            }
            return out;
        }
        let range = edge.curve.parameter_range();
        for k in 0..=n {
            let f = k as f64 / n as f64;
            let f = if forward { f } else { 1.0 - f };
            let t = range.start + (range.end - range.start) * f;
            let Ok(d) = edge.curve.evaluate(t, 0) else {
                continue;
            };
            let Ok(mut q) = self.surface.parameter_at_point(d.point) else {
                continue;
            };
            if let Some(p) = *prev {
                q = Point2::new(unwrap_near(q.x, p.x, pu), unwrap_near(q.y, p.y, pv));
            }
            *prev = Some(q);
            out.push((t, q));
        }
        out
    }

    /// The parameter of `edge`'s point at curve parameter `t`, unwrapped near `near`.
    fn uv_at(&self, edge_id: EdgeId, t: f64, near: Point2) -> Option<Point2> {
        let edge = self.topo.edge(edge_id)?;
        let p = edge.curve.evaluate(t, 0).ok()?.point;
        let q = self.surface.parameter_at_point(p).ok()?;
        Some(Point2::new(
            unwrap_near(q.x, near.x, self.surface.period_u()),
            unwrap_near(q.y, near.y, self.surface.period_v()),
        ))
    }

    /// The extremes of the face's loops in the parameter plane, each sampled extreme
    /// refined by golden-section search along its co-edge.
    fn loop_box(&self) -> Option<(Point2, Point2)> {
        let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for coedges in self.loop_coedges() {
            let mut prev = None;
            for (edge_id, forward) in coedges {
                let samples = self.coedge_samples(edge_id, forward, BOX_SAMPLES, &mut prev);
                for (k, &(_, q)) in samples.iter().enumerate() {
                    lo = Point2::new(lo.x.min(q.x), lo.y.min(q.y));
                    hi = Point2::new(hi.x.max(q.x), hi.y.max(q.y));
                    let interior = k > 0 && k + 1 < samples.len();
                    if !interior {
                        continue;
                    }
                    let (a, b) = (samples[k - 1].0, samples[k + 1].0);
                    for axis in 0..2 {
                        for sign in [1.0, -1.0] {
                            let value = |p: Point2| sign * if axis == 0 { p.x } else { p.y };
                            let (prev_v, here, next_v) =
                                (value(samples[k - 1].1), value(q), value(samples[k + 1].1));
                            if here < prev_v || here < next_v {
                                continue;
                            }
                            if let Some(best) = self.refine_extreme(edge_id, a, b, q, &value) {
                                lo = Point2::new(lo.x.min(best.x), lo.y.min(best.y));
                                hi = Point2::new(hi.x.max(best.x), hi.y.max(best.y));
                            }
                        }
                    }
                }
            }
        }
        lo.x.is_finite().then_some((lo, hi))
    }

    /// Golden-section search on `(a, b)` for the curve parameter maximising `value`.
    fn refine_extreme(
        &self,
        edge_id: EdgeId,
        a: f64,
        b: f64,
        near: Point2,
        value: &dyn Fn(Point2) -> f64,
    ) -> Option<Point2> {
        let ratio = 0.5 * (5f64.sqrt() - 1.0);
        let (mut a, mut b) = (a, b);
        let mut c = b - ratio * (b - a);
        let mut d = a + ratio * (b - a);
        let mut fc = value(self.uv_at(edge_id, c, near)?);
        let mut fd = value(self.uv_at(edge_id, d, near)?);
        for _ in 0..80 {
            if fc > fd {
                b = d;
                d = c;
                fd = fc;
                c = b - ratio * (b - a);
                fc = value(self.uv_at(edge_id, c, near)?);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + ratio * (b - a);
                fd = value(self.uv_at(edge_id, d, near)?);
            }
        }
        self.uv_at(edge_id, 0.5 * (a + b), near)
    }

    /// Splits `[lo, hi]` into the pieces where `inside` holds, sampling and bisecting each
    /// change of state.
    fn trimmed_pieces(lo: f64, hi: f64, inside: &dyn Fn(f64) -> bool, out: &mut Vec<Interval>) {
        let n = TRIM_SAMPLES;
        let at = |k: usize| lo + (hi - lo) * k as f64 / n as f64;
        let edge_between = |mut a: f64, mut b: f64, a_in: bool| {
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                if inside(m) == a_in {
                    a = m;
                } else {
                    b = m;
                }
            }
            0.5 * (a + b)
        };
        let mut start: Option<f64> = inside(lo).then_some(lo);
        let mut prev_in = start.is_some();
        for k in 1..=n {
            let t = at(k);
            let now_in = inside(t);
            if now_in != prev_in {
                let cut = edge_between(at(k - 1), t, prev_in);
                if now_in {
                    start = Some(cut);
                } else if let Some(s) = start.take() {
                    out.push(Interval::new(s, cut));
                }
            }
            prev_in = now_in;
        }
        if let Some(s) = start {
            out.push(Interval::new(s, hi));
        }
    }
}

/// Every output slice must have the input's length (an empty input with empty outputs
/// included).
fn check_lengths(input: usize, outputs: &[usize]) -> Result<(), EvalError> {
    match outputs.iter().find(|&&len| len != input) {
        Some(&actual) => Err(EvalError::LengthMismatch {
            expected: input,
            actual,
        }),
        None => Ok(()),
    }
}

/// A face-evaluator batch: an empty input succeeds with empty outputs; otherwise every
/// element is computed before anything is written, so the first failure leaves the outputs
/// untouched and fails the whole call.
fn all_or_nothing<I: Copy, T: Copy, const N: usize>(
    inputs: &[I],
    outs: &mut [&mut [T]; N],
    mut compute: impl FnMut(I) -> Result<[T; N], EvalError>,
) -> Result<(), EvalError> {
    let lengths: Vec<usize> = outs.iter().map(|o| o.len()).collect();
    check_lengths(inputs.len(), &lengths)?;
    let values = inputs
        .iter()
        .map(|&i| compute(i))
        .collect::<Result<Vec<[T; N]>, EvalError>>()?;
    for (i, row) in values.into_iter().enumerate() {
        for (out, value) in outs.iter_mut().zip(row) {
            out[i] = value;
        }
    }
    Ok(())
}

/// The singular value nearest `on` on its high (`toward_high`) or low side.
fn nearest_singular(values: &[f64], on: f64, toward_high: bool) -> Option<f64> {
    values
        .iter()
        .copied()
        .filter(|&s| if toward_high { s >= on } else { s <= on })
        .min_by(|a, b| (a - on).abs().total_cmp(&(b - on).abs()))
}

impl SurfaceEvaluator for FaceEvaluator<'_> {
    fn u_range(&self) -> Interval {
        self.surface.u_range()
    }

    fn v_range(&self) -> Interval {
        self.surface.v_range()
    }

    /// The untrimmed surface at any finite parameters; non-finite ones fail.
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        if !uv.x.is_finite() || !uv.y.is_finite() {
            return Err(EvalError::NonFinite);
        }
        let mut d = self.surface.evaluate(uv, order)?;
        if let Some(m) = &self.transform {
            transform_derivatives(&mut d, m);
        }
        Ok(d)
    }

    /// The single-point lookup moves `point` by the occurrence transform itself (not its
    /// inverse) before projecting it onto the native surface, as the product does; the
    /// batch [`parameters_at_points`](Self::parameters_at_points) and the normal lookups
    /// move it back by the inverse. With no occurrence the two agree.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        let moved = match &self.transform {
            None => point,
            Some(m) => m.transform_point(point),
        };
        self.surface.parameter_at_point(moved)
    }

    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        self.normal_at_parameter(self.native_parameter(point)?)
    }

    fn period_u(&self) -> Option<f64> {
        self.surface.period_u()
    }

    fn period_v(&self) -> Option<f64> {
        self.surface.period_v()
    }

    fn is_closed_in_u(&self) -> bool {
        self.surface.is_closed_in_u()
    }

    fn is_closed_in_v(&self) -> bool {
        self.surface.is_closed_in_v()
    }

    fn singularities_u(&self) -> Singularities {
        self.surface.singularities_u()
    }

    fn singularities_v(&self) -> Singularities {
        self.surface.singularities_v()
    }

    /// The face's own parameter box. A direction a loop wraps around reports the
    /// principal period; a direction the face reaches a pinched end in includes that
    /// end; a face without loops, or one whose loops are all holes on a closed surface,
    /// reports the surface's range (a box of zeros for an unbounded plane).
    fn parametric_range(&self) -> BoundingBox2 {
        let whole = parametric_range_box(self.surface.u_range(), self.surface.v_range());
        let Some(region) = &self.region else {
            return whole;
        };
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        if Self::only_holes(region, pu, pv) {
            return whole;
        }
        let Some((mut lo, mut hi)) = self.loop_box() else {
            return whole;
        };
        let wraps_u = region.loops.iter().any(|l| wraps(l.wrap_u, pu));
        let wraps_v = region.loops.iter().any(|l| wraps(l.wrap_v, pv));
        let (ur, vr) = (self.surface.u_range(), self.surface.v_range());
        if wraps_u {
            (lo.x, hi.x) = (ur.start, ur.end);
            // The pinched ends of v the material reaches.
            let base = self.base(region, false);
            if self.surface.singularities_v().as_slice().contains(&base) {
                lo.y = lo.y.min(base);
                hi.y = hi.y.max(base);
            }
        } else if let Some(p) = pu {
            let shift = ((ur.start - lo.x) / p).ceil() * p;
            lo.x += shift;
            hi.x += shift;
        }
        if wraps_v {
            (lo.y, hi.y) = (vr.start, vr.end);
            let base = self.base(region, true);
            if self.surface.singularities_u().as_slice().contains(&base) {
                lo.x = lo.x.min(base);
                hi.x = hi.x.max(base);
            }
        } else if let Some(p) = pv {
            let shift = ((vr.start - lo.y) / p).ceil() * p;
            lo.y += shift;
            hi.y += shift;
        }
        BoundingBox2 { min: lo, max: hi }
    }

    /// Inside the trimmed face: the model point of `uv` lies within the kernel point
    /// tolerance of an edge of the face (seams left out, vertices included), or inside
    /// the face's loops. No parameter-range check is made: any parameters naming a point
    /// of the face are on it. Non-finite parameters are not.
    fn is_parameter_on_face(&self, uv: Point2) -> bool {
        if !uv.x.is_finite() || !uv.y.is_finite() {
            return false;
        }
        let Ok(d) = self.surface.evaluate(self.canonical(uv), 0) else {
            return false;
        };
        if self.on_boundary(d.point) {
            return true;
        }
        match &self.region {
            None => true,
            Some(region) => region.contains(d.point),
        }
    }

    /// The pieces of the iso curve inside the face, in parameter order.
    fn iso_curve_spans(
        &self,
        fixed: f64,
        direction: IsoDirection,
        out: &mut Vec<Interval>,
    ) -> Result<(), EvalError> {
        out.clear();
        if !fixed.is_finite() {
            return Err(EvalError::NonFinite);
        }
        let full = match direction {
            IsoDirection::U => self.surface.u_range(),
            IsoDirection::V => self.surface.v_range(),
        };
        let bounds = self.parametric_range();
        let (lo, hi) = match direction {
            IsoDirection::U if full.is_bounded() => (full.start, full.end),
            IsoDirection::U => (bounds.min.x, bounds.max.x),
            IsoDirection::V if full.is_bounded() => (full.start, full.end),
            IsoDirection::V => (bounds.min.y, bounds.max.y),
        };
        out.clear();
        if !(lo.is_finite() && hi.is_finite()) || lo >= hi {
            return Ok(());
        }
        let inside = |t: f64| match direction {
            IsoDirection::U => self.strictly_inside(Point2::new(t, fixed)),
            IsoDirection::V => self.strictly_inside(Point2::new(fixed, t)),
        };
        Self::trimmed_pieces(lo, hi, &inside, out);
        Ok(())
    }

    /// The pieces of the mapped parameter curve inside the face, in parameter order.
    fn model_curve_spans(
        &self,
        curve: &dyn CurveEvaluator2,
        out: &mut Vec<Interval>,
    ) -> Result<(), EvalError> {
        out.clear();
        let range = curve.parameter_range();
        if !range.is_bounded() {
            out.push(range);
            return Ok(());
        }
        let inside = |t: f64| {
            curve
                .evaluate(t, 0)
                .is_ok_and(|d| self.strictly_inside(d.point))
        };
        Self::trimmed_pieces(range.start, range.end, &inside, out);
        Ok(())
    }

    /// The face's area in cm²: holes subtracted, a face without loops the whole surface,
    /// positive whichever way the face runs, a double-sided face counted once. The area is
    /// the native face's (an occurrence transform does not apply). A computed area just
    /// below zero (above −1e-12 cm²) is zero. A torus face gets the torus boundary
    /// integral whatever its loops are, so loops that bound no valid face (crossing each
    /// other, or running the wrong way) give that sum as it is, possibly above the whole
    /// torus, or negative and so a failure.
    ///
    /// # Errors
    /// An unbounded face (an infinite surface with no boundary, or only holes in an open
    /// surface), loops that wrap different directions of a doubly periodic surface other
    /// than a torus, an evaluation failure along the boundary, or a computed area at or
    /// below −1e-12 cm². Each is an internal failure (code 2) at the API.
    fn area(&self) -> Result<f64, EvalError> {
        let raw = match self.surface {
            Surface::Plane(p) => face_area::plane_area(self.topo, self.slot, p, self.reversed)?,
            Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::EllipticalCylinder(_)
            | Surface::EllipticalCone(_) => {
                face_area::cone_area(self.topo, self.slot, self.surface, self.reversed)?
            }
            Surface::Nurbs(_) => {
                face_area::spline_area(self.topo, self.slot, self.surface, self.reversed)?
            }
            _ => match &self.region {
                None => self.whole_area()?,
                Some(region) => self.trimmed_area(region)?,
            },
        };
        if raw <= NEGATIVE_AREA_FLOOR {
            return Err(EvalError::NoSolution);
        }
        Ok(raw.max(0.0))
    }

    fn points_at(&self, uvs: &[Point2], out: &mut [Point3]) -> Result<(), EvalError> {
        all_or_nothing(uvs, &mut [out], |uv| Ok([self.evaluate(uv, 0)?.point]))
    }

    fn first_derivatives(
        &self,
        uvs: &[Point2],
        du: &mut [Vector3],
        dv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        all_or_nothing(uvs, &mut [du, dv], |uv| {
            let d = self.evaluate(uv, 1)?;
            Ok([d.du, d.dv])
        })
    }

    fn second_derivatives(
        &self,
        uvs: &[Point2],
        duu: &mut [Vector3],
        duv: &mut [Vector3],
        dvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        all_or_nothing(uvs, &mut [duu, duv, dvv], |uv| {
            let d = self.evaluate(uv, 2)?;
            Ok([d.duu, d.duv, d.dvv])
        })
    }

    fn third_derivatives(
        &self,
        uvs: &[Point2],
        duuu: &mut [Vector3],
        dvvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        all_or_nothing(uvs, &mut [duuu, dvvv], |uv| {
            let d = self.evaluate(uv, 3)?;
            Ok([d.duuu, d.dvvv])
        })
    }

    fn normals_at_parameters(&self, uvs: &[Point2], out: &mut [Vector3]) -> Result<(), EvalError> {
        all_or_nothing(uvs, &mut [out], |uv| Ok([self.normal_at_parameter(uv)?]))
    }

    fn normals_at_points(&self, points: &[Point3], out: &mut [Vector3]) -> Result<(), EvalError> {
        all_or_nothing(points, &mut [out], |p| Ok([self.normal_at_point(p)?]))
    }

    fn parameters_at_points(&self, points: &[Point3], out: &mut [Point2]) -> Result<(), EvalError> {
        all_or_nothing(points, &mut [out], |p| Ok([self.native_parameter(p)?]))
    }

    fn curvatures(
        &self,
        uvs: &[Point2],
        max_tangents: &mut [Vector3],
        max_curvatures: &mut [f64],
        min_curvatures: &mut [f64],
    ) -> Result<(), EvalError> {
        check_lengths(uvs.len(), &[max_curvatures.len(), min_curvatures.len()])?;
        let mut values = Vec::with_capacity(uvs.len());
        all_or_nothing(uvs, &mut [max_tangents], |uv| {
            let c = self.curvature(uv)?;
            values.push((c.max_curvature, c.min_curvature));
            Ok([c.max_tangent])
        })?;
        for (i, (max, min)) in values.into_iter().enumerate() {
            max_curvatures[i] = max;
            min_curvatures[i] = min;
        }
        Ok(())
    }

    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let mut n = self.surface.normal_at_parameter(uv)?;
        if self.reversed {
            n = -n;
        }
        if let Some(m) = &self.transform {
            n = m.transform_vector(n).normalized();
        }
        Ok(n)
    }

    /// Principal curvatures of the surface at `uv`, not flipped on a reversed face.
    fn curvature(&self, uv: Point2) -> Result<PrincipalCurvatures, EvalError> {
        let d = self.evaluate(uv, 2)?;
        let mut n = self.surface.normal_at_parameter(uv)?;
        if let Some(m) = &self.transform {
            n = m.transform_vector(n).normalized();
        }
        Ok(principal_curvatures(&d, n))
    }
}

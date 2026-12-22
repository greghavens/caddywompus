//! The coordinate transforms and the projection, inclusion and intersection helpers.
//!
//! `project`, `project2`, `include` and `intersectWithSketchPlane` share one pipeline: every
//! input becomes geometry, and the results are created in two passes, so the returned ids
//! are always every standalone point first (in input order), then every curve (in input
//! order). A text yields no geometry and is skipped. The points a projected curve needs (its
//! defining points) are not returned: an existing point with the same flags at the same
//! location is reused, otherwise a new one is made, so two projected lines meeting at a corner
//! share one point.
//!
//! `projectCutEdges`, `projectToSurface` and the B-Rep and construction-geometry inputs
//! belong with the crate that owns B-Rep and construction geometry.

use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D};
use cw_math::{Point3, Vector3};

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, conic_nurbs};
use crate::solve::features;
use crate::spline_fit::fitted_curve;
use crate::trim::Shape;

/// The distance below which a projected curve collapses to a point, points coincide and a
/// point lies on the sketch plane (cm).
const PROJECT_TOL: f64 = 1e-6;

/// Segments sampled per curve to measure it, to look for self-crossings and to find plane
/// crossings.
const SAMPLES: usize = 256;

/// One entity a projection batch will create.
enum PlannedShape {
    Point(Point3),
    Curve(CurveKind, CurveGeometry),
}

/// How a batch's geometry reaches the plan: `project2` flattens onto the sketch plane,
/// `include` copies in place.
#[derive(Clone, Copy, PartialEq)]
enum ProjectionMode {
    Flatten,
    InPlace,
}

fn flat(p: Point3) -> Point3 {
    Point3::new(p.x, p.y, 0.0)
}

fn flat_vec(v: Vector3) -> Vector3 {
    Vector3::new(v.x, v.y, 0.0)
}

fn projection_failed() -> SketchError {
    SketchError::InvalidGeometry("project_self_intersecting")
}

/// The flattening of the planar conic `c + cos θ·p + sin θ·q`, over `range` (start and end
/// angle) or whole. A circle stays a circle when `circle` and its projection is round; a
/// conic seen edge-on becomes the line its points cover. Results run counter-clockwise
/// about the sketch normal.
fn flatten_conic(
    center: Point3,
    p: Vector3,
    q: Vector3,
    range: Option<(f64, f64)>,
    circle: bool,
) -> Result<PlannedShape, SketchError> {
    let (c, p, q) = (flat(center), flat_vec(p), flat_vec(q));
    let at = |t: f64| c + p * t.cos() + q * t.sin();
    let counter_clockwise = p.x * q.y - p.y * q.x > 0.0;
    // The principal axes of the conjugate semi-diameters p and q.
    let t0 = 0.5 * (2.0 * p.dot(q)).atan2(p.dot(p) - q.dot(q));
    let mut major = p * t0.cos() + q * t0.sin();
    let mut minor = q * t0.cos() - p * t0.sin();
    if minor.length() > major.length() {
        std::mem::swap(&mut major, &mut minor);
    }
    let (a, b) = (major.length(), minor.length());
    if a < PROJECT_TOL {
        return Ok(PlannedShape::Point(at(range.map_or(0.0, |r| r.0))));
    }
    let m = major * (1.0 / a);
    if b < PROJECT_TOL {
        // Edge-on: the points cover a stretch of the major axis.
        let s = |t: f64| (at(t) - c).dot(m);
        let (lo, hi) = match range {
            None => (-a, a),
            Some((t0, t1)) => {
                let phi = (q.dot(m)).atan2(p.dot(m));
                let mut values = vec![s(t0), s(t1)];
                for k in -2..=2 {
                    for base in [phi, phi + std::f64::consts::PI] {
                        let t = base + f64::from(k) * std::f64::consts::TAU;
                        if t > t0 && t < t1 {
                            values.push(s(t));
                        }
                    }
                }
                let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                if s(t0) > s(t1) { (hi, lo) } else { (lo, hi) }
            }
        };
        if (hi - lo).abs() < PROJECT_TOL {
            return Ok(PlannedShape::Point(c + m * lo));
        }
        return Ok(PlannedShape::Curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(c + m * lo, c + m * hi)),
        ));
    }
    let bad = |_| projection_failed();
    if circle && (a - b).abs() <= 1e-12 * a.max(1.0) {
        return Ok(match range {
            None => PlannedShape::Curve(
                CurveKind::Circle,
                CurveGeometry::Circle(Circle3D::create_by_center(c, Vector3::Z, a).map_err(bad)?),
            ),
            Some((t0, t1)) => {
                let angle = |t: f64| {
                    let d = at(t) - c;
                    d.y.atan2(d.x)
                };
                let (s, e) = if counter_clockwise {
                    (angle(t0), angle(t1))
                } else {
                    (angle(t1), angle(t0))
                };
                PlannedShape::Curve(
                    CurveKind::Arc,
                    CurveGeometry::Arc(
                        Arc3D::create_by_center(c, Vector3::Z, Vector3::X, a, s, e).map_err(bad)?,
                    ),
                )
            }
        });
    }
    let n = Vector3::Z.cross(m);
    let eccentric = |t: f64| {
        let d = at(t) - c;
        (d.dot(n) / b).atan2(d.dot(m) / a)
    };
    Ok(match range {
        None => PlannedShape::Curve(
            CurveKind::Ellipse,
            CurveGeometry::Ellipse(Ellipse3D::create(c, Vector3::Z, m, a, b).map_err(bad)?),
        ),
        Some((t0, t1)) => {
            let (s, e) = if counter_clockwise {
                (eccentric(t0), eccentric(t1))
            } else {
                (eccentric(t1), eccentric(t0))
            };
            PlannedShape::Curve(
                CurveKind::EllipticalArc,
                CurveGeometry::EllipticalArc(
                    EllipticalArc3D::create(c, Vector3::Z, m, a, b, s, e).map_err(bad)?,
                ),
            )
        }
    })
}

/// The orthogonal projection of `curve` onto the sketch plane: points and control points
/// dropped onto it, circles and ellipses re-derived (a tilted circle becomes an ellipse, an
/// edge-on one a line), a curve shorter than the tolerance a point at its projected start.
/// A projected spline or conic that crosses itself fails with code 3.
fn flatten_curve(curve: &SketchCurve) -> Result<PlannedShape, SketchError> {
    let shape = match &curve.curve {
        CurveGeometry::Line(l) => {
            let (s, e) = (flat(l.start()), flat(l.end()));
            if s.distance_to(e) < PROJECT_TOL {
                return Ok(PlannedShape::Point(s));
            }
            PlannedShape::Curve(CurveKind::Line, CurveGeometry::Line(SketchLine::new(s, e)))
        }
        CurveGeometry::Circle(c) => {
            let u = c.reference_vector();
            let v = c.normal().cross(u);
            flatten_conic(c.center(), u * c.radius(), v * c.radius(), None, true)?
        }
        CurveGeometry::Arc(a) => {
            let u = a.reference_vector();
            let v = a.normal().cross(u);
            let range = (a.start_angle(), a.start_angle() + a.sweep());
            flatten_conic(
                a.center(),
                u * a.radius(),
                v * a.radius(),
                Some(range),
                true,
            )?
        }
        CurveGeometry::Ellipse(e) => {
            let m = e.major_axis();
            let n = e.normal().cross(m);
            flatten_conic(
                e.center(),
                m * e.major_radius(),
                n * e.minor_radius(),
                None,
                false,
            )?
        }
        CurveGeometry::EllipticalArc(e) => {
            let m = e.major_axis();
            let n = e.normal().cross(m);
            let range = (e.start_angle(), e.start_angle() + e.sweep());
            flatten_conic(
                e.center(),
                m * e.major_radius(),
                n * e.minor_radius(),
                Some(range),
                false,
            )?
        }
        CurveGeometry::Conic {
            rho,
            control_points,
            ..
        } => {
            let pts: Vec<Point3> = control_points.iter().copied().map(flat).collect();
            let nurbs =
                conic_nurbs(pts[0], pts[1], pts[2], *rho).map_err(|_| projection_failed())?;
            PlannedShape::Curve(
                CurveKind::Conic,
                CurveGeometry::Conic {
                    nurbs,
                    rho: *rho,
                    control_points: pts,
                },
            )
        }
        CurveGeometry::ControlPointSpline {
            degree,
            control_points,
            knots,
        } => PlannedShape::Curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: *degree,
                control_points: control_points.iter().copied().map(flat).collect(),
                knots: knots.clone(),
            },
        ),
        CurveGeometry::FittedSpline { degree, fit_points } => {
            if fit_points.iter().all(|p| p.z == 0.0) {
                PlannedShape::Curve(
                    CurveKind::FittedSpline,
                    CurveGeometry::FittedSpline {
                        degree: *degree,
                        fit_points: fit_points.clone(),
                    },
                )
            } else {
                // The projection of the interpolant: its control points dropped onto the
                // plane (re-interpolating flattened fit points would change the curve).
                let n = fitted_curve(fit_points).ok_or_else(projection_failed)?;
                PlannedShape::Curve(
                    CurveKind::ControlPointSpline,
                    CurveGeometry::ControlPointSpline {
                        degree: u32::try_from(n.degree()).map_err(|_| projection_failed())?,
                        control_points: n.control_points().iter().copied().map(flat).collect(),
                        knots: n.knots().to_vec(),
                    },
                )
            }
        }
        CurveGeometry::FixedSpline {
            degree,
            control_points,
            knots,
            weights,
            fit_points,
        } => PlannedShape::Curve(
            CurveKind::FixedSpline,
            CurveGeometry::FixedSpline {
                degree: *degree,
                control_points: control_points.iter().copied().map(flat).collect(),
                knots: knots.clone(),
                weights: weights.clone(),
                fit_points: fit_points.iter().copied().map(flat).collect(),
            },
        ),
    };
    let PlannedShape::Curve(kind, geometry) = shape else {
        return Ok(shape);
    };
    let Some(form) = Shape::of(&geometry) else {
        return Err(projection_failed());
    };
    let (lo, hi) = form.domain();
    let samples: Vec<Point3> = (0..=SAMPLES)
        .map(|i| form.point(lo + (hi - lo) * (i as f64 / SAMPLES as f64)))
        .collect();
    let length: f64 = samples.windows(2).map(|w| w[0].distance_to(w[1])).sum();
    if length < PROJECT_TOL {
        return Ok(PlannedShape::Point(samples[0]));
    }
    let spline_like = matches!(
        kind,
        CurveKind::Conic
            | CurveKind::ControlPointSpline
            | CurveKind::FittedSpline
            | CurveKind::FixedSpline
    );
    if spline_like && crosses_itself(&samples, form.closed()) {
        return Err(projection_failed());
    }
    Ok(PlannedShape::Curve(kind, geometry))
}

/// True when two non-adjacent segments of the polyline through `points` cross in the
/// sketch plane (the first and last segments are adjacent on a closed curve).
fn crosses_itself(points: &[Point3], closed: bool) -> bool {
    let n = points.len().saturating_sub(1);
    for i in 0..n {
        for j in i + 2..n {
            if closed && i == 0 && j == n - 1 {
                continue;
            }
            let (p0, p1, q0, q1) = (points[i], points[i + 1], points[j], points[j + 1]);
            let (rx, ry) = (p1.x - p0.x, p1.y - p0.y);
            let (sx, sy) = (q1.x - q0.x, q1.y - q0.y);
            let den = rx * sy - ry * sx;
            if den == 0.0 {
                continue;
            }
            let (qx, qy) = (q0.x - p0.x, q0.y - p0.y);
            let a = (qx * sy - qy * sx) / den;
            let b = (qx * ry - qy * rx) / den;
            if a > 0.0 && a < 1.0 && b > 0.0 && b < 1.0 {
                return true;
            }
        }
    }
    false
}

/// The points where `curve` meets the sketch plane. A curve lying in the plane meets it
/// along its whole length: an open curve contributes its two ends, a closed one its start.
fn plane_crossings(curve: &SketchCurve) -> Vec<Point3> {
    if let CurveGeometry::Line(l) = &curve.curve {
        let (s, e) = (l.start(), l.end());
        let dz = e.z - s.z;
        if dz.abs() <= PROJECT_TOL * 1e-3 {
            return if s.z.abs() <= PROJECT_TOL {
                vec![flat(s), flat(e)]
            } else {
                Vec::new()
            };
        }
        let t = -s.z / dz;
        if !(-PROJECT_TOL..=1.0 + PROJECT_TOL).contains(&t) {
            return Vec::new();
        }
        return vec![flat(s + (e - s) * t)];
    }
    let Some(form) = Shape::of(&curve.curve) else {
        return Vec::new();
    };
    let (lo, hi) = form.domain();
    let closed = form.closed();
    let samples: Vec<(f64, Point3)> = (0..=SAMPLES)
        .map(|i| {
            let t = lo + (hi - lo) * (i as f64 / SAMPLES as f64);
            (t, form.point(t))
        })
        .collect();
    if samples.iter().all(|(_, p)| p.z.abs() <= PROJECT_TOL) {
        let start = flat(samples[0].1);
        return if closed {
            vec![start]
        } else {
            vec![start, flat(samples[SAMPLES].1)]
        };
    }
    let z = |t: f64| form.point(t).z;
    let mut out: Vec<Point3> = Vec::new();
    let push = |p: Point3, out: &mut Vec<Point3>| {
        let p = flat(p);
        if !out.iter().any(|q| q.distance_to(p) <= PROJECT_TOL) {
            out.push(p);
        }
    };
    for w in samples.windows(2) {
        let ((t0, p0), (t1, p1)) = (w[0], w[1]);
        if p0.z == 0.0 {
            push(p0, &mut out);
        }
        if (p0.z < 0.0) != (p1.z < 0.0) && p1.z != 0.0 && p0.z != 0.0 {
            let (mut a, mut b) = (t0, t1);
            for _ in 0..200 {
                let m = 0.5 * (a + b);
                if (z(a) < 0.0) == (z(m) < 0.0) {
                    a = m;
                } else {
                    b = m;
                }
            }
            push(form.point(0.5 * (a + b)), &mut out);
        }
    }
    if samples[SAMPLES].1.z == 0.0 {
        push(samples[SAMPLES].1, &mut out);
    }
    // A curve that only touches the plane: a sampled minimum of |z| refined by golden
    // section, kept when it reaches the plane.
    for i in 1..SAMPLES {
        let (zp, zc, zn) = (
            samples[i - 1].1.z.abs(),
            samples[i].1.z.abs(),
            samples[i + 1].1.z.abs(),
        );
        if zc <= zp && zc <= zn && zc > 0.0 {
            let (mut a, mut b) = (samples[i - 1].0, samples[i + 1].0);
            for _ in 0..200 {
                let m1 = b - (b - a) * 0.618_033_988_749_895;
                let m2 = a + (b - a) * 0.618_033_988_749_895;
                if z(m1).abs() < z(m2).abs() {
                    b = m2;
                } else {
                    a = m1;
                }
            }
            let t = 0.5 * (a + b);
            if z(t).abs() <= PROJECT_TOL * 1e-3 {
                push(form.point(t), &mut out);
            }
        }
    }
    out
}

impl Sketch {
    // ------------------------------------------------------------------
    // Coordinate helpers
    // ------------------------------------------------------------------

    /// `sketchToModelSpace(Point3D sketchCoordinate)`: a sketch-space point in model space.
    /// The crate's placement maps sketch space to model space (the same mapping as
    /// [`Sketch::world_point`]): a sketch placed 10 cm along model +X maps sketch (1, 0, 0)
    /// to model (11, 0, 0).
    #[must_use]
    pub fn sketch_to_model_space(&self, p: Point3) -> Point3 {
        self.placement().transform_point(p)
    }

    /// `modelToSketchSpace(Point3D modelCoordinate)`: a model-space point in sketch space,
    /// through the placement's inverse. Matrix inversion never fails, so neither does this;
    /// a singular placement yields non-finite coordinates.
    #[must_use]
    pub fn model_to_sketch_space(&self, p: Point3) -> Point3 {
        self.placement().inverse().transform_point(p)
    }

    // ------------------------------------------------------------------
    // Projection, inclusion, intersection
    // ------------------------------------------------------------------

    /// `project(entity)` (retired in favour of `project2`): projects onto the sketch X-Y
    /// plane with linked results. An empty input stands for the null entity and fails with
    /// code 3; an input that yields nothing (a text) gives an empty result.
    pub fn project(&mut self, entities: &[EntityId]) -> Result<Vec<EntityId>, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidParameter("entity"));
        }
        let plan = self.plan_projection(entities, ProjectionMode::Flatten)?;
        Ok(self.commit_projection(plan, true))
    }

    /// `project2(entities, isLinked)`: projects the inputs orthogonally onto the sketch X-Y
    /// plane. Points drop onto the plane; lines project their ends; a tilted circle or arc
    /// becomes an ellipse or elliptical arc, one seen edge-on a line; ellipses stay
    /// ellipses; splines and conics drop their control points onto the plane; results run
    /// counter-clockwise about the sketch normal; a curve shorter than 1e-6 cm after
    /// projection becomes a point at its projected start. Linked results carry `isReference`
    /// and `isLinked`; unlinked ones carry neither.
    ///
    /// Failures: an empty input array or an entry this sketch does not hold → code 3; a
    /// projected spline or conic that crosses itself → code 3; inputs that yield nothing at
    /// all (only texts) → code 2. Every entry is planned before anything is created.
    pub fn project2(
        &mut self,
        entities: &[EntityId],
        is_linked: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidParameter("entities"));
        }
        let plan = self.plan_projection(entities, ProjectionMode::Flatten)?;
        if plan.is_empty() {
            return Err(SketchError::InternalValidation("project_nothing"));
        }
        Ok(self.commit_projection(plan, is_linked))
    }

    /// `include(entity)`: copies the inputs into the sketch in place, in 3D, without
    /// projecting, with linked results. An empty input stands for the null entity and fails
    /// with code 3; an input that yields nothing (a text) gives an empty result.
    pub fn include(&mut self, entities: &[EntityId]) -> Result<Vec<EntityId>, SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidParameter("entity"));
        }
        let plan = self.plan_projection(entities, ProjectionMode::InPlace)?;
        Ok(self.commit_projection(plan, true))
    }

    /// `intersectWithSketchPlane(entities)`: a new linked point at every place an input meets
    /// the sketch plane. Every curve kind takes part: a curve crossing or touching the plane
    /// gives each crossing (duplicates within 1e-6 cm removed), a curve lying in the plane
    /// its two ends (a closed one its start), a curve off the plane and parallel to it
    /// nothing. A point gives a point when it lies on the plane. Texts are skipped. An empty
    /// result is valid; an entry this sketch does not hold fails with code 3.
    pub fn intersect_with_sketch_plane(
        &mut self,
        entities: &[EntityId],
    ) -> Result<Vec<EntityId>, SketchError> {
        let mut crossings: Vec<Point3> = Vec::new();
        for &id in entities {
            match self.entity_by_id(id) {
                None => return Err(SketchError::NotOnSketch("entities")),
                Some(SketchEntity::Point(p)) => {
                    if p.geometry().z.abs() <= PROJECT_TOL {
                        crossings.push(flat(p.geometry()));
                    }
                }
                Some(SketchEntity::Curve(c)) => crossings.extend(plane_crossings(c)),
                Some(SketchEntity::Text(_)) => {}
            }
        }
        let plan = crossings.into_iter().map(PlannedShape::Point).collect();
        Ok(self.commit_projection(plan, true))
    }

    /// Resolves a projection batch into its plan, in input order, before anything is
    /// created: the first bad entry fails the whole batch.
    fn plan_projection(
        &self,
        entities: &[EntityId],
        mode: ProjectionMode,
    ) -> Result<Vec<PlannedShape>, SketchError> {
        let mut plan = Vec::with_capacity(entities.len());
        for &id in entities {
            match self.entity_by_id(id) {
                None => return Err(SketchError::NotOnSketch("entities")),
                Some(SketchEntity::Point(p)) => plan.push(PlannedShape::Point(match mode {
                    ProjectionMode::Flatten => flat(p.geometry()),
                    ProjectionMode::InPlace => p.geometry(),
                })),
                Some(SketchEntity::Curve(c)) => plan.push(match mode {
                    ProjectionMode::InPlace => PlannedShape::Curve(c.kind, c.curve.clone()),
                    ProjectionMode::Flatten => flatten_curve(c)?,
                }),
                Some(SketchEntity::Text(_)) => {}
            }
        }
        Ok(plan)
    }

    /// A point with the result flags `linked` at `p`: an existing one there, or a new one.
    fn projected_point_at(&mut self, p: Point3, linked: bool) -> EntityId {
        let existing = self.iter().find_map(|e| match e {
            SketchEntity::Point(q)
                if q.is_projected == linked
                    && q.is_reference == linked
                    && q.point.distance_to(p) <= PROJECT_TOL =>
            {
                Some(q.id)
            }
            _ => None,
        });
        existing.unwrap_or_else(|| self.new_projected_point(p, linked))
    }

    fn new_projected_point(&mut self, p: Point3, linked: bool) -> EntityId {
        let id = self.alloc();
        self.entities
            .push(SketchEntity::Point(crate::entity::SketchPoint {
                id,
                name: None,
                point: p,
                is_fixed: false,
                is_reference: linked,
                is_visible: true,
                is_projected: linked,
            }));
        id
    }

    /// Creates the planned entities with the link choice's flags: the standalone points
    /// first, then the curves, each curve with its defining points found or made.
    fn commit_projection(&mut self, plan: Vec<PlannedShape>, linked: bool) -> Vec<EntityId> {
        let mut ids = Vec::with_capacity(plan.len());
        let mut curves = Vec::new();
        for planned in plan {
            match planned {
                PlannedShape::Point(p) => ids.push(self.new_projected_point(p, linked)),
                PlannedShape::Curve(kind, geometry) => curves.push((kind, geometry)),
            }
        }
        for (kind, geometry) in curves {
            let refs = features(&geometry)
                .into_iter()
                .map(|f| self.projected_point_at(f, linked))
                .collect();
            let id = self.alloc();
            let mut curve = SketchCurve::fresh(id, kind, geometry, refs);
            curve.is_reference = linked;
            curve.is_projected = linked;
            self.entities.push(SketchEntity::Curve(curve));
            ids.push(id);
        }
        ids
    }
}

/// Test-only hook: stores a prepared curve directly (the projection tests need curves out
/// of the sketch plane, which the validated creators reject).
impl Sketch {
    #[cfg(test)]
    pub(crate) fn push_curve_for_test(&mut self, curve: SketchCurve) -> EntityId {
        let id = self.alloc();
        let mut stored = curve;
        stored.id = id;
        self.entities.push(SketchEntity::Curve(stored));
        id
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchPoint;
    use crate::error::SketchErrorCode;
    use crate::sketch::PointArg;
    use cw_math::Matrix4;

    fn sketch_at(placement: Matrix4) -> Sketch {
        Sketch::new("s", placement)
    }

    fn add_line(s: &mut Sketch, start: Point3, end: Point3) -> EntityId {
        s.add_line_by_two_points(Some(PointArg::Raw(start)), Some(PointArg::Raw(end)))
            .expect("valid line")
    }

    fn add_point(s: &mut Sketch, p: Point3) -> EntityId {
        s.add_raw_point(p)
    }

    fn curve_of(s: &Sketch, id: EntityId) -> &SketchCurve {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c,
            _ => panic!("not a curve"),
        }
    }

    fn point_of(s: &Sketch, id: EntityId) -> &SketchPoint {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p,
            _ => panic!("not a point"),
        }
    }

    // Coordinate helpers -------------------------------------------------------

    #[test]
    fn sketch_to_model_space_applies_a_translated_placement() {
        // A sketch placed 10 cm along model +X: sketch (1,0,0) is model (11,0,0).
        let s = sketch_at(Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)));
        let model = s.sketch_to_model_space(Point3::new(1.0, 0.0, 0.0));
        assert!(
            model.distance_to(Point3::new(11.0, 0.0, 0.0)) < 1e-12,
            "{model:?}"
        );
        let back = s.model_to_sketch_space(model);
        assert!(back.distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
    }

    #[test]
    fn sketch_to_model_space_applies_a_rotated_placement() {
        // A sketch rotated a quarter turn about model Z and moved to (0,0,5): sketch X runs
        // along model Y, so sketch (2,0,0) is model (0,2,5) and sketch (0,1,0) is (−1,0,5).
        let rotation = Matrix4::from_rows([
            [0.0, -1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 5.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let s = sketch_at(rotation);
        let a = s.sketch_to_model_space(Point3::new(2.0, 0.0, 0.0));
        assert!(a.distance_to(Point3::new(0.0, 2.0, 5.0)) < 1e-12, "{a:?}");
        let b = s.sketch_to_model_space(Point3::new(0.0, 1.0, 0.0));
        assert!(b.distance_to(Point3::new(-1.0, 0.0, 5.0)) < 1e-12, "{b:?}");
        let back = s.model_to_sketch_space(a);
        assert!(back.distance_to(Point3::new(2.0, 0.0, 0.0)) < 1e-12);
        // The world mapping agrees.
        assert_eq!(s.world_point(Point3::new(2.0, 0.0, 0.0)), a);
    }

    #[test]
    fn sketch_to_model_space_identity_is_identity() {
        let s = sketch_at(Matrix4::IDENTITY);
        let p = Point3::new(1.0, 2.0, 3.0);
        assert_eq!(s.sketch_to_model_space(p), p);
        assert_eq!(s.model_to_sketch_space(p), p);
    }

    // Projection, inclusion ----------------------------------------------------

    fn text(s: &mut Sketch) -> EntityId {
        let input =
            crate::text::SketchTextInput::create_input("t", 1.0, Point3::ORIGIN).expect("input");
        s.add_text(input).expect("text")
    }

    fn tilted(s: &mut Sketch, geometry: CurveGeometry, kind: CurveKind) -> EntityId {
        s.push_curve_for_test(SketchCurve::fresh(0, kind, geometry, Vec::new()))
    }

    fn assert_near(a: Point3, b: Point3) {
        assert!(a.distance_to(b) < 1e-9, "{a:?} != {b:?}");
    }

    #[test]
    fn project2_linked_line_keeps_planar_geometry_and_flags() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        );
        let ids = s.project2(&[line], true).expect("project");
        assert_eq!(ids.len(), 1);
        let copy = curve_of(&s, ids[0]);
        let CurveGeometry::Line(l) = &copy.curve else {
            panic!("expected a line");
        };
        assert_eq!(l.start(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(l.end(), Point3::new(2.0, 0.0, 0.0));
        assert!(copy.is_reference && copy.is_projected);
        assert!(copy.is_visible && !copy.is_fixed);
        // Its end points are linked points of their own, not the input's.
        assert_eq!(copy.point_refs.len(), 2);
        for r in &copy.point_refs {
            let p = point_of(&s, *r);
            assert!(p.is_reference && p.is_projected);
            assert!(!curve_of(&s, line).point_refs.contains(r));
        }
        assert!(!curve_of(&s, line).is_reference);
    }

    #[test]
    fn project2_returns_points_before_curves() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(1.0, 2.0, 0.0));
        let l = add_line(&mut s, Point3::ORIGIN, Point3::new(3.0, 0.0, 0.0));
        for (batch, linked) in [([l, p], true), ([p, l], false)] {
            let ids = s.project2(&batch, linked).expect("project");
            assert_eq!(ids.len(), 2);
            let point = point_of(&s, ids[0]);
            assert_eq!(point.geometry(), Point3::new(1.0, 2.0, 0.0));
            assert_eq!(point.is_reference, linked);
            assert_eq!(point.is_projected, linked);
            let line = curve_of(&s, ids[1]);
            let CurveGeometry::Line(g) = &line.curve else {
                panic!("expected a line");
            };
            assert_eq!(g.start(), Point3::ORIGIN);
            assert_eq!(g.end(), Point3::new(3.0, 0.0, 0.0));
            assert_eq!(line.is_reference, linked);
            assert_eq!(line.is_projected, linked);
        }
    }

    #[test]
    fn projected_lines_meeting_at_a_corner_share_their_point() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let a = add_line(&mut s, Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let b = add_line(
            &mut s,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        );
        let ids = s.project2(&[a, b], true).expect("project");
        assert_eq!(
            curve_of(&s, ids[0]).point_refs[1],
            curve_of(&s, ids[1]).point_refs[0]
        );
    }

    #[test]
    fn project2_flattens_points_and_off_plane_line_endpoints() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(1.0, 2.0, 5.0));
        let line = s
            .add_line_by_two_points(
                Some(PointArg::Raw(Point3::new(0.0, 0.0, 1e-7))),
                Some(PointArg::Raw(Point3::new(1.0, 0.0, 0.0))),
            )
            .expect("valid line");
        let ids = s.project2(&[p, line], true).expect("project");
        assert_eq!(point_of(&s, ids[0]).geometry(), Point3::new(1.0, 2.0, 0.0));
        let CurveGeometry::Line(l) = &curve_of(&s, ids[1]).curve else {
            panic!("expected a line");
        };
        assert_eq!(l.start().z, 0.0);
        assert_eq!(l.end().z, 0.0);
    }

    #[test]
    fn project2_projects_tilted_curves_orthogonally() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        // A circle tilted 60° about X: an ellipse with major radius 2 along X, minor 1.
        let (sin, cos) = 60f64.to_radians().sin_cos();
        let circle = Circle3D::create_by_center(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(0.0, sin, cos),
            2.0,
        )
        .unwrap();
        let id = tilted(&mut s, CurveGeometry::Circle(circle), CurveKind::Circle);
        let ids = s.project2(&[id], true).expect("project");
        assert_eq!(ids.len(), 1);
        let CurveGeometry::Ellipse(e) = &curve_of(&s, ids[0]).curve else {
            panic!("expected an ellipse");
        };
        assert_near(e.center(), Point3::ORIGIN);
        assert!((e.major_radius() - 2.0).abs() < 1e-12);
        assert!((e.minor_radius() - 1.0).abs() < 1e-12);
        assert!(e.major_axis().cross(Vector3::X).length() < 1e-12);
        assert!((e.normal().z - 1.0).abs() < 1e-12);
        // Edge-on: the line across the diameter.
        let circle =
            Circle3D::create_by_center(Point3::new(0.0, 0.0, 1.0), Vector3::Y, 2.0).unwrap();
        let id = tilted(&mut s, CurveGeometry::Circle(circle), CurveKind::Circle);
        let ids = s.project2(&[id], true).expect("project");
        let CurveGeometry::Line(l) = &curve_of(&s, ids[0]).curve else {
            panic!("expected a line");
        };
        let ends = [l.start(), l.end()];
        assert!(
            ends.iter()
                .any(|p| p.distance_to(Point3::new(-2.0, 0.0, 0.0)) < 1e-9)
        );
        assert!(
            ends.iter()
                .any(|p| p.distance_to(Point3::new(2.0, 0.0, 0.0)) < 1e-9)
        );
        // A line along the normal: a point at its projected start.
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(1.0, 1.0, 5.0));
        let id = tilted(&mut s, CurveGeometry::Line(line), CurveKind::Line);
        let ids = s.project2(&[id], true).expect("project");
        assert_eq!(point_of(&s, ids[0]).geometry(), Point3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn projected_arcs_run_counter_clockwise_about_the_sketch_normal() {
        // A quarter arc about −Z from (1, 0) to (0, −1): projected it runs counter-clockwise
        // from (0, −1) to (1, 0).
        let mut s = sketch_at(Matrix4::IDENTITY);
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            -Vector3::Z,
            Vector3::X,
            1.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let id = tilted(&mut s, CurveGeometry::Arc(arc), CurveKind::Arc);
        let ids = s.project2(&[id], true).expect("project");
        let CurveGeometry::Arc(a) = &curve_of(&s, ids[0]).curve else {
            panic!("expected an arc");
        };
        assert!((a.normal().z - 1.0).abs() < 1e-12);
        assert_near(a.start_point(), Point3::new(0.0, -1.0, 0.0));
        assert_near(a.end_point(), Point3::new(1.0, 0.0, 0.0));
        // Tilted 60° about X, the arc becomes an elliptical arc with the same ends.
        let (sin, cos) = 60f64.to_radians().sin_cos();
        let n = Vector3::new(0.0, sin, cos);
        let arc = Arc3D::create_by_center(
            Point3::ORIGIN,
            n,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let (start, end) = (arc.start_point(), arc.end_point());
        let id = tilted(&mut s, CurveGeometry::Arc(arc), CurveKind::Arc);
        let ids = s.project2(&[id], true).expect("project");
        let geometry = curve_of(&s, ids[0]).curve.clone();
        assert!(matches!(geometry, CurveGeometry::EllipticalArc(_)));
        let shape = Shape::of(&geometry).unwrap();
        let (lo, hi) = shape.domain();
        assert_near(shape.point(lo), Point3::new(start.x, start.y, 0.0));
        assert_near(shape.point(hi), Point3::new(end.x, end.y, 0.0));
    }

    #[test]
    fn a_projected_spline_that_crosses_itself_fails() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        // A spline that passes over itself only in projection.
        let spline = CurveGeometry::ControlPointSpline {
            degree: 1,
            control_points: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 1.0),
                Point3::new(2.0, 0.0, 2.0),
                Point3::new(0.0, 2.0, 3.0),
            ],
            knots: vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0],
        };
        let id = tilted(&mut s, spline, CurveKind::ControlPointSpline);
        let count = s.entity_count();
        let err = s.project2(&[id], true).unwrap_err();
        assert_eq!(
            err,
            SketchError::InvalidGeometry("project_self_intersecting")
        );
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), count);
        // Its control points dropped onto the plane otherwise.
        let spline = CurveGeometry::ControlPointSpline {
            degree: 1,
            control_points: vec![
                Point3::new(0.0, 0.0, 1.0),
                Point3::new(1.0, 1.0, 2.0),
                Point3::new(2.0, 0.0, 3.0),
            ],
            knots: vec![0.0, 0.0, 1.0, 2.0, 2.0],
        };
        let id = tilted(&mut s, spline, CurveKind::ControlPointSpline);
        let ids = s.project2(&[id], true).expect("project");
        let CurveGeometry::ControlPointSpline { control_points, .. } = &curve_of(&s, ids[0]).curve
        else {
            panic!("expected a spline");
        };
        assert_eq!(control_points[1], Point3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn texts_are_skipped() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let t = text(&mut s);
        let line = add_line(&mut s, Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let ids = s.project2(&[t, line], true).expect("project");
        assert_eq!(ids.len(), 1);
        assert!(matches!(curve_of(&s, ids[0]).curve, CurveGeometry::Line(_)));
        let count = s.entity_count();
        let err = s.project2(&[t], true).unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("project_nothing"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(s.entity_count(), count);
        assert!(s.include(&[t]).expect("include").is_empty());
        assert!(s.project(&[t]).expect("project").is_empty());
    }

    #[test]
    fn project2_unlinked_results_are_independent() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(&mut s, Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let ids = s.project2(&[line], false).expect("project");
        let copy = curve_of(&s, ids[0]);
        assert!(!copy.is_reference && !copy.is_projected);
    }

    #[test]
    fn project2_rejects_unknown_ids_atomically() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(&mut s, Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let count = s.entity_count();
        let err = s.project2(&[line, 999], true).unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("entities"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), count);
    }

    #[test]
    fn empty_inputs_raise_code_3() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let count = s.entity_count();
        assert_eq!(
            s.project2(&[], true).unwrap_err(),
            SketchError::InvalidParameter("entities")
        );
        assert_eq!(
            s.project(&[]).unwrap_err(),
            SketchError::InvalidParameter("entity")
        );
        assert_eq!(
            s.include(&[]).unwrap_err(),
            SketchError::InvalidParameter("entity")
        );
        assert_eq!(s.entity_count(), count);
    }

    #[test]
    fn include_copies_in_place_with_linked_flags() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let p = add_point(&mut s, Point3::new(1.0, 2.0, 5.0));
        let ids = s.include(&[p]).expect("include");
        let copy = point_of(&s, ids[0]);
        assert_eq!(copy.geometry(), Point3::new(1.0, 2.0, 5.0));
        assert!(copy.is_reference && copy.is_projected);
    }

    #[test]
    fn project_is_project2_linked() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let line = add_line(&mut s, Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let ids = s.project(&[line]).expect("project");
        let copy = curve_of(&s, ids[0]);
        assert!(copy.is_reference && copy.is_projected);
    }

    // Intersection with the sketch plane ---------------------------------------

    fn intersect_points(s: &mut Sketch, ids: &[EntityId]) -> Vec<Point3> {
        let out = s.intersect_with_sketch_plane(ids).expect("intersect");
        out.iter()
            .map(|id| {
                let p = point_of(s, *id);
                assert!(p.is_reference && p.is_projected);
                p.geometry()
            })
            .collect()
    }

    #[test]
    fn intersect_lines() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let crossing = add_line(
            &mut s,
            Point3::new(0.0, 0.0, -1.0),
            Point3::new(2.0, 0.0, 1.0),
        );
        assert_eq!(
            intersect_points(&mut s, &[crossing]),
            vec![Point3::new(1.0, 0.0, 0.0)]
        );
        let vertical = tilted(
            &mut s,
            CurveGeometry::Line(SketchLine::new(
                Point3::new(0.0, 0.0, -1.0),
                Point3::new(0.0, 0.0, 1.0),
            )),
            CurveKind::Line,
        );
        assert_eq!(intersect_points(&mut s, &[vertical]), vec![Point3::ORIGIN]);
        // In the plane: both ends.
        let in_plane = add_line(
            &mut s,
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(4.0, 1.0, 0.0),
        );
        assert_eq!(
            intersect_points(&mut s, &[in_plane]),
            vec![Point3::new(1.0, 1.0, 0.0), Point3::new(4.0, 1.0, 0.0)]
        );
        // Parallel and off the plane, or ending before it: nothing.
        let off = tilted(
            &mut s,
            CurveGeometry::Line(SketchLine::new(
                Point3::new(0.0, 0.0, 1.0),
                Point3::new(3.0, 0.0, 1.0),
            )),
            CurveKind::Line,
        );
        let short = tilted(
            &mut s,
            CurveGeometry::Line(SketchLine::new(
                Point3::new(0.0, 0.0, 1.0),
                Point3::new(0.0, 0.0, 2.0),
            )),
            CurveKind::Line,
        );
        assert!(intersect_points(&mut s, &[off, short]).is_empty());
        assert!(intersect_points(&mut s, &[]).is_empty());
    }

    #[test]
    fn intersect_every_curve_kind() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        // A circle standing in the Y-Z plane crosses at (0, ±2, 0).
        let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 2.0).unwrap();
        let id = tilted(&mut s, CurveGeometry::Circle(circle), CurveKind::Circle);
        let mut points = intersect_points(&mut s, &[id]);
        points.sort_by(|a, b| a.y.total_cmp(&b.y));
        assert_eq!(points.len(), 2);
        assert_near(points[0], Point3::new(0.0, -2.0, 0.0));
        assert_near(points[1], Point3::new(0.0, 2.0, 0.0));
        // A circle in the plane: its start point.
        let flat_circle = s
            .add_circle_by_center_radius(Some(PointArg::Raw(Point3::ORIGIN)), 1.0)
            .expect("circle");
        assert_eq!(intersect_points(&mut s, &[flat_circle]).len(), 1);
        // A circle touching the plane from above: one point.
        let touching =
            Circle3D::create_by_center(Point3::new(0.0, 0.0, 1.0), Vector3::X, 1.0).unwrap();
        let id = tilted(&mut s, CurveGeometry::Circle(touching), CurveKind::Circle);
        let points = intersect_points(&mut s, &[id]);
        assert_eq!(points.len(), 1);
        assert_near(points[0], Point3::ORIGIN);
        // A spline crossing the plane once.
        let spline = CurveGeometry::ControlPointSpline {
            degree: 2,
            control_points: vec![
                Point3::new(0.0, 0.0, -1.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 1.0),
            ],
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        };
        let id = tilted(&mut s, spline, CurveKind::ControlPointSpline);
        let points = intersect_points(&mut s, &[id]);
        assert_eq!(points.len(), 1);
        assert_near(points[0], Point3::new(1.0, 0.0, 0.0));
        // Points: only those on the plane.
        let on = add_point(&mut s, Point3::new(5.0, 5.0, 0.0));
        let above = add_point(&mut s, Point3::new(5.0, 5.0, 1.0));
        let t = text(&mut s);
        assert_eq!(
            intersect_points(&mut s, &[on, above, t]),
            vec![Point3::new(5.0, 5.0, 0.0)]
        );
    }

    #[test]
    fn intersect_unknown_id_is_not_on_sketch() {
        let mut s = sketch_at(Matrix4::IDENTITY);
        let err = s.intersect_with_sketch_plane(&[999]).unwrap_err();
        assert_eq!(err, SketchError::NotOnSketch("entities"));
    }
}

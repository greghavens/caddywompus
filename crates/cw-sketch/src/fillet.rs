//! §8.3 sketch fillets: the arc of a given radius tangent to two open curves — a line and a
//! line, a line and an arc (either order) or two arcs — with both inputs trimmed or
//! extended to their tangency points.
//!
//! Each hint is first projected onto its own curve (clamped to the line segment or the
//! arc's span); the projected hint of the SECOND curve is the reference for the choices
//! below. Every "nearest" choice measures plain distance and an exact tie goes to the second
//! candidate, the candidates coming in this order:
//! - a line and a circle meet at `foot ± k·d` (d the line's unit direction, foot the
//!   centre's foot on the line, `k = √(R² − h²)`, `h = n·(centre − start)` with `n = +Z × d`):
//!   the first candidate is `foot + k·d` when `h ≥ 0`, `foot − k·d` otherwise;
//! - two circles meet first at the point left of the direction from the first centre to
//!   the second.
//!
//! Line and arc: the corner K is the line/circle crossing nearest the reference; the line
//! is offset by the radius towards the arc's projected hint; the circle is offset to
//! `R − r` when the arc's centre and the line's projected hint lie on the same side of K,
//! else to `R + r`; the centre is the offset crossing nearest the reference. When both
//! projected hints are the same point, the line hint is moved 0.25 cm in from the line's
//! nearer end and the arc hint becomes the arc's 25 % or 75 % point nearer it (75 % on a
//! tie).
//!
//! Two arcs: K is where the arcs meet (their full circles when the arcs themselves do not),
//! nearest the raw second hint. Arc one is offset to `R1 + r` when the raw second hint lies
//! outside it as seen from its nearest point on arc one, else to `R1 − r`; arc two likewise
//! with the first hint. The centre is the offset-circle crossing nearest the raw second
//! hint, and the tangency points must lie on the arcs themselves (an arc–arc fillet never
//! extends its inputs).
//!
//! The tangency points are the centre's foot on a line and its nearest point on a circle.
//! The fillet arc passes through the first tangency, the point at the radius from the
//! centre towards K, and the second tangency; it must have the requested radius. It is
//! stored counter-clockwise about +Z.
//!
//! Trimming uses the crossing X of the inputs' carriers nearest the raw second hint. A line
//! moves its end at X; with X inside the segment, the end on the far side of X from the
//! hint; otherwise the end nearer X. An arc moves its end at X (its start when the hint is
//! at X too); otherwise the end moves when the segment from the fillet's midpoint to the
//! point halfway along the input from its start to its tangency crosses the line through
//! the two centres, and the start moves when it does not.
//!
//! Points and constraints: the fillet arc gets new start, end and centre points (an input's
//! end point is reused when the tangency lands exactly on it and no other curve uses it).
//! Each trimmed input takes the fillet's end point at its moved end; the old end point is
//! deleted when nothing else uses it, and otherwise stays with one point-on-curve
//! coincident constraint per input that ended there. Midpoint constraints of the trimmed
//! inputs and the equal constraints of a trimmed line are removed; an input trimmed to zero
//! length loses all its constraints. One tangent constraint is added per input of non-zero
//! length; no dimension is added. The arc is construction when both inputs are.

use cw_geom::Arc3D;
use cw_math::{Point3, Tolerance, Vector3};

use crate::constraints::GeometricConstraint;
use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{ForeignStyle, PointArg, Sketch};

/// The smallest radius a fillet accepts (cm).
const MIN_RADIUS: f64 = 1e-6;
/// The global point tolerance (cm).
const POINT_TOL: f64 = Tolerance::GLOBAL.equal_point;
/// How far a coinciding line hint is moved in from the line's nearer end (cm).
const HINT_SHIFT: f64 = 0.25;
/// The margin of the arc–arc offset side test.
const SIDE_TOL: f64 = 1e-10;
/// The relative tolerance of the fillet arc's radius check.
const RADIUS_TOL: f64 = 1e-9;

fn failed() -> SketchError {
    SketchError::InvalidGeometry("fillet_failed")
}

/// A circle in the sketch plane.
#[derive(Clone, Copy, Debug)]
struct Circle {
    centre: Point3,
    radius: f64,
}

/// One fillet input's geometry.
#[derive(Clone, Copy, Debug)]
enum Input {
    Line(SketchLine),
    Arc(Arc3D),
}

/// Which end of an input moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    Start,
    End,
}

/// The planned fillet: its arc, centre and tangency points, and each input's moved end with
/// its new geometry.
#[derive(Debug)]
struct Plan {
    arc: Arc3D,
    tangency: [Point3; 2],
    moved: [(End, CurveGeometry); 2],
}

fn near(a: Point3, b: Point3) -> bool {
    a.distance_to(b) <= POINT_TOL
}

/// `a` when it is strictly nearer `reference` than `b`, else `b` (a tie goes to the second).
fn pick(candidates: [Point3; 2], reference: Point3) -> Point3 {
    if candidates[0].distance_to(reference) < candidates[1].distance_to(reference) {
        candidates[0]
    } else {
        candidates[1]
    }
}

/// The in-plane perpendicular `+Z × d`.
fn left(d: Vector3) -> Vector3 {
    Vector3::Z.cross(d)
}

/// Where the infinite line through `start` along the unit `d` meets `circle`, in candidate
/// order; `None` when it misses.
fn line_circle(start: Point3, d: Vector3, circle: Circle) -> Option<[Point3; 2]> {
    let h = left(d).dot(circle.centre - start);
    let k2 = circle.radius * circle.radius - h * h;
    if k2.is_nan() || k2 < 0.0 {
        return None;
    }
    let k = k2.sqrt();
    let foot = start + d * (circle.centre - start).dot(d);
    Some(if h >= 0.0 {
        [foot + d * k, foot - d * k]
    } else {
        [foot - d * k, foot + d * k]
    })
}

/// Where two circles meet, the point left of the first centre → second centre direction
/// first; `None` when they do not meet or are concentric.
fn circle_circle(a: Circle, b: Circle) -> Option<[Point3; 2]> {
    let v = b.centre - a.centre;
    let d = v.length();
    if d.is_nan() || d <= 0.0 || d > a.radius + b.radius || d < (a.radius - b.radius).abs() {
        return None;
    }
    let u = v * (1.0 / d);
    let along = (a.radius * a.radius - b.radius * b.radius + d * d) / (2.0 * d);
    let across = (a.radius * a.radius - along * along).max(0.0).sqrt();
    let base = a.centre + u * along;
    Some([base + left(u) * across, base - left(u) * across])
}

/// The angle of `p` in the arc's own frame (from its reference vector about its normal).
fn arc_param(arc: &Arc3D, p: Point3) -> f64 {
    let x = arc.reference_vector();
    let y = arc.normal().cross(x);
    let v = p - arc.center();
    v.dot(y).atan2(v.dot(x))
}

/// The point of the arc's circle at `angle` in the arc's frame.
fn arc_point(arc: &Arc3D, angle: f64) -> Point3 {
    let x = arc.reference_vector();
    let y = arc.normal().cross(x);
    arc.center() + (x * angle.cos() + y * angle.sin()) * arc.radius()
}

/// The counter-clockwise angle from `from` to `to`, in [0, 2π).
fn ccw(from: f64, to: f64) -> f64 {
    (to - from).rem_euclid(std::f64::consts::TAU)
}

/// True when `p` lies on the arc itself (on its circle and within its span).
fn on_arc(arc: &Arc3D, p: Point3) -> bool {
    (p.distance_to(arc.center()) - arc.radius()).abs() <= POINT_TOL
        && (ccw(arc.start_angle(), arc_param(arc, p)) <= arc.sweep()
            || near(p, arc.start_point())
            || near(p, arc.end_point()))
}

/// The point of the arc nearest `p`: its radial projection when that lies within the span,
/// otherwise the nearer end.
fn project_on_arc(arc: &Arc3D, p: Point3) -> Point3 {
    if p.distance_to(arc.center()) > 0.0 {
        let angle = arc_param(arc, p);
        if ccw(arc.start_angle(), angle) <= arc.sweep() {
            return arc_point(arc, angle);
        }
    }
    let (s, e) = (arc.start_point(), arc.end_point());
    if s.distance_to(p) <= e.distance_to(p) {
        s
    } else {
        e
    }
}

/// The point of the segment nearest `p`.
fn project_on_segment(line: &SketchLine, p: Point3) -> Point3 {
    let d = line.direction();
    let len2 = d.dot(d);
    if len2 == 0.0 {
        return line.start();
    }
    let t = ((p - line.start()).dot(d) / len2).clamp(0.0, 1.0);
    line.start() + d * t
}

/// The foot of `p` on the line's carrier.
fn foot(line: &SketchLine, p: Point3) -> Point3 {
    let d = line.direction().normalized();
    line.start() + d * (p - line.start()).dot(d)
}

/// The point of the circle nearest `p`.
fn nearest_on_circle(circle: Circle, p: Point3) -> Option<Point3> {
    let v = p - circle.centre;
    let len = v.length();
    (len > 0.0).then(|| circle.centre + v * (circle.radius / len))
}

/// The radius of the circle through three points, `None` when they are collinear.
fn circumradius(a: Point3, b: Point3, c: Point3) -> Option<f64> {
    let (ab, bc, ca) = (a.distance_to(b), b.distance_to(c), c.distance_to(a));
    let twice_area = (b - a).cross(c - a).length();
    (twice_area > 0.0).then(|| ab * bc * ca / (2.0 * twice_area))
}

/// The fillet arc about `centre` through `t1`, the point at the radius towards `corner`, and
/// `t2`, stored counter-clockwise about +Z; it must have the radius `r`.
fn fillet_arc(
    centre: Point3,
    r: f64,
    corner: Point3,
    t1: Point3,
    t2: Point3,
) -> Result<Arc3D, SketchError> {
    let towards = corner - centre;
    let len = towards.length();
    if len.is_nan() || len <= POINT_TOL {
        return Err(failed());
    }
    let mid = centre + towards * (r / len);
    let radius = circumradius(t1, mid, t2).ok_or_else(failed)?;
    let off = (radius - r).abs();
    if off.is_nan() || off > RADIUS_TOL * r.max(1.0) {
        return Err(failed());
    }
    let angle = |p: Point3| {
        let v = p - centre;
        v.y.atan2(v.x)
    };
    let (a1, am, a2) = (angle(t1), angle(mid), angle(t2));
    // Counter-clockwise from t1 to t2 passes the middle point, or the arc runs from t2.
    let (start, sweep) = if ccw(a1, am) < ccw(a1, a2) {
        (a1, ccw(a1, a2))
    } else {
        (a2, ccw(a2, a1))
    };
    Arc3D::create_by_center(centre, Vector3::Z, Vector3::X, r, start, start + sweep)
        .map_err(|_| failed())
}

/// The end of a line that moves: the end at X; with X inside the segment, the end on the
/// far side of X from the hint; otherwise the end nearer X.
fn line_moved_end(line: &SketchLine, hint: Point3, x: Point3) -> End {
    if near(line.start(), x) {
        return End::Start;
    }
    if near(line.end(), x) {
        return End::End;
    }
    let d = line.direction();
    let len2 = d.dot(d);
    let tx = (x - line.start()).dot(d) / len2;
    if tx > 0.0 && tx < 1.0 {
        let th = (hint - line.start()).dot(d) / len2;
        if th < tx {
            return End::End;
        }
        if th > tx {
            return End::Start;
        }
        return if line.start().distance_to(hint) >= line.end().distance_to(hint) {
            End::Start
        } else {
            End::End
        };
    }
    if line.start().distance_to(x) <= line.end().distance_to(x) {
        End::Start
    } else {
        End::End
    }
}

/// The end of an arc that moves (module rules).
fn arc_moved_end(arc: &Arc3D, hint: Point3, x: Point3, fillet: &Arc3D, tangency: Point3) -> End {
    let at_start = near(arc.start_point(), x);
    let at_end = near(arc.end_point(), x);
    if at_start || at_end {
        if near(hint, x) || !at_end {
            return End::Start;
        }
        return End::End;
    }
    let axis = fillet.center() - arc.center();
    if axis.length() > POINT_TOL {
        let fillet_mid = arc_point(fillet, fillet.start_angle() + fillet.sweep() / 2.0);
        let delta = ccw(arc.start_angle(), arc_param(arc, tangency));
        let halfway = arc_point(arc, arc.start_angle() + delta / 2.0);
        let side = |p: Point3| axis.cross(p - arc.center()).z;
        return if side(fillet_mid) * side(halfway) < 0.0 {
            End::End
        } else {
            End::Start
        };
    }
    // The end at the smaller angle from X's direction.
    let ax = arc_param(arc, x);
    let to_start = ccw(ax, arc.start_angle()).min(ccw(arc.start_angle(), ax));
    let end_angle = arc.start_angle() + arc.sweep();
    let to_end = ccw(ax, end_angle).min(ccw(end_angle, ax));
    if to_end <= to_start {
        End::End
    } else {
        End::Start
    }
}

/// The input's geometry with `end` moved to `to`.
fn moved_geometry(input: &Input, end: End, to: Point3) -> Result<CurveGeometry, SketchError> {
    match input {
        Input::Line(l) => Ok(CurveGeometry::Line(match end {
            End::Start => SketchLine::new(to, l.end()),
            End::End => SketchLine::new(l.start(), to),
        })),
        Input::Arc(a) => {
            let t = arc_param(a, to);
            let old_end = a.start_angle() + a.sweep();
            let (start, sweep) = match end {
                End::Start => (t, ccw(t, old_end)),
                End::End => (a.start_angle(), ccw(a.start_angle(), t)),
            };
            if sweep.is_nan() || sweep <= 0.0 {
                return Err(failed());
            }
            Arc3D::create_by_center(
                a.center(),
                a.normal(),
                a.reference_vector(),
                a.radius(),
                start,
                start + sweep,
            )
            .map(CurveGeometry::Arc)
            .map_err(|_| failed())
        }
    }
}

/// The fillet between two lines: the existing corner rule (each line offset towards its
/// hint, the centre where the offsets cross).
fn plan_line_line(
    l1: &SketchLine,
    h1: Point3,
    l2: &SketchLine,
    h2: Point3,
    r: f64,
) -> Result<Plan, SketchError> {
    if l1.is_zero_length() || l2.is_zero_length() {
        return Err(failed());
    }
    let d1 = l1.direction().normalized();
    let d2 = l2.direction().normalized();
    let cross = d1.cross(d2).z;
    if cross.abs() < 1e-15 {
        return Err(failed());
    }
    let corner = {
        let t = (l2.start() - l1.start()).cross(d2).z / cross;
        l1.start() + d1 * t
    };
    let side = |l: &SketchLine, d: Vector3, h: Point3| {
        let n = left(d);
        if (h - l.start()).dot(n) >= 0.0 { n } else { -n }
    };
    let o1 = l1.start() + side(l1, d1, h1) * r;
    let o2 = l2.start() + side(l2, d2, h2) * r;
    let t = (o2 - o1).cross(d2).z / cross;
    let centre = o1 + d1 * t;
    let t1 = foot(l1, centre);
    let t2 = foot(l2, centre);
    let arc = fillet_arc(centre, r, corner, t1, t2)?;
    let e1 = line_moved_end(l1, h1, corner);
    let e2 = line_moved_end(l2, h2, corner);
    Ok(Plan {
        arc,
        tangency: [t1, t2],
        moved: [
            (e1, moved_geometry(&Input::Line(*l1), e1, t1)?),
            (e2, moved_geometry(&Input::Line(*l2), e2, t2)?),
        ],
    })
}

/// The fillet between a line and an arc; `line_first` gives the argument order.
fn plan_line_arc(
    line: &SketchLine,
    line_hint: Point3,
    arc: &Arc3D,
    arc_hint: Point3,
    r: f64,
    line_first: bool,
) -> Result<Plan, SketchError> {
    if line.is_zero_length() {
        return Err(failed());
    }
    let d = line.direction().normalized();
    let n = left(d);
    let mut ph_line = project_on_segment(line, line_hint);
    let mut ph_arc = project_on_arc(arc, arc_hint);
    if near(ph_line, ph_arc) {
        ph_line = if line.start().distance_to(ph_line) <= line.end().distance_to(ph_line) {
            line.start() + d * HINT_SHIFT
        } else {
            line.end() - d * HINT_SHIFT
        };
        let quarter = arc_point(arc, arc.start_angle() + arc.sweep() * 0.25);
        let three_quarters = arc_point(arc, arc.start_angle() + arc.sweep() * 0.75);
        ph_arc = pick([quarter, three_quarters], ph_line);
    }
    let reference = if line_first { ph_arc } else { ph_line };
    let circle = Circle {
        centre: arc.center(),
        radius: arc.radius(),
    };
    let crossings = line_circle(line.start(), d, circle).ok_or_else(failed)?;
    let corner = pick(crossings, reference);
    let arc_side = n.dot(ph_arc - line.start());
    if arc_side.abs() <= POINT_TOL || on_arc(arc, ph_line) {
        return Err(failed());
    }
    let offset_start = line.start() + n * (arc_side.signum() * r);
    let offset_radius = if (circle.centre - corner).dot(ph_line - corner) > 0.0 {
        circle.radius - r
    } else {
        circle.radius + r
    };
    let offset = Circle {
        centre: circle.centre,
        radius: offset_radius.abs(),
    };
    let centre = pick(
        line_circle(offset_start, d, offset).ok_or_else(failed)?,
        reference,
    );
    let t_line = foot(line, centre);
    let t_arc = nearest_on_circle(circle, centre).ok_or_else(failed)?;
    let (t1, t2) = if line_first {
        (t_line, t_arc)
    } else {
        (t_arc, t_line)
    };
    let fillet = fillet_arc(centre, r, corner, t1, t2)?;
    let raw_second = if line_first { arc_hint } else { line_hint };
    let x = pick(crossings, raw_second);
    let line_end = line_moved_end(line, line_hint, x);
    let arc_end = arc_moved_end(arc, arc_hint, x, &fillet, t_arc);
    let line_moved = (
        line_end,
        moved_geometry(&Input::Line(*line), line_end, t_line)?,
    );
    let arc_moved = (arc_end, moved_geometry(&Input::Arc(*arc), arc_end, t_arc)?);
    Ok(Plan {
        arc: fillet,
        tangency: [t1, t2],
        moved: if line_first {
            [line_moved, arc_moved]
        } else {
            [arc_moved, line_moved]
        },
    })
}

/// The fillet between two arcs.
fn plan_arc_arc(
    a1: &Arc3D,
    h1: Point3,
    a2: &Arc3D,
    h2: Point3,
    r: f64,
) -> Result<Plan, SketchError> {
    if a1.center().distance_to(a2.center()) <= POINT_TOL {
        return Err(failed());
    }
    let c1 = Circle {
        centre: a1.center(),
        radius: a1.radius(),
    };
    let c2 = Circle {
        centre: a2.center(),
        radius: a2.radius(),
    };
    let crossings = circle_circle(c1, c2).ok_or_else(failed)?;
    let on_both: Vec<Point3> = crossings
        .iter()
        .copied()
        .filter(|p| on_arc(a1, *p) && on_arc(a2, *p))
        .collect();
    let corner = match on_both.as_slice() {
        [only] => *only,
        _ => pick(crossings, h2),
    };
    let offset = |arc: &Arc3D, circle: Circle, hint: Point3| {
        let q = project_on_arc(arc, hint);
        let radius = if (q - circle.centre).dot(hint - q) > SIDE_TOL {
            circle.radius + r
        } else {
            circle.radius - r
        };
        Circle {
            centre: circle.centre,
            radius: radius.abs(),
        }
    };
    let centre = pick(
        circle_circle(offset(a1, c1, h2), offset(a2, c2, h1)).ok_or_else(failed)?,
        h2,
    );
    let t1 = project_on_arc(a1, centre);
    let t2 = project_on_arc(a2, centre);
    let fillet = fillet_arc(centre, r, corner, t1, t2)?;
    let x = pick(crossings, h2);
    let e1 = arc_moved_end(a1, h1, x, &fillet, t1);
    let e2 = arc_moved_end(a2, h2, x, &fillet, t2);
    Ok(Plan {
        arc: fillet,
        tangency: [t1, t2],
        moved: [
            (e1, moved_geometry(&Input::Arc(*a1), e1, t1)?),
            (e2, moved_geometry(&Input::Arc(*a2), e2, t2)?),
        ],
    })
}

/// The planned fillet between the two inputs; any other pair fails with code 3.
fn plan(
    c1: &SketchCurve,
    h1: Point3,
    c2: &SketchCurve,
    h2: Point3,
    r: f64,
) -> Result<Plan, SketchError> {
    match (&c1.curve, &c2.curve) {
        (CurveGeometry::Line(l1), CurveGeometry::Line(l2)) => plan_line_line(l1, h1, l2, h2, r),
        (CurveGeometry::Line(l), CurveGeometry::Arc(a)) => plan_line_arc(l, h1, a, h2, r, true),
        (CurveGeometry::Arc(a), CurveGeometry::Line(l)) => plan_line_arc(l, h2, a, h1, r, false),
        (CurveGeometry::Arc(a1), CurveGeometry::Arc(a2)) => plan_arc_arc(a1, h1, a2, h2, r),
        _ => Err(failed()),
    }
}

/// The position of an input's `end`.
fn end_position(g: &CurveGeometry, end: End) -> Option<Point3> {
    match (g, end) {
        (CurveGeometry::Line(l), End::Start) => Some(l.start()),
        (CurveGeometry::Line(l), End::End) => Some(l.end()),
        (CurveGeometry::Arc(a), End::Start) => Some(a.start_point()),
        (CurveGeometry::Arc(a), End::End) => Some(a.end_point()),
        _ => None,
    }
}

/// True when the input has zero length after the trim.
fn is_zero_length(g: &CurveGeometry) -> bool {
    match g {
        CurveGeometry::Line(l) => l.start().distance_to(l.end()) <= POINT_TOL,
        CurveGeometry::Arc(a) => a.sweep() * a.radius() <= POINT_TOL,
        _ => false,
    }
}

impl Sketch {
    /// The curve `id` of this sketch.
    fn fillet_input(&self, id: EntityId) -> Result<SketchCurve, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => Ok(c.clone()),
            _ => Err(SketchError::InvalidParameter("firstEntity")),
        }
    }

    /// The point of `curve` sitting at `at`, if it references one.
    fn point_of_curve_at(&self, curve: &SketchCurve, at: Point3) -> Option<EntityId> {
        curve.point_refs.iter().copied().find(
            |r| matches!(self.entity_by_id(*r), Some(SketchEntity::Point(p)) if near(p.point, at)),
        )
    }

    /// True when a curve other than those in `except`, a constraint or a dimension uses the
    /// point `id`.
    fn point_used_beyond(&self, id: EntityId, except: &[EntityId]) -> bool {
        self.iter().any(|e| {
            matches!(e, SketchEntity::Curve(c) if !except.contains(&c.id) && c.point_refs.contains(&id))
        }) || self.constraints.iter().any(|c| c.entities().contains(&id))
            || self.dimensions.iter().any(|d| d.kind.references(id))
    }

    /// §8.3 `SketchArcs.addFillet(firstEntity, firstEntityPoint, secondEntity,
    /// secondEntityPoint, radius) → SketchArc`: the fillet arc between a line and a line, a
    /// line and an arc, or two arcs, with the inputs trimmed or extended to the tangency
    /// points (module rules). Every failure is code 3 and leaves the sketch unchanged: a
    /// radius of 1e-6 cm or less, a null curve or point, a pair of other curve kinds, and a
    /// fillet that cannot be computed (`InvalidGeometry("fillet_failed")`).
    pub fn add_fillet(
        &mut self,
        first_entity: Option<EntityId>,
        first_entity_point: PointArg,
        second_entity: Option<EntityId>,
        second_entity_point: PointArg,
        radius: f64,
    ) -> Result<EntityId, SketchError> {
        if !radius.is_finite() || radius <= MIN_RADIUS {
            return Err(failed());
        }
        let (h1, _) = self.resolve_owned(
            "firstEntityPoint",
            "point_unresolved",
            first_entity_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (h2, _) = self.resolve_owned(
            "secondEntityPoint",
            "point_unresolved",
            second_entity_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (id1, id2) = match (first_entity, second_entity) {
            (Some(a), Some(b)) => (a, b),
            _ => return Err(SketchError::InvalidParameter("firstEntity")),
        };
        let inputs = [self.fillet_input(id1)?, self.fillet_input(id2)?];
        if id1 == id2 {
            return Err(failed());
        }
        let plan = plan(&inputs[0], h1, &inputs[1], h2, radius)?;
        let ids = [id1, id2];
        // The fillet's end points: an input's moved end point is reused when the tangency
        // lands exactly on it and no other curve uses it.
        let mut old_points: [Option<EntityId>; 2] = [None, None];
        let mut reused: [Option<EntityId>; 2] = [None, None];
        for i in 0..2 {
            let old_at = end_position(&inputs[i].curve, plan.moved[i].0).ok_or_else(failed)?;
            old_points[i] = self.point_of_curve_at(&inputs[i], old_at);
            if let Some(p) = old_points[i]
                && near(old_at, plan.tangency[i])
                && !self.iter().any(|e| {
                    matches!(e, SketchEntity::Curve(c) if c.id != ids[i] && c.point_refs.contains(&p))
                })
            {
                reused[i] = Some(p);
            }
        }
        // The fillet arc's points, in creation order start, end, centre.
        let start_first = near(plan.arc.start_point(), plan.tangency[0]);
        let tangency_points: Vec<EntityId> = (0..2)
            .map(|k| {
                let i = if start_first { k } else { 1 - k };
                reused[i].unwrap_or_else(|| self.add_raw_point(plan.tangency[i]))
            })
            .collect();
        let (start_point, end_point) = (tangency_points[0], tangency_points[1]);
        let centre_point = self.add_raw_point(plan.arc.center());
        let by_input = if start_first {
            [start_point, end_point]
        } else {
            [end_point, start_point]
        };
        let arc_id = self.push_curve(
            CurveKind::Arc,
            CurveGeometry::Arc(plan.arc),
            vec![centre_point, start_point, end_point],
        );
        if inputs[0].is_construction
            && inputs[1].is_construction
            && let Some(i) = self.entity_index(arc_id)
            && let SketchEntity::Curve(c) = &mut self.entities[i]
        {
            c.is_construction = true;
        }
        // Trim or extend the inputs: each takes the fillet's end point at its moved end.
        for i in 0..2 {
            if let Some(index) = self.entity_index(ids[i])
                && let SketchEntity::Curve(c) = &mut self.entities[index]
            {
                c.curve = plan.moved[i].1.clone();
                match old_points[i] {
                    Some(old) => {
                        for r in &mut c.point_refs {
                            if *r == old {
                                *r = by_input[i];
                            }
                        }
                    }
                    None => c.point_refs.push(by_input[i]),
                }
            }
        }
        // The inputs' constraints: midpoints go, a trimmed line's equal constraints go, and a
        // zero-length input loses every constraint.
        let zero = [
            is_zero_length(&plan.moved[0].1),
            is_zero_length(&plan.moved[1].1),
        ];
        let lines = [
            matches!(plan.moved[0].1, CurveGeometry::Line(_)),
            matches!(plan.moved[1].1, CurveGeometry::Line(_)),
        ];
        self.constraints.retain(|c| {
            (0..2).all(|i| {
                let id = ids[i];
                if !c.entities().contains(&id) {
                    return true;
                }
                if zero[i] {
                    return false;
                }
                match c {
                    GeometricConstraint::MidPoint { line, .. } => *line != id,
                    GeometricConstraint::Equal { .. } => !lines[i],
                    _ => true,
                }
            })
        });
        // The old end points: deleted when nothing else uses them, otherwise held on each
        // input that ended there by a point-on-curve coincident constraint.
        let mut handled: Vec<EntityId> = Vec::new();
        for i in 0..2 {
            let Some(old) = old_points[i] else {
                continue;
            };
            if reused[i] == Some(old) || handled.contains(&old) {
                continue;
            }
            handled.push(old);
            if self.point_used_beyond(old, &[]) {
                for (j, &input) in ids.iter().enumerate() {
                    if old_points[j] == Some(old) && reused[j] != Some(old) {
                        self.constraints.push(GeometricConstraint::Coincident {
                            first: old,
                            second: input,
                        });
                    }
                }
            } else {
                self.delete_entity(old);
            }
        }
        for i in 0..2 {
            if !zero[i] {
                self.constraints.push(GeometricConstraint::Tangent {
                    first: arc_id,
                    second: ids[i],
                });
            }
        }
        Ok(arc_id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::Sketch;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn raw(x: f64, y: f64) -> PointArg {
        PointArg::Raw(p(x, y))
    }

    fn assert_near(a: Point3, b: Point3, tol: f64) {
        assert!(a.distance_to(b) <= tol, "{a:?} != {b:?}");
    }

    fn curve(s: &Sketch, id: EntityId) -> SketchCurve {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.clone(),
            _ => panic!("curve {id}"),
        }
    }

    fn line(s: &Sketch, id: EntityId) -> SketchLine {
        match curve(s, id).curve {
            CurveGeometry::Line(l) => l,
            _ => panic!("line"),
        }
    }

    fn arc(s: &Sketch, id: EntityId) -> Arc3D {
        match curve(s, id).curve {
            CurveGeometry::Arc(a) => a,
            _ => panic!("arc"),
        }
    }

    fn point(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.point,
            _ => panic!("point {id}"),
        }
    }

    fn tangents(s: &Sketch) -> Vec<(EntityId, EntityId)> {
        s.constraints()
            .iter()
            .filter_map(|c| match c {
                GeometricConstraint::Tangent { first, second } => Some((*first, *second)),
                _ => None,
            })
            .collect()
    }

    /// Line AB (1,1)→(5,1) and the arc B→T about (3,1) from (5,1) to (3,3), sharing B.
    fn line_and_arc(s: &mut Sketch) -> (EntityId, EntityId, EntityId) {
        let ab = s
            .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
            .expect("AB");
        let b = curve(s, ab).point_refs[1];
        let a = Arc3D::create_by_center(
            p(3.0, 1.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let centre = s.add_raw_point(p(3.0, 1.0));
        let t = s.add_raw_point(p(3.0, 3.0));
        let bt = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(a), vec![centre, b, t]);
        (ab, bt, b)
    }

    #[test]
    fn line_and_arc_fixture() {
        // A 0.2 fillet between AB (hint A) and the arc B→T (hint T): the hints tie for both
        // the corner and the centre, so the second candidates win — the centre outside the
        // circle at (3 + √4.8, 1.2), the line's A end extended past B to the tangency.
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let (ab, bt, b) = line_and_arc(&mut s);
        let a_point = curve(&s, ab).point_refs[0];
        let t_point = curve(&s, bt).point_refs[2];
        let fillet = s
            .add_fillet(Some(ab), raw(1.0, 1.0), Some(bt), raw(3.0, 3.0), 0.2)
            .expect("fillet");
        let f = arc(&s, fillet);
        let cx = 3.0 + 4.8f64.sqrt();
        assert_near(f.center(), p(cx, 1.2), 1e-9);
        assert!((cx - 5.1908902300).abs() < 1e-9);
        assert!((f.radius() - 0.2).abs() < 1e-12);
        // The line keeps B and moves its A end to the tangency (an extension).
        let l = line(&s, ab);
        assert_near(l.start(), p(cx, 1.0), 1e-9);
        assert_near(l.end(), p(5.0, 1.0), 0.0);
        // The arc keeps B and ends at its tangency point.
        let a = arc(&s, bt);
        assert_near(a.start_point(), p(5.0, 1.0), 1e-12);
        assert_near(a.end_point(), p(4.9917183909, 1.1818181818), 1e-9);
        // The fillet runs counter-clockwise the long way from the line's tangency.
        assert_near(f.start_point(), p(cx, 1.0), 1e-9);
        assert_near(f.end_point(), p(4.9917183909, 1.1818181818), 1e-9);
        assert!((f.sweep().to_degrees() - 275.2).abs() < 0.1);
        // B stays shared; A and T were used by nothing else and are gone; the inputs share
        // the fillet's end points.
        assert_eq!(curve(&s, ab).point_refs[1], b);
        assert!(s.entity_by_id(a_point).is_none());
        assert!(s.entity_by_id(t_point).is_none());
        let f_refs = curve(&s, fillet).point_refs;
        assert_near(point(&s, f_refs[0]), f.center(), 1e-12);
        assert_eq!(curve(&s, ab).point_refs[0], f_refs[1]);
        assert_eq!(curve(&s, bt).point_refs[2], f_refs[2]);
        assert_eq!(tangents(&s), vec![(fillet, ab), (fillet, bt)]);
        assert!(s.dimensions().is_empty());
    }

    #[test]
    fn arc_and_line_swapped() {
        // The same pair with the arc first: the reference is now the line's hint, giving
        // the other side of the circle.
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let (ab, bt, _) = line_and_arc(&mut s);
        let fillet = s
            .add_fillet(Some(bt), raw(3.0, 3.0), Some(ab), raw(1.0, 1.0), 0.2)
            .expect("fillet");
        let f = arc(&s, fillet);
        assert_near(f.center(), p(0.8091097700, 1.2), 1e-9);
        let l = line(&s, ab);
        assert_near(l.start(), p(0.8091097700, 1.0), 1e-9);
        assert_near(l.end(), p(5.0, 1.0), 0.0);
        let a = arc(&s, bt);
        assert_near(a.start_point(), p(5.0, 1.0), 1e-12);
        assert_near(a.end_point(), p(1.0082816091, 1.1818181818), 1e-9);
        assert_eq!(tangents(&s), vec![(fillet, bt), (fillet, ab)]);
    }

    #[test]
    fn inside_corner_of_a_line_and_an_arc() {
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let (ab, bt, _) = line_and_arc(&mut s);
        let fillet = s
            .add_fillet(Some(ab), raw(1.0, 1.0), Some(bt), raw(5.0, 1.5), 0.2)
            .expect("fillet");
        assert_near(arc(&s, fillet).center(), p(4.7888543820, 1.2), 1e-9);
        let l = line(&s, ab);
        assert_near(l.start(), p(1.0, 1.0), 0.0);
        assert_near(l.end(), p(4.7888543820, 1.0), 1e-9);
        let a = arc(&s, bt);
        assert_near(a.start_point(), p(4.9876159800, 1.2222222222), 1e-9);
        assert_near(a.end_point(), p(3.0, 3.0), 1e-12);
    }

    /// Arc one about the origin from (2,0) to (0,2) and arc two about (2,2) from (2,4) to
    /// (0,2), sharing (0,2); `span` is arc one's sweep in degrees.
    fn two_arcs(s: &mut Sketch, span: f64) -> (EntityId, EntityId, EntityId) {
        let a1 = Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            span.to_radians(),
        )
        .expect("arc one");
        let a2 = Arc3D::create_by_center(
            p(2.0, 2.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI,
        )
        .expect("arc two");
        let o = s.add_raw_point(Point3::ORIGIN);
        let s1 = s.add_raw_point(a1.start_point());
        let corner = s.add_raw_point(p(0.0, 2.0));
        let e1 = if span == 90.0 {
            corner
        } else {
            s.add_raw_point(a1.end_point())
        };
        let id1 = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(a1), vec![o, s1, e1]);
        let o2 = s.add_raw_point(p(2.0, 2.0));
        let s2 = s.add_raw_point(p(2.0, 4.0));
        let id2 = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(a2), vec![o2, s2, corner]);
        (id1, id2, corner)
    }

    #[test]
    fn two_arcs_fixture() {
        for n in [0.0, 1.0, 2.0] {
            let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
            let (id1, id2, corner) = two_arcs(&mut s, 90.0);
            let fillet = s
                .add_fillet(Some(id1), raw(2.0, n), Some(id2), raw(n, 4.0), 0.2)
                .expect("fillet");
            let f = arc(&s, fillet);
            assert_near(f.center(), p(0.210050506339, 2.189949493661), 1e-9);
            let t1 = p(0.190955005763, 1.990863176056);
            let t2 = p(0.011167229265, 2.211054992957);
            // Both inputs' ends at (0,2) move to their tangency points.
            assert_near(arc(&s, id1).start_point(), p(2.0, 0.0), 1e-12);
            assert_near(arc(&s, id1).end_point(), t1, 1e-9);
            assert_near(arc(&s, id2).start_point(), p(2.0, 4.0), 1e-12);
            assert_near(arc(&s, id2).end_point(), t2, 1e-9);
            // Counter-clockwise about +Z the fillet runs from arc two's tangency.
            assert_near(f.start_point(), t2, 1e-9);
            assert_near(f.end_point(), t1, 1e-9);
            assert!(s.entity_by_id(corner).is_none());
            assert_eq!(tangents(&s), vec![(fillet, id1), (fillet, id2)]);
            assert!(
                !s.constraints()
                    .iter()
                    .any(|c| matches!(c, GeometricConstraint::Coincident { .. }))
            );
        }
    }

    #[test]
    fn an_arc_fillet_that_needs_an_extension_fails() {
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let (id1, id2, _) = two_arcs(&mut s, 80.0);
        let before = s.entity_count();
        let err = s
            .add_fillet(Some(id1), raw(2.0, 0.0), Some(id2), raw(0.0, 4.0), 0.2)
            .unwrap_err();
        assert_eq!(err, failed());
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn a_kept_corner_point_is_held_on_both_inputs() {
        // A third line also ends at B: B stays and gets a point-on-curve coincidence with
        // each input; the inputs take the fillet's points.
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let ab = s
            .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
            .expect("AB");
        let b = curve(&s, ab).point_refs[1];
        let d = s.add_raw_point(p(5.0, 4.0));
        let bd = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p(5.0, 1.0), p(5.0, 4.0))),
            vec![b, d],
        );
        let other = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p(5.0, 1.0), p(8.0, 0.0))),
            vec![b],
        );
        let fillet = s
            .add_fillet(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2)
            .expect("fillet");
        assert_near(point(&s, b), p(5.0, 1.0), 0.0);
        assert!(curve(&s, other).point_refs.contains(&b));
        assert!(!curve(&s, ab).point_refs.contains(&b));
        let coincident: Vec<(EntityId, EntityId)> = s
            .constraints()
            .iter()
            .filter_map(|c| match c {
                GeometricConstraint::Coincident { first, second } => Some((*first, *second)),
                _ => None,
            })
            .collect();
        assert_eq!(coincident, vec![(b, ab), (b, bd)]);
        assert_eq!(tangents(&s), vec![(fillet, ab), (fillet, bd)]);
    }

    #[test]
    fn trimmed_inputs_lose_midpoint_and_line_equal_constraints() {
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let ab = s
            .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
            .expect("AB");
        let b = curve(&s, ab).point_refs[1];
        let d = s.add_raw_point(p(5.0, 4.0));
        let bd = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p(5.0, 1.0), p(5.0, 4.0))),
            vec![b, d],
        );
        let m = s.add_raw_point(p(3.0, 1.0));
        let spare = s
            .add_line_by_two_points(Some(raw(0.0, 9.0)), Some(raw(4.0, 9.0)))
            .expect("spare");
        s.constraints
            .push(GeometricConstraint::MidPoint { line: ab, point: m });
        s.constraints.push(GeometricConstraint::Equal {
            first: ab,
            second: spare,
        });
        s.constraints
            .push(GeometricConstraint::Horizontal { line: ab });
        s.add_fillet(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2)
            .expect("fillet");
        assert!(!s.constraints().iter().any(|c| matches!(
            c,
            GeometricConstraint::MidPoint { .. } | GeometricConstraint::Equal { .. }
        )));
        assert!(
            s.constraints()
                .iter()
                .any(|c| matches!(c, GeometricConstraint::Horizontal { line } if *line == ab))
        );
    }

    #[test]
    fn unsupported_pairs_and_impossible_fillets_fail() {
        let mut s = Sketch::new("Fillet", cw_math::Matrix4::IDENTITY);
        let (ab, _, _) = line_and_arc(&mut s);
        let circle = s
            .add_circle_by_center_radius(Some(raw(9.0, 9.0)), 1.0)
            .expect("circle");
        let before = s.entity_count();
        assert_eq!(
            s.add_fillet(Some(ab), raw(1.0, 1.0), Some(circle), raw(9.0, 10.0), 0.2)
                .unwrap_err(),
            failed()
        );
        // A line that misses the arc's circle.
        let far = s
            .add_line_by_two_points(Some(raw(0.0, 7.0)), Some(raw(6.0, 7.0)))
            .expect("far");
        let (_, bt, _) = line_and_arc(&mut s);
        let before_far = s.entity_count();
        assert_eq!(
            s.add_fillet(Some(far), raw(0.0, 7.0), Some(bt), raw(3.0, 3.0), 0.2)
                .unwrap_err(),
            failed()
        );
        assert_eq!(s.entity_count(), before_far);
        // The radius floor and the same curve twice.
        assert_eq!(
            s.add_fillet(Some(ab), raw(1.0, 1.0), Some(bt), raw(3.0, 3.0), 1e-6)
                .unwrap_err(),
            failed()
        );
        assert_eq!(
            s.add_fillet(Some(ab), raw(1.0, 1.0), Some(ab), raw(5.0, 1.0), 0.2)
                .unwrap_err(),
            failed()
        );
        assert!(s.entity_count() >= before);
    }
}

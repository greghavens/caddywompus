//! The rest of the SKETCH tab that the sketch layer can do: arcs, the ellipse, the conic,
//! fit-point and control-point splines, the five slots and text as click tools; the
//! sketch fillet, the three chamfers, the blend curve, offset, sketch scale, the
//! 2-tangent and 3-tangent circles and the coincident, collinear and equal constraints
//! on the selected curves; and Trim and Break as clicks on a curve. Project and
//! Intersect bring body edges and the body's section by the sketch plane into the sketch.

use cw_design::geometry::{SketchCurve, SketchPlane};
use cw_design::sketch_edits::{SketchCurveInput, SketchEdit};
use cw_design::sketch_geometry::{SketchConstraint, SketchPointRef};
use eframe::egui;

use crate::modeling::SketchTool;
use crate::shell::Shell;
use crate::viewport::ViewRect;

/// The commands this module runs.
pub const IDS: [&str; 37] = [
    "ArcThreePoint",
    "ArcCenterTwoPoint",
    "ArcTangent",
    "CircleElipse",
    "ConicCurveCmd",
    "DrawSpline",
    "DrawCVMSpline3D",
    "DrawCVMSpline5D",
    "ShapeSlotCenterToCenter",
    "ShapeSlotOverall",
    "ShapeSlotCenterPoint",
    "ShapeArcSlotThreePoint",
    "ShapeArcSlotCenterTwoPoint",
    "MTextCmd",
    "FilletSketchCmd",
    "ChamferSketchEqualDistance",
    "ChamferSketchDistanceDistance",
    "ChamferSketchDistanceAngle",
    "BlendG1CurveSketchCmd",
    "Offset",
    "SketchScaleCmd",
    "CircleTanTanRadius",
    "CircleThreeTangent",
    "ConstraintCoincident",
    "ConstraintCollinear",
    "ConstraintEqual",
    "TrimSketchCmd",
    "BreakSketchCmd",
    "ProjectNewCmd",
    "Include3DGeometry",
    "IntersectCmd",
    "IntersectionCurve",
    "ProjectToSurface",
    "SketchAutoConstrainAndFinish",
    "FitCurvesToSectionCommand",
    "SketchIsoparametricCurve",
    "SpunProfileCmd",
];

/// The click tool of each command that draws by clicks.
#[must_use]
pub fn tool_of(id: &str) -> Option<SketchTool> {
    Some(match id {
        "ArcThreePoint" => SketchTool::ThreePointArc,
        "ArcCenterTwoPoint" => SketchTool::CenterArc,
        "ArcTangent" => SketchTool::TangentArc,
        "CircleElipse" => SketchTool::Ellipse,
        "ConicCurveCmd" => SketchTool::Conic,
        "DrawSpline" => SketchTool::FitSpline,
        "DrawCVMSpline3D" => SketchTool::ControlSpline(3),
        "DrawCVMSpline5D" => SketchTool::ControlSpline(5),
        "ShapeSlotCenterToCenter" => SketchTool::CenterToCenterSlot,
        "ShapeSlotOverall" => SketchTool::OverallSlot,
        "ShapeSlotCenterPoint" => SketchTool::CenterPointSlot,
        "ShapeArcSlotThreePoint" => SketchTool::ThreePointArcSlot,
        "ShapeArcSlotCenterTwoPoint" => SketchTool::CenterPointArcSlot,
        "MTextCmd" => SketchTool::Text,
        _ => return None,
    })
}

/// The rho of a new conic.
const CONIC_RHO: f64 = 0.5;

type P = [f64; 2];

/// A curve by creation index and the sketch point it is picked at.
type Picked = (usize, P);

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}
fn scale(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k]
}
fn len(a: P) -> f64 {
    a[0].hypot(a[1])
}
fn unit(a: P) -> Option<P> {
    let l = len(a);
    (l > 1e-12).then(|| scale(a, 1.0 / l))
}
fn left(a: P) -> P {
    [-a[1], a[0]]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn z(p: P) -> [f64; 3] {
    [p[0], p[1], 0.0]
}
fn angle(p: P, c: P) -> f64 {
    (p[1] - c[1]).atan2(p[0] - c[0])
}
/// The counterclockwise turn from angle `a` to angle `b`, in [0, 2π).
fn ccw(a: f64, b: f64) -> f64 {
    (b - a).rem_euclid(std::f64::consts::TAU)
}
fn at(c: P, r: f64, a: f64) -> P {
    [c[0] + r * a.cos(), c[1] + r * a.sin()]
}

/// The centre of the circle through three points.
fn circumcenter(a: P, b: P, c: P) -> Option<P> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() <= 1e-12 {
        return None;
    }
    let s = |p: P| p[0] * p[0] + p[1] * p[1];
    Some([
        (s(a) * (b[1] - c[1]) + s(b) * (c[1] - a[1]) + s(c) * (a[1] - b[1])) / d,
        (s(a) * (c[0] - b[0]) + s(b) * (a[0] - c[0]) + s(c) * (b[0] - a[0])) / d,
    ])
}

/// A counterclockwise arc about `c` from angle `a0` turning `sweep`.
fn arc(c: P, r: f64, a0: f64, sweep: f64) -> SketchCurveInput {
    SketchCurveInput::ArcCenterStartSweep {
        center: z(c),
        start: z(at(c, r, a0)),
        sweep,
    }
}

/// The arc from `a` to `b` through `m`: its centre, radius, start angle and
/// counterclockwise sweep.
fn arc_through(a: P, b: P, m: P) -> Option<(P, f64, f64, f64)> {
    let c = circumcenter(a, b, m)?;
    let r = len(sub(a, c));
    let (aa, ab, am) = (angle(a, c), angle(b, c), angle(m, c));
    // Counterclockwise from a to b passes m, or the arc runs counterclockwise from b.
    if ccw(aa, am) <= ccw(aa, ab) {
        Some((c, r, aa, ccw(aa, ab)))
    } else {
        Some((c, r, ab, ccw(ab, aa)))
    }
}

/// A straight slot between two centres with a half width.
fn straight_slot(c1: P, c2: P, w: f64) -> Option<Vec<SketchCurveInput>> {
    let u = unit(sub(c2, c1))?;
    if w <= 1e-12 {
        return None;
    }
    let n = scale(left(u), w);
    let (a, b, c, d) = (add(c1, n), add(c2, n), sub(c2, n), sub(c1, n));
    let base = u[1].atan2(u[0]);
    Some(vec![
        SketchCurveInput::Line {
            start: z(d),
            end: z(c),
        },
        arc(
            c2,
            w,
            base - std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI,
        ),
        SketchCurveInput::Line {
            start: z(b),
            end: z(a),
        },
        arc(
            c1,
            w,
            base + std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI,
        ),
    ])
}

/// An arc slot about `o`: the centre arc of radius `r` from angle `a0` turning `sweep`,
/// with a half width `w`.
fn arc_slot(o: P, r: f64, a0: f64, sweep: f64, w: f64) -> Option<Vec<SketchCurveInput>> {
    if w <= 1e-12 || w >= r || sweep <= 1e-9 {
        return None;
    }
    let a1 = a0 + sweep;
    let (ea, eb) = (at(o, r, a0), at(o, r, a1));
    Some(vec![
        arc(o, r + w, a0, sweep),
        // The cap at the end runs outward round the front, the one at the start round
        // the back, both counterclockwise about their centre.
        arc(eb, w, a1, std::f64::consts::PI),
        arc(o, r - w, a0, sweep),
        arc(ea, w, a0 + std::f64::consts::PI, std::f64::consts::PI),
    ])
}

/// The distance from `p` to the line through `a` and `b`.
fn line_distance(p: P, a: P, b: P) -> Option<f64> {
    let u = unit(sub(b, a))?;
    Some(dot(sub(p, a), left(u)).abs())
}

/// The curves a click tool makes from its points (the last may be the pointer), or
/// `None` while the points do not yet make one. `tangent` is the direction a tangent
/// arc leaves its start in.
#[must_use]
pub fn tool_curves(tool: SketchTool, p: &[P], tangent: Option<P>) -> Option<Vec<SketchCurveInput>> {
    Some(match (tool, p) {
        (SketchTool::ThreePointArc, [a, b, m]) => {
            let (c, r, a0, sweep) = arc_through(*a, *b, *m)?;
            vec![arc(c, r, a0, sweep)]
        }
        (SketchTool::CenterArc, [c, s, e]) => {
            let r = len(sub(*s, *c));
            if r <= 1e-12 {
                return None;
            }
            let (a0, a1) = (angle(*s, *c), angle(*e, *c));
            vec![arc(*c, r, a0, ccw(a0, a1))]
        }
        (SketchTool::TangentArc, [s, e]) => {
            let t = tangent.and_then(unit).unwrap_or([1.0, 0.0]);
            let n = left(t);
            let d = sub(*e, *s);
            let k = dot(d, n);
            if k.abs() <= 1e-12 {
                return Some(vec![SketchCurveInput::Line {
                    start: z(*s),
                    end: z(*e),
                }]);
            }
            let r = dot(d, d) / (2.0 * k);
            let c = add(*s, scale(n, r));
            let (as_, ae) = (angle(*s, c), angle(*e, c));
            // A centre on the left turns counterclockwise from the start.
            if r > 0.0 {
                vec![arc(c, r.abs(), as_, ccw(as_, ae))]
            } else {
                vec![arc(c, r.abs(), ae, ccw(ae, as_))]
            }
        }
        (SketchTool::Ellipse, [c, m, q]) => {
            let a = len(sub(*m, *c));
            let u = unit(sub(*m, *c))?;
            let d = sub(*q, *c);
            let (x, y) = (dot(d, u), dot(d, left(u)));
            if a <= 1e-12 || x.abs() >= a || y.abs() <= 1e-12 {
                return None;
            }
            vec![SketchCurveInput::Ellipse {
                center: z(*c),
                major: z(*m),
                point: z(*q),
            }]
        }
        (SketchTool::Conic, [s, e, apex]) => vec![SketchCurveInput::Conic {
            start: z(*s),
            end: z(*e),
            apex: z(*apex),
            rho: CONIC_RHO,
        }],
        (SketchTool::FitSpline, pts) if pts.len() >= 2 => vec![SketchCurveInput::FittedSpline {
            points: pts.iter().map(|q| z(*q)).collect(),
        }],
        (SketchTool::ControlSpline(degree), pts) if pts.len() > degree as usize => {
            vec![SketchCurveInput::ControlPointSpline {
                points: pts.iter().map(|q| z(*q)).collect(),
                degree,
            }]
        }
        (SketchTool::CenterToCenterSlot, [c1, c2, q]) => {
            straight_slot(*c1, *c2, line_distance(*q, *c1, *c2)?)?
        }
        (SketchTool::OverallSlot, [e1, e2, q]) => {
            let w = line_distance(*q, *e1, *e2)?;
            let u = unit(sub(*e2, *e1))?;
            if len(sub(*e2, *e1)) <= 2.0 * w {
                return None;
            }
            straight_slot(add(*e1, scale(u, w)), sub(*e2, scale(u, w)), w)?
        }
        (SketchTool::CenterPointSlot, [m, c2, q]) => {
            let c1 = sub(scale(*m, 2.0), *c2);
            straight_slot(c1, *c2, line_distance(*q, c1, *c2)?)?
        }
        (SketchTool::ThreePointArcSlot, [a, b, m, q]) => {
            let (o, r, a0, sweep) = arc_through(*a, *b, *m)?;
            arc_slot(o, r, a0, sweep, (len(sub(*q, o)) - r).abs())?
        }
        (SketchTool::CenterPointArcSlot, [o, s, e, q]) => {
            let r = len(sub(*s, *o));
            let (a0, a1) = (angle(*s, *o), angle(*e, *o));
            arc_slot(*o, r, a0, ccw(a0, a1), (len(sub(*q, *o)) - r).abs())?
        }
        _ => return None,
    })
}

/// Points along curves, for the rubber band.
#[must_use]
pub fn preview_points(curves: &[SketchCurveInput]) -> Vec<Vec<P>> {
    let steps = 32;
    let xy = |p: [f64; 3]| [p[0], p[1]];
    let circular = |center: P, r: f64, a: f64, sweep: f64| {
        (0..=steps)
            .map(|i| at(center, r, a + sweep * f64::from(i) / f64::from(steps)))
            .collect::<Vec<_>>()
    };
    curves
        .iter()
        .map(|c| match c {
            SketchCurveInput::Line { start, end } => vec![xy(*start), xy(*end)],
            SketchCurveInput::TwoPointCircle { points } => {
                let [a, b] = points.map(xy);
                let center = scale(add(a, b), 0.5);
                circular(
                    center,
                    len(sub(a, center)),
                    angle(a, center),
                    std::f64::consts::TAU,
                )
            }
            SketchCurveInput::ThreePointCircle { points } => {
                let [a, b, c] = points.map(xy);
                circumcenter(a, b, c).map_or_else(Vec::new, |center| {
                    circular(
                        center,
                        len(sub(a, center)),
                        angle(a, center),
                        std::f64::consts::TAU,
                    )
                })
            }
            SketchCurveInput::ThreePointArc { points } => {
                let [start, middle, end] = points.map(xy);
                arc_through(start, end, middle).map_or_else(Vec::new, |(center, r, a, sweep)| {
                    circular(center, r, a, sweep)
                })
            }
            // Shared inputs come from the live sketch. The rubber band has
            // only transient coordinates, so omit unresolved entity handles.
            SketchCurveInput::SharedLine {
                points:
                    [
                        cw_design::sketch_edits::SketchPointInput::Position(a),
                        cw_design::sketch_edits::SketchPointInput::Position(b),
                    ],
            } => vec![xy(*a), xy(*b)],
            SketchCurveInput::SharedLine { .. } | SketchCurveInput::SharedCircle { .. } => {
                Vec::new()
            }
            SketchCurveInput::ArcCenterStartSweep {
                center,
                start,
                sweep,
            } => {
                let c = [center[0], center[1]];
                let s = [start[0], start[1]];
                let (r, a0) = (len(sub(s, c)), angle(s, c));
                circular(c, r, a0, *sweep)
            }
            SketchCurveInput::ArcCenterStartEnd { center, start, end } => {
                let c = [center[0], center[1]];
                let (s, e) = ([start[0], start[1]], [end[0], end[1]]);
                let (r, a0) = (len(sub(s, c)), angle(s, c));
                let sweep = ccw(a0, angle(e, c));
                circular(c, r, a0, sweep)
            }
            SketchCurveInput::Ellipse {
                center,
                major,
                point,
            } => {
                let c = [center[0], center[1]];
                let m = sub([major[0], major[1]], c);
                let a = len(m);
                let Some(u) = unit(m) else {
                    return Vec::new();
                };
                let d = sub([point[0], point[1]], c);
                let (x, y) = (dot(d, u), dot(d, left(u)));
                let b = y.abs() / (1.0 - (x / a).powi(2)).max(1e-12).sqrt();
                (0..=steps * 2)
                    .map(|i| {
                        let t = std::f64::consts::TAU * f64::from(i) / f64::from(steps * 2);
                        add(c, add(scale(u, a * t.cos()), scale(left(u), b * t.sin())))
                    })
                    .collect()
            }
            SketchCurveInput::Conic {
                start, end, apex, ..
            } => {
                // The rational quadratic through the start and end with the apex weighted
                // by rho / (1 - rho).
                let w = CONIC_RHO / (1.0 - CONIC_RHO);
                let (s, e, a) = ([start[0], start[1]], [end[0], end[1]], [apex[0], apex[1]]);
                (0..=steps)
                    .map(|i| {
                        let t = f64::from(i) / f64::from(steps);
                        let (b0, b1, b2) = ((1.0 - t).powi(2), 2.0 * t * (1.0 - t) * w, t * t);
                        let d = b0 + b1 + b2;
                        scale(add(add(scale(s, b0), scale(a, b1)), scale(e, b2)), 1.0 / d)
                    })
                    .collect()
            }
            SketchCurveInput::FittedSpline { points }
            | SketchCurveInput::ControlPointSpline { points, .. } => {
                points.iter().map(|p| [p[0], p[1]]).collect()
            }
            SketchCurveInput::Text { position, .. } => vec![[position[0], position[1]]],
        })
        .collect()
}

/// A dialog of a selection edit.
#[derive(Clone, Debug, PartialEq)]
pub struct EditDialog {
    /// The command.
    pub id: &'static str,
    /// The value fields, as typed.
    pub values: Vec<String>,
}

/// The fields of each edit dialog: label and starting value.
fn fields(id: &str) -> &'static [(&'static str, &'static str)] {
    match id {
        "FilletSketchCmd" => &[("Radius", "0")],
        "ChamferSketchEqualDistance" => &[("Distance", "0")],
        "ChamferSketchDistanceDistance" => &[("Distance 1", "0"), ("Distance 2", "0")],
        "ChamferSketchDistanceAngle" => &[("Distance", "0"), ("Angle", "45 deg")],
        "Offset" => &[("Offset position", "0")],
        "SketchScaleCmd" => &[("Scale Factor", "1")],
        "CircleTanTanRadius" => &[("Radius", "0")],
        "MTextCmd" => &[("Text", ""), ("Height", "0.5")],
        _ => &[],
    }
}

/// What a selection edit takes.
fn selects(id: &str) -> &'static str {
    match id {
        "FilletSketchCmd" | "BlendG1CurveSketchCmd" => "two curves",
        "ChamferSketchEqualDistance"
        | "ChamferSketchDistanceDistance"
        | "ChamferSketchDistanceAngle"
        | "CircleTanTanRadius"
        | "ConstraintCollinear" => "two lines",
        "CircleThreeTangent" => "three lines",
        "ConstraintCoincident" | "ConstraintEqual" => "two curves",
        "Offset" | "SketchScaleCmd" => "curves",
        "ProjectNewCmd" | "Include3DGeometry" | "ProjectToSurface" => "body edges or faces",
        "IntersectCmd" | "IntersectionCurve" => "bodies or faces",
        _ => "",
    }
}

/// The ends of a curve shape.
fn ends(shape: &SketchCurve) -> Option<(P, P)> {
    match shape {
        SketchCurve::Line { start, end } => Some((*start, *end)),
        SketchCurve::Polyline(points) => Some((*points.first()?, *points.last()?)),
        SketchCurve::Circle { .. } => None,
    }
}

/// The points two curves are picked at for an edit at the corner they share: for each,
/// a point a quarter of the way in from the end nearest the other curve.
fn corner_points(a: &SketchCurve, b: &SketchCurve) -> Option<(P, P, bool, bool)> {
    let (a0, a1) = ends(a)?;
    let (b0, b1) = ends(b)?;
    let pairs = [
        (a0, b0, true, true),
        (a0, b1, true, false),
        (a1, b0, false, true),
        (a1, b1, false, false),
    ];
    let (_, _, sa, sb) = pairs
        .iter()
        .copied()
        .min_by(|x, y| len(sub(x.0, x.1)).total_cmp(&len(sub(y.0, y.1))))?;
    let inside = |s: P, e: P, from_start: bool| {
        if from_start {
            add(s, scale(sub(e, s), 0.25))
        } else {
            add(e, scale(sub(s, e), 0.25))
        }
    };
    Some((inside(a0, a1, sa), inside(b0, b1, sb), sa, sb))
}

/// The point where two lines meet.
fn meet(a: (P, P), b: (P, P)) -> Option<P> {
    let (d1, d2) = (sub(a.1, a.0), sub(b.1, b.0));
    let den = d1[0] * d2[1] - d1[1] * d2[0];
    if den.abs() <= 1e-12 {
        return None;
    }
    let t = ((b.0[0] - a.0[0]) * d2[1] - (b.0[1] - a.0[1]) * d2[0]) / den;
    Some(add(a.0, scale(d1, t)))
}

/// The direction a tangent arc leaves a sketch point in: along the line or arc that ends
/// there.
fn tangent_at(shapes: &[SketchCurve], p: P, tol: f64) -> Option<P> {
    shapes.iter().find_map(|s| match s {
        SketchCurve::Line { start, end } if len(sub(*end, p)) <= tol => unit(sub(*end, *start)),
        SketchCurve::Line { start, end } if len(sub(*start, p)) <= tol => unit(sub(*start, *end)),
        SketchCurve::Polyline(pts) if pts.len() >= 2 => {
            let (n, last) = (pts.len(), pts[pts.len() - 1]);
            if len(sub(last, p)) <= tol {
                unit(sub(last, pts[n - 2]))
            } else if len(sub(pts[0], p)) <= tol {
                unit(sub(pts[0], pts[1]))
            } else {
                None
            }
        }
        _ => None,
    })
}

/// The distance from a sketch point to a curve shape.
fn distance_to(shape: &SketchCurve, p: P) -> f64 {
    let seg = |a: P, b: P| {
        let d = sub(b, a);
        let l2 = dot(d, d);
        let t = if l2 <= 1e-24 {
            0.0
        } else {
            (dot(sub(p, a), d) / l2).clamp(0.0, 1.0)
        };
        len(sub(p, add(a, scale(d, t))))
    };
    match shape {
        SketchCurve::Line { start, end } => seg(*start, *end),
        SketchCurve::Circle { center, radius } => (len(sub(p, *center)) - radius).abs(),
        SketchCurve::Polyline(pts) => pts
            .windows(2)
            .map(|w| seg(w[0], w[1]))
            .fold(f64::INFINITY, f64::min),
    }
}

/// Turns model-space edge points into sketch curves on a plane: a straight run is a
/// line, a closed run equally far from its centre a circle, anything else a fit-point
/// spline through the points.
fn edge_curves(plane: &SketchPlane, runs: &[Vec<[f64; 3]>]) -> Vec<SketchCurveInput> {
    let mut out = Vec::new();
    for run in runs {
        let mut pts: Vec<P> = run.iter().map(|p| plane.to_sketch(*p)).collect();
        pts.dedup_by(|a, b| len(sub(*a, *b)) <= 1e-9);
        if pts.len() < 2 {
            continue;
        }
        let (first, last) = (pts[0], pts[pts.len() - 1]);
        let closed = pts.len() > 3 && len(sub(first, last)) <= 1e-7;
        if closed {
            let body = &pts[..pts.len() - 1];
            #[allow(clippy::cast_precision_loss)]
            let c = scale(
                body.iter().fold([0.0, 0.0], |s, q| add(s, *q)),
                1.0 / body.len() as f64,
            );
            let r = len(sub(first, c));
            if r > 1e-9 && body.iter().all(|q| (len(sub(*q, c)) - r).abs() <= r * 1e-3) {
                out.push(SketchCurveInput::ArcCenterStartSweep {
                    center: z(c),
                    start: z(first),
                    sweep: std::f64::consts::TAU,
                });
                continue;
            }
        }
        let straight = unit(sub(last, first)).is_some_and(|u| {
            pts.iter()
                .all(|q| dot(sub(*q, first), left(u)).abs() <= 1e-7)
        });
        if straight || pts.len() == 2 {
            out.push(SketchCurveInput::Line {
                start: z(first),
                end: z(last),
            });
        } else {
            out.push(SketchCurveInput::FittedSpline {
                points: pts.iter().map(|q| z(*q)).collect(),
            });
        }
    }
    out
}

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_sketch_tool_command(&mut self, id: &str) -> bool {
        let Some(id) = IDS.iter().copied().find(|i| *i == id) else {
            return false;
        };
        let label = crate::labels::label(id);
        match id {
            "SketchAutoConstrainAndFinish" => {
                // The sketch layer adds no constraints by itself, so the sketch finishes.
                self.finish_sketch();
                return true;
            }
            "FitCurvesToSectionCommand" | "SketchIsoparametricCurve" | "SpunProfileCmd" => {
                self.status = format!("{label}: the sketch layer cannot make these curves yet");
                return true;
            }
            _ => {}
        }
        let Some(session) = self.sketch.as_mut() else {
            if let Some(tool) = tool_of(id) {
                self.pending_tool = Some(tool);
                self.feature_dialog = Some(crate::modeling::FeatureDialog::CreateSketch);
            } else {
                self.status = format!("{label}: edit a sketch first");
            }
            return true;
        };
        if let Some(tool) = tool_of(id) {
            session.tool = Some(tool);
            session.points.clear();
            self.click_edit = None;
            if tool == SketchTool::Text {
                self.sketch_edit = Some(EditDialog {
                    id,
                    values: fields(id).iter().map(|f| f.1.to_owned()).collect(),
                });
            }
            return true;
        }
        match id {
            "TrimSketchCmd" | "BreakSketchCmd" => {
                session.tool = None;
                self.click_edit = Some(id);
            }
            "ConstraintCoincident"
            | "ConstraintCollinear"
            | "ConstraintEqual"
            | "CircleThreeTangent"
            | "BlendG1CurveSketchCmd"
            | "ProjectNewCmd"
            | "Include3DGeometry"
            | "ProjectToSurface"
            | "IntersectCmd"
            | "IntersectionCurve" => self.apply_sketch_edit(id, &[]),
            _ => {
                self.sketch_edit = Some(EditDialog {
                    id,
                    values: fields(id).iter().map(|f| f.1.to_owned()).collect(),
                });
            }
        }
        true
    }

    /// The direction a tangent arc starting at `p` leaves in.
    pub(crate) fn tangent_for(&self, p: P, rect: ViewRect) -> Option<P> {
        let session = self.sketch.as_ref()?;
        let doc = self.app.documents.active()?;
        let shapes = doc.design().sketch_shapes(session.sketch).ok()?;
        let tol =
            crate::viewport::PICK_TOLERANCE * 2.0 * crate::viewport::pixel_size(&doc.camera, rect);
        tangent_at(&shapes.curves, p, tol)
    }

    /// Text placed at a sketch point with the Text dialog's values.
    pub(crate) fn text_input(&self, p: P) -> Option<SketchCurveInput> {
        let dialog = self.sketch_edit.as_ref().filter(|d| d.id == "MTextCmd")?;
        let text = dialog.values.first()?.clone();
        let height = self.length_cm(dialog.values.get(1)?)?;
        (!text.trim().is_empty()).then_some(SketchCurveInput::Text {
            text,
            height,
            position: z(p),
        })
    }

    /// A Trim or Break click at a sketch point: the edit on the curve nearest the point
    /// within the pick tolerance. Returns whether a click edit is active.
    pub(crate) fn click_edit_at(&mut self, rect: ViewRect, p: P) -> bool {
        let Some(id) = self.click_edit else {
            return false;
        };
        let (Some(session), Some(doc)) = (self.sketch.as_ref(), self.app.documents.active()) else {
            return true;
        };
        let key = session.sketch;
        let tol =
            crate::viewport::PICK_TOLERANCE * 2.0 * crate::viewport::pixel_size(&doc.camera, rect);
        let Ok(shapes) = doc.design().sketch_shapes(key) else {
            return true;
        };
        let nearest = shapes
            .curves
            .iter()
            .enumerate()
            .filter(|(_, s)| !matches!(s, SketchCurve::Polyline(pts) if pts.is_empty()))
            .map(|(i, s)| (i, distance_to(s, p)))
            .filter(|(_, d)| *d <= tol)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((curve, _)) = nearest else {
            return true;
        };
        let edit = if id == "TrimSketchCmd" {
            SketchEdit::Trim { curve, point: z(p) }
        } else {
            SketchEdit::Break { curve, point: z(p) }
        };
        if let Some(doc) = self.app.documents.active_mut()
            && let Err(e) = doc
                .design_mut()
                .edit_sketch(key, edit, &crate::labels::label(id))
        {
            self.status = format!("{}: {}", crate::labels::label(id), e.message());
        }
        true
    }

    /// A length as typed, in centimetres (a bare number is in the design's unit).
    fn length_cm(&self, text: &str) -> Option<f64> {
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let t = text.trim();
        let expr = if t.parse::<f64>().is_ok() {
            format!("{t} {unit}")
        } else {
            t.to_owned()
        };
        self.app
            .documents
            .active()?
            .design()
            .evaluate_expression(&expr, "cm")
            .ok()
    }

    /// The model-space points of the selected body edges, and of the edges round the
    /// selected body faces.
    fn selected_edge_runs(&mut self) -> Vec<Vec<[f64; 3]>> {
        let meshes = self.body_meshes();
        let bodies = self.solid_bodies_cached();
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let mut runs = Vec::new();
        for s in doc.selection.iter() {
            let id = s.entity.id();
            if let Some(rest) = id.strip_prefix("edge:") {
                let mut parts = rest.split(':').filter_map(|v| v.parse::<usize>().ok());
                if let (Some(body), Some(edge)) = (parts.next(), parts.next()) {
                    for (k, pts) in meshes.edges.iter().enumerate() {
                        if meshes.edge_bodies[k] == body && meshes.edge_ids[k] == edge {
                            runs.push(pts.iter().map(|p| [p.x, p.y, p.z]).collect());
                        }
                    }
                }
            } else if let Some(rest) = id.strip_prefix("face:") {
                let mut parts = rest.split(':').filter_map(|v| v.parse::<usize>().ok());
                if let (Some(body), Some(face)) = (parts.next(), parts.next()) {
                    runs.extend(crate::bodies::face_edge_runs(&bodies, body, face));
                }
            }
        }
        runs
    }

    /// The bodies the canvas shows, in the order the selection numbers them.
    fn solid_bodies_cached(&mut self) -> std::rc::Rc<Vec<cw_brep::BRepBody>> {
        let _ = self.body_meshes();
        self.meshes
            .as_ref()
            .map(|m| m.0.clone())
            .unwrap_or_default()
    }

    /// The bodies the selection names (a selected face or edge names its body).
    fn selected_body_indexes(&self) -> Vec<usize> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let mut out: Vec<usize> = doc
            .selection
            .iter()
            .filter_map(|s| {
                let id = s.entity.id();
                let rest = id
                    .strip_prefix("face:")
                    .or_else(|| id.strip_prefix("edge:"))
                    .or_else(|| id.strip_prefix("body:"))?;
                rest.split(':').next()?.parse().ok()
            })
            .collect();
        out.dedup();
        out
    }

    /// Runs a selection edit with its dialog values; an error message on failure.
    pub(crate) fn apply_sketch_edit(&mut self, id: &'static str, values: &[String]) {
        let label = crate::labels::label(id);
        let result = self.sketch_edit_result(id, values);
        match result {
            Ok(()) => {
                if let Some(doc) = self.app.documents.active_mut() {
                    doc.selection.clear();
                }
                self.sketch_edit = None;
            }
            Err(m) => self.status = format!("{label}: {m}"),
        }
    }

    fn sketch_edit_result(&mut self, id: &'static str, values: &[String]) -> Result<(), String> {
        let key = self
            .sketch
            .as_ref()
            .map(|s| s.sketch)
            .ok_or_else(|| "edit a sketch first".to_owned())?;
        let plane = self.sketch.as_ref().map(|s| s.plane).unwrap_or_default();
        let curves = self.selected_curves();
        let shapes = self.curve_shapes(&curves);
        let want = || format!("select {}", selects(id));
        let value = |i: usize| -> Result<f64, String> {
            values
                .get(i)
                .and_then(|t| self.length_cm(t))
                .ok_or_else(|| "enter a value".to_owned())
        };
        let angle = |i: usize| -> Result<f64, String> {
            values
                .get(i)
                .and_then(|t| t.trim().trim_end_matches("deg").trim().parse::<f64>().ok())
                .map(f64::to_radians)
                .ok_or_else(|| "enter an angle".to_owned())
        };
        let lines: Vec<(usize, (P, P))> = shapes
            .iter()
            .filter_map(|(i, s)| match s {
                SketchCurve::Line { start, end } => Some((*i, (*start, *end))),
                _ => None,
            })
            .collect();
        enum Do {
            Edit(SketchEdit),
            Curves(Vec<SketchCurveInput>),
            Constraint(SketchConstraint),
        }
        let pair = || -> Result<[Picked; 2], String> {
            match shapes.as_slice() {
                [(i, a), (j, b)] => {
                    let (pa, pb, _, _) = corner_points(a, b).ok_or_else(want)?;
                    Ok([(*i, pa), (*j, pb)])
                }
                _ => Err(want()),
            }
        };
        let action = match id {
            "FilletSketchCmd" => {
                let [a, b] = pair()?;
                Do::Edit(SketchEdit::Fillet {
                    curves: [(a.0, z(a.1)), (b.0, z(b.1))],
                    radius: value(0)?,
                })
            }
            "ChamferSketchEqualDistance" | "ChamferSketchDistanceDistance" => {
                if lines.len() != 2 {
                    return Err(want());
                }
                let [a, b] = pair()?;
                let one = value(0)?;
                let two = if id == "ChamferSketchEqualDistance" {
                    one
                } else {
                    value(1)?
                };
                Do::Edit(SketchEdit::DistanceChamfer {
                    lines: [(a.0, z(a.1)), (b.0, z(b.1))],
                    one,
                    two,
                })
            }
            "ChamferSketchDistanceAngle" => {
                if lines.len() != 2 {
                    return Err(want());
                }
                let [a, b] = pair()?;
                Do::Edit(SketchEdit::AngleChamfer {
                    lines: [(a.0, z(a.1)), (b.0, z(b.1))],
                    distance: value(0)?,
                    angle: angle(1)?,
                })
            }
            "BlendG1CurveSketchCmd" => {
                let [a, b] = pair()?;
                Do::Edit(SketchEdit::Blend {
                    curves: [(a.0, z(a.1)), (b.0, z(b.1))],
                    curvature: false,
                })
            }
            "Offset" => {
                let Some((_, first)) = shapes.first() else {
                    return Err(want());
                };
                // The offset starts from a point on the first curve; its sign picks the
                // side.
                let base = match first {
                    SketchCurve::Line { start, end } => scale(add(*start, *end), 0.5),
                    SketchCurve::Circle { center, radius } => add(*center, [*radius, 0.0]),
                    SketchCurve::Polyline(p) => *p.first().ok_or_else(want)?,
                };
                Do::Edit(SketchEdit::Offset {
                    curves: curves.clone(),
                    distance: value(0)?,
                    base: z(base),
                })
            }
            "SketchScaleCmd" => {
                if curves.is_empty() {
                    return Err(want());
                }
                let factor = values
                    .first()
                    .and_then(|t| t.trim().parse::<f64>().ok())
                    .filter(|f| *f > 0.0)
                    .ok_or_else(|| "enter a scale factor above 0".to_owned())?;
                Do::Edit(SketchEdit::Scale {
                    curves: curves.clone(),
                    origin: [0.0; 3],
                    factor,
                })
            }
            "CircleTanTanRadius" => {
                let [(_, l1), (_, l2)] = lines.as_slice() else {
                    return Err(want());
                };
                let r = value(0)?;
                let x = meet(*l1, *l2).ok_or_else(|| "the lines are parallel".to_owned())?;
                let far = |l: (P, P)| {
                    if len(sub(l.0, x)) > len(sub(l.1, x)) {
                        l.0
                    } else {
                        l.1
                    }
                };
                let (u1, u2) = (
                    unit(sub(far(*l1), x)).ok_or_else(want)?,
                    unit(sub(far(*l2), x)).ok_or_else(want)?,
                );
                let bis = unit(add(u1, u2)).ok_or_else(want)?;
                let half = (dot(u1, u2).clamp(-1.0, 1.0).acos() / 2.0).sin();
                if half <= 1e-9 || r <= 0.0 {
                    return Err("enter a radius above 0".to_owned());
                }
                let c = add(x, scale(bis, r / half));
                Do::Curves(vec![SketchCurveInput::ArcCenterStartSweep {
                    center: z(c),
                    start: z(add(c, [r, 0.0])),
                    sweep: std::f64::consts::TAU,
                }])
            }
            "CircleThreeTangent" => {
                let [(_, l1), (_, l2), (_, l3)] = lines.as_slice() else {
                    return Err(want());
                };
                let a = meet(*l2, *l3).ok_or_else(|| "two lines are parallel".to_owned())?;
                let b = meet(*l1, *l3).ok_or_else(|| "two lines are parallel".to_owned())?;
                let c = meet(*l1, *l2).ok_or_else(|| "two lines are parallel".to_owned())?;
                let (la, lb, lc) = (len(sub(b, c)), len(sub(a, c)), len(sub(a, b)));
                let p = la + lb + lc;
                if p <= 1e-12 {
                    return Err(want());
                }
                let centre = scale(add(add(scale(a, la), scale(b, lb)), scale(c, lc)), 1.0 / p);
                let s = p / 2.0;
                let area = (s * (s - la) * (s - lb) * (s - lc)).max(0.0).sqrt();
                let r = area / s;
                Do::Curves(vec![SketchCurveInput::ArcCenterStartSweep {
                    center: z(centre),
                    start: z(add(centre, [r, 0.0])),
                    sweep: std::f64::consts::TAU,
                }])
            }
            "ConstraintCoincident" => {
                let [(i, a), (j, b)] = shapes.as_slice() else {
                    return Err(want());
                };
                let (_, _, sa, sb) = corner_points(a, b).ok_or_else(want)?;
                let end = |k: usize, start: bool| {
                    if start {
                        SketchPointRef::Start(k)
                    } else {
                        SketchPointRef::End(k)
                    }
                };
                Do::Constraint(SketchConstraint::CoincidentPoints(end(*i, sa), end(*j, sb)))
            }
            "ConstraintCollinear" => match lines.as_slice() {
                [(i, _), (j, _)] => Do::Constraint(SketchConstraint::Collinear(*i, *j)),
                _ => return Err(want()),
            },
            "ConstraintEqual" => match shapes.as_slice() {
                [(i, _), (j, _)] => Do::Constraint(SketchConstraint::Equal(*i, *j)),
                _ => return Err(want()),
            },
            "ProjectNewCmd" | "Include3DGeometry" | "ProjectToSurface" => {
                let runs = self.selected_edge_runs();
                let made = edge_curves(&plane, &runs);
                if made.is_empty() {
                    return Err(want());
                }
                Do::Curves(made)
            }
            "IntersectCmd" | "IntersectionCurve" => {
                let bodies = self.solid_bodies_cached();
                let picked = self.selected_body_indexes();
                if picked.is_empty() {
                    return Err(want());
                }
                let n = plane.normal();
                let geom = cw_geom::Plane::create(
                    cw_math::Point3::new(plane.origin[0], plane.origin[1], plane.origin[2]),
                    cw_math::Vector3::new(n[0], n[1], n[2]),
                )
                .map_err(|_| "the sketch plane is not usable".to_owned())?;
                let mut runs = Vec::new();
                for b in picked {
                    let Some(body) = bodies.get(b) else {
                        continue;
                    };
                    if let Ok(wire) =
                        cw_brep::TemporaryBRepManager::get().plane_intersection(body, &geom)
                    {
                        let m = crate::bodies::BodyMeshes::build(std::slice::from_ref(&wire));
                        runs.extend(
                            m.edges
                                .iter()
                                .map(|e| e.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>()),
                        );
                    }
                }
                let made = edge_curves(&plane, &runs);
                if made.is_empty() {
                    return Err("the sketch plane does not cut the selected bodies".to_owned());
                }
                Do::Curves(made)
            }
            _ => return Err(want()),
        };
        let label = crate::labels::label(id);
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        let design = doc.design_mut();
        match action {
            Do::Edit(edit) => design.edit_sketch(key, edit, &label).map(drop),
            Do::Curves(c) => design.add_sketch_curve_inputs(key, &c, &label).map(drop),
            Do::Constraint(c) => design.add_sketch_constraint(key, c),
        }
        .map_err(|e| e.message().to_owned())
    }

    /// Draws the open selection edit's dialog.
    pub(crate) fn sketch_edit_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.sketch_edit.take() else {
            return;
        };
        let title = crate::labels::label(dialog.id);
        let picked = self.selected_curves().len();
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("sketch-edit-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("sketch-edit-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        if dialog.id != "MTextCmd" {
                            ui.label("Curves");
                            ui.label(if picked == 0 {
                                "Select".to_owned()
                            } else {
                                format!("{picked} selected")
                            });
                            ui.end_row();
                        }
                        for (k, (name, _)) in fields(dialog.id).iter().enumerate() {
                            ui.label(*name);
                            ui.horizontal(|ui| {
                                if let Some(v) = dialog.values.get_mut(k) {
                                    ui.text_edit_singleline(v);
                                }
                                if matches!(
                                    *name,
                                    "Radius"
                                        | "Distance"
                                        | "Distance 1"
                                        | "Distance 2"
                                        | "Offset position"
                                        | "Height"
                                ) {
                                    ui.label(&unit);
                                }
                            });
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    if dialog.id != "MTextCmd" {
                        ok |= ui.button("OK").clicked();
                    }
                });
            });
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }
        if cancel {
            if dialog.id == "MTextCmd"
                && let Some(s) = self.sketch.as_mut()
            {
                s.tool = None;
            }
            return;
        }
        let id = dialog.id;
        let values = dialog.values.clone();
        self.sketch_edit = Some(dialog);
        if ok {
            self.apply_sketch_edit(id, &values);
        }
    }
}

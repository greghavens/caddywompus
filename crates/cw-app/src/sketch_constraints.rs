//! The sketch commands that work on picked curves and points: the geometric constraints,
//! Fix, the construction and centre line types, and what Sketch Dimension measures.
//!
//! The selection is read in pick order. As in the sketch layer the first entity stays and
//! the second one moves. Points are the sketch's own points: curve ends, centres, single
//! points and the sketch origin.

use cw_design::geometry::{SketchCurve, SketchPlane};
use cw_design::sketch_geometry::{
    CurveKind, SketchConstraint, SketchDimensionInput, SketchDistanceAxis, SketchItem,
    SketchPointRef,
};
use cw_design::{Design, EntryKey};

use crate::shell::Shell;

/// The commands this module runs.
pub const IDS: [&str; 14] = [
    "ConstraintHorizontalVertical",
    "ConstraintParallel",
    "ConstraintPerpendicular",
    "ConstraintConcentric",
    "ConstraintCoincident",
    "ConstraintCollinear",
    "ConstraintEqual",
    "ConstraintTangent",
    "ConstraintMidPoint",
    "ConstraintFix",
    "ConstraintSymmetry",
    "ConstraintSmooth",
    "SketchConstructionCmd",
    "SketchCenterLineCmd",
];

type P = [f64; 2];

/// The line type new sketch curves take.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LineType {
    /// Normal curves.
    #[default]
    Normal,
    /// Construction curves, which bound no profile.
    Construction,
    /// Centre lines.
    Center,
}

impl LineType {
    /// The dash and gap lengths it is drawn with (px).
    pub(crate) const fn dashes(self) -> &'static [f32] {
        match self {
            Self::Normal => &[1.0, 0.0],
            Self::Construction => &[6.0, 4.0],
            Self::Center => &[12.0, 3.0, 2.0, 3.0],
        }
    }
}

/// The construction curves and centre lines of the design's sketches, by selection id.
pub(crate) fn line_types(design: &Design) -> std::collections::HashMap<String, LineType> {
    let mut out = std::collections::HashMap::new();
    for key in crate::modeling::live_sketches(design) {
        for (_, i, _, construction) in design.sketch_curves(key).unwrap_or_default() {
            let center = design
                .sketch_curve_flags(key, i)
                .is_ok_and(|f| f.centerline);
            if construction || center {
                let line_type = if center {
                    LineType::Center
                } else {
                    LineType::Construction
                };
                out.insert(crate::modeling::curve_id(key, i), line_type);
            }
        }
    }
    out
}

/// The curve or point of a sketch a selection id names.
pub(crate) fn sketch_item(sketch: EntryKey, id: &str) -> Option<SketchItem> {
    let (kind, rest) = id.split_once(':')?;
    let (owner, index) = rest.rsplit_once(':')?;
    let index = index.parse().ok()?;
    if owner != format!("{sketch:?}") {
        return None;
    }
    match kind {
        "curve" => Some(SketchItem::Curve(index)),
        "point" => Some(SketchItem::Point(point(index))),
        _ => None,
    }
}

/// A picked entity of the open sketch.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Item {
    /// A curve: creation index, kind, shape.
    Curve(usize, CurveKind, SketchCurve),
    /// A point: entity id and position.
    Point(usize, P),
}

impl Item {
    fn line(&self) -> Option<(usize, P, P)> {
        match self {
            Self::Curve(i, CurveKind::Line, SketchCurve::Line { start, end }) => {
                Some((*i, *start, *end))
            }
            _ => None,
        }
    }

    /// A curve with a centre.
    fn round(&self) -> Option<usize> {
        match self {
            Self::Curve(
                i,
                CurveKind::Circle | CurveKind::Arc | CurveKind::Ellipse | CurveKind::EllipticalArc,
                _,
            ) => Some(*i),
            _ => None,
        }
    }
}

/// The centre of a picked circle, or of an arc by three of its points.
fn centre_of(item: &Item) -> Option<P> {
    match item {
        Item::Curve(_, CurveKind::Circle, SketchCurve::Circle { center, .. }) => Some(*center),
        Item::Curve(_, CurveKind::Arc, SketchCurve::Polyline(p)) if p.len() >= 3 => {
            crate::sketch_tools::circumcenter(p[0], p[p.len() / 2], p[p.len() - 1])
        }
        _ => None,
    }
}

const fn point(id: usize) -> SketchPointRef {
    SketchPointRef::Entity(id)
}

fn len(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// The ends of two open curves nearest each other.
fn nearest_ends(a: &Item, b: &Item) -> Option<(SketchPointRef, SketchPointRef)> {
    let ends = |item: &Item| match item {
        Item::Curve(i, CurveKind::Line | CurveKind::Arc, shape) => {
            let (s, e) = match shape {
                SketchCurve::Line { start, end } => (*start, *end),
                SketchCurve::Polyline(p) => (*p.first()?, *p.last()?),
                SketchCurve::Circle { .. } => return None,
            };
            Some([(SketchPointRef::Start(*i), s), (SketchPointRef::End(*i), e)])
        }
        _ => None,
    };
    let (ea, eb) = (ends(a)?, ends(b)?);
    ea.iter()
        .flat_map(|p| eb.iter().map(move |q| (p, q)))
        .min_by(|x, y| len(x.0.1, x.1.1).total_cmp(&len(y.0.1, y.1.1)))
        .map(|(p, q)| (p.0, q.0))
}

/// The constraints a command makes of the picked entities, or what it needs picked.
pub(crate) fn constraints(id: &str, items: &[Item]) -> Result<Vec<SketchConstraint>, &'static str> {
    use Item::{Curve, Point};
    use SketchConstraint as C;
    let lines = |make: fn(usize, usize) -> C| match items {
        [a, b] => match (a.line(), b.line()) {
            (Some(a), Some(b)) if a.0 != b.0 => Ok(vec![make(a.0, b.0)]),
            _ => Err("two lines"),
        },
        _ => Err("two lines"),
    };
    match id {
        "ConstraintHorizontalVertical" => match items {
            // The nearer axis: level when the entities lie more along X than along Y.
            [Point(a, p), Point(b, q)] => Ok(vec![if (q[0] - p[0]).abs() >= (q[1] - p[1]).abs() {
                C::HorizontalPoints(point(*a), point(*b))
            } else {
                C::VerticalPoints(point(*a), point(*b))
            }]),
            [] => Err("a line or two points"),
            many => many
                .iter()
                .map(|item| {
                    let (i, s, e) = item.line().ok_or("a line or two points")?;
                    Ok(if (e[0] - s[0]).abs() >= (e[1] - s[1]).abs() {
                        C::Horizontal(i)
                    } else {
                        C::Vertical(i)
                    })
                })
                .collect(),
        },
        "ConstraintParallel" => lines(C::Parallel),
        "ConstraintCollinear" => lines(C::Collinear),
        "ConstraintPerpendicular" => match items {
            [a, b] => match (a.line(), b.line()) {
                (Some(a), Some(b)) => Ok(vec![C::Perpendicular(a.0, b.0)]),
                (Some(l), None) if b.round().is_some() => Ok(b
                    .round()
                    .map(|c| C::PerpendicularToCurve(l.0, c))
                    .into_iter()
                    .collect()),
                (None, Some(l)) if a.round().is_some() => Ok(a
                    .round()
                    .map(|c| C::PerpendicularToCurve(l.0, c))
                    .into_iter()
                    .collect()),
                _ => Err("two lines, or a line and a circle, arc or ellipse"),
            },
            _ => Err("two lines, or a line and a circle, arc or ellipse"),
        },
        "ConstraintConcentric" => match items {
            [a, b] => match (a.round(), b.round()) {
                (Some(a), Some(b)) if a != b => Ok(vec![C::Concentric(a, b)]),
                _ => Err("two circles, arcs or ellipses"),
            },
            _ => Err("two circles, arcs or ellipses"),
        },
        "ConstraintCoincident" => match items {
            [Point(a, _), Point(b, _)] if a != b => {
                Ok(vec![C::CoincidentPoints(point(*a), point(*b))])
            }
            [Point(p, _), Curve(c, ..)] | [Curve(c, ..), Point(p, _)] => {
                Ok(vec![C::CoincidentToCurve(point(*p), *c)])
            }
            [a, b] => nearest_ends(a, b)
                .map(|(p, q)| vec![C::CoincidentPoints(p, q)])
                .ok_or("a point and a point or curve"),
            _ => Err("a point and a point or curve"),
        },
        "ConstraintEqual" => match items {
            [Curve(a, k, _), Curve(b, l, _)]
                if a != b
                    && k == l
                    && matches!(k, CurveKind::Line | CurveKind::Circle | CurveKind::Arc) =>
            {
                Ok(vec![C::Equal(*a, *b)])
            }
            _ => Err("two lines, two circles or two arcs"),
        },
        "ConstraintTangent" => match items {
            [Curve(a, k, _), Curve(b, l, _)]
                if a != b && !(*k == CurveKind::Line && *l == CurveKind::Line) =>
            {
                Ok(vec![C::Tangent(*a, *b)])
            }
            _ => Err("two curves, one of them not a line"),
        },
        "ConstraintSmooth" => {
            let spline = |k: &CurveKind| {
                matches!(
                    k,
                    CurveKind::ControlPointSpline
                        | CurveKind::FittedSpline
                        | CurveKind::FixedSpline
                )
            };
            match items {
                [Curve(a, k, _), Curve(b, l, _)] if a != b && (spline(k) || spline(l)) => {
                    Ok(vec![C::Smooth(*a, *b)])
                }
                _ => Err("a spline and a curve that shares its end"),
            }
        }
        "ConstraintMidPoint" => match items {
            [Point(p, _), Curve(c, CurveKind::Line | CurveKind::Arc, _)]
            | [Curve(c, CurveKind::Line | CurveKind::Arc, _), Point(p, _)] => {
                Ok(vec![C::MidPoint(point(*p), *c)])
            }
            _ => Err("a point and a line or arc"),
        },
        "ConstraintSymmetry" => {
            let need = "two points or two curves of one kind, then the symmetry line";
            match items {
                [a, b, axis] => {
                    let (line, ..) = axis.line().ok_or(need)?;
                    match (a, b) {
                        (Point(a, _), Point(b, _)) if a != b => {
                            Ok(vec![C::SymmetricPoints(point(*a), point(*b), line)])
                        }
                        (Curve(a, k, _), Curve(b, l, _)) if a != b && k == l => {
                            Ok(vec![C::SymmetricCurves(*a, *b, line)])
                        }
                        _ => Err(need),
                    }
                }
                _ => Err(need),
            }
        }
        _ => Err("sketch geometry"),
    }
}

/// How Sketch Dimension measures what is picked, where that leaves a choice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Measure {
    /// The straight distance, a circle's diameter, an arc's radius, an ellipse's major
    /// radius.
    #[default]
    Default,
    /// The distance along the sketch's X.
    Horizontal,
    /// The distance along the sketch's Y.
    Vertical,
    /// The other of diameter and radius, or the minor radius.
    Other,
}

/// What Sketch Dimension measures of the picked entities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Dimension {
    /// The dimension.
    pub(crate) input: SketchDimensionInput,
    /// Whether its value is an angle.
    pub(crate) angle: bool,
    /// The measures the pick can take besides the default one, with their names.
    pub(crate) choices: &'static [(Measure, &'static str)],
}

const DISTANCE: &[(Measure, &str)] = &[
    (Measure::Default, "Aligned"),
    (Measure::Horizontal, "Horizontal"),
    (Measure::Vertical, "Vertical"),
];
const CIRCLE: &[(Measure, &str)] = &[(Measure::Default, "Diameter"), (Measure::Other, "Radius")];
const ARC: &[(Measure, &str)] = &[(Measure::Default, "Radius"), (Measure::Other, "Diameter")];
const FROM_CENTER_LINE: &[(Measure, &str)] =
    &[(Measure::Default, "Distance"), (Measure::Other, "Diameter")];
const ELLIPSE: &[(Measure, &str)] = &[
    (Measure::Default, "Major Radius"),
    (Measure::Other, "Minor Radius"),
];

/// A point beside the segment from `a` to `b`, where its dimension's text goes.
fn beside(a: P, b: P) -> [f64; 3] {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    [
        (a[0] + b[0]) / 2.0 + dy * 0.2,
        (a[1] + b[1]) / 2.0 - dx * 0.2,
        0.0,
    ]
}

/// A dimension with its text at a place of the sketch.
pub(crate) fn placed(mut input: SketchDimensionInput, at: P) -> SketchDimensionInput {
    use SketchDimensionInput as D;
    let (D::Offset { text, .. }
    | D::Diameter { text, .. }
    | D::Distance { text, .. }
    | D::PointOffset { text, .. }
    | D::Angular { text, .. }
    | D::Radial { text, .. }
    | D::EllipseRadius { text, .. }
    | D::ConcentricCircles { text, .. }
    | D::LinearDiameter { text, .. }
    | D::AngularPoints { text, .. }) = &mut input;
    *text = [at[0], at[1], 0.0];
    input
}

/// The dimension of the picked entities, or what the command needs picked. A distance from
/// one of the `centerlines` can be a diameter about it.
pub(crate) fn dimension(
    items: &[Item],
    measure: Measure,
    centerlines: &[usize],
) -> Result<Dimension, &'static str> {
    use SketchDimensionInput as D;
    let need = "a line, circle or arc, two points, lines or circles, or three points";
    let distance = |a: SketchPointRef, p: P, b: SketchPointRef, q: P| Dimension {
        input: D::Distance {
            points: [a, b],
            axis: match measure {
                Measure::Horizontal => SketchDistanceAxis::Horizontal,
                Measure::Vertical => SketchDistanceAxis::Vertical,
                _ => SketchDistanceAxis::Aligned,
            },
            text: beside(p, q),
        },
        angle: false,
        choices: DISTANCE,
    };
    // A point, or the centre of a round curve.
    let place = |item: &Item| match item {
        Item::Point(id, p) => Some((point(*id), *p)),
        Item::Curve(i, _, shape) => {
            item.round()?;
            let at = match shape {
                SketchCurve::Circle { center, .. } => *center,
                SketchCurve::Polyline(p) => *p.first()?,
                SketchCurve::Line { start, .. } => *start,
            };
            Some((SketchPointRef::Center(*i), at))
        }
    };
    // The diameter about a centre line, when that is asked for.
    let about = |line: usize, entity: SketchItem, text: [f64; 3], plain: D| {
        let center = centerlines.contains(&line);
        Dimension {
            input: if center && measure == Measure::Other {
                D::LinearDiameter { line, entity, text }
            } else {
                plain
            },
            angle: false,
            choices: if center { FROM_CENTER_LINE } else { &[] },
        }
    };
    match items {
        [item @ Item::Curve(i, kind, shape)] => {
            if let Some((_, s, e)) = item.line() {
                return Ok(distance(
                    SketchPointRef::Start(*i),
                    s,
                    SketchPointRef::End(*i),
                    e,
                ));
            }
            let text = match shape {
                SketchCurve::Circle { center, radius } => {
                    [center[0] + radius, center[1] + radius, 0.0]
                }
                SketchCurve::Polyline(p) => {
                    let m = p.get(p.len() / 2).copied().unwrap_or_default();
                    [m[0], m[1], 0.0]
                }
                SketchCurve::Line { start, .. } => [start[0], start[1], 0.0],
            };
            let other = measure == Measure::Other;
            let (input, choices) = match kind {
                CurveKind::Circle if !other => (D::Diameter { curve: *i, text }, CIRCLE),
                CurveKind::Circle => (D::Radial { curve: *i, text }, CIRCLE),
                CurveKind::Arc if !other => (D::Radial { curve: *i, text }, ARC),
                CurveKind::Arc => (D::Diameter { curve: *i, text }, ARC),
                CurveKind::Ellipse => (
                    D::EllipseRadius {
                        curve: *i,
                        major: !other,
                        text,
                    },
                    ELLIPSE,
                ),
                _ => return Err(need),
            };
            Ok(Dimension {
                input,
                angle: false,
                choices,
            })
        }
        [a, b] => {
            if let (Some((i, s, e)), Some((j, t, f))) = (a.line(), b.line()) {
                let (d1, d2) = ([e[0] - s[0], e[1] - s[1]], [f[0] - t[0], f[1] - t[1]]);
                let sine = (d1[0] * d2[1] - d1[1] * d2[0]) / (len(s, e) * len(t, f));
                if i == j || !sine.is_finite() {
                    return Err(need);
                }
                let mid = |p: P, q: P| [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
                let (m, n) = (mid(s, e), mid(t, f));
                let between = mid(m, n);
                // Parallel lines are a distance apart. Others meet at an angle: the text
                // lies in the sector the two segments span.
                return Ok(if sine.abs() <= 1e-9 {
                    let text = [between[0], between[1], 0.0];
                    // The centre line is the one measured from.
                    let (line, other) = if centerlines.contains(&j) && !centerlines.contains(&i) {
                        (j, i)
                    } else {
                        (i, j)
                    };
                    about(
                        line,
                        SketchItem::Curve(other),
                        text,
                        D::Offset { line, other, text },
                    )
                } else {
                    Dimension {
                        input: D::Angular {
                            lines: [i, j],
                            text: [between[0], between[1], 0.0],
                        },
                        angle: true,
                        choices: &[],
                    }
                });
            }
            let to_line = |line: (usize, P, P), item: &Item| {
                place(item).map(|(p, at)| {
                    let text = beside(at, line.1);
                    about(
                        line.0,
                        SketchItem::Point(p),
                        text,
                        D::PointOffset {
                            line: line.0,
                            point: p,
                            text,
                        },
                    )
                })
            };
            if let Some(line) = a.line() {
                return to_line(line, b).ok_or(need);
            }
            if let Some(line) = b.line() {
                return to_line(line, a).ok_or(need);
            }
            // Circles or arcs of one centre are a gap apart.
            if let (
                Item::Curve(i, CurveKind::Circle | CurveKind::Arc, one),
                Item::Curve(j, CurveKind::Circle | CurveKind::Arc, _),
            ) = (a, b)
                && i != j
                && let (Some(at), Some(to)) = (centre_of(a), centre_of(b))
                && len(at, to) <= 1e-9
            {
                let text = match one {
                    SketchCurve::Circle { center, radius } => [center[0] + radius, center[1], 0.0],
                    _ => [at[0], at[1], 0.0],
                };
                return Ok(Dimension {
                    input: D::ConcentricCircles {
                        circles: [*i, *j],
                        text,
                    },
                    angle: false,
                    choices: &[],
                });
            }
            match (place(a), place(b)) {
                (Some((p, at)), Some((q, to))) if a != b => Ok(distance(p, at, q, to)),
                _ => Err(need),
            }
        }
        // The angle at the second of three points.
        [a, v, b] => {
            let (Some((p, at)), Some((vertex, o)), Some((q, to))) = (place(a), place(v), place(b))
            else {
                return Err(need);
            };
            if a == v || b == v || a == b {
                return Err(need);
            }
            Ok(Dimension {
                input: D::AngularPoints {
                    points: [p, vertex, q],
                    text: [
                        (at[0] + to[0]) / 2.0 + (at[0] + to[0] - 2.0 * o[0]) * 0.1,
                        (at[1] + to[1]) / 2.0 + (at[1] + to[1] - 2.0 * o[1]) * 0.1,
                        0.0,
                    ],
                },
                angle: true,
                choices: &[],
            })
        }
        _ => Err(need),
    }
}

/// A curve between two positions that share the sketch points already there.
fn shared(design: &Design, sketch: EntryKey, p: P) -> cw_design::sketch_edits::SketchPointInput {
    use cw_design::sketch_edits::SketchPointInput as I;
    design
        .sketch_point_ids(sketch)
        .unwrap_or_default()
        .into_iter()
        .find(|id| {
            design.sketch_point(sketch, *id).is_ok_and(|q| {
                let g = q.geometry();
                len([g.x, g.y], p) <= 1e-9 && g.z.abs() <= 1e-9
            })
        })
        .map_or(I::Position([p[0], p[1], 0.0]), I::Existing)
}

/// Adds the lines and circles of a click tool, sharing the points they start, end or
/// centre on, as one undo step in the session's line type.
pub(crate) fn add_tool_curves(
    design: &mut Design,
    sketch: EntryKey,
    curves: &[SketchCurve],
    line_type: LineType,
) -> Result<(), String> {
    use cw_design::sketch_edits::{SketchCurveInput, SketchPointInput};
    let made: Vec<SketchCurveInput> = curves
        .iter()
        .filter_map(|c| match c {
            SketchCurve::Line { start, end } => Some(SketchCurveInput::SharedLine {
                points: [shared(design, sketch, *start), shared(design, sketch, *end)],
            }),
            SketchCurve::Circle { center, radius } => Some(match shared(design, sketch, *center) {
                SketchPointInput::Existing(center) => SketchCurveInput::SharedCircle {
                    center,
                    radius: *radius,
                },
                SketchPointInput::Position(c) => SketchCurveInput::ArcCenterStartSweep {
                    center: c,
                    start: [c[0] + radius, c[1], 0.0],
                    sweep: std::f64::consts::TAU,
                },
            }),
            SketchCurve::Polyline(_) => None,
        })
        .collect();
    if made.is_empty() {
        return Ok(());
    }
    let label = match curves.first() {
        Some(SketchCurve::Circle { .. }) => "create circle",
        _ => "create line",
    };
    in_line_type(design, sketch, line_type, label, |d| {
        // A circle without a shared centre keeps its own creator.
        for (input, curve) in made.iter().zip(curves) {
            match (input, curve) {
                (
                    SketchCurveInput::ArcCenterStartSweep { center, .. },
                    SketchCurve::Circle { radius, .. },
                ) => d.add_sketch_circle(sketch, *center, *radius).map(drop),
                _ => d
                    .add_sketch_curve_inputs(sketch, std::slice::from_ref(input), label)
                    .map(drop),
            }?;
        }
        Ok(())
    })
}

/// Adds the curves of a tool that uses the sketch layer's creators. An arc shares the
/// points it starts, ends or centres on; a tangent arc is also held tangent to the curve it
/// leaves.
pub(crate) fn add_creator_curves(
    design: &mut Design,
    sketch: EntryKey,
    curves: &[cw_design::sketch_edits::SketchCurveInput],
    label: &str,
    tangent: bool,
) -> Result<(), cw_design::DesignError> {
    use cw_design::sketch_edits::{SketchCurveInput as I, SketchPointInput};
    let inputs: Vec<I> = curves
        .iter()
        .map(|c| match c {
            I::ArcCenterStartSweep {
                center,
                start,
                sweep,
            } if *sweep < std::f64::consts::TAU - 1e-9 => {
                let (x, y) = (start[0] - center[0], start[1] - center[1]);
                let (sin, cos) = sweep.sin_cos();
                let end = [center[0] + x * cos - y * sin, center[1] + x * sin + y * cos];
                let points = [[center[0], center[1]], [start[0], start[1]], end]
                    .map(|p| shared(design, sketch, p));
                if points
                    .iter()
                    .any(|p| matches!(p, SketchPointInput::Existing(_)))
                {
                    I::SharedArc {
                        points,
                        sweep: Some(*sweep),
                    }
                } else {
                    c.clone()
                }
            }
            other => other.clone(),
        })
        .collect();
    let first = design.sketch_curve_count(sketch)?;
    design.add_sketch_curve_inputs(sketch, &inputs, label)?;
    if !tangent {
        return Ok(());
    }
    // The curve the arc leaves is the one whose end it shares.
    let ends = |d: &Design, i: usize| -> Vec<usize> {
        [SketchPointRef::Start(i), SketchPointRef::End(i)]
            .into_iter()
            .filter_map(|p| d.sketch_point_id(sketch, p).ok())
            .collect()
    };
    let own = ends(design, first);
    if let Some(from) = (0..first)
        .rev()
        .find(|i| ends(design, *i).iter().any(|p| own.contains(p)))
    {
        // A curve that cannot hold a tangency leaves the arc as drawn.
        let _ = design.add_sketch_constraint(sketch, SketchConstraint::Tangent(from, first));
    }
    Ok(())
}

/// Runs a call that adds curves and gives them the session's line type, as one undo step.
pub(crate) fn in_line_type(
    design: &mut Design,
    sketch: EntryKey,
    line_type: LineType,
    label: &str,
    add: impl FnOnce(&mut Design) -> Result<(), cw_design::DesignError>,
) -> Result<(), String> {
    let first = design.sketch_curve_count(sketch).unwrap_or(0);
    design.begin_transaction(label);
    let result = add(design).and_then(|()| {
        for (_, i, kind, _) in design.sketch_curves(sketch)? {
            if i < first {
                continue;
            }
            match line_type {
                LineType::Normal => {}
                LineType::Construction => design.set_sketch_curve_construction(sketch, i, true)?,
                LineType::Center if kind == CurveKind::Line => {
                    design.set_sketch_line_centerline(sketch, i, true)?;
                }
                LineType::Center => {}
            }
        }
        Ok(())
    });
    match result {
        Ok(()) => {
            design.commit_transaction();
            Ok(())
        }
        Err(e) => {
            let _ = design.abort_transaction();
            Err(e.message().to_owned())
        }
    }
}

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_sketch_constraint_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        let label = crate::labels::label(id);
        let Some(key) = self.sketch.as_ref().map(|s| s.sketch) else {
            self.status = format!("{label}: edit a sketch first");
            return true;
        };
        let items = self.picked_items();
        let result = match id {
            "SketchConstructionCmd" => self.set_line_type(key, &items, LineType::Construction),
            "SketchCenterLineCmd" => self.set_line_type(key, &items, LineType::Center),
            "ConstraintFix" => self.toggle_fix(key, &items),
            _ => constraints(id, &items)
                .map_err(|need| format!("select {need}"))
                .and_then(|list| {
                    self.as_one_step("create constraint", |d| {
                        list.iter()
                            .try_for_each(|c| d.add_sketch_constraint(key, *c))
                    })
                }),
        };
        match result {
            Ok(()) => {
                if let Some(doc) = self.app.documents.active_mut() {
                    doc.selection.clear();
                }
            }
            Err(message) => self.status = format!("{label}: {message}"),
        }
        true
    }

    /// The picked curves and points of the open sketch, in pick order.
    pub(crate) fn picked_items(&self) -> Vec<Item> {
        let (Some(session), Some(doc)) = (&self.sketch, self.app.documents.active()) else {
            return Vec::new();
        };
        let (design, key) = (doc.design(), session.sketch);
        let kinds: std::collections::BTreeMap<usize, CurveKind> = design
            .sketch_curves(key)
            .unwrap_or_default()
            .into_iter()
            .map(|(_, i, kind, _)| (i, kind))
            .collect();
        let Ok(shapes) = design.sketch_shapes(key) else {
            return Vec::new();
        };
        let (curve, point) = (format!("curve:{key:?}:"), format!("point:{key:?}:"));
        doc.selection
            .iter()
            .filter_map(|s| {
                let id = s.entity.id();
                if let Some(i) = id.strip_prefix(curve.as_str()) {
                    let i = i.parse().ok()?;
                    Some(Item::Curve(
                        i,
                        *kinds.get(&i)?,
                        shapes.curves.get(i)?.clone(),
                    ))
                } else {
                    let i = id.strip_prefix(point.as_str())?.parse().ok()?;
                    let p = design.sketch_point(key, i).ok()?.geometry();
                    Some(Item::Point(i, [p.x, p.y]))
                }
            })
            .collect()
    }

    /// The centre lines of the open sketch.
    pub(crate) fn centerlines(&self) -> Vec<usize> {
        let (Some(session), Some(doc)) = (&self.sketch, self.app.documents.active()) else {
            return Vec::new();
        };
        let design = doc.design();
        (0..design.sketch_curve_count(session.sketch).unwrap_or(0))
            .filter(|i| {
                design
                    .sketch_curve_flags(session.sketch, *i)
                    .is_ok_and(|f| f.centerline)
            })
            .collect()
    }

    /// The commands of this module that take what is picked in the open sketch.
    pub(crate) fn applicable_sketch_commands(&self) -> Vec<&'static str> {
        let items = self.picked_items();
        let curves = items.iter().any(|i| matches!(i, Item::Curve(..)));
        IDS.into_iter()
            .filter(|id| match *id {
                "SketchConstructionCmd" => curves,
                "SketchCenterLineCmd" => curves && items.iter().all(|i| i.line().is_some()),
                "ConstraintFix" => !items.is_empty(),
                other => constraints(other, &items).is_ok(),
            })
            .collect()
    }

    /// Runs design calls as one undo step; none of them stays when one fails.
    fn as_one_step(
        &mut self,
        label: &str,
        run: impl FnOnce(&mut Design) -> Result<(), cw_design::DesignError>,
    ) -> Result<(), String> {
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        let design = doc.design_mut();
        design.begin_transaction(label);
        match run(design) {
            Ok(()) => {
                design.commit_transaction();
                Ok(())
            }
            Err(e) => {
                let _ = design.abort_transaction();
                Err(e.message().to_owned())
            }
        }
    }

    /// Construction and Centerline: the picked curves take the line type, or become normal
    /// when all of them have it. With nothing picked, what is drawn next takes it.
    fn set_line_type(
        &mut self,
        key: EntryKey,
        items: &[Item],
        line_type: LineType,
    ) -> Result<(), String> {
        let center = line_type == LineType::Center;
        let curves: Vec<(usize, CurveKind)> = items
            .iter()
            .filter_map(|item| match item {
                Item::Curve(i, kind, _) => Some((*i, *kind)),
                Item::Point(..) => None,
            })
            .collect();
        if curves.is_empty() {
            if let Some(session) = self.sketch.as_mut() {
                session.line_type = if session.line_type == line_type {
                    LineType::Normal
                } else {
                    line_type
                };
            }
            return Ok(());
        }
        if center && curves.iter().any(|(_, k)| *k != CurveKind::Line) {
            return Err("select lines".to_owned());
        }
        self.as_one_step(
            if center {
                "set centerline"
            } else {
                "set construction"
            },
            |d| {
                let mut all = true;
                for (i, _) in &curves {
                    let flags = d.sketch_curve_flags(key, *i)?;
                    all &= if center {
                        flags.centerline
                    } else {
                        flags.construction
                    };
                }
                // A curve has one line type: taking one leaves the other.
                for (i, kind) in &curves {
                    d.set_sketch_curve_construction(key, *i, !all && !center)?;
                    if *kind == CurveKind::Line {
                        d.set_sketch_line_centerline(key, *i, !all && center)?;
                    }
                }
                Ok(())
            },
        )
    }

    /// Fix/UnFix: each picked entity is fixed, or freed when it is fixed.
    fn toggle_fix(&mut self, key: EntryKey, items: &[Item]) -> Result<(), String> {
        if items.is_empty() {
            return Err("select sketch curves or points".to_owned());
        }
        self.as_one_step("fix", |d| {
            for item in items {
                let entity = match item {
                    Item::Curve(i, ..) => SketchItem::Curve(*i),
                    Item::Point(i, _) => SketchItem::Point(point(*i)),
                };
                let fixed = d.sketch_item_is_fixed(key, entity)?;
                d.set_sketch_item_fixed(key, entity, !fixed)?;
            }
            Ok(())
        })
    }

    /// The sketch point under a click, so what is drawn shares it.
    pub(crate) fn snapped(
        &self,
        plane: &SketchPlane,
        sketch: EntryKey,
        rect: crate::viewport::ViewRect,
        px: [f64; 2],
        p: P,
    ) -> P {
        let Some(doc) = self.app.documents.active() else {
            return p;
        };
        let design = doc.design();
        let mut best = (crate::viewport::PICK_TOLERANCE, p);
        for id in design.sketch_point_ids(sketch).unwrap_or_default() {
            let Ok(q) = design.sketch_point(sketch, id) else {
                continue;
            };
            let g = q.geometry();
            let world = plane.to_world([g.x, g.y]);
            if let Some(s) = crate::viewport::project(
                &doc.camera,
                rect,
                cw_math::Point3::new(world[0], world[1], world[2]),
            ) {
                let d = (s[0] - px[0]).hypot(s[1] - px[1]);
                if d <= best.0 && g.z.abs() <= 1e-9 {
                    best = (d, [g.x, g.y]);
                }
            }
        }
        best.1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use crate::edit_feature::{curve_pick, point_pick};
    use crate::modeling::SketchTool;

    struct NoAnswers;
    impl crate::documents::Prompter for NoAnswers {
        fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
            crate::documents::SaveChoice::Cancel
        }
        fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
            None
        }
    }

    fn design(ui: &mut Shell) -> &mut Design {
        ui.app.documents.active_mut().unwrap().design_mut()
    }

    /// A shell with a new sketch open.
    fn sketching() -> (Shell, EntryKey) {
        let mut ui = Shell::new(Application::start(None));
        let d = design(&mut ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.edit_sketch_entry(k).unwrap();
        ui.sync_sketch();
        (ui, k)
    }

    /// Picks entities and runs a command; its status text.
    fn run(ui: &mut Shell, id: &str, picks: Vec<crate::selection::Selection>) -> String {
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.clear();
        for p in picks {
            doc.selection.add(p);
        }
        assert!(ui.is_available(id), "{id}");
        ui.run_command(id, "", &mut NoAnswers);
        ui.status.clone()
    }

    fn line(ui: &mut Shell, k: EntryKey, a: P, b: P) -> usize {
        design(ui)
            .add_sketch_line(k, [a[0], a[1], 0.], [b[0], b[1], 0.])
            .unwrap()
    }

    fn ends(ui: &mut Shell, k: EntryKey, i: usize) -> (P, P) {
        match design(ui).sketch_shapes(k).unwrap().curves[i] {
            SketchCurve::Line { start, end } => (start, end),
            ref other => panic!("{other:?}"),
        }
    }

    fn center(ui: &mut Shell, k: EntryKey, i: usize) -> P {
        match design(ui).sketch_shapes(k).unwrap().curves[i] {
            SketchCurve::Circle { center, .. } => center,
            ref other => panic!("{other:?}"),
        }
    }

    fn id(ui: &mut Shell, k: EntryKey, p: SketchPointRef) -> usize {
        design(ui).sketch_point_id(k, p).unwrap()
    }

    fn near(a: P, b: P) -> bool {
        len(a, b) < 1e-7
    }

    /// Dimensions the picks through the dialog.
    fn dimension(
        ui: &mut Shell,
        picks: Vec<crate::selection::Selection>,
        value: &str,
        measure: Measure,
    ) -> Result<(), String> {
        run(ui, "SketchDimension", picks);
        ui.feature_dialog = None;
        ui.apply_feature_dialog(&crate::modeling::FeatureDialog::SketchDimension {
            value: value.to_owned(),
            measure,
            text: None,
        })
    }

    #[test]
    fn constraints_take_the_points_and_curves_they_are_defined_for() {
        let (mut ui, k) = sketching();
        let base = line(&mut ui, k, [0., 0.], [10., 0.]);
        let c = design(&mut ui)
            .add_sketch_circle(k, [4., 5., 0.], 2.)
            .unwrap();
        assert_eq!(
            run(
                &mut ui,
                "ConstraintTangent",
                vec![curve_pick(k, base), curve_pick(k, c)]
            ),
            ""
        );
        assert!(near(center(&mut ui, k, c), [4., 2.]));
        // A point at the middle of a line, then level with the circle's centre.
        let p = design(&mut ui).add_sketch_point(k, [7., 7., 0.]).unwrap();
        assert_eq!(
            run(
                &mut ui,
                "ConstraintMidPoint",
                vec![point_pick(k, p), curve_pick(k, base)]
            ),
            ""
        );
        let q = design(&mut ui).sketch_point(k, p).unwrap().geometry();
        assert!(near([q.x, q.y], [5., 0.]));
        let hub = id(&mut ui, k, SketchPointRef::Center(c));
        let r = design(&mut ui).add_sketch_point(k, [9., 3., 0.]).unwrap();
        assert_eq!(
            run(
                &mut ui,
                "ConstraintHorizontalVertical",
                vec![point_pick(k, hub), point_pick(k, r)]
            ),
            ""
        );
        let q = design(&mut ui).sketch_point(k, r).unwrap().geometry();
        assert!(near([q.x, q.y], [9., 2.]));
        // Symmetry about a line.
        let axis = line(&mut ui, k, [20., -5.], [20., 5.]);
        let one = line(&mut ui, k, [21., 0.], [23., 1.]);
        let two = line(&mut ui, k, [15., 3.], [17., 0.]);
        assert_eq!(
            run(
                &mut ui,
                "ConstraintSymmetry",
                vec![curve_pick(k, one), curve_pick(k, two), curve_pick(k, axis)]
            ),
            ""
        );
        let (s, e) = ends(&mut ui, k, two);
        assert!(near(s, [17., 1.]) && near(e, [19., 0.]));
        // Coincident: a point onto a point, and a point onto a curve.
        let a = id(&mut ui, k, SketchPointRef::End(base));
        let far = line(&mut ui, k, [11., 1.], [14., 1.]);
        let b = id(&mut ui, k, SketchPointRef::Start(far));
        assert_eq!(
            run(
                &mut ui,
                "ConstraintCoincident",
                vec![point_pick(k, a), point_pick(k, b)]
            ),
            ""
        );
        assert!(near(ends(&mut ui, k, far).0, [10., 0.]));
        // Two circles share a centre, an arc with a circle too.
        let ring = design(&mut ui)
            .add_sketch_circle(k, [30., 5., 0.], 1.)
            .unwrap();
        assert_eq!(
            run(
                &mut ui,
                "ConstraintConcentric",
                vec![curve_pick(k, c), curve_pick(k, ring)]
            ),
            ""
        );
        assert!(near(center(&mut ui, k, ring), [4., 2.]));
        // What a constraint does not take is refused and named.
        let refused = run(
            &mut ui,
            "ConstraintTangent",
            vec![curve_pick(k, one), curve_pick(k, two)],
        );
        assert!(refused.contains("two curves, one of them not a line"));
        assert!(run(&mut ui, "ConstraintSmooth", vec![curve_pick(k, one)]).contains("spline"));
        let steps = design(&mut ui).undo_labels().len();
        ui.run_command("UndoCommand", "", &mut NoAnswers);
        assert_eq!(design(&mut ui).undo_labels().len(), steps - 1);
        assert!(near(center(&mut ui, k, ring), [30., 5.]));
    }

    #[test]
    fn fix_holds_geometry_and_the_line_types_switch_together() {
        let (mut ui, k) = sketching();
        let a = line(&mut ui, k, [0., 0.], [4., 0.]);
        let b = line(&mut ui, k, [0., 2.], [4., 3.]);
        let picks = |list: &[usize]| list.iter().map(|i| curve_pick(k, *i)).collect::<Vec<_>>();
        assert_eq!(run(&mut ui, "ConstraintFix", picks(&[b])), "");
        assert_eq!(run(&mut ui, "ConstraintFix", picks(&[a])), "");
        assert!(run(&mut ui, "ConstraintParallel", picks(&[a, b])).contains("Parallel"));
        // The free one turns, though it was picked first.
        assert_eq!(run(&mut ui, "ConstraintFix", picks(&[a])), "");
        assert_eq!(run(&mut ui, "ConstraintParallel", picks(&[a, b])), "");
        assert_eq!(ends(&mut ui, k, b), ([0., 2.], [4., 3.]));
        assert_eq!(run(&mut ui, "ConstraintFix", picks(&[b])), "");
        // All become construction, then all normal.
        assert_eq!(run(&mut ui, "SketchConstructionCmd", picks(&[a])), "");
        assert_eq!(run(&mut ui, "SketchConstructionCmd", picks(&[a, b])), "");
        let flags = |ui: &mut Shell, i| design(ui).sketch_curve_flags(k, i).unwrap();
        assert!(flags(&mut ui, a).construction && flags(&mut ui, b).construction);
        assert_eq!(run(&mut ui, "SketchCenterLineCmd", picks(&[a])), "");
        assert!(flags(&mut ui, a).centerline && !flags(&mut ui, a).construction);
        assert_eq!(run(&mut ui, "SketchCenterLineCmd", picks(&[a])), "");
        assert!(!flags(&mut ui, a).centerline);
        assert_eq!(run(&mut ui, "SketchConstructionCmd", picks(&[a, b])), "");
        assert_eq!(run(&mut ui, "SketchConstructionCmd", picks(&[a, b])), "");
        assert!(!flags(&mut ui, a).construction && !flags(&mut ui, b).construction);
        // With nothing picked the next curves take the line type, until it is put off.
        assert_eq!(run(&mut ui, "SketchConstructionCmd", Vec::new()), "");
        let line_type = ui.sketch.as_ref().unwrap().line_type;
        assert_eq!(line_type, LineType::Construction);
        let curve = SketchCurve::Line {
            start: [0., 0.],
            end: [0., 5.],
        };
        add_tool_curves(design(&mut ui), k, &[curve], line_type).unwrap();
        assert!(flags(&mut ui, 2).construction);
        // It starts at the point the first line starts at.
        let (p, q) = (
            id(&mut ui, k, SketchPointRef::Start(2)),
            design(&mut ui).sketch_point_ids(k).unwrap()[0],
        );
        assert_eq!(p, q);
        run(&mut ui, "SketchConstructionCmd", Vec::new());
        assert_eq!(ui.sketch.as_ref().unwrap().line_type, LineType::Normal);
    }

    #[test]
    fn dimensions_measure_and_drive_every_kind_of_pick() {
        let (mut ui, k) = sketching();
        let a = line(&mut ui, k, [1., 1.], [5., 1.]);
        dimension(&mut ui, vec![curve_pick(k, a)], "60", Measure::Default).unwrap();
        let (s, e) = ends(&mut ui, k, a);
        assert!((len(s, e) - 6.).abs() < 1e-7);
        // An angle between two lines, in degrees.
        let b = line(&mut ui, k, [1., 5.], [4., 8.]);
        let picks = vec![curve_pick(k, a), curve_pick(k, b)];
        dimension(&mut ui, picks, "30", Measure::Default).unwrap();
        let (s, e) = ends(&mut ui, k, b);
        let turn = ((e[1] - s[1]) / (e[0] - s[0])).atan().to_degrees();
        assert!((turn - 30.).abs() < 1e-6, "{turn}");
        // A circle's diameter and radius, and two centres' distance along X.
        let c = design(&mut ui)
            .add_sketch_circle(k, [20., 20., 0.], 2.)
            .unwrap();
        dimension(&mut ui, vec![curve_pick(k, c)], "30 mm", Measure::Default).unwrap();
        let g = design(&mut ui)
            .add_sketch_circle(k, [24., 25., 0.], 2.)
            .unwrap();
        dimension(&mut ui, vec![curve_pick(k, g)], "10 mm", Measure::Other).unwrap();
        let radius = |ui: &mut Shell, i: usize| match design(ui).sketch_shapes(k).unwrap().curves[i]
        {
            SketchCurve::Circle { radius, .. } => radius,
            ref other => panic!("{other:?}"),
        };
        assert!((radius(&mut ui, c) - 1.5).abs() < 1e-7);
        assert!((radius(&mut ui, g) - 1.).abs() < 1e-7);
        let picks = vec![curve_pick(k, c), curve_pick(k, g)];
        dimension(&mut ui, picks, "70", Measure::Horizontal).unwrap();
        let (p, q) = (center(&mut ui, k, c), center(&mut ui, k, g));
        assert!(((q[0] - p[0]).abs() - 7.).abs() < 1e-7);
        // A point from a line; an empty value takes what is measured.
        let p = design(&mut ui).add_sketch_point(k, [30., 3., 0.]).unwrap();
        let picks = vec![curve_pick(k, a), point_pick(k, p)];
        dimension(&mut ui, picks, "", Measure::Default).unwrap();
        let dims = design(&mut ui).sketch_dimensions(k).unwrap().len();
        assert_eq!(dims, 6);
        // Two circles of one centre: the gap between them.
        let ring = design(&mut ui)
            .add_sketch_circle(k, [40., 0., 0.], 2.)
            .unwrap();
        let outer = design(&mut ui)
            .add_sketch_circle(k, [40., 0., 0.], 3.)
            .unwrap();
        let picks = vec![curve_pick(k, ring), curve_pick(k, outer)];
        dimension(&mut ui, picks, "25", Measure::Default).unwrap();
        assert!((radius(&mut ui, outer) - radius(&mut ui, ring) - 2.5).abs() < 1e-7);
        // The diameter about a centre line is twice the distance from it.
        let axis = line(&mut ui, k, [50., 0.], [50., 9.]);
        let side = line(&mut ui, k, [52., 0.], [52., 9.]);
        design(&mut ui)
            .set_sketch_line_centerline(k, axis, true)
            .unwrap();
        let picks = vec![curve_pick(k, side), curve_pick(k, axis)];
        dimension(&mut ui, picks, "60", Measure::Other).unwrap();
        assert!((ends(&mut ui, k, side).0[0] - 53.).abs() < 1e-7);
        assert!(dimension(&mut ui, Vec::new(), "1", Measure::Default).is_err());
    }

    #[test]
    fn fitted_splines_bend_and_ellipses_touch_through_the_commands() {
        use cw_design::sketch_edits::SketchCurveInput as I;
        let (mut ui, k) = sketching();
        let l = line(&mut ui, k, [-3., 0.], [0., 0.]);
        let first = design(&mut ui).sketch_curve_count(k).unwrap();
        design(&mut ui)
            .add_sketch_curve_inputs(
                k,
                &[
                    I::FittedSpline {
                        points: vec![[0., 0., 0.], [1., 2., 0.], [3., 1., 0.]],
                    },
                    I::Ellipse {
                        center: [0., 9., 0.],
                        major: [4., 9., 0.],
                        point: [0., 11., 0.],
                    },
                ],
                "curves",
            )
            .unwrap();
        let kinds = design(&mut ui).sketch_curves(k).unwrap();
        let of = |kind: CurveKind| kinds.iter().find(|c| c.2 == kind).unwrap().1;
        let (spline, ellipse) = (of(CurveKind::FittedSpline), of(CurveKind::Ellipse));
        assert!(spline >= first);
        let picks = |a: usize, b: usize| vec![curve_pick(k, a), curve_pick(k, b)];
        assert_eq!(run(&mut ui, "ConstraintSmooth", picks(l, spline)), "");
        assert_eq!(run(&mut ui, "ConstraintTangent", picks(l, ellipse)), "");
        let c = design(&mut ui)
            .add_sketch_circle(k, [9., 2., 0.], 1.)
            .unwrap();
        assert_eq!(run(&mut ui, "ConstraintTangent", picks(ellipse, c)), "");
        assert_eq!(design(&mut ui).sketch_constraints(k).unwrap().len(), 3 + 4);
        // On the line's own row: 2 above it, a half height of the ellipse.
        let shapes = design(&mut ui).sketch_shapes(k).unwrap();
        let SketchCurve::Polyline(points) = &shapes.curves[ellipse] else {
            panic!("an ellipse")
        };
        let low = points.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
        assert!(low.abs() < 1e-3, "{low}");
    }

    #[test]
    fn the_text_place_picks_the_angle_and_three_points_make_one() {
        let (mut ui, k) = sketching();
        let (sin, cos) = 60_f64.to_radians().sin_cos();
        let a = line(&mut ui, k, [0., 0.], [4., 0.]);
        let b = line(&mut ui, k, [0., 0.], [4. * cos, 4. * sin]);
        // The sector the segments span, and the one beside it by a click placed there.
        for (text, wanted) in [
            (None, 60.),
            (Some([-1., 1.]), 120.),
            (Some([1., -1.]), 120.),
        ] {
            run(
                &mut ui,
                "SketchDimension",
                vec![curve_pick(k, a), curve_pick(k, b)],
            );
            let rect = crate::viewport::ViewRect {
                width: 800.,
                height: 600.,
            };
            assert!(ui.dimension_place(rect, [400., 300.]).is_some());
            ui.feature_dialog = None;
            ui.apply_feature_dialog(&crate::modeling::FeatureDialog::SketchDimension {
                value: String::new(),
                measure: Measure::Default,
                text,
            })
            .unwrap();
            let d = design(&mut ui);
            let value = d.sketch_dimensions(k).unwrap()[0].1.value().to_degrees();
            assert!((value - wanted).abs() < 1e-9, "{value}");
            d.undo().unwrap();
        }
        // Three points of a sketch without lines between them, the second the vertex.
        let points: Vec<usize> = [[10., 0.], [8., 0.], [8., 3.]]
            .into_iter()
            .map(|p| {
                design(&mut ui)
                    .add_sketch_point(k, [p[0], p[1], 0.])
                    .unwrap()
            })
            .collect();
        let picks: Vec<_> = points
            .iter()
            .map(|p| crate::edit_feature::point_pick(k, *p))
            .collect();
        dimension(&mut ui, picks, "30", Measure::Default).unwrap();
        let d = design(&mut ui);
        let at = |i: usize| {
            let g = d.sketch_point(k, points[i]).unwrap().geometry();
            [g.x, g.y]
        };
        let (p, v, q) = (at(0), at(1), at(2));
        let (u, w) = ([p[0] - v[0], p[1] - v[1]], [q[0] - v[0], q[1] - v[1]]);
        let turn = (u[0] * w[1] - u[1] * w[0]).atan2(u[0] * w[0] + u[1] * w[1]);
        assert!((turn.to_degrees() - 30.).abs() < 1e-6, "{p:?} {v:?} {q:?}");
    }

    #[test]
    fn an_arc_of_more_than_half_a_turn_shares_points_and_keeps_its_turn() {
        // A shared centre, a shared end, and both.
        for (centre, end) in [(true, false), (false, true), (true, true)] {
            let (mut ui, k) = sketching();
            let d = design(&mut ui);
            // Off the origin, which is itself a point of the sketch.
            let o = [5., 5.];
            let shared: Vec<usize> = [(centre, o), (end, [5., 4.])]
                .into_iter()
                .filter(|(on, _)| *on)
                .map(|(_, p)| d.add_sketch_point(k, [p[0], p[1], 0.]).unwrap())
                .collect();
            let arc = crate::sketch_tools::tool_curves(
                SketchTool::ThreePointArc,
                &[[6., 5.], [5., 4.], [4., 5.]],
                None,
            )
            .unwrap();
            add_creator_curves(d, k, &arc, "create arc", false).unwrap();
            let SketchCurve::Polyline(p) = &d.sketch_shapes(k).unwrap().curves[0] else {
                panic!("an arc")
            };
            assert!(near(p[0], [6., 5.]) && near(p[p.len() - 1], [5., 4.]));
            // It passes the point picked on it.
            assert!(p.iter().any(|q| q[0] < 4.05), "{p:?}");
            let own: Vec<usize> = [
                SketchPointRef::Center(0),
                SketchPointRef::Start(0),
                SketchPointRef::End(0),
            ]
            .into_iter()
            .map(|r| d.sketch_point_id(k, r).unwrap())
            .collect();
            assert!(shared.iter().all(|p| own.contains(p)));
        }
    }

    #[test]
    fn a_tangent_arc_shares_the_end_it_leaves_and_stays_tangent() {
        let (mut ui, k) = sketching();
        let l = line(&mut ui, k, [0., 0.], [4., 0.]);
        let arc = crate::sketch_tools::tool_curves(
            SketchTool::TangentArc,
            &[[4., 0.], [4., 4.]],
            Some([1., 0.]),
        )
        .unwrap();
        add_creator_curves(design(&mut ui), k, &arc, "create arc", true).unwrap();
        let d = design(&mut ui);
        let end = d.sketch_point_id(k, SketchPointRef::End(l)).unwrap();
        assert_eq!(d.sketch_point_id(k, SketchPointRef::Start(1)).unwrap(), end);
        assert_eq!(d.sketch_constraints(k).unwrap().len(), 1);
        // The line turns about its start; the arc goes on tangent from its end.
        assert!(
            d.drag_sketch_item(k, SketchItem::Point(point(end)), [4., 0.], [4., 1.])
                .unwrap()
        );
        assert!(near(ends(&mut ui, k, l).1, [4., 1.]));
        let shapes = design(&mut ui).sketch_shapes(k).unwrap();
        let SketchCurve::Polyline(p) = &shapes.curves[1] else {
            panic!("an arc")
        };
        assert!(near(p[0], [4., 1.]), "{:?}", p[0]);
        let leaves = [p[1][0] - p[0][0], p[1][1] - p[0][1]];
        let turn = leaves[1].atan2(leaves[0]) - 0.25_f64.atan();
        assert!(turn > 0. && turn < 0.2, "{turn}");
    }

    #[test]
    fn a_drag_in_the_canvas_moves_the_sketch_in_one_step() {
        use eframe::egui;
        let (mut ui, k) = sketching();
        let a = line(&mut ui, k, [0., 0.], [3., 0.]);
        let doc = ui.app.documents.active_mut().unwrap();
        doc.camera = crate::canvas::look_along(&doc.camera, &doc.scene, cw_math::Vector3::Z);
        let ctx = egui::Context::default();
        let mut time = 0.0;
        let mut frame = |ui: &mut Shell, events: Vec<egui::Event>| {
            time += 0.1;
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1280.0, 800.0),
                )),
                time: Some(time),
                events,
                ..Default::default()
            };
            ctx.run_ui(input, |u| ui.draw(u)).textures_delta.clear();
        };
        frame(&mut ui, Vec::new());
        frame(&mut ui, Vec::new());
        // Where the canvas shows a point of the sketch.
        let on_screen = |ui: &Shell, p: P| {
            let doc = ui.app.documents.active().unwrap();
            let s = crate::viewport::project(
                &doc.camera,
                ui.rect,
                cw_math::Point3::new(p[0], p[1], 0.),
            )
            .unwrap();
            // The canvas lies below the application bar and the toolbar.
            use crate::theme::size;
            egui::pos2(s[0] as f32, size::APP_BAR + size::TOOLBAR + s[1] as f32)
        };
        let steps = design(&mut ui).undo_labels().len();
        let (from, to) = (on_screen(&ui, [3., 0.]), on_screen(&ui, [3., 2.]));
        let button = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::default(),
        };
        frame(&mut ui, vec![egui::Event::PointerMoved(from)]);
        frame(&mut ui, vec![button(from, true)]);
        frame(&mut ui, vec![egui::Event::PointerMoved(from.lerp(to, 0.5))]);
        frame(&mut ui, vec![egui::Event::PointerMoved(to)]);
        assert!(ui.sketch.as_ref().unwrap().drag.is_some());
        // Nothing is in the design until the pointer lets go.
        assert!(near(ends(&mut ui, k, a).1, [3., 0.]));
        frame(&mut ui, vec![button(to, false)]);
        frame(&mut ui, Vec::new());
        let (s, e) = ends(&mut ui, k, a);
        assert!(near(s, [0., 0.]) && len(e, [3., 2.]) < 0.1, "{e:?}");
        assert_eq!(design(&mut ui).undo_labels().len(), steps + 1);
    }

    #[test]
    fn a_drawn_chain_shares_its_corners_and_snaps_to_points() {
        let (mut ui, k) = sketching();
        ui.sketch.as_mut().unwrap().tool = Some(SketchTool::Line);
        let rect = crate::viewport::ViewRect {
            width: 800.,
            height: 600.,
        };
        let doc = ui.app.documents.active().unwrap();
        let at = |p: P| {
            crate::viewport::project(&doc.camera, rect, cw_math::Point3::new(p[0], p[1], 0.))
                .unwrap()
        };
        let clicks: Vec<[f64; 2]> = [[0.4, 0.3], [3., 0.], [3., 2.]].map(at).into();
        for (i, mut px) in clicks.clone().into_iter().chain([clicks[0]]).enumerate() {
            // The first click lies beside the corner it is drawn from.
            if i == 3 {
                px[0] += 1.;
            }
            assert!(ui.sketch_click(rect, px));
        }
        let d = design(&mut ui);
        assert_eq!(d.sketch_curve_count(k), Ok(3));
        assert_eq!(d.sketch_profile_count(k), Ok(1));
        for i in 0..3 {
            assert_eq!(
                d.sketch_point_id(k, SketchPointRef::End(i)).unwrap(),
                d.sketch_point_id(k, SketchPointRef::Start((i + 1) % 3))
                    .unwrap()
            );
        }
    }
}

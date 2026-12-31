//! Geometric relations attached to live sketch entities.
use super::*;
use cw_design::sketch_geometry::SketchConstraint as Input;
use cw_sketch::GeometricConstraint as G;

pub(super) const COLLECTION: &str = "cw::fusion::GeometricConstraints";
const RELATION: &str = "cw::fusion::GeometricConstraint";
const COINCIDENT: &str = "cw::fusion::CoincidentConstraint";
const CONCENTRIC: &str = "cw::fusion::ConcentricConstraint";
const PARALLEL: &str = "cw::fusion::ParallelConstraint";
const PERPENDICULAR: &str = "cw::fusion::PerpendicularConstraint";
const HORIZONTAL: &str = "cw::fusion::HorizontalConstraint";
const VERTICAL: &str = "cw::fusion::VerticalConstraint";
const EQUAL: &str = "cw::fusion::EqualConstraint";
const COLLINEAR: &str = "cw::fusion::CollinearConstraint";

/// A collection index shifts on deletion. Identify the relation by its participants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::core_api::design) struct Relation {
    pub(super) class: &'static str,
    first: usize,
    second: Option<usize>,
}

impl From<&G> for Relation {
    fn from(c: &G) -> Self {
        let class = match c {
            G::Coincident { .. } => COINCIDENT,
            G::Concentric { .. } => CONCENTRIC,
            G::Horizontal { .. } => HORIZONTAL,
            G::Vertical { .. } => VERTICAL,
            G::Parallel { .. } => PARALLEL,
            G::Perpendicular { .. } => PERPENDICULAR,
            G::Equal { .. } => EQUAL,
            G::Collinear { .. } => COLLINEAR,
            G::MidPoint { .. } => "cw::fusion::MidPointConstraint",
            G::HorizontalPoints { .. } => "cw::fusion::HorizontalPointsConstraint",
            G::VerticalPoints { .. } => "cw::fusion::VerticalPointsConstraint",
            G::Tangent { .. } => "cw::fusion::TangentConstraint",
            G::Smooth { .. } => "cw::fusion::SmoothConstraint",
            G::Symmetry { .. } => "cw::fusion::SymmetryConstraint",
            G::Polygon { .. } => "cw::fusion::PolygonConstraint",
            G::CoincidentToSurface { .. } => "cw::fusion::CoincidentToSurfaceConstraint",
        };
        let ids = c.entities();
        Self {
            class,
            first: ids[0],
            second: ids.get(1).copied(),
        }
    }
}
impl Relation {
    pub(super) fn live(self, d: &Design, k: EntryKey) -> bool {
        d.sketch_constraints(k)
            .is_ok_and(|list| list.iter().any(|c| Self::from(c) == self))
    }
}

fn local_index(d: &Design, sketch: EntryKey, s: Item) -> DesignResult<usize> {
    match s {
        Curve(owner, id, _) if owner == sketch => Ok(curve(d, sketch, id)?.0),
        _ => Err(cw_design::DesignError::bad_call(
            "expected a curve in this sketch",
        )),
    }
}

fn commit(d: &mut Design, k: EntryKey, op: Input) -> DesignResult<ApiValue> {
    d.add_sketch_constraint(k, op)?;
    let last = d
        .sketch_constraints(k)?
        .last()
        .ok_or_else(|| cw_design::DesignError::internal("missing constraint"))?;
    Ok(item(d, Relation(k, Relation::from(last))))
}

fn add_line(o: &ObjRef, a: &[ApiValue], make: fn(usize) -> Input) -> BindingResult<ApiValue> {
    let line = input(&a[0])?;
    on(o, |d, s| {
        let Constraints(k) = s else { unreachable!() };
        commit(d, k, make(local_index(d, k, line)?))
    })
}
fn add_pair(
    o: &ObjRef,
    a: &[ApiValue],
    make: fn(usize, usize) -> Input,
) -> BindingResult<ApiValue> {
    let (x, y) = (input(&a[0])?, input(&a[1])?);
    on(o, |d, s| {
        let Constraints(k) = s else { unreachable!() };
        commit(d, k, make(local_index(d, k, x)?, local_index(d, k, y)?))
    })
}

fn coincident(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let Point(owner, id) = input(&a[0])? else {
        return Err(invalid());
    };
    let other = input(&a[1])?;
    on(o, |d, s| {
        let Constraints(k) = s else { unreachable!() };
        if owner != k {
            return Err(cw_design::DesignError::bad_call("foreign sketch point"));
        }
        let point = SketchPointRef::Entity(id);
        let op = match other {
            Point(sketch, b) if sketch == k => {
                Input::CoincidentPoints(point, SketchPointRef::Entity(b))
            }
            _ => Input::CoincidentToCurve(point, local_index(d, k, other)?),
        };
        commit(d, k, op)
    })
}

fn participant(o: &ObjRef, second: bool) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Relation(k, r) = s else { unreachable!() };
        let id = if second {
            r.second
                .ok_or_else(|| cw_design::DesignError::bad_call("no second entity"))?
        } else {
            r.first
        };
        if d.sketch_point_ids(k)?.contains(&id) {
            return Ok(item(d, Point(k, id)));
        }
        let (_, _, kind, _) = d
            .sketch_curves(k)?
            .into_iter()
            .find(|q| q.0 == id)
            .ok_or_else(|| cw_design::DesignError::bad_call("missing sketch curve"))?;
        Ok(item(d, Curve(k, id, kind)))
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut methods = collection_members("cw.fusion.GeometricConstraint");
    let pair = || {
        vec![
            Param::new("lineOne", object(LINE)),
            Param::new("lineTwo", object(LINE)),
        ]
    };
    let entities = || {
        vec![
            Param::new("entityOne", object(CURVE)),
            Param::new("entityTwo", object(CURVE)),
        ]
    };
    let line = || vec![Param::new("line", object(LINE))];
    methods.extend([
        method(
            "addHorizontal",
            line(),
            "cw.fusion.HorizontalConstraint",
            |o, a| add_line(o, a, Input::Horizontal),
        ),
        method(
            "addVertical",
            line(),
            "cw.fusion.VerticalConstraint",
            |o, a| add_line(o, a, Input::Vertical),
        ),
        method(
            "addParallel",
            pair(),
            "cw.fusion.ParallelConstraint",
            |o, a| add_pair(o, a, Input::Parallel),
        ),
        method(
            "addPerpendicular",
            pair(),
            "cw.fusion.PerpendicularConstraint",
            |o, a| add_pair(o, a, Input::Perpendicular),
        ),
        method(
            "addPerpendicular2",
            vec![
                Param::new("line", object(LINE)),
                Param::new("curve", object(CURVE)),
            ],
            "cw.fusion.PerpendicularConstraint",
            |o, a| add_pair(o, a, Input::PerpendicularToCurve),
        ),
        method(
            "addCollinear",
            pair(),
            "cw.fusion.CollinearConstraint",
            |o, a| add_pair(o, a, Input::Collinear),
        ),
        method(
            "addConcentric",
            entities(),
            "cw.fusion.ConcentricConstraint",
            |o, a| add_pair(o, a, Input::Concentric),
        ),
        method(
            "addEqual",
            vec![
                Param::new("curveOne", object(CURVE)),
                Param::new("curveTwo", object(CURVE)),
            ],
            "cw.fusion.EqualConstraint",
            |o, a| add_pair(o, a, Input::Equal),
        ),
        method(
            "addCoincident",
            vec![
                Param::new("point", object(POINT)),
                Param::new("sketchEntity", object(BASE)),
            ],
            "cw.fusion.CoincidentConstraint",
            coincident,
        ),
    ]);
    let mut classes = vec![
        class(COLLECTION, Some(BASE), methods),
        class(
            RELATION,
            Some(BASE),
            vec![prop("parentSketch", "cw.fusion.Sketch", |o| {
                on(o, |d, s| {
                    let Relation(k, _) = s else { unreachable!() };
                    Ok(item(d, Sketch(k)))
                })
            })],
        ),
    ];
    for (ty, names) in [
        (HORIZONTAL, ("line", "")),
        (VERTICAL, ("line", "")),
        (PARALLEL, ("lineOne", "lineTwo")),
        (COLLINEAR, ("lineOne", "lineTwo")),
        (PERPENDICULAR, ("line", "curve")),
        (EQUAL, ("curveOne", "curveTwo")),
        (CONCENTRIC, ("entityOne", "entityTwo")),
        (COINCIDENT, ("point", "entity")),
        ("cw::fusion::MidPointConstraint", ("line", "point")),
        (
            "cw::fusion::HorizontalPointsConstraint",
            ("pointOne", "pointTwo"),
        ),
        (
            "cw::fusion::VerticalPointsConstraint",
            ("pointOne", "pointTwo"),
        ),
        ("cw::fusion::TangentConstraint", ("curveOne", "curveTwo")),
        ("cw::fusion::SmoothConstraint", ("curveOne", "curveTwo")),
        ("cw::fusion::SymmetryConstraint", ("entityOne", "entityTwo")),
        ("cw::fusion::PolygonConstraint", ("", "")),
        ("cw::fusion::CoincidentToSurfaceConstraint", ("point", "")),
    ] {
        let mut members = Vec::new();
        if !names.0.is_empty() {
            members.push(prop(names.0, "cw.core.Base", |o| participant(o, false)));
        }
        if !names.1.is_empty() {
            members.push(prop(names.1, "cw.core.Base", |o| participant(o, true)));
        }
        classes.push(class(ty, Some(RELATION), members));
    }
    classes
}

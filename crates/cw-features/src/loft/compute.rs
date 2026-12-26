//! Free loft sections resolved in component coordinates.
use super::{
    Component, FeatureError, FeatureId, LoftEndCondition, LoftSectionEntity as Entity, LoftState,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::brep_build::BodyBuilder;
use crate::extrude::ProfileShape;
use crate::polyhedral::{face_loops, newell};
use crate::sections;
use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_geom::{Cone, Surface};
use cw_math::{Point3, Vector3};

const INVALID: FeatureError =
    FeatureError::InternalValidation("the loft sections cannot be joined");

enum Section {
    Ring(Vec<Point3>),
    Circle(Point3, Vector3, f64),
    Point(Point3),
}

fn resolve(c: &Component, e: &Entity) -> Option<Section> {
    match e {
        Entity::Profile(id) => {
            let g = c.profile(*id)?;
            match &g.shape {
                ProfileShape::Circle { center, radius } => Some(Section::Circle(
                    *center,
                    g.normal.try_normalized()?,
                    *radius,
                )),
                ProfileShape::Polygon {
                    points,
                    closed: true,
                } if points.len() >= 3 => Some(Section::Ring(points.clone())),
                _ => None,
            }
        }
        Entity::BRepFace(id) => {
            let (_, body) = c.face_owner(*id)?;
            let mut loops = face_loops(body.topology(), *id)?;
            if loops.len() == 1 && loops[0].len() >= 3 {
                Some(Section::Ring(loops.pop()?))
            } else {
                None
            }
        }
        Entity::SketchPoint(id) => c.sketch_point_position(*id).map(Section::Point),
        Entity::ConstructionPoint(id) => c.construction_point_position(*id).map(Section::Point),
        _ => None,
    }
}

fn round(a: Point3, r: f64, b: Point3, s: f64, solid: bool) -> Result<BRepBody, FeatureError> {
    if solid {
        return TemporaryBRepManager::get()
            .create_cylinder_or_cone(a, r, b, s)
            .map_err(|_| INVALID);
    }
    let axis = (b - a).try_normalized().ok_or(INVALID)?;
    if (r - s).abs() < 1e-10 {
        return sections::circular((a, axis), (b, axis), None, vec![r], false, false);
    }
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(false, false)?;
    let start = builder.circle(a, axis, r)?.0;
    let end = if s == 0. {
        let apex = builder.vertex(b);
        builder.degenerate_edge(apex)?
    } else {
        builder.circle(b, axis, s)?.0
    };
    let cone =
        Cone::create(a, axis, r, ((s - r) / (b - a).length()).atan()).map_err(|_| INVALID)?;
    builder.face(
        shell,
        Surface::Cone(cone),
        &[vec![(start, true)], vec![(end, false)]],
    )?;
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

/// Preserve cyclic order and choose the least displacement of corresponding corners.
fn align(rings: &mut [Vec<Point3>]) -> Result<(), FeatureError> {
    let direction = rings.last().ok_or(INVALID)?[0] - rings[0][0];
    for i in 0..rings.len() {
        if newell(&rings[i]).dot(direction) < 0. {
            rings[i].reverse();
        }
        if i != 0 {
            let score = |index: usize| {
                rings[i - 1]
                    .iter()
                    .zip(rings[i].iter().cycle().skip(index))
                    .map(|(p, q)| {
                        let d = *p - *q;
                        d.dot(d)
                    })
                    .sum::<f64>()
            };
            let best = (0..rings[i].len())
                .min_by(|a, b| score(*a).total_cmp(&score(*b)))
                .ok_or(INVALID)?;
            rings[i].rotate_left(best);
        }
    }
    Ok(())
}

pub(super) fn plan(
    comp: &Component,
    inputs: &InputSnapshot,
    state: &LoftState,
) -> Result<Option<BodyOutcome>, FeatureError> {
    if state.is_closed
        || !state.rails.is_empty()
        || state.sections.iter().any(|s| {
            !matches!(
                s.end_condition,
                LoftEndCondition::Free | LoftEndCondition::PointSharp
            )
        })
    {
        return Ok(None);
    }
    let Some(sections) = state
        .sections
        .iter()
        .map(|s| resolve(comp, &s.entity))
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(None);
    };
    let solid = state.is_solid;
    let axial = |a: Point3, b: Point3, n: Vector3| {
        (b - a).length() > 1e-7 && (b - a).cross(n).length() < 1e-7
    };
    let body = match sections.as_slice() {
        [Section::Circle(a, n, r), Section::Circle(b, m, s)]
            if axial(*a, *b, *n) && axial(*a, *b, *m) =>
        {
            round(*a, *r, *b, *s, solid)?
        }
        [Section::Circle(a, n, r), Section::Point(b)]
        | [Section::Point(b), Section::Circle(a, n, r)]
            if axial(*a, *b, *n) =>
        {
            round(*a, *r, *b, 0., solid)?
        }
        [Section::Ring(a), Section::Ring(b)] if a.len() == b.len() => {
            let mut rings = [a.clone(), b.clone()];
            align(&mut rings)?;
            sections::polygon(&rings, true, solid)?
        }
        _ => return Ok(None),
    };
    sections::outcome(inputs, &body, state.operation, &state.participant_bodies).map(Some)
}

pub(super) fn faces(comp: &mut Component, id: FeatureId, state: &LoftState) {
    let cap = |section: Option<&super::LoftSectionState>| {
        state.is_solid
            && section.is_some_and(|s| {
                !matches!(
                    s.entity,
                    Entity::ConstructionPoint(_) | Entity::SketchPoint(_)
                )
            })
    };
    comp.record_section_faces(
        id,
        state.operation,
        cap(state.sections.first()),
        cap(state.sections.last()),
    );
}

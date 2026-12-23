//! The existing-dimension step: dimensions already on a view enter the engine as locked
//! groups, so the recipes rank them first and propose nothing that repeats them. A linear
//! dimension along a view axis also locks the same distance in the other views of the chain.

use cw_math::{Point2, Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_angular::AngularDimension;
use crate::ade_constraint::{
    CircularDimension, ConstraintKind, DimensionRecipe, FungibleConstraint, LinearDimension,
    LinearDirection, PointRef, ZONE_LOCKED, dimension_point_of,
};
use crate::ade_engine::EngineViewData;
use crate::ade_interview::{InterViewInfo, points_including_fungible_ones};
use crate::ade_linear::{AxisAlignedHelper, find_dimension_point};
use crate::dimension::{Attachment, Dimension, DimensionKind};
use crate::drawing::Drawing;
use crate::view::CurveRef;

/// The footprint of dimensions found on the sheet.
pub const EXISTING_FOOTPRINT: u64 = 0x10_0000_0000;

/// The priority of the dimensions the step adds in the other views.
pub const EXISTING_PRIORITY: i64 = 1;

/// How close two points must be to count as one (the geometry library's point tolerance).
const POINT_TOLERANCE: f64 = 1e-10;

/// The engine curve of view entry `v` a drawing curve stands for (same model edge).
fn engine_curve(
    drawing: &Drawing,
    views: &[EngineViewData],
    v: usize,
    c: CurveRef,
) -> Option<usize> {
    let ev = &views[v].view;
    if c.view != ev.view {
        return None;
    }
    let origin = drawing.view(c.view).ok()?.curve(c.handle)?.origin;
    ev.curves.iter().position(|k| k.origin == origin)
}

/// The engine point an attachment stands for: of its curve's points (a line's two ends, the
/// centre of an arc), the one at the attachment's position.
fn engine_point(
    drawing: &Drawing,
    views: &[EngineViewData],
    v: usize,
    a: &Attachment,
) -> Option<PointRef> {
    let curve = engine_curve(drawing, views, v, a.curve)?;
    let at = drawing.attachment_point(a)?;
    let ev = &views[v].view;
    let roles: &[PointRole] = match ev.curves[curve].shape {
        CurveShape::Line { .. } => &[PointRole::Start, PointRole::End],
        CurveShape::CircArc { .. } => &[PointRole::Center],
        CurveShape::General(_) => &[],
    };
    let point = ev.points.iter().position(|p| {
        p.curve == curve
            && roles.contains(&p.role)
            && Point2::new(p.position[0], p.position[1]).distance_to(at) <= POINT_TOLERANCE
    })?;
    // Only points gathered into a dimension point carry a dimension.
    let r = PointRef { view: v, point };
    dimension_point_of(views, r).map(|_| r)
}

/// The axis a direction runs along: x, y, or neither.
fn axis_of(d: Vector3) -> LinearDirection {
    let tol = Tolerance::default();
    if d.length() > 0.0 && d.is_parallel_to_with(Vector3::X, tol) {
        LinearDirection::X
    } else if d.length() > 0.0 && d.is_parallel_to_with(Vector3::Y, tol) {
        LinearDirection::Y
    } else {
        LinearDirection::Aligned
    }
}

fn position(views: &[EngineViewData], p: PointRef) -> [f64; 3] {
    views[p.view].view.points[p.point].position
}

/// The constraint a dimension of view entry `v` stands for, when its geometry is in the
/// engine.
fn constraint_of(
    drawing: &Drawing,
    views: &[EngineViewData],
    v: usize,
    d: &Dimension,
) -> Option<ConstraintKind> {
    match &d.kind {
        DimensionKind::Linear {
            start,
            end,
            aligned,
            horizontal,
        } => {
            let s = engine_point(drawing, views, v, start)?;
            let e = engine_point(drawing, views, v, end)?;
            let (ps, pe) = (position(views, s), position(views, e));
            let span = Vector3::new(pe[0] - ps[0], pe[1] - ps[1], pe[2] - ps[2]);
            if span.length() <= POINT_TOLERANCE {
                return None;
            }
            // A rotated dimension measures the span along its rotation.
            let along = if *aligned {
                span
            } else if *horizontal {
                Vector3::new(span.x, 0.0, 0.0)
            } else {
                Vector3::new(0.0, span.y, 0.0)
            };
            Some(ConstraintKind::Linear(LinearDimension {
                start: s,
                end: e,
                direction: axis_of(along),
            }))
        }
        DimensionKind::Diameter { curve } | DimensionKind::Radius { curve } => {
            let k = engine_curve(drawing, views, v, *curve)?;
            match views[v].view.curves[k].shape {
                CurveShape::CircArc { .. } => Some(ConstraintKind::Circular(
                    CircularDimension::new(views, v, k),
                )),
                _ => None,
            }
        }
        DimensionKind::Angular { first, second } => {
            let a = engine_curve(drawing, views, v, *first)?;
            let b = engine_curve(drawing, views, v, *second)?;
            let line = |k: usize| matches!(views[v].view.curves[k].shape, CurveShape::Line { .. });
            if a == b || !line(a) || !line(b) {
                return None;
            }
            Some(ConstraintKind::Angular(AngularDimension {
                view: v,
                first: a,
                second: b,
            }))
        }
        DimensionKind::Ordinate {
            point,
            datum,
            along_x,
        } => {
            let o = drawing.attachment_point(datum)?;
            let origin = find_dimension_point(&views[v], [o.x, o.y, 0.0])?;
            let s = PointRef {
                view: v,
                point: views[v].dims[origin].points[0],
            };
            let e = engine_point(drawing, views, v, point)?;
            Some(ConstraintKind::Linear(LinearDimension {
                start: s,
                end: e,
                direction: if *along_x {
                    LinearDirection::X
                } else {
                    LinearDirection::Y
                },
            }))
        }
        _ => None,
    }
}

/// The same distance in every view of the chain where its direction shows: in each, a
/// dimension between the points lined up with its two ends. Returns the groups made.
fn in_other_views(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    helpers: &mut [[AxisAlignedHelper; 2]],
    l: &LinearDimension,
) -> Vec<usize> {
    let v = l.start.view;
    let info = InterViewInfo::new(views, recipe);
    let a = match l.direction {
        LinearDirection::X => 0,
        LinearDirection::Y => 1,
        LinearDirection::Aligned => return Vec::new(),
    };
    let d3 = info.views[v].dirs[a];
    let (Some(s), Some(e)) = (
        dimension_point_of(views, l.start),
        dimension_point_of(views, l.end),
    ) else {
        return Vec::new();
    };
    let from = points_including_fungible_ones(&info, views, v, s, d3);
    let to = points_including_fungible_ones(&info, views, v, e, d3);
    let mut out = Vec::new();
    for w in 0..views.len() {
        let Some(b) = info.views[w].axis_of(d3) else {
            continue;
        };
        if from[w].is_empty() || to[w].is_empty() {
            continue;
        }
        let helper = &mut helpers[w][b];
        helper.force_input = true;
        if let Some(g) = helper.create_and_add(views, recipe, &from[w], &to[w]) {
            out.push(g);
        }
    }
    out
}

/// Put the dimensions on the sheet's views into the engine-level recipe: each as a locked
/// group, a linear one along a view axis joined by the same distance in the other views.
pub fn run_existing_dimension_step(
    drawing: &Drawing,
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
) {
    let mut helpers: Vec<[AxisAlignedHelper; 2]> = (0..views.len())
        .map(|v| {
            [0, 1].map(|axis| {
                AxisAlignedHelper::new(
                    views,
                    v,
                    axis,
                    [EXISTING_FOOTPRINT, 0, 0, 0],
                    EXISTING_PRIORITY,
                )
            })
        })
        .collect();
    for v in 0..views.len() {
        let id = views[v].view.view;
        let Ok(sheet) = drawing.view_sheet(id) else {
            continue;
        };
        let Ok(s) = drawing.sheet(sheet) else {
            continue;
        };
        let dims: Vec<Dimension> = s
            .content
            .dimensions
            .iter()
            .filter(|d| d.view == id)
            .cloned()
            .collect();
        for d in &dims {
            let Some(kind) = constraint_of(drawing, views, v, d) else {
                continue;
            };
            let linear = match &kind {
                ConstraintKind::Linear(l) => Some(*l),
                _ => None,
            };
            let mut c = FungibleConstraint::new(kind);
            c.set_zone(ZONE_LOCKED);
            c.set_footprint(&[EXISTING_FOOTPRINT, 0, 0, 0]);
            c.entity = Some(d.id);
            if recipe.add_dimension(views, c, None).is_none() {
                continue;
            }
            let Some(l) = linear else {
                continue;
            };
            let groups = in_other_views(views, recipe, &mut helpers, &l);
            // Join every group made into the first; merging removes a group, so later
            // indices move down.
            let mut groups = groups;
            for i in 1..groups.len() {
                let (into, from) = (groups[0], groups[i]);
                if into == from {
                    continue;
                }
                if recipe.merge(into, from) {
                    for g in groups.iter_mut().skip(i + 1) {
                        if *g > from {
                            *g -= 1;
                        }
                    }
                    if groups[0] > from {
                        groups[0] -= 1;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_engine::{DimensionEngine, DimensionRunSettings};
    use crate::drawing::{EntityId, SheetId, ViewId};
    use crate::enums::{
        DrawingStandardTypes, DrawingUnitTypes, ViewCurveTypes, ViewOrientationTypes,
    };
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;

    /// A 10 x 6 x 2 cm block's front view, with a view projected above it when `top`.
    fn block(top: bool) -> (Drawing, SheetId, ViewId) {
        let model = StaticModel::new("Part").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(10.0, 6.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 100.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        if top {
            let mut p = d.create_projected_view_input(v).unwrap();
            p.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 250.0)));
            d.add_projected_view(s, &p).unwrap();
        }
        (d, s, v)
    }

    /// A horizontal dimension along the front view's bottom edge.
    fn width_dimension(d: &mut Drawing, s: SheetId, v: ViewId) -> EntityId {
        let bottom = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .filter(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Line)
            .min_by(|a, b| {
                let ya = d.curve_start_point(*a).unwrap().coordinate().y
                    + d.curve_end_point(*a).unwrap().coordinate().y;
                let yb = d.curve_start_point(*b).unwrap().coordinate().y
                    + d.curve_end_point(*b).unwrap().coordinate().y;
                ya.total_cmp(&yb)
            })
            .unwrap();
        let a = d.curve_start_point(bottom).unwrap();
        let b = d.curve_end_point(bottom).unwrap();
        let place = DrawingPoint::create(Point2::new(200.0, 40.0));
        d.add_linear_dimension(s, Some(&a), Some(&b), Some(&place), false)
            .unwrap()
    }

    fn engine(d: &Drawing, v: ViewId) -> DimensionEngine {
        let mut e = DimensionEngine::new(
            &engine_view(d, v).unwrap().unwrap(),
            &DimensionRunSettings::defaults(true),
        );
        e.initialize_on(Some(d));
        e
    }

    #[test]
    fn a_dimension_on_the_view_becomes_a_locked_group() {
        let (mut d, s, v) = block(false);
        let id = width_dimension(&mut d, s, v);
        let e = engine(&d, v);
        let r = &e.engine_level_recipe;
        assert_eq!(r.groups.len(), 1);
        let m = r.groups[0].members[0];
        let c = &r.constraints[m];
        assert_eq!(c.zone, ZONE_LOCKED);
        assert_eq!(c.entity, Some(id));
        assert_eq!(c.footprint, [EXISTING_FOOTPRINT, 0, 0, 0]);
        let ConstraintKind::Linear(l) = c.kind else {
            panic!("{:?}", c.kind);
        };
        assert_eq!(l.direction, LinearDirection::X);
        let w = (position(&e.views, l.end)[0] - position(&e.views, l.start)[0]).abs();
        assert!((w - 100.0).abs() < 1e-6, "{w}");
    }

    #[test]
    fn the_same_width_in_the_view_above_joins_the_locked_group() {
        let (mut d, s, v) = block(true);
        width_dimension(&mut d, s, v);
        let e = engine(&d, v);
        assert_eq!(e.views.len(), 2);
        let r = &e.engine_level_recipe;
        assert_eq!(r.groups.len(), 1, "{:?}", r.groups);
        let views: Vec<usize> = r.groups[0]
            .members
            .iter()
            .map(|&m| r.constraints[m].view())
            .collect();
        assert!(views.contains(&0) && views.contains(&1), "{views:?}");
        let best = r.best_of(&e.views, 0).unwrap();
        assert_eq!(r.constraints[best].zone, ZONE_LOCKED);
    }

    #[test]
    fn a_view_without_dimensions_adds_nothing() {
        let (d, _, v) = block(true);
        let e = engine(&d, v);
        assert!(e.engine_level_recipe.groups.is_empty());
    }
}

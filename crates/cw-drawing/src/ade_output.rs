//! The drawing dimensions a dimensioning run creates from the engine's dimensions: where each
//! kind is placed and what text it carries.

use cw_math::{Point2, Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, LinearDimension, LinearDirection, PointRef,
    dimension_point_of, position,
};
use crate::ade_engine::EngineViewData;
use crate::ade_modifiers::{axis_aligned_dimensions, edge_shared_by};
use crate::ade_ordinate::ORDINATE_FOOTPRINT;
use crate::dimension::{AttachRole, Attachment, DimensionKind};
use crate::drawing::{Drawing, ViewId};
use crate::geometry2d::ViewGeometry;
use crate::projection::{CurveOrigin, EdgeCurve3};
use crate::view::CurveRef;

/// The angle a diameter dimension crosses its circle at (radians).
pub const DIAMETER_ANGLE: f64 = 0.523_598_775_598_298_8;

/// The geometric tolerance the host's tests use.
const GLOBAL: Tolerance = Tolerance {
    equal_point: 1e-10,
    equal_vector: 1e-10,
};

/// The text of a linear dimension measuring a diameter: the diameter sign before the value.
pub const DIAMETER_TEXT: &str = "\u{2205}<>";

/// The value placeholder in a dimension text.
pub const VALUE_PLACEHOLDER: &str = "<>";

/// The smallest radius of an angular dimension's arc (paper mm): 5 mm, or 0.19685 in when
/// the measurement is English.
fn min_angular_radius(metric: bool) -> f64 {
    if metric {
        5.0
    } else {
        0.196_850_393_700_787_38 * 25.4
    }
}

/// What a run's output depends on besides the engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputContext {
    /// The datum corner of the recipe.
    pub datum: i32,
    /// The distance between a view and the first dimension line (paper mm): the dimension
    /// style's baseline spacing times its scale (1 when the scale is 0).
    pub spacing: f64,
    /// Metric measurement.
    pub metric: bool,
}

/// A drawing dimension to create.
#[derive(Clone, Debug, PartialEq)]
pub struct CreatedDimension {
    /// Its view.
    pub view: ViewId,
    /// What it measures.
    pub kind: DimensionKind,
    /// The dimension line point, chord point or arc point.
    pub placement: Point2,
    /// The text that replaces the measured value, with `<>` standing for it.
    pub text: Option<String>,
}

/// Where horizontal and vertical dimension lines of a view start: one spacing outside the
/// datum corner of the view's paper extent, below or above it for horizontal ones, left or
/// right of it for vertical ones.
#[must_use]
pub fn anchors(lo: Point2, hi: Point2, datum: i32, spacing: f64) -> (Point2, Point2) {
    let (c, dx, dy) = match datum {
        0 => (lo, -1.0, -1.0),
        1 => (Point2::new(hi.x, lo.y), 1.0, -1.0),
        2 => (Point2::new(lo.x, hi.y), -1.0, 1.0),
        3 => (hi, 1.0, 1.0),
        _ => (Point2::new(0.0, 0.0), 0.0, 0.0),
    };
    (
        Point2::new(c.x, c.y + spacing * dy),
        Point2::new(c.x + spacing * dx, c.y),
    )
}

/// The drawing curve and role a view point stands for: a drawn piece of its edge that ends
/// there, else the whole edge (which a hidden or partly hidden edge needs).
fn attachment_of(drawing: &Drawing, views: &[EngineViewData], p: PointRef) -> Option<Attachment> {
    let ev = &views[p.view].view;
    let vp = ev.points.get(p.point)?;
    let origin = ev.curves.get(vp.curve)?.origin;
    let view = drawing.view(ev.view).ok()?;
    let at = Point2::new(vp.position[0], vp.position[1]);
    let near = |q: Point2| q.distance_to(at) <= 1e-6;
    let role_on = |g: &ViewGeometry| match vp.role {
        PointRole::Center => match g {
            ViewGeometry::Circle { .. } | ViewGeometry::Arc { .. } => Some(AttachRole::Center),
            _ => None,
        },
        _ if g.start_point().is_some_and(near) => Some(AttachRole::Start),
        _ if g.end_point().is_some_and(near) => Some(AttachRole::End),
        _ => None,
    };
    let attach = |handle: u64, role: AttachRole| Attachment {
        curve: CurveRef {
            view: ev.view,
            handle,
        },
        role,
    };
    view.curves()
        .iter()
        .filter(|c| c.origin == origin)
        .find_map(|c| role_on(&c.geometry).map(|r| attach(c.handle(), r)))
        .or_else(|| {
            view.edges
                .iter()
                .filter(|e| e.origin == origin)
                .find_map(|e| role_on(&e.geometry).map(|r| attach(e.handle, r)))
        })
}

/// The drawing curve showing an engine curve: its first drawn piece, else the whole edge.
fn curve_of(
    drawing: &Drawing,
    views: &[EngineViewData],
    view: usize,
    curve: usize,
) -> Option<CurveRef> {
    let ev = &views[view].view;
    let origin = ev.curves.get(curve)?.origin;
    let v = drawing.view(ev.view).ok()?;
    v.curves()
        .iter()
        .find(|c| c.origin == origin)
        .map(|c| c.handle())
        .or_else(|| {
            v.edges
                .iter()
                .find(|e| e.origin == origin)
                .map(|e| e.handle)
        })
        .map(|handle| CurveRef {
            view: ev.view,
            handle,
        })
}

/// The point a dimension point stands for: the first sheet point it gathers.
fn representative(views: &[EngineViewData], p: PointRef) -> PointRef {
    match dimension_point_of(views, p) {
        Some(d) => PointRef {
            view: p.view,
            point: views[p.view].dims[d].points[0],
        },
        None => p,
    }
}

/// Some dimension of the group spanning the same stretch runs along an edge that is a
/// circle seen edge on: a straight sheet edge as long as the circle's diameter.
fn measures_diameter_edge_on(views: &[EngineViewData], recipe: &DimensionRecipe, m: usize) -> bool {
    axis_aligned_dimensions(views, recipe, m)
        .into_iter()
        .any(|o| {
            let ConstraintKind::Linear(l) = recipe.constraints[o].kind else {
                return false;
            };
            let v = &views[l.start.view];
            let (Some(a), Some(b)) = (
                dimension_point_of(views, l.start),
                dimension_point_of(views, l.end),
            ) else {
                return false;
            };
            let Some(e) = edge_shared_by(v, a, b) else {
                return false;
            };
            let curve = &v.view.curves[e];
            let (EdgeCurve3::Arc { radius, .. }, CurveShape::Line { start, end }) =
                (&curve.model, &curve.shape)
            else {
                return false;
            };
            (start.distance_to(*end) - (radius + radius)).abs() <= 1e-6
        })
}

/// Each end of the dimension is a single silhouette edge, both silhouettes of one face, and
/// both edges are straight and square to the measured direction.
fn measures_diameter_between_silhouettes(views: &[EngineViewData], l: &LinearDimension) -> bool {
    let silhouette = |p: PointRef| -> Option<(usize, usize)> {
        let d = dimension_point_of(views, p)?;
        let dp = &views[p.view].dims[d];
        if dp.points.len() != 1 {
            return None;
        }
        let e = views[p.view].view.points[dp.points[0]].curve;
        match views[p.view].view.curves[e].origin {
            CurveOrigin::Silhouette { .. } => Some((p.view, e)),
            CurveOrigin::Edge { .. } => None,
        }
    };
    let (Some(s), Some(t)) = (silhouette(l.start), silhouette(l.end)) else {
        return false;
    };
    let (cs, ct) = (&views[s.0].view.curves[s.1], &views[t.0].view.curves[t.1]);
    if cs.origin != ct.origin {
        return false;
    }
    let dir = l.direction(views);
    let dir = Vector3::new(dir[0], dir[1], dir[2]);
    [cs, ct].iter().all(|c| match c.shape {
        CurveShape::Line { start, end } => dir
            .is_perpendicular_to_with(Vector3::new(end.x - start.x, end.y - start.y, 0.0), GLOBAL),
        _ => false,
    })
}

/// Of the dimensions of a group spanning the same stretch, the one lying nearest the
/// ordinate origin across its direction: horizontal dimensions compare their `y`, vertical
/// ones their `x`, each by its end nearer the origin; the first wins a tie. The recipes of a
/// drawing set no ordinate origin, so it is the sheet's origin.
fn nearest_to_origin(views: &[EngineViewData], recipe: &DimensionRecipe, m: usize) -> usize {
    let set = axis_aligned_dimensions(views, recipe, m);
    if set.len() < 2 {
        return m;
    }
    let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
        return m;
    };
    let dir = l.direction(views);
    let k =
        usize::from(Vector3::new(dir[0], dir[1], dir[2]).is_parallel_to_with(Vector3::X, GLOBAL));
    let reach = |o: usize| {
        let ConstraintKind::Linear(ol) = recipe.constraints[o].kind else {
            return f64::INFINITY;
        };
        let a = (position(views, ol.start)[k]).abs();
        let b = (position(views, ol.end)[k]).abs();
        if a <= b { a } else { b }
    };
    let mut best = set[0];
    for &o in &set[1..] {
        if reach(o) < reach(best) {
            best = o;
        }
    }
    best
}

/// An ordinate dimension from a linear one: the end lying on the origin's line (the sheet
/// origin, within 1e-6) is the datum, else the end is; the leader ends at the horizontal
/// anchor whichever axis it measures.
fn ordinate(
    drawing: &Drawing,
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    m: usize,
    ctx: OutputContext,
) -> Option<CreatedDimension> {
    let m = nearest_to_origin(views, recipe, m);
    let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
        return None;
    };
    let dir = l.direction(views);
    let along_x = Vector3::new(dir[0], dir[1], dir[2]).is_parallel_to_with(Vector3::X, GLOBAL);
    let k = if along_x { 0 } else { 1 };
    let (first, second) = if position(views, l.start)[k].abs() <= 1e-6 {
        (l.start, l.end)
    } else {
        (l.end, l.start)
    };
    let datum = attachment_of(drawing, views, representative(views, first))?;
    let point = attachment_of(drawing, views, representative(views, second))?;
    let view = views[l.start.view].view.view;
    let (lo, hi) = drawing.view(view).ok()?.extent_mm()?;
    let (h, _) = anchors(lo, hi, ctx.datum, ctx.spacing);
    Some(CreatedDimension {
        view,
        kind: DimensionKind::Ordinate {
            point,
            datum,
            along_x,
        },
        placement: h,
        text: None,
    })
}

fn linear(
    drawing: &Drawing,
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    m: usize,
    l: &LinearDimension,
    ctx: OutputContext,
) -> Option<CreatedDimension> {
    let dir = l.direction(views);
    let horizontal = Vector3::new(dir[0], dir[1], dir[2]).is_parallel_to_with(Vector3::X, GLOBAL);
    // Each end starts from the nearest end of a center mark on it when it has one (the start
    // nearest the end's point, the end nearest wherever the start went), else from its point.
    let dim_of = |p: PointRef| dimension_point_of(views, p).map(|d| &views[p.view].dims[d]);
    let at = |p: PointRef| dim_of(p).map_or_else(|| position(views, p), |d| d.position);
    let mark = |e: crate::ade_center_mark::CenterMarkPoint| Attachment {
        curve: e.curve,
        role: AttachRole::CenterMarkEnd(e.end),
    };
    let (start, start_at) = match dim_of(l.start)
        .and_then(|d| crate::ade_center_mark::nearest_end(d, horizontal, at(l.end)))
    {
        Some(e) => (mark(e), e.position),
        None => (
            attachment_of(drawing, views, representative(views, l.start))?,
            at(l.start),
        ),
    };
    let end = match dim_of(l.end)
        .and_then(|d| crate::ade_center_mark::nearest_end(d, horizontal, start_at))
    {
        Some(e) => mark(e),
        None => attachment_of(drawing, views, representative(views, l.end))?,
    };
    let view = views[l.start.view].view.view;
    let (lo, hi) = drawing.view(view).ok()?.extent_mm()?;
    let (h, v) = anchors(lo, hi, ctx.datum, ctx.spacing);
    let vertical = l.direction == LinearDirection::Y
        || (l.direction == LinearDirection::Aligned
            && Vector3::new(dir[0], dir[1], dir[2]).is_parallel_to_with(Vector3::Y, GLOBAL));
    let text = (measures_diameter_edge_on(views, recipe, m)
        || measures_diameter_between_silhouettes(views, l))
    .then(|| DIAMETER_TEXT.to_owned());
    Some(CreatedDimension {
        view,
        kind: DimensionKind::Linear {
            start,
            end,
            aligned: !horizontal && !vertical,
            horizontal,
        },
        placement: if horizontal { h } else { v },
        text,
    })
}

/// A radius dimension's chord point: past the centre by the sum of the vectors to the arc's
/// ends, or toward the arc's middle when they cancel out.
fn radius_chord(center: Point2, start: Point2, end: Point2, mid: Point2) -> Point2 {
    let sum = (start - center) + (end - center);
    if sum.length() < 1e-10 {
        center + (mid - center)
    } else {
        center + sum
    }
}

/// The arc point of an angular dimension between two straight edges.
fn angular_arc_point(first: (Point2, Point2), second: (Point2, Point2), metric: bool) -> Point2 {
    let (p1, p2) = first;
    let (p3, p4) = second;
    let d1 = p2 - p1;
    let d2 = p4 - p3;
    let cross = d1.x * d2.y - d1.y * d2.x;
    let i = if Vector3::new(d1.x, d1.y, 0.0)
        .is_parallel_to_with(Vector3::new(d2.x, d2.y, 0.0), GLOBAL)
        || cross == 0.0
    {
        p4
    } else {
        let t = ((p3.x - p1.x) * d2.y - (p3.y - p1.y) * d2.x) / cross;
        p1 + d1 * t
    };
    let u = if i.distance_to(p2) < i.distance_to(p1) {
        p1 - i
    } else {
        p2 - i
    };
    let v = if i.distance_to(p4) < i.distance_to(p3) {
        p3 - i
    } else {
        p4 - i
    };
    let (lu, lv) = (u.length(), v.length());
    let c = min_angular_radius(metric);
    let shorter = lu.min(lv) * 0.8;
    let r = if c <= shorter {
        shorter
    } else {
        c.max(lu.max(lv) * 0.5)
    };
    let s = u + v;
    let n = if s.length() > 0.0 { s / s.length() } else { s };
    i + n * r
}

/// The drawing dimension an engine dimension becomes, when its geometry is on the sheet.
#[must_use]
pub fn created_dimension(
    drawing: &Drawing,
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    m: usize,
    ctx: OutputContext,
) -> Option<CreatedDimension> {
    match &recipe.constraints[m].kind {
        ConstraintKind::Linear(_)
            if recipe.constraints[m].has_footprint_of(&[ORDINATE_FOOTPRINT, 0, 0, 0]) =>
        {
            ordinate(drawing, views, recipe, m, ctx)
        }
        ConstraintKind::Linear(l) => linear(drawing, views, recipe, m, l, ctx),
        ConstraintKind::Circular(k) => {
            let curve = curve_of(drawing, views, k.view, k.curve)?;
            let ev = &views[k.view].view;
            let CurveShape::CircArc {
                center,
                radius,
                start,
                end,
                ..
            } = ev.curves[k.curve].shape
            else {
                return None;
            };
            let (kind, placement) = if k.radial {
                let mid = drawing.curve_mid_point(curve).ok()?.coordinate();
                (
                    DimensionKind::Radius { curve },
                    radius_chord(center, start, end, mid),
                )
            } else {
                (
                    DimensionKind::Diameter { curve },
                    Point2::new(
                        center.x + DIAMETER_ANGLE.cos() * radius,
                        center.y + DIAMETER_ANGLE.sin() * radius,
                    ),
                )
            };
            Some(CreatedDimension {
                view: ev.view,
                kind,
                placement,
                text: None,
            })
        }
        ConstraintKind::Angular(a) => {
            let ends = |c: usize| match views[a.view].view.curves[c].shape {
                CurveShape::Line { start, end } => Some((start, end)),
                _ => None,
            };
            let (f, s) = (ends(a.first)?, ends(a.second)?);
            Some(CreatedDimension {
                view: views[a.view].view.view,
                kind: DimensionKind::Angular {
                    first: curve_of(drawing, views, a.view, a.first)?,
                    second: curve_of(drawing, views, a.view, a.second)?,
                },
                placement: angular_arc_point(f, s, ctx.metric),
                text: None,
            })
        }
        ConstraintKind::HoleNote(_) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn anchors_sit_one_spacing_outside_the_datum_corner() {
        let lo = Point2::new(10.0, 20.0);
        let hi = Point2::new(110.0, 80.0);
        let (h, v) = anchors(lo, hi, 0, 10.0);
        assert_eq!((h, v), (Point2::new(10.0, 10.0), Point2::new(0.0, 20.0)));
        let (h, v) = anchors(lo, hi, 3, 10.0);
        assert_eq!((h, v), (Point2::new(110.0, 90.0), Point2::new(120.0, 80.0)));
        let (h, v) = anchors(lo, hi, 4, 10.0);
        assert_eq!((h, v), (Point2::new(0.0, 0.0), Point2::new(0.0, 0.0)));
    }

    #[test]
    fn a_quarter_arc_chord_point_lies_past_the_centre_by_both_end_vectors() {
        let c = Point2::new(0.0, 0.0);
        let p = radius_chord(
            c,
            Point2::new(5.0, 0.0),
            Point2::new(0.0, 5.0),
            Point2::new(9.0, 9.0),
        );
        assert_eq!(p, Point2::new(5.0, 5.0));
        let p = radius_chord(
            c,
            Point2::new(5.0, 0.0),
            Point2::new(-5.0, 0.0),
            Point2::new(0.0, 5.0),
        );
        assert_eq!(p, Point2::new(0.0, 5.0));
    }

    #[test]
    fn an_angular_arc_takes_most_of_the_shorter_edge_or_the_minimum() {
        // Two 20 mm edges meeting at the origin: 0.8 × 20 = 16 along the bisector.
        let p = angular_arc_point(
            (Point2::new(0.0, 0.0), Point2::new(20.0, 0.0)),
            (Point2::new(0.0, 0.0), Point2::new(0.0, 20.0)),
            true,
        );
        let r = 16.0 / 2f64.sqrt();
        assert!(p.distance_to(Point2::new(r, r)) < 1e-9);
        // Short edges (4 and 6 mm): 0.8 × 4 < 5, so max(5, 0.5 × 6) = 5.
        let p = angular_arc_point(
            (Point2::new(0.0, 0.0), Point2::new(4.0, 0.0)),
            (Point2::new(0.0, 0.0), Point2::new(0.0, 6.0)),
            true,
        );
        assert!((p.distance_to(Point2::new(0.0, 0.0)) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn an_ordinate_step_dimension_becomes_an_ordinate_dimension() {
        use crate::ade::engine_view;
        use crate::ade_constraint::RecipeSettings;
        use crate::ade_engine::{DimensionEngine, DimensionRunSettings};
        use crate::ade_ordinate::run_ordinate_step;
        use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
        use crate::model::{ModelBody, StaticModel};
        use crate::view::DrawingPoint;

        let model = StaticModel::new("Part").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(10.0, 6.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let mut e = DimensionEngine::new(
            &engine_view(&d, v).unwrap().unwrap(),
            &DimensionRunSettings::defaults(true),
        );
        e.initialize();
        let mut recipe = DimensionRecipe::new(RecipeSettings::default());
        run_ordinate_step(&e.views, &mut recipe, 1);
        let ctx = OutputContext {
            datum: 0,
            spacing: 10.0,
            metric: true,
        };
        let made: Vec<_> = (0..recipe.constraints.len())
            .filter_map(|m| created_dimension(&d, &e.views, &recipe, m, ctx))
            .collect();
        assert!(!made.is_empty());
        for c in &made {
            assert!(
                matches!(c.kind, DimensionKind::Ordinate { .. }),
                "{:?}",
                c.kind
            );
            assert_eq!(c.view, v);
        }
        assert!(
            made.iter()
                .any(|c| matches!(c.kind, DimensionKind::Ordinate { along_x: true, .. }))
        );
        assert!(
            made.iter()
                .any(|c| matches!(c.kind, DimensionKind::Ordinate { along_x: false, .. }))
        );
    }
}

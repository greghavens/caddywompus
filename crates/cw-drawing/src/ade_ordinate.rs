//! The dimension engine's ordinate step: every coordinate of a view measured from one
//! origin, vertically and then horizontally.

use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{AxisAlignedHelper, sort_dimension_points};

/// The ordinate step's footprint bit.
pub const ORDINATE_FOOTPRINT: u64 = 0x2000_0000_0000;

/// The ordinate step's default priority.
pub const ORDINATE_PRIORITY: i64 = 2500;

/// The tolerance two coordinates are the same within.
const TOLERANCE: f64 = 1e-6;

/// The dimension point a datum corner picks as the origin of a view: walking the points in
/// order, a point becomes the origin when it is at or beyond the current one toward the
/// datum's side in both `x` and `y` (bottom left 0 and 4, bottom right 1, top left 2, top
/// right 3).
#[must_use]
pub fn origin(view: &EngineViewData, datum: i32) -> Option<usize> {
    let (mut bx, mut by) = match datum {
        1 => (f64::MIN_POSITIVE, f64::MAX),
        2 => (f64::MAX, f64::MIN_POSITIVE),
        3 => (f64::MIN_POSITIVE, f64::MIN_POSITIVE),
        _ => (f64::MAX, f64::MAX),
    };
    let toward_max_x = matches!(datum, 1 | 3);
    let toward_max_y = matches!(datum, 2 | 3);
    let beyond = |v: f64, best: f64, toward_max: bool| {
        (v - best).abs() < TOLERANCE || if toward_max { v > best } else { v < best }
    };
    let mut out = None;
    for (i, d) in view.dims.iter().enumerate() {
        let (x, y) = (d.position[0], d.position[1]);
        if beyond(x, bx, toward_max_x) && beyond(y, by, toward_max_y) {
            out = Some(i);
            bx = x;
            by = y;
        }
    }
    out
}

/// Dimensions along one axis from the origin to every coordinate of a view; the origin
/// becomes the view's fixed point.
fn ordinate_axis(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    v: usize,
    datum: i32,
    axis: usize,
    origin: Option<usize>,
    priority: i64,
) {
    if views[v].dims.is_empty() {
        return;
    }
    let helper = AxisAlignedHelper::new(views, v, axis, [ORDINATE_FOOTPRINT, 0, 0, 0], priority);
    let at_origin = origin
        .map(|o| helper.points_at_coordinate(views, o))
        .unwrap_or_default();
    if at_origin.is_empty() && datum != 4 {
        return;
    }
    recipe.fixed_points.retain(|&(w, _)| w != v);
    if let Some(o) = origin {
        recipe.fixed_points.push((v, o));
    }
    let all: Vec<usize> = (0..views[v].dims.len()).collect();
    let sorted = sort_dimension_points(&views[v], axis, &all);
    if sorted.len() <= 1 {
        return;
    }
    let start = if at_origin.is_empty() {
        sorted[0].1.clone()
    } else {
        at_origin
    };
    for (_, list) in &sorted {
        if !start.is_empty() && !list.is_empty() {
            helper.create_and_add(views, recipe, &start, list);
        }
        if recipe.is_limit_reached() {
            break;
        }
    }
}

/// Run the ordinate step on every view until the recipe is full: from the origin (the
/// view's fixed point when the datum is a fixed point and the view has one, else the
/// datum's corner), vertical dimensions to every `y`, then horizontal ones to every `x`.
pub fn run_ordinate_step(views: &[EngineViewData], recipe: &mut DimensionRecipe, priority: i64) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let datum = recipe.settings.datum;
        let fixed = recipe.fixed_point(v);
        let o = if datum == 4 && fixed.is_some() {
            fixed
        } else {
            origin(&views[v], datum)
        };
        ordinate_axis(views, recipe, v, datum, 1, o, priority);
        ordinate_axis(views, recipe, v, datum, 0, o, priority);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_constraint::{ConstraintKind, LinearDirection, RecipeSettings};
    use crate::ade_engine::DimensionEngine;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    fn block_front() -> DimensionEngine {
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
        let mut e = DimensionEngine::new(&engine_view(&d, v).unwrap().unwrap());
        e.initialize();
        e
    }

    #[test]
    fn each_datum_corner_picks_its_corner_of_the_view() {
        let e = block_front();
        let view = &e.views[0];
        let (lo, hi) = view
            .dims
            .iter()
            .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), d| {
                (
                    [lo[0].min(d.position[0]), lo[1].min(d.position[1])],
                    [hi[0].max(d.position[0]), hi[1].max(d.position[1])],
                )
            });
        for (datum, want) in [
            (0, [lo[0], lo[1]]),
            (1, [hi[0], lo[1]]),
            (2, [lo[0], hi[1]]),
            (3, [hi[0], hi[1]]),
            (4, [lo[0], lo[1]]),
        ] {
            let o = origin(view, datum).unwrap();
            let p = view.dims[o].position;
            assert!(
                (p[0] - want[0]).abs() < 1e-9 && (p[1] - want[1]).abs() < 1e-9,
                "datum {datum}: {p:?}"
            );
        }
    }

    #[test]
    fn a_block_gets_its_height_then_its_width_from_the_origin() {
        let e = block_front();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_ordinate_step(&e.views, &mut r, ORDINATE_PRIORITY);
        let got: Vec<(LinearDirection, f64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [ORDINATE_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, ORDINATE_PRIORITY);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (l.direction, l.measuring_distance(&e.views))
            })
            .collect();
        assert_eq!(
            got,
            vec![(LinearDirection::Y, 60.0), (LinearDirection::X, 100.0)]
        );
        assert_eq!(r.fixed_point(0), origin(&e.views[0], 0));
    }
}

//! The dimension engine's ordinate step: every coordinate of a view measured from one
//! origin, vertically and then horizontally.

use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{AxisAlignedHelper, sort_dimension_points};

/// The ordinate step's footprint bit.
pub const ORDINATE_FOOTPRINT: u64 = 0x2000_0000_0000;

/// The ordinate step's default priority.
pub const ORDINATE_PRIORITY: i64 = 2500;

/// The symmetric-with-ordinate step's footprint bit (its end-to-end dimensions; its
/// ordinates carry the ordinate step's).
pub const SYMMETRIC_ORDINATE_FOOTPRINT: u64 = 0x8000_0000_0000;

/// The symmetric-with-ordinate step's default priority.
pub const SYMMETRIC_ORDINATE_PRIORITY: i64 = 100;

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

/// Dimensions along one axis from the origin to every coordinate of `points`; the origin
/// becomes the view's fixed point.
#[allow(clippy::too_many_arguments)]
fn ordinate_axis(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    v: usize,
    datum: i32,
    axis: usize,
    origin: Option<usize>,
    points: &[usize],
    priority: i64,
) {
    if points.is_empty() {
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
    let sorted = sort_dimension_points(&views[v], axis, points);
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
        let all: Vec<usize> = (0..views[v].dims.len()).collect();
        ordinate_axis(views, recipe, v, datum, 1, o, &all, priority);
        ordinate_axis(views, recipe, v, datum, 0, o, &all, priority);
    }
}

/// The point of a loop on the datum's side: the first with the lowest or highest `x`
/// (`horizontal`) or `y`, toward the datum corner; for a fixed-point datum, the first
/// nearest `origin` in that coordinate.
#[must_use]
pub fn datum_point(
    view: &EngineViewData,
    points: &[usize],
    datum: i32,
    horizontal: bool,
    origin: [f64; 3],
) -> Option<usize> {
    let toward_max = if horizontal {
        matches!(datum, 1 | 3)
    } else {
        matches!(datum, 2 | 3)
    };
    let mut best = if toward_max && datum != 4 {
        f64::MIN_POSITIVE
    } else {
        f64::MAX
    };
    let k = usize::from(!horizontal);
    let mut out = None;
    for &d in points {
        let mut c = view.dims[d].position[k];
        if datum == 4 {
            c = (c - origin[k]).abs();
        }
        let better = if toward_max && datum != 4 {
            c > best
        } else {
            c < best
        };
        if better {
            out = Some(d);
        }
        best = if toward_max && datum != 4 {
            best.max(c)
        } else {
            best.min(c)
        };
    }
    out
}

/// Run the symmetric-with-ordinate step on every view whose loops all have their symmetry
/// known, until the recipe is full. For the first loop of each group of same loops:
/// across a symmetric direction the loop is dimensioned end to end, and in that direction
/// only its datum-side point stays among the view's points. Then ordinates run from the
/// origin over the remaining points, vertically and then horizontally.
pub fn run_symmetric_with_ordinate_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    priority: i64,
) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let view = &views[v];
        let Some(loops) = &view.loops else {
            continue;
        };
        if loops.loops.is_empty()
            || loops.symmetry.is_empty()
            || loops.loops.len() != loops.symmetry.len()
        {
            continue;
        }
        let datum = recipe.settings.datum;
        let fixed = recipe.fixed_point(v);
        let o = if datum == 4 && fixed.is_some() {
            fixed
        } else {
            origin(view, datum)
        };
        let at = o.map(|o| view.dims[o].position).unwrap_or([0.0; 3]);
        let mut horizontal: Vec<usize> = (0..view.dims.len()).collect();
        let mut vertical = horizontal.clone();
        for group in &loops.same_loops {
            let Some(&first) = group.first() else {
                continue;
            };
            let (Some(lp), Some(&symmetry)) = (loops.loops.get(first), loops.symmetry.get(first))
            else {
                continue;
            };
            for (bit, list, flag) in [(2u8, &mut horizontal, true), (1, &mut vertical, false)] {
                if symmetry & bit == 0 {
                    continue;
                }
                crate::ade_symmetric::end_to_end(
                    views,
                    recipe,
                    v,
                    &lp.points,
                    usize::from(!flag),
                    SYMMETRIC_ORDINATE_FOOTPRINT,
                    priority,
                );
                list.retain(|d| !lp.points.contains(d));
                if let Some(d) = datum_point(view, &lp.points, datum, flag, at) {
                    list.push(d);
                }
            }
        }
        ordinate_axis(views, recipe, v, datum, 1, o, &vertical, priority);
        ordinate_axis(views, recipe, v, datum, 0, o, &horizontal, priority);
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
        let mut e = DimensionEngine::new(
            &engine_view(&d, v).unwrap().unwrap(),
            &crate::ade_engine::DimensionRunSettings::defaults(true),
        );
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

    #[test]
    fn a_symmetric_block_is_dimensioned_end_to_end_and_its_ordinates_have_one_point_each() {
        let e = block_front();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_symmetric_with_ordinate_step(&e.views, &mut r, SYMMETRIC_ORDINATE_PRIORITY);
        let got: Vec<(LinearDirection, f64, u64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (l.direction, l.measuring_distance(&e.views), c.footprint[0])
            })
            .collect();
        assert_eq!(
            got,
            vec![
                (LinearDirection::X, 100.0, SYMMETRIC_ORDINATE_FOOTPRINT),
                (LinearDirection::Y, 60.0, SYMMETRIC_ORDINATE_FOOTPRINT)
            ]
        );
        assert_eq!(r.fixed_point(0), origin(&e.views[0], 0));
    }

    #[test]
    fn the_datum_point_of_a_loop_lies_toward_the_datum_corner() {
        let e = block_front();
        let view = &e.views[0];
        let all: Vec<usize> = (0..view.dims.len()).collect();
        let x = |d: usize| view.dims[d].position[0];
        let y = |d: usize| view.dims[d].position[1];
        let lo_x = all.iter().map(|&d| x(d)).fold(f64::MAX, f64::min);
        let hi_y = all.iter().map(|&d| y(d)).fold(f64::MIN, f64::max);
        let p = datum_point(view, &all, 2, true, [0.0; 3]).unwrap();
        assert_eq!(x(p), lo_x);
        let p = datum_point(view, &all, 2, false, [0.0; 3]).unwrap();
        assert_eq!(y(p), hi_y);
        let p = datum_point(view, &all, 4, true, [lo_x + 1.0, 0.0, 0.0]).unwrap();
        assert_eq!(x(p), lo_x);
    }
}

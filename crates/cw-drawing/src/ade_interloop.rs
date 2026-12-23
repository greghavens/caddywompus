//! The inter-loop step: horizontal and vertical dimensions that place each loop of a view
//! relative to its neighbour, taken from the side of the datum.

use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{
    AxisAlignedHelper, curve_end_point, dimension_point_edges, find_dimension_point,
    generate_dimensions,
};

/// The inter-loop step's footprint bit.
pub const INTER_LOOP_FOOTPRINT: u64 = 0x2_0000;

/// The inter-loop step's default priority.
pub const INTER_LOOP_PRIORITY: i64 = 1500;

/// The largest finite double, where a search for a smallest coordinate starts.
const LARGEST: f64 = f64::MAX;
/// The smallest positive normal double, where a search for a largest coordinate starts.
const SMALLEST_POSITIVE: f64 = f64::MIN_POSITIVE;

/// The datum point of a loop: the point furthest to the datum's side along the axis (x
/// when `horizontal`), or for a fixed-point datum the point nearest `fixed` along it. The
/// first of equals wins. A search for a largest coordinate starts at the smallest
/// positive double, so a loop lying wholly at or below zero has none.
#[must_use]
pub fn datum_point(
    view: &EngineViewData,
    points: &[usize],
    datum: i32,
    horizontal: bool,
    fixed: [f64; 3],
) -> Option<usize> {
    let (mut bx, mut by) = match datum {
        2 => (LARGEST, SMALLEST_POSITIVE),
        3 => (SMALLEST_POSITIVE, SMALLEST_POSITIVE),
        1 => (SMALLEST_POSITIVE, LARGEST),
        _ => (LARGEST, LARGEST),
    };
    let mut best = None;
    for &d in points {
        let p = view.dims[d].position;
        match datum {
            0 => {
                if if horizontal { bx > p[0] } else { by > p[1] } {
                    best = Some(d);
                }
                bx = p[0].min(bx);
                by = p[1].min(by);
            }
            2 => {
                if if horizontal { bx > p[0] } else { p[1] > by } {
                    best = Some(d);
                }
                bx = p[0].min(bx);
                by = p[1].max(by);
            }
            3 => {
                if if horizontal { p[0] > bx } else { p[1] > by } {
                    best = Some(d);
                }
                bx = p[0].max(bx);
                by = p[1].max(by);
            }
            1 => {
                if if horizontal { p[0] > bx } else { by > p[1] } {
                    best = Some(d);
                }
                bx = p[0].max(bx);
                by = p[1].min(by);
            }
            4 => {
                let dx = (p[0] - fixed[0]).abs();
                let dy = (p[1] - fixed[1]).abs();
                if if horizontal { bx > dx } else { by > dy } {
                    best = Some(d);
                }
                bx = dx.min(bx);
                by = dy.min(by);
            }
            _ => {}
        }
    }
    best
}

/// Whether loop `a`'s datum point comes before loop `b`'s, walking from the datum side.
fn datum_before(view: &EngineViewData, horizontal: bool, datum: i32, a: usize, b: usize) -> bool {
    let pa = view.dims[a].position;
    let pb = view.dims[b].position;
    if horizontal {
        if matches!(datum, 0 | 2 | 4) {
            pa[0] < pb[0]
        } else {
            pb[0] < pa[0]
        }
    } else if matches!(datum, 0 | 1 | 4) {
        pa[1] < pb[1]
    } else {
        pb[1] < pa[1]
    }
}

/// The nearest pair of points, one from each list: the first pair strictly nearer than
/// every pair before it.
fn closest_points(view: &EngineViewData, a: &[usize], b: &[usize]) -> Option<(usize, usize)> {
    let mut best = f64::MAX;
    let mut out = None;
    for &p in a {
        for &q in b {
            let u = view.dims[p].position;
            let v = view.dims[q].position;
            let d = ((u[0] - v[0]).powi(2) + (u[1] - v[1]).powi(2) + (u[2] - v[2]).powi(2)).sqrt();
            if d < best {
                best = d;
                out = Some((p, q));
            }
        }
    }
    out
}

/// A loop's datum point paired with its points.
type Entry = (usize, Vec<usize>);

/// The datum point of every loop of a view that has points, with the loop's points, in
/// loop order.
fn loop_entries(
    view: &EngineViewData,
    datum: i32,
    horizontal: bool,
    fixed: [f64; 3],
    centre_arc_ends: bool,
) -> Vec<Entry> {
    let Some(loops) = &view.loops else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for lp in &loops.loops {
        if lp.points.is_empty() {
            continue;
        }
        let Some(mut d) = datum_point(view, &lp.points, datum, horizontal, fixed) else {
            continue;
        };
        if centre_arc_ends {
            d = arc_centre_for_end(view, d).unwrap_or(d);
        }
        out.push((d, lp.points.clone()));
    }
    out
}

/// When a dimension point lies on one circular arc only and is that arc's start or end,
/// the dimension point at the arc's centre.
fn arc_centre_for_end(view: &EngineViewData, d: usize) -> Option<usize> {
    let edges = dimension_point_edges(view, d);
    let [e] = edges.as_slice() else {
        return None;
    };
    let curve = &view.view.curves[*e];
    let crate::ade::CurveShape::CircArc { center, .. } = curve.shape else {
        return None;
    };
    let dim_of = |p: usize| view.dims.iter().position(|q| q.points.contains(&p));
    let start = curve_end_point(view, *e, crate::ade::PointRole::Start).and_then(dim_of)?;
    let end = curve_end_point(view, *e, crate::ade::PointRole::End).and_then(dim_of)?;
    if d != start && d != end {
        return None;
    }
    find_dimension_point(view, [center.x, center.y, 0.0])
}

/// The datum point and every other point of a loop at its coordinate along the axis.
fn points_at_datum(view: &EngineViewData, entry: &Entry, horizontal: bool) -> Vec<usize> {
    let axis = usize::from(!horizontal);
    let at = view.dims[entry.0].position[axis];
    let mut out = vec![entry.0];
    for &p in &entry.1 {
        if p != entry.0 && (view.dims[p].position[axis] - at).abs() <= 1e-6 {
            out.push(p);
        }
    }
    out
}

/// One direction of the step on one view, chain style: loops sorted by their datum points,
/// and each with the next placed by the nearest pair of their points.
fn chain_direction(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    horizontal: bool,
    fixed: [f64; 3],
    priority: i64,
) {
    let vd = &views[view];
    if vd.loops.as_ref().is_none_or(|l| l.loops.is_empty()) {
        return;
    }
    let datum = recipe.settings.datum;
    let helper = AxisAlignedHelper::new(
        views,
        view,
        usize::from(!horizontal),
        [INTER_LOOP_FOOTPRINT, 0, 0, 0],
        priority,
    );
    let mut entries = loop_entries(vd, datum, horizontal, fixed, false);
    crate::stl_sort::sort_by(&mut entries, |a, b| {
        datum_before(vd, horizontal, datum, a.0, b.0)
    });
    if entries.len() == 1 {
        return;
    }
    for i in 0..entries.len().saturating_sub(1) {
        let Some((a, b)) = closest_points(vd, &entries[i].1, &entries[i + 1].1) else {
            continue;
        };
        helper.create_and_add(views, recipe, &[a], &[b]);
        if recipe.is_limit_reached() {
            return;
        }
    }
}

/// One direction of the step on one view, baseline style: the datum points of every loop
/// (an arc end moved to the arc's centre) with the points of their loop at the same
/// coordinate, dimensioned as a baseline from the datum side.
fn baseline_direction(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    horizontal: bool,
    fixed: [f64; 3],
    priority: i64,
) {
    let vd = &views[view];
    if vd.loops.as_ref().is_none_or(|l| l.loops.is_empty()) {
        return;
    }
    let datum = recipe.settings.datum;
    let helper = AxisAlignedHelper::new(
        views,
        view,
        usize::from(!horizontal),
        [INTER_LOOP_FOOTPRINT, 0, 0, 0],
        priority,
    );
    let mut entries = loop_entries(vd, datum, horizontal, fixed, true);
    crate::stl_sort::sort_by(&mut entries, |a, b| {
        datum_before(vd, horizontal, datum, a.0, b.0)
    });
    let mut points = Vec::new();
    for e in &entries {
        points.extend(points_at_datum(vd, e, horizontal));
    }
    let start = match find_dimension_point(vd, fixed) {
        Some(d) if datum == 4 => helper.points_at_coordinate(views, d),
        _ => Vec::new(),
    };
    generate_dimensions(views, recipe, &helper, datum, &points, false, false, &start);
}

/// Run the inter-loop step on every view until the recipe is full: along x, then along y.
/// Recipes whose flags' upper half is 2 (the baseline kinds) use the baseline style, the
/// others the chain style. The walk is measured from the recipe's fixed point of the view
/// when it has one, else from the origin.
pub fn run_inter_loop_step(views: &[EngineViewData], recipe: &mut DimensionRecipe, priority: i64) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let fixed = recipe
            .fixed_point(v)
            .map(|d| views[v].dims[d].position)
            .unwrap_or([0.0; 3]);
        if recipe.settings.flags >> 16 == 2 {
            baseline_direction(views, recipe, v, true, fixed, priority);
            baseline_direction(views, recipe, v, false, fixed, priority);
        } else {
            chain_direction(views, recipe, v, true, fixed, priority);
            chain_direction(views, recipe, v, false, fixed, priority);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_constraint::{ConstraintKind, RecipeSettings};
    use crate::ade_engine::DimensionEngine;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    /// The front view of a 10 x 6 block carrying a boss of radius 1 at its centre: the
    /// block's outline and the boss's circle are separate loops.
    fn boss_front_engine() -> DimensionEngine {
        let mut model = StaticModel::new("Part");
        for (i, b) in crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0)
            .into_iter()
            .enumerate()
        {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", b));
        }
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

    fn measured(e: &DimensionEngine, r: &DimensionRecipe) -> Vec<(bool, f64, usize)> {
        r.groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [INTER_LOOP_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, INTER_LOOP_PRIORITY);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (
                    matches!(l.direction, crate::ade_constraint::LinearDirection::X),
                    l.measuring_distance(&e.views),
                    g.members.len(),
                )
            })
            .collect()
    }

    #[test]
    fn the_boss_is_placed_from_the_nearest_corner_of_the_block() {
        let e = boss_front_engine();
        assert_eq!(e.views[0].loops.as_ref().unwrap().loops.len(), 2);
        for flags in [0x1_0002, 0x2_0002] {
            let mut r = DimensionRecipe::new(RecipeSettings {
                flags,
                ..RecipeSettings::default()
            });
            run_inter_loop_step(&e.views, &mut r, INTER_LOOP_PRIORITY);
            assert_eq!(
                measured(&e, &r),
                vec![(true, 50.0, 2), (false, 30.0, 2)],
                "flags {flags:x}"
            );
        }
    }

    #[test]
    fn a_largest_coordinate_search_finds_nothing_at_or_below_zero() {
        let mut e = boss_front_engine();
        let pts = e.views[0].loops.as_ref().unwrap().loops[0].points.clone();
        assert!(datum_point(&e.views[0], &pts, 3, true, [0.0; 3]).is_some());
        for d in &mut e.views[0].dims {
            d.position[0] = -d.position[0];
        }
        assert_eq!(datum_point(&e.views[0], &pts, 3, true, [0.0; 3]), None);
        assert!(datum_point(&e.views[0], &pts, 0, true, [0.0; 3]).is_some());
    }
}

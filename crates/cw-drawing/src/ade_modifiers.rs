//! The dimension engine's modifiers: the steps that run after every generator of a recipe,
//! reranking, moving between zones or merging the dimensions proposed.

use cw_math::{Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_aligned::ALIGNED_FOOTPRINT;
use crate::ade_angular::ANGULAR_FOOTPRINT;
use crate::ade_chamfer::{CHAMFER_FOOTPRINT, chamfer_groups};
use crate::ade_circular::CIRCULAR_FOOTPRINT;
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, LinearDimension, ZONE_LOCKED, ZONE_RED, ZONE_YELLOW,
    dimension_point_of,
};
use crate::ade_engine::EngineViewData;
use crate::ade_hole_note::HOLE_NOTE_FOOTPRINT;
use crate::ade_interloop::INTER_LOOP_FOOTPRINT;
use crate::ade_linear::{
    EDGE_FOOTPRINT, HORIZONTAL_BASELINE, HORIZONTAL_CHAIN, TANGENCY_HORIZONTAL, VERTICAL_BASELINE,
    VERTICAL_CHAIN,
};
use crate::ade_linear::{
    curve_end_point, dimension_point_edges, sort_dimension_points, tangency_point,
};
use crate::ade_ordinate::{ORDINATE_FOOTPRINT, SYMMETRIC_ORDINATE_FOOTPRINT};
use crate::ade_overall::OVERALL_FOOTPRINT;
use crate::ade_sections::SectionDirection;
use crate::ade_symmetric::{SYMMETRIC_BASELINE_FOOTPRINT, SYMMETRIC_FOOTPRINT};
use crate::projection::EdgeCurve3;

/// The projected-and-3D length check's footprint bit.
pub const LENGTH_CHECK_FOOTPRINT: u64 = 0x80;

/// The tolerance the engine's general geometry tests use.
const GLOBAL: Tolerance = Tolerance {
    equal_point: 1e-10,
    equal_vector: 1e-12,
};

/// The tolerance an edge is horizontal or vertical within.
const AXIS: Tolerance = Tolerance {
    equal_point: 1e-8,
    equal_vector: 1e-8,
};

fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

/// The edge running between two dimension points: the first edge of the first point whose
/// two ends lie at the two points.
#[must_use]
pub fn edge_shared_by(view: &EngineViewData, a: usize, b: usize) -> Option<usize> {
    let dim_of = |p: usize| view.dims.iter().position(|d| d.points.contains(&p));
    for &p in &view.dims[a].points {
        let e = view.view.points[p].curve;
        let (Some(s), Some(t)) = (
            curve_end_point(view, e, PointRole::Start),
            curve_end_point(view, e, PointRole::End),
        ) else {
            continue;
        };
        let (Some(ds), Some(dt)) = (dim_of(s), dim_of(t)) else {
            continue;
        };
        if (ds == a && dt == b) || (ds == b && dt == a) {
            return Some(e);
        }
    }
    None
}

/// Whether a straight edge measured along `x` (`along_x`) or `y` shows its true length: an
/// edge that runs that way on the sheet but is longer in the model is foreshortened.
fn shows_true_length(view: &EngineViewData, edge: usize, along_x: bool) -> bool {
    let curve = &view.view.curves[edge];
    let EdgeCurve3::Line { start, end } = curve.model else {
        return true;
    };
    let CurveShape::Line { start: s, end: e } = curve.shape else {
        return true;
    };
    let d = Vector3::new(e.x - s.x, e.y - s.y, 0.0);
    let runs = if along_x {
        d.is_parallel_to_with(Vector3::X, AXIS)
    } else {
        d.is_parallel_to_with(Vector3::Y, AXIS)
    };
    if !runs {
        return true;
    }
    let projected = d.length();
    let full = (v3(end) - v3(start)).length();
    (full - projected).abs() <= 1e-6
}

/// The projected-and-3D length check: a horizontal or vertical dimension along an edge that
/// is foreshortened in the view is moved to the red zone.
pub fn run_projected_3d_length_check(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[k];
            let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
                continue;
            };
            let d = v3(l.direction(views));
            let along_x = d.is_parallel_to_with(Vector3::X, GLOBAL);
            let along_y = d.is_parallel_to_with(Vector3::Y, GLOBAL);
            if !along_x && !along_y {
                continue;
            }
            let (Some(a), Some(b)) = (
                dimension_point_of(views, l.start),
                dimension_point_of(views, l.end),
            ) else {
                continue;
            };
            let view = &views[l.start.view];
            let Some(e) = edge_shared_by(view, a, b) else {
                continue;
            };
            if !shows_true_length(view, e, along_x) {
                let c = &mut recipe.constraints[m];
                c.set_zone(ZONE_RED);
                c.set_footprint(&[LENGTH_CHECK_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

/// The tangency-point priority step's footprint bit.
pub const TANGENCY_PRIORITY_FOOTPRINT: u64 = 0x100;

/// Whether a dimension point is a tangency point whose tangent runs other than `across`.
fn tangent_not_across(view: &EngineViewData, d: usize, across: Vector3) -> bool {
    match tangency_point(view, d) {
        Some(t) => !Vector3::new(t.x, t.y, 0.0).is_parallel_to_with(across, GLOBAL),
        None => false,
    }
}

/// Whether one of a dimension point's edges is straight or circular in the model.
fn from_line_or_circle(view: &EngineViewData, d: usize) -> bool {
    dimension_point_edges(view, d).iter().any(|&e| {
        matches!(
            view.view.curves[e].model,
            EdgeCurve3::Line { .. } | EdgeCurve3::Arc { .. }
        )
    })
}

/// The tangency-point priority step: a linear dimension ending at a tangency point whose
/// tangent does not run across the dimension (only its end on an ordinate recipe) goes to
/// the red zone, or the yellow zone when `move_to_yellow` is set. An overall dimension is
/// left alone when such a point lies on an edge that is neither straight nor circular in
/// the model.
pub fn run_tangency_point_priority(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    move_to_yellow: bool,
) {
    for view in 0..views.len() {
        for g in 0..recipe.groups.len() {
            for k in 0..recipe.groups[g].members.len() {
                let m = recipe.groups[g].members[k];
                let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
                    continue;
                };
                if l.start.view != view || !l.is_valid(views) {
                    continue;
                }
                let d = v3(l.direction(views));
                let across = Vector3::new(d.y, -d.x, 0.0);
                let data = &views[view];
                let start = dimension_point_of(views, l.start);
                let end = dimension_point_of(views, l.end);
                let mut demote = end.is_some_and(|e| tangent_not_across(data, e, across));
                if !recipe.is_ordinate {
                    demote |= start.is_some_and(|s| tangent_not_across(data, s, across));
                }
                if !demote {
                    continue;
                }
                let c = &recipe.constraints[m];
                if c.has_footprint_of(&[OVERALL_FOOTPRINT, 0, 0, 0]) {
                    let curved = |p: Option<usize>| {
                        p.is_some_and(|p| {
                            tangent_not_across(data, p, across) && !from_line_or_circle(data, p)
                        })
                    };
                    if curved(start) || curved(end) {
                        continue;
                    }
                }
                let c = &mut recipe.constraints[m];
                c.set_zone(if move_to_yellow {
                    ZONE_YELLOW
                } else {
                    ZONE_RED
                });
                c.set_footprint(&[TANGENCY_PRIORITY_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

/// Add a group under a radius in a list kept in ascending radius order, radii within
/// `tol` sharing an entry.
fn push_by_radius(list: &mut Vec<(f64, Vec<usize>)>, radius: f64, tol: f64, group: usize) {
    let less = |a: f64, b: f64| (a - b).abs() > tol && a < b;
    let at = list.partition_point(|(k, _)| less(*k, radius));
    if at < list.len() && !less(radius, list[at].0) {
        list[at].1.push(group);
    } else {
        list.insert(at, (radius, vec![group]));
    }
}

/// The same-circle fungibility step: per view, the groups holding a radius or diameter
/// dimension of the same size become one group, arcs first, then full circles, each in
/// ascending size. A group merged away takes no further part as the one merged; when the
/// group a list starts with has itself been merged away, the others' dimensions go with it
/// and leave the recipe.
pub fn run_same_circular_fungibility(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    tol: f64,
) {
    for (view, data) in views.iter().enumerate() {
        let mut arcs: Vec<(f64, Vec<usize>)> = Vec::new();
        let mut circles: Vec<(f64, Vec<usize>)> = Vec::new();
        for g in 0..recipe.groups.len() {
            for &m in &recipe.groups[g].members {
                let ConstraintKind::Circular(c) = recipe.constraints[m].kind else {
                    continue;
                };
                if c.view != view {
                    continue;
                }
                let curve = &data.view.curves[c.curve];
                let CurveShape::CircArc { radius, .. } = curve.shape else {
                    continue;
                };
                if curve.is_closed() {
                    push_by_radius(&mut circles, radius, tol, g);
                } else {
                    push_by_radius(&mut arcs, radius, tol, g);
                }
            }
        }
        // Where each group collected above now is, if still in the recipe, and what a group
        // merged away has taken in since.
        let mut now: Vec<Option<usize>> = (0..recipe.groups.len()).map(Some).collect();
        let mut taken: Vec<Vec<usize>> = vec![Vec::new(); recipe.groups.len()];
        for (_, list) in arcs.iter().chain(circles.iter()) {
            let first = list[0];
            for &other in &list[1..] {
                let Some(b) = now[other] else {
                    continue;
                };
                if let Some(a) = now[first] {
                    if !recipe.merge(a, b) {
                        continue;
                    }
                } else {
                    let locked = |ms: &[usize]| {
                        ms.iter()
                            .any(|&m| recipe.constraints[m].zone & ZONE_LOCKED != 0)
                    };
                    if locked(&taken[first]) && locked(&recipe.groups[b].members) {
                        continue;
                    }
                    let moved = recipe.remove_group(b);
                    taken[first].extend(moved);
                }
                now[other] = None;
                for slot in now.iter_mut().flatten() {
                    if *slot > b {
                        *slot -= 1;
                    }
                }
            }
        }
    }
}

/// The centre-mark dimension step's footprint bit.
pub const CENTER_MARK_DIM_FOOTPRINT: u64 = 0x100_0000;

/// The footprint bits of every dimension-proposing step.
pub const GENERATOR_FOOTPRINTS: u64 = HORIZONTAL_CHAIN.footprint
    | HORIZONTAL_BASELINE.footprint
    | VERTICAL_CHAIN.footprint
    | VERTICAL_BASELINE.footprint
    | CIRCULAR_FOOTPRINT
    | TANGENCY_HORIZONTAL.footprint
    | EDGE_FOOTPRINT
    | INTER_LOOP_FOOTPRINT
    | SYMMETRIC_FOOTPRINT
    | OVERALL_FOOTPRINT
    | CENTER_MARK_DIM_FOOTPRINT
    | CHAMFER_FOOTPRINT
    | HOLE_NOTE_FOOTPRINT
    | SYMMETRIC_BASELINE_FOOTPRINT
    | ANGULAR_FOOTPRINT
    | ALIGNED_FOOTPRINT
    | ORDINATE_FOOTPRINT
    | SYMMETRIC_ORDINATE_FOOTPRINT;

/// The strategy priority step's footprint bit.
pub const STRATEGY_PRIORITY_FOOTPRINT: u64 = 0x400;

/// The priority-by-strategy step. A linear dimension proposed only by a chain step (the
/// tangency step counting as one) or only by a baseline step is moved to the red zone when
/// that kind does not suit the recipe: on a chain recipe a baseline one, on a baseline
/// recipe a chain one, on any other recipe either. Every linear dimension takes the step's
/// footprint.
pub fn run_priority_by_strategy(recipe: &mut DimensionRecipe) {
    let strategy = recipe.settings.flags & 0xffff;
    let tangency = TANGENCY_HORIZONTAL.footprint;
    let chains = [
        HORIZONTAL_CHAIN.footprint,
        VERTICAL_CHAIN.footprint,
        tangency,
        tangency | HORIZONTAL_CHAIN.footprint,
        tangency | VERTICAL_CHAIN.footprint,
    ];
    let baselines = [HORIZONTAL_BASELINE.footprint, VERTICAL_BASELINE.footprint];
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[k];
            let c = &mut recipe.constraints[m];
            if !matches!(c.kind, ConstraintKind::Linear(_)) {
                continue;
            }
            let by = c.footprint[0] & GENERATOR_FOOTPRINTS;
            let chain = chains.contains(&by);
            let baseline = baselines.contains(&by);
            let demote = match strategy {
                1 => !chain && baseline,
                2 => !baseline && chain,
                _ => chain || baseline,
            };
            if demote {
                c.set_zone(ZONE_RED);
            }
            c.set_footprint(&[STRATEGY_PRIORITY_FOOTPRINT, 0, 0, 0]);
        }
    }
}

/// The small-dimension step's footprint bit.
pub const SMALL_DIM_FOOTPRINT: u64 = 0x2000;

/// `a` is below `b` by more than 1e-6.
fn clearly_below(a: f64, b: f64) -> bool {
    (a - b).abs() > 1e-6 && a < b
}

fn move_to_yellow_as_small(recipe: &mut DimensionRecipe, m: usize) {
    let c = &mut recipe.constraints[m];
    c.set_zone(ZONE_YELLOW);
    c.set_footprint(&[SMALL_DIM_FOOTPRINT, 0, 0, 0]);
}

/// The linear dimension a constraint is, if any.
pub(crate) fn linear_of(recipe: &DimensionRecipe, m: usize) -> Option<LinearDimension> {
    match recipe.constraints[m].kind {
        ConstraintKind::Linear(l) => Some(l),
        _ => None,
    }
}

/// Per loop of a view, the given dimensions that start and end on it (each in the first such
/// loop).
pub(crate) fn dimensions_per_loop(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    view: usize,
    dims: &[usize],
) -> Vec<Vec<usize>> {
    let Some(data) = &views[view].loops else {
        return Vec::new();
    };
    let mut out = vec![Vec::new(); data.loops.len()];
    for &m in dims {
        let Some(l) = linear_of(recipe, m) else {
            continue;
        };
        let (Some(a), Some(b)) = (
            dimension_point_of(views, l.start),
            dimension_point_of(views, l.end),
        ) else {
            continue;
        };
        if let Some(i) = data
            .loops
            .iter()
            .position(|lp| lp.points.contains(&a) && lp.points.contains(&b))
        {
            out[i].push(m);
        }
    }
    out
}

/// A coordinate of a dimension's start or end point.
fn end_coordinate(views: &[EngineViewData], l: &LinearDimension, start: bool, axis: usize) -> f64 {
    let p = if start { l.start } else { l.end };
    crate::ade_constraint::position(views, p)[axis]
}

/// Lists of dimensions.
type DimensionLists = Vec<Vec<usize>>;

/// Baseline dimensions of one loop by the coordinates they reach, when they share one origin
/// coordinate: the lists below the origin and the lists above it, each in ascending order. A
/// dimension running toward a lower coordinate is left out.
fn sort_baseline(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    dims: &[usize],
    horizontal: bool,
) -> Option<(DimensionLists, DimensionLists)> {
    if dims.len() < 2 {
        return None;
    }
    let axis = usize::from(!horizontal);
    let mut by: Vec<(f64, Vec<usize>)> = Vec::new();
    let mut backward = 0;
    for &m in dims {
        let l = linear_of(recipe, m)?;
        let a = end_coordinate(views, &l, true, axis);
        let b = end_coordinate(views, &l, false, axis);
        if (a - b).abs() <= 1e-6 || b < a {
            backward += 1;
            continue;
        }
        push_by_radius(&mut by, a, 1e-6, m);
        push_by_radius(&mut by, b, 1e-6, m);
    }
    let forward = dims.len() - backward;
    let origin = by.iter().position(|(_, l)| l.len() == forward)?;
    let below = by[..origin].iter().map(|(_, l)| l.clone()).collect();
    let above = by[origin + 1..].iter().map(|(_, l)| l.clone()).collect();
    Some((below, above))
}

/// Whether the start (or end) point of every dimension of a list is a tangency point whose
/// tangent does not run along `along`.
fn all_tangent_across(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    list: &[usize],
    start: bool,
    along: Vector3,
) -> bool {
    list.iter().all(|&m| {
        let Some(l) = linear_of(recipe, m) else {
            return false;
        };
        let p = if start { l.start } else { l.end };
        dimension_point_of(views, p).is_some_and(|d| tangent_not_across(&views[p.view], d, along))
    })
}

/// The baseline part of the small-dimension step on one view.
fn small_baseline_gaps(views: &[EngineViewData], recipe: &mut DimensionRecipe, view: usize) {
    let mut horizontal = Vec::new();
    let mut vertical = Vec::new();
    for g in 0..recipe.groups.len() {
        for &m in &recipe.groups[g].members {
            let c = &recipe.constraints[m];
            let ConstraintKind::Linear(l) = c.kind else {
                continue;
            };
            if !l.is_valid(views) || l.start.view != view {
                continue;
            }
            if c.has_footprint_of(&[HORIZONTAL_BASELINE.footprint, 0, 0, 0]) {
                horizontal.push(m);
            } else if c.has_footprint_of(&[VERTICAL_BASELINE.footprint, 0, 0, 0]) {
                vertical.push(m);
            }
        }
    }
    let threshold = recipe.settings.small_threshold;
    for (dims, is_horizontal, along) in [
        (horizontal, true, Vector3::Y),
        (vertical, false, Vector3::X),
    ] {
        let axis = usize::from(!is_horizontal);
        for list in dimensions_per_loop(views, recipe, view, &dims) {
            if list.len() < 2 {
                continue;
            }
            let Some((below, above)) = sort_baseline(views, recipe, &list, is_horizontal) else {
                continue;
            };
            let first_coordinate = |recipe: &DimensionRecipe, l: &[usize], start: bool| {
                linear_of(recipe, l[0]).map_or(0.0, |d| end_coordinate(views, &d, start, axis))
            };
            if let Some(last) = below.last() {
                let mut reference = first_coordinate(recipe, last, false);
                for list in below[1..].iter().rev() {
                    if all_tangent_across(views, recipe, list, true, along) {
                        continue;
                    }
                    let here = first_coordinate(recipe, list, true);
                    let gap = reference - here;
                    reference = here;
                    if clearly_below(gap, threshold) {
                        for &m in list {
                            move_to_yellow_as_small(recipe, m);
                        }
                    }
                }
            }
            if let Some(first) = above.first() {
                let mut reference = first_coordinate(recipe, first, true);
                for list in &above[..above.len() - 1] {
                    if all_tangent_across(views, recipe, list, false, along) {
                        continue;
                    }
                    let here = first_coordinate(recipe, list, false);
                    let gap = here - reference;
                    reference = here;
                    if clearly_below(gap, threshold) {
                        for &m in list {
                            move_to_yellow_as_small(recipe, m);
                        }
                    }
                }
            }
        }
    }
}

/// The symmetric part of the small-dimension step for one loop: dimensions spanning a mirrored
/// pair of the loop's coordinates across the loop's axis of symmetry (`vertical_dims` for an
/// axis that is horizontal) are listed by the coordinates they reach; walking the lower half
/// of those coordinates, a coordinate too close to the last one taken moves its dimensions to
/// the yellow zone. A coordinate is taken when one of its points is neither a tangency point
/// nor on a chamfer, or is one whose direction runs along the other axis.
fn small_symmetric_gaps(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    points: &[usize],
    dims: &[usize],
    vertical_dims: bool,
) {
    let data = &views[view];
    let axis = usize::from(vertical_dims);
    let sorted = sort_dimension_points(data, axis, points);
    if sorted.len() <= 3 {
        return;
    }
    let index_of = |x: f64| {
        let at = sorted.partition_point(|(k, _)| clearly_below(*k, x));
        (at < sorted.len() && !clearly_below(x, sorted[at].0)).then_some(at)
    };
    let measured = if vertical_dims {
        Vector3::Y
    } else {
        Vector3::X
    };
    let mut by: Vec<(f64, Vec<(usize, usize)>)> = Vec::new();
    let push = |by: &mut Vec<(f64, Vec<(usize, usize)>)>, x: f64, entry: (usize, usize)| {
        let at = by.partition_point(|(k, _)| clearly_below(*k, x));
        if at < by.len() && !clearly_below(x, by[at].0) {
            by[at].1.push(entry);
        } else {
            by.insert(at, (x, vec![entry]));
        }
    };
    for &m in dims {
        let Some(l) = linear_of(recipe, m) else {
            continue;
        };
        if !v3(l.direction(views)).is_parallel_to_with(measured, GLOBAL) {
            continue;
        }
        let (Some(a), Some(b)) = (
            dimension_point_of(views, l.start),
            dimension_point_of(views, l.end),
        ) else {
            continue;
        };
        let (x, y) = (data.dims[a].position[axis], data.dims[b].position[axis]);
        let (lo, hi) = if y < x { (y, x) } else { (x, y) };
        let (Some(i), Some(j)) = (index_of(lo), index_of(hi)) else {
            continue;
        };
        if i != sorted.len() - j - 1 {
            continue;
        }
        push(&mut by, x, (a, m));
        push(&mut by, y, (b, m));
    }
    if by.len() <= 3 {
        return;
    }
    let along = if vertical_dims {
        Vector3::X
    } else {
        Vector3::Y
    };
    let taken = |d: usize| {
        let direction = if let Some(t) = tangency_point(data, d) {
            Vector3::new(t.x, t.y, 0.0)
        } else if let Some(c) = crate::ade_chamfer::chamfer_point_direction(data, d) {
            v3(c)
        } else {
            return true;
        };
        direction.is_parallel_to_with(along, GLOBAL)
    };
    let threshold = recipe.settings.small_threshold;
    let mut previous: Option<f64> = None;
    for (x, entries) in &by[..by.len() / 2] {
        if !entries.iter().any(|&(d, _)| taken(d)) {
            continue;
        }
        if let Some(p) = previous
            && clearly_below(x - p, threshold)
        {
            for &(_, m) in entries {
                move_to_yellow_as_small(recipe, m);
            }
        }
        previous = Some(*x);
    }
}

/// The small-dimension step. A linear dimension (not a chamfer's) measuring less than the
/// recipe's small threshold goes to the yellow zone. Then, per view, the same holds for the
/// gaps between neighbouring baseline dimensions of a loop, and between neighbouring
/// symmetric dimensions of a symmetric loop.
pub fn run_small_dimension_priority(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let threshold = recipe.settings.small_threshold;
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[k];
            let c = &recipe.constraints[m];
            let ConstraintKind::Linear(l) = c.kind else {
                continue;
            };
            if c.has_footprint_of(&[CHAMFER_FOOTPRINT, 0, 0, 0]) {
                continue;
            }
            if clearly_below(l.measuring_distance(views), threshold) {
                move_to_yellow_as_small(recipe, m);
            }
        }
    }
    for view in 0..views.len() {
        small_baseline_gaps(views, recipe, view);
    }
    let symmetric = [
        SYMMETRIC_FOOTPRINT,
        SYMMETRIC_BASELINE_FOOTPRINT,
        SYMMETRIC_ORDINATE_FOOTPRINT,
    ];
    for view in 0..views.len() {
        let Some(data) = &views[view].loops else {
            continue;
        };
        if data.loops.len() != data.symmetry.len() {
            continue;
        }
        let mut dims = Vec::new();
        for g in 0..recipe.groups.len() {
            for &m in &recipe.groups[g].members {
                let c = &recipe.constraints[m];
                let ConstraintKind::Linear(l) = c.kind else {
                    continue;
                };
                if l.is_valid(views)
                    && l.start.view == view
                    && symmetric.iter().any(|&f| c.has_footprint_of(&[f, 0, 0, 0]))
                {
                    dims.push(m);
                }
            }
        }
        let per_loop = dimensions_per_loop(views, recipe, view, &dims);
        for (i, list) in per_loop.iter().enumerate() {
            if list.is_empty() {
                continue;
            }
            let points = data.loops[i].points.clone();
            if data.symmetry[i] & 1 != 0 {
                small_symmetric_gaps(views, recipe, view, &points, list, true);
            }
            if data.symmetry[i] & 2 != 0 {
                small_symmetric_gaps(views, recipe, view, &points, list, false);
            }
        }
    }
}

/// The symmetry fungibility step's footprint bit.
pub const SYMMETRY_FUNGIBILITY_FOOTPRINT: u64 = 0x1_0000;

/// The groups a step started with, followed through merges: entry `i` names the group that
/// was at index `i` when the step began, and is removed once that group is merged away.
pub(crate) struct GroupIds {
    ids: Vec<usize>,
}

impl GroupIds {
    pub(crate) fn new(recipe: &DimensionRecipe) -> GroupIds {
        GroupIds {
            ids: (0..recipe.groups.len()).collect(),
        }
    }

    pub(crate) fn id(&self, index: usize) -> usize {
        self.ids[index]
    }

    fn index(&self, id: usize) -> Option<usize> {
        self.ids.iter().position(|&x| x == id)
    }

    /// Merge group `from` into group `into` (both by id).
    pub(crate) fn merge(&mut self, recipe: &mut DimensionRecipe, into: usize, from: usize) -> bool {
        let (Some(a), Some(b)) = (self.index(into), self.index(from)) else {
            return false;
        };
        if recipe.merge(a, b) {
            self.ids.remove(b);
            true
        } else {
            false
        }
    }
}

/// Adds a pair of group ids to a list of sets: every set holding either joins the pair,
/// and the joined set goes last.
pub(crate) fn join_sets(sets: &mut Vec<Vec<usize>>, pair: [usize; 2]) {
    let mut joined = pair.to_vec();
    sets.retain(|set| {
        if set.iter().any(|x| pair.contains(x)) {
            joined.extend_from_slice(set);
            false
        } else {
            true
        }
    });
    sets.push(joined);
}

/// The position of the dimension point a sheet point belongs to (the point's own when none).
fn merged_position(views: &[EngineViewData], p: crate::ade_constraint::PointRef) -> [f64; 3] {
    dimension_point_of(views, p).map_or_else(
        || crate::ade_constraint::position(views, p),
        |d| views[p.view].dims[d].position,
    )
}

/// `a <= b` within 1e-6.
fn at_most(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 || a < b
}

/// The symmetry fungibility step for one loop and one axis of symmetry (`across_x` for an
/// axis running along y, measured by horizontal dimensions). The dimensions of the given
/// groups that measure across the axis are split into those lying wholly on the low side
/// (or, for a baseline dimension, ending there) and the rest. A low-side dimension matching
/// an earlier one joins its group; then each remaining low-side dimension takes into its
/// group every other dimension whose ends lie as far from the axis as its own.
fn symmetric_mirror_merge(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    ids: &mut GroupIds,
    view: usize,
    bounds: ([f64; 3], [f64; 3]),
    groups: &[usize],
    across_x: bool,
) {
    let (lo, hi) = bounds;
    let axis = usize::from(!across_x);
    let low = lo[axis];
    let mid = (hi[axis] + lo[axis]) * 0.5;
    let baseline = |recipe: &DimensionRecipe, m: usize| {
        recipe.constraints[m].has_footprint_of(&[HORIZONTAL_BASELINE.footprint, 0, 0, 0])
    };
    let ends = |l: &LinearDimension| {
        (
            merged_position(views, l.start),
            merged_position(views, l.end),
        )
    };
    let mut low_side: Vec<usize> = Vec::new();
    let mut rest: Vec<usize> = Vec::new();
    let mut sets: Vec<Vec<usize>> = Vec::new();
    for &gid in groups {
        let Some(g) = ids.index(gid) else {
            continue;
        };
        for m in recipe.groups[g].members.clone() {
            let Some(l) = linear_of(recipe, m) else {
                continue;
            };
            if l.start.view != view {
                continue;
            }
            let d = v3(l.direction(views));
            let along_x = d.is_parallel_to_with(Vector3::X, GLOBAL);
            let along_y = d.is_parallel_to_with(Vector3::Y, GLOBAL);
            if !((along_x && across_x) || (along_y && !across_x)) {
                continue;
            }
            let (s, e) = ends(&l);
            let (s, e) = (s[axis], e[axis]);
            let both_low = at_most(low, s) && at_most(s, mid) && at_most(low, e) && at_most(e, mid);
            let end_low = baseline(recipe, m) && at_most(low, e) && at_most(e, mid);
            if !(both_low || end_low) {
                rest.push(m);
                continue;
            }
            let k = usize::from(!(along_x && across_x));
            let (ms, me) = ends(&l);
            let twin = low_side.iter().copied().find(|&o| {
                let Some(ol) = linear_of(recipe, o) else {
                    return false;
                };
                let (os, oe) = ends(&ol);
                (os[k] - ms[k]).abs() <= 1e-6 && (oe[k] - me[k]).abs() <= 1e-6
            });
            let Some(twin) = twin else {
                low_side.push(m);
                continue;
            };
            let (Some(gm), Some(gt)) =
                (recipe.constraints[m].group, recipe.constraints[twin].group)
            else {
                continue;
            };
            for c in [m, twin] {
                recipe.constraints[c].set_footprint(&[SYMMETRY_FUNGIBILITY_FOOTPRINT, 0, 0, 0]);
            }
            join_sets(&mut sets, [ids.id(gm), ids.id(gt)]);
        }
    }
    for set in &sets {
        for &x in &set[1..] {
            ids.merge(recipe, set[0], x);
        }
    }
    let from_axis = |recipe: &DimensionRecipe, m: usize| {
        let l = linear_of(recipe, m).expect("linear");
        let (s, e) = ends(&l);
        ((s[axis] - mid).abs(), (e[axis] - mid).abs())
    };
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-6;
    for &l in &low_side {
        let (ls, le) = from_axis(recipe, l);
        let lb = baseline(recipe, l);
        let mut k = 0;
        while k < rest.len() {
            let u = rest[k];
            let (us, ue) = from_axis(recipe, u);
            let same = ((close(le, ue) || close(le, us)) && (close(ls, ue) || close(ls, us)))
                || (lb && baseline(recipe, u) && close(ls, us));
            let (Some(gl), Some(gu)) = (recipe.constraints[l].group, recipe.constraints[u].group)
            else {
                k += 1;
                continue;
            };
            if !same {
                k += 1;
                continue;
            }
            for c in [l, u] {
                recipe.constraints[c].set_footprint(&[SYMMETRY_FUNGIBILITY_FOOTPRINT, 0, 0, 0]);
            }
            let (a, b) = (ids.id(gl), ids.id(gu));
            ids.merge(recipe, a, b);
            rest.remove(k);
        }
    }
}

/// The symmetry fungibility step: on every other loop of each view (the first, third, …) that
/// is symmetric, dimensions mirrored across its axis of symmetry become one group.
pub fn run_symmetry_fungibility(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let mut ids = GroupIds::new(recipe);
    for (view, data) in views.iter().enumerate() {
        let Some(loops) = &data.loops else {
            continue;
        };
        if loops.loops.is_empty() || loops.loops.len() != loops.symmetry.len() {
            continue;
        }
        for i in (0..loops.loops.len()).step_by(2) {
            let mut lo = [f64::MAX; 3];
            let mut hi = [f64::MIN_POSITIVE; 3];
            for &d in &loops.loops[i].points {
                let p = data.dims[d].position;
                for k in 0..3 {
                    if p[k] <= lo[k] {
                        lo[k] = p[k];
                    }
                    if hi[k] <= p[k] {
                        hi[k] = p[k];
                    }
                }
            }
            let inside =
                |p: [f64; 3]| lo[0] <= p[0] && p[0] <= hi[0] && lo[1] <= p[1] && p[1] <= hi[1];
            let mut groups = Vec::new();
            for g in 0..recipe.groups.len() {
                let qualifies = recipe.groups[g].members.iter().any(|&m| {
                    recipe.constraints[m].view() == view
                        && linear_of(recipe, m).is_some_and(|l| {
                            inside(merged_position(views, l.start))
                                && inside(merged_position(views, l.end))
                        })
                });
                if qualifies {
                    groups.push(ids.id(g));
                }
            }
            if groups.len() < 2 {
                continue;
            }
            let bits = loops.symmetry[i];
            if bits & 1 != 0 {
                symmetric_mirror_merge(views, recipe, &mut ids, view, (lo, hi), &groups, false);
            }
            if bits & 2 != 0 {
                symmetric_mirror_merge(views, recipe, &mut ids, view, (lo, hi), &groups, true);
            }
        }
    }
}

/// The different-x-and-y step's footprint bit.
pub const DIFFERENT_XY_FOOTPRINT: u64 = 0x20_0000;

/// The priority the different-x-and-y step takes off by default.
pub const DIFFERENT_XY_PRIORITY: i64 = 80;

/// Whether a horizontal dimension's ends lie at one height, or a vertical one's at one
/// distance across, within 1e-6 (never when an end has no dimension point).
fn ends_line_up(views: &[EngineViewData], l: &LinearDimension) -> bool {
    if dimension_point_of(views, l.start).is_none() || dimension_point_of(views, l.end).is_none() {
        return false;
    }
    let d = v3(l.direction(views));
    let (s, e) = (
        merged_position(views, l.start),
        merged_position(views, l.end),
    );
    (d.is_parallel_to_with(Vector3::X, GLOBAL) && (s[1] - e[1]).abs() <= 1e-6)
        || (d.is_parallel_to_with(Vector3::Y, GLOBAL) && (s[0] - e[0]).abs() <= 1e-6)
}

/// The different-x-and-y step: a horizontal or vertical dimension (not one between loops)
/// whose ends do not line up across the way it measures loses `by` priority.
pub fn run_different_xy(views: &[EngineViewData], recipe: &mut DimensionRecipe, by: i64) {
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[k];
            let c = &recipe.constraints[m];
            let ConstraintKind::Linear(l) = c.kind else {
                continue;
            };
            if c.has_footprint_of(&[INTER_LOOP_FOOTPRINT, 0, 0, 0]) {
                continue;
            }
            let d = v3(l.direction(views));
            let along_x = d.is_parallel_to_with(Vector3::X, GLOBAL);
            let along_y = d.is_parallel_to_with(Vector3::Y, GLOBAL);
            if !along_x && !along_y {
                continue;
            }
            if !ends_line_up(views, &l) {
                let c = &mut recipe.constraints[m];
                c.decrease_priority(by);
                c.set_footprint(&[DIFFERENT_XY_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

/// The unique-section priority step's footprint bit.
pub const UNIQUE_SECTION_FOOTPRINT: u64 = 0x400_0000;

/// The priority the unique-section step takes off by default.
pub const UNIQUE_SECTION_PRIORITY: i64 = 50;

/// The unique-section step: on a view whose loops each got their sections, a horizontal or
/// vertical dimension of a loop that does not start and end on that loop's repeating part
/// moves to the yellow zone and loses `by` priority. A horizontal section checks the
/// horizontal dimensions, a vertical one the vertical, a round one both; a dimension can be
/// marked down once per section it misses.
pub fn run_unique_section_priority(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    by: i64,
) {
    for view in 0..views.len() {
        let Some(data) = &views[view].loops else {
            continue;
        };
        let sections = &views[view].sections;
        if data.loops.is_empty() || sections.len() != data.loops.len() {
            continue;
        }
        let mut across = Vec::new();
        let mut down = Vec::new();
        for g in 0..recipe.groups.len() {
            for &m in &recipe.groups[g].members {
                let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
                    continue;
                };
                if !l.is_valid(views) || l.start.view != view {
                    continue;
                }
                let d = v3(l.direction(views));
                if d.is_parallel_to_with(Vector3::X, GLOBAL) {
                    across.push(m);
                } else if d.is_parallel_to_with(Vector3::Y, GLOBAL) {
                    down.push(m);
                }
            }
        }
        let across = dimensions_per_loop(views, recipe, view, &across);
        let down = dimensions_per_loop(views, recipe, view, &down);
        for (i, found) in sections.iter().enumerate() {
            let of = |dir: SectionDirection| found.iter().find(|(d, _)| *d == dir).map(|(_, s)| s);
            if let Some(s) = of(SectionDirection::Horizontal) {
                outside_section(views, recipe, &across[i], &s.points, by);
            }
            if let Some(s) = of(SectionDirection::Vertical) {
                outside_section(views, recipe, &down[i], &s.points, by);
            }
            if let Some(s) = of(SectionDirection::Circular) {
                outside_section(views, recipe, &across[i], &s.points, by);
                outside_section(views, recipe, &down[i], &s.points, by);
            }
        }
    }
}

/// Moves to yellow, with less priority, each dimension that does not start and end on the
/// section's points.
fn outside_section(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    dims: &[usize],
    points: &[usize],
    by: i64,
) {
    for &m in dims {
        let Some(l) = linear_of(recipe, m) else {
            continue;
        };
        let on = |p| dimension_point_of(views, p).is_some_and(|d| points.contains(&d));
        if !(on(l.start) && on(l.end)) {
            let c = &mut recipe.constraints[m];
            c.set_zone(ZONE_YELLOW);
            c.decrease_priority(by);
            c.set_footprint(&[UNIQUE_SECTION_FOOTPRINT, 0, 0, 0]);
        }
    }
}

/// The chamfer priority step's footprint bit.
pub const CHAMFER_PRIORITY_FOOTPRINT: u64 = 0x1000_0000;

/// The priority the chamfer priority step takes off by default.
pub const CHAMFER_DIM_PRIORITY: i64 = 80;

/// One end of a chamfer: the dimension point there and the direction of the leg it meets.
type ChamferEnd = (Option<usize>, [f64; 3]);

/// The ends of each chamfer of a view whose two ends both meet a leg. A chamfer end's leg is
/// the first of the chamfer's two neighbouring edges with an end at that point.
fn chamfer_ends(view: &EngineViewData) -> Vec<(ChamferEnd, ChamferEnd)> {
    let at = |g: &crate::ade_chamfer::ChamferGroup, role: PointRole| -> Option<ChamferEnd> {
        let p = curve_end_point(view, g[1], role)?;
        let here = view.view.points[p].position;
        let leg = [g[0], g[2]].into_iter().find(|&e| {
            [PointRole::Start, PointRole::End].into_iter().any(|r| {
                curve_end_point(view, e, r)
                    .is_some_and(|q| same_point(view.view.points[q].position, here))
            })
        })?;
        let d = view.dims.iter().position(|d| d.points.contains(&p));
        Some((d, crate::ade_chamfer::edge_direction(view, leg)))
    };
    chamfer_groups(view)
        .iter()
        .filter_map(|g| Some((at(g, PointRole::Start)?, at(g, PointRole::End)?)))
        .collect()
}

/// Whether two points lie together within the engine's general tolerance.
fn same_point(a: [f64; 3], b: [f64; 3]) -> bool {
    v3([a[0] - b[0], a[1] - b[1], a[2] - b[2]]).length() <= GLOBAL.equal_point
}

/// When dimension point `d` is a chamfer end whose leg does not run across the dimension,
/// the chamfer's other end.
fn other_chamfer_end(
    ends: &[(usize, (ChamferEnd, ChamferEnd))],
    view: usize,
    d: usize,
    across: Vector3,
) -> Option<Option<usize>> {
    let (dir, other) = ends
        .iter()
        .filter(|(v, _)| *v == view)
        .find_map(|(_, (a, b))| {
            if a.0 == Some(d) {
                Some((a.1, b.0))
            } else if b.0 == Some(d) {
                Some((b.1, a.0))
            } else {
                None
            }
        })?;
    if v3(dir).is_parallel_to_with(across, GLOBAL) {
        None
    } else {
        Some(other)
    }
}

/// The first linear dimension, over every group's members in order, from `a` to `b`: one
/// along the axis asked for (x when `horizontal`) may also run from `a` to `b`, any may run
/// from `b` to `a`.
fn find_dimension(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    view: usize,
    (a, b): (Option<usize>, Option<usize>),
    horizontal: bool,
) -> Option<usize> {
    let axis = if horizontal { Vector3::X } else { Vector3::Y };
    let dim = |p| dimension_point_of(views, p);
    recipe
        .groups
        .iter()
        .flat_map(|g| &g.members)
        .copied()
        .find(|&m| {
            let Some(l) = linear_of(recipe, m) else {
                return false;
            };
            if l.start.view != view {
                return false;
            }
            let (s, e) = (dim(l.start), dim(l.end));
            let forward = v3(l.direction(views)).is_parallel_to_with(axis, GLOBAL)
                && s.is_some()
                && s == a
                && e.is_some()
                && e == b;
            forward || (e.is_some() && e == a && s.is_some() && s == b)
        })
}

/// The chamfer priority step. A linear dimension not made by the chamfer step with an end on
/// a chamfer, where the chamfer's leg there does not run across it, is marked. When both ends
/// are on chamfers and it is horizontal or vertical, the dimension between the chamfers'
/// other ends (if any) loses `by` priority, joins its group and this one goes yellow;
/// otherwise this one goes red. Groups to join are joined once each view is done.
pub fn run_chamfer_dim_priority(views: &[EngineViewData], recipe: &mut DimensionRecipe, by: i64) {
    let mut ends = Vec::new();
    let mut ids = GroupIds::new(recipe);
    for view in 0..views.len() {
        ends.extend(chamfer_ends(&views[view]).into_iter().map(|e| (view, e)));
        let mut sets: Vec<Vec<usize>> = Vec::new();
        for g in 0..recipe.groups.len() {
            for k in 0..recipe.groups[g].members.len() {
                let m = recipe.groups[g].members[k];
                let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
                    continue;
                };
                if !l.is_valid(views) || l.start.view != view {
                    continue;
                }
                if recipe.constraints[m].has_footprint_of(&[CHAMFER_FOOTPRINT, 0, 0, 0]) {
                    continue;
                }
                let dir = v3(l.direction(views));
                let across = dir.cross(Vector3::Z);
                let mut start = dimension_point_of(views, l.start);
                let mut end = dimension_point_of(views, l.end);
                let on_start = start
                    .and_then(|d| other_chamfer_end(&ends, view, d, across))
                    .inspect(|&o| start = o)
                    .is_some();
                let on_end = end
                    .and_then(|d| other_chamfer_end(&ends, view, d, across))
                    .inspect(|&o| end = o)
                    .is_some();
                if !on_start && !on_end {
                    continue;
                }
                let horizontal = dir.is_parallel_to_with(Vector3::X, GLOBAL);
                let vertical = dir.is_parallel_to_with(Vector3::Y, GLOBAL);
                let found = if on_start && on_end && (horizontal || vertical) {
                    find_dimension(views, recipe, view, (start, end), horizontal)
                } else {
                    None
                };
                match found {
                    Some(f) => {
                        if let (Some(gf), Some(gm)) =
                            (recipe.constraints[f].group, recipe.constraints[m].group)
                        {
                            join_sets(&mut sets, [ids.id(gf), ids.id(gm)]);
                        }
                        recipe.constraints[f].decrease_priority(by);
                        recipe.constraints[m].set_zone(ZONE_YELLOW);
                    }
                    None => recipe.constraints[m].set_zone(ZONE_RED),
                }
                recipe.constraints[m].set_footprint(&[CHAMFER_PRIORITY_FOOTPRINT, 0, 0, 0]);
            }
        }
        for set in &sets {
            for &x in &set[1..] {
                ids.merge(recipe, set[0], x);
            }
        }
    }
}

/// The move-chamfers-to-yellow step's footprint bit, in the footprint's second word.
pub const MOVE_CHAMFER_FOOTPRINT: u64 = 0x10_0000_0000_0000;

/// The move-chamfers-to-yellow step: every dimension the chamfer step made goes yellow.
pub fn run_move_chamfers_to_yellow(recipe: &mut DimensionRecipe) {
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let c = &mut recipe.constraints[recipe.groups[g].members[k]];
            if c.has_footprint_of(&[CHAMFER_FOOTPRINT, 0, 0, 0]) {
                c.set_zone(ZONE_YELLOW);
                c.set_footprint(&[0, MOVE_CHAMFER_FOOTPRINT, 0, 0]);
            }
        }
    }
}

/// The feature data of a hole note's first curve.
fn note_feature<'a>(
    views: &'a [EngineViewData],
    note: &crate::ade_constraint::HoleAndThreadNote,
) -> Option<&'a crate::ade::FeatureData> {
    let c = *note.curves.first()?;
    let f = views[note.view].view.curves[c].feature?;
    views[note.view].view.features.get(&f.id())
}

/// The similar-hole step: on each view, the groups holding hole notes are sorted by the
/// largest radius among each note's circles (within 1e-6), and among one radius the groups
/// whose first notes' features are alike become one group.
pub fn run_similar_holes(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let mut ids = GroupIds::new(recipe);
    for view in 0..views.len() {
        let mut by_radius: Vec<(f64, Vec<usize>)> = Vec::new();
        for g in 0..recipe.groups.len() {
            for &m in &recipe.groups[g].members {
                let ConstraintKind::HoleNote(n) = &recipe.constraints[m].kind else {
                    continue;
                };
                if n.view != view {
                    continue;
                }
                let mut r = 0.0_f64;
                for &c in &n.curves {
                    if let CurveShape::CircArc { radius, .. } = views[view].view.curves[c].shape
                        && 1e-6 < (r - radius).abs()
                        && r < radius
                    {
                        r = radius;
                    }
                }
                let at = by_radius
                    .iter()
                    .position(|(k, _)| (k - r).abs() <= 1e-6 || r < *k);
                let slot = match at {
                    Some(i) if (by_radius[i].0 - r).abs() <= 1e-6 => i,
                    Some(i) => {
                        by_radius.insert(i, (r, Vec::new()));
                        i
                    }
                    None => {
                        by_radius.push((r, Vec::new()));
                        by_radius.len() - 1
                    }
                };
                let id = ids.id(g);
                let set = &mut by_radius[slot].1;
                if let Err(i) = set.binary_search(&id) {
                    set.insert(i, id);
                }
            }
        }
        for (_, set) in &by_radius {
            let first_note = |recipe: &DimensionRecipe, id: usize| {
                let g = ids.index(id)?;
                let m = *recipe.groups[g].members.first()?;
                match &recipe.constraints[m].kind {
                    ConstraintKind::HoleNote(n) => note_feature(views, n),
                    _ => None,
                }
            };
            let mut clusters: Vec<Vec<usize>> = Vec::new();
            for &id in set {
                let mine = first_note(recipe, id);
                let found =
                    clusters
                        .iter_mut()
                        .find(|cl| match (first_note(recipe, cl[0]), mine) {
                            (Some(a), Some(b)) => a.is_similar(b),
                            _ => false,
                        });
                match found {
                    Some(cl) => cl.push(id),
                    None => clusters.push(vec![id]),
                }
            }
            for cl in &clusters {
                for &x in &cl[1..] {
                    ids.merge(recipe, cl[0], x);
                }
            }
        }
    }
}

/// Whether two linear dimensions of one view run the same way, horizontal or vertical, and
/// span the same stretch of that axis (both ends within 1e-6).
fn are_axis_aligned(views: &[EngineViewData], a: &LinearDimension, b: &LinearDimension) -> bool {
    if a.start.view != b.start.view {
        return false;
    }
    let (da, db) = (v3(a.direction(views)), v3(b.direction(views)));
    if !da.is_parallel_to_with(db, GLOBAL) {
        return false;
    }
    let along_x = da.is_parallel_to_with(Vector3::X, GLOBAL);
    if !along_x && !db.is_parallel_to_with(Vector3::Y, GLOBAL) {
        return false;
    }
    let k = usize::from(!along_x);
    let (a0, a1) = (
        merged_position(views, a.start)[k],
        merged_position(views, a.end)[k],
    );
    let (b0, b1) = (
        merged_position(views, b.start)[k],
        merged_position(views, b.end)[k],
    );
    let (a_low, a_high) = if a0 > a1 { (a1, a0) } else { (a0, a1) };
    let (b_low, b_high) = if b0 > b1 { (b1, b0) } else { (b0, b1) };
    (a_low - b_low).abs() <= 1e-6 && (a_high - b_high).abs() <= 1e-6
}

/// A linear dimension and the other linear dimensions of its group spanning the same stretch
/// of the same axis.
pub(crate) fn axis_aligned_dimensions(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    m: usize,
) -> Vec<usize> {
    let mut out = vec![m];
    let Some(l) = linear_of(recipe, m) else {
        return out;
    };
    let Some(g) = recipe.constraints[m].group else {
        return out;
    };
    for &o in &recipe.groups[g].members {
        if o == m {
            continue;
        }
        if let Some(ol) = linear_of(recipe, o)
            && are_axis_aligned(views, &l, &ol)
        {
            out.push(o);
        }
    }
    out
}

/// A double truncated to an integer as the processor does: anything out of range, or not a
/// number, gives the lowest integer.
fn truncate_like_processor(x: f64) -> i32 {
    if x.is_nan() || x >= 2_147_483_648.0 || x < -2_147_483_648.0 {
        i32::MIN
    } else {
        x as i32
    }
}

/// The relatively-small step's footprint bit.
pub const RELATIVELY_SMALL_FOOTPRINT: u64 = 0x8000_0000;

/// The relatively-small step: on each view, a linear dimension (not a chamfer's) under 5% of
/// the view's longest one goes yellow when neither it nor any dimension of its group spanning
/// the same stretch has ends that line up.
pub fn run_relatively_small(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for view in 0..views.len() {
        let mut dims = Vec::new();
        for g in 0..recipe.groups.len() {
            for &m in &recipe.groups[g].members {
                if DimensionRecipe::is_valid_constraint(views, &recipe.constraints[m])
                    && recipe.constraints[m].view() == view
                {
                    dims.push(m);
                }
            }
        }
        let mut longest = 0.0_f64;
        for &m in &dims {
            if let Some(l) = linear_of(recipe, m) {
                let d = l.measuring_distance(views);
                if 1e-6 < (d - longest).abs() && longest < d {
                    longest = d;
                }
            }
        }
        for &m in &dims {
            let Some(l) = linear_of(recipe, m) else {
                continue;
            };
            if recipe.constraints[m].has_footprint_of(&[CHAMFER_FOOTPRINT, 0, 0, 0]) {
                continue;
            }
            if dimension_point_of(views, l.start).is_none()
                || dimension_point_of(views, l.end).is_none()
            {
                continue;
            }
            let none_line_up = axis_aligned_dimensions(views, recipe, m)
                .iter()
                .all(|&o| linear_of(recipe, o).is_some_and(|ol| !ends_line_up(views, &ol)));
            let share = truncate_like_processor(l.measuring_distance(views) / longest * 100.0);
            if share < 5 && none_line_up {
                let c = &mut recipe.constraints[m];
                c.set_zone(ZONE_YELLOW);
                c.set_footprint(&[RELATIVELY_SMALL_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}
#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::ade::{DimensionPoint, EngineView, ViewCurve, ViewPoint};
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, PointRef, RecipeSettings, ZONE_GREEN,
    };
    use crate::projection::CurveOrigin;
    use cw_math::Point2;

    /// A straight edge: its sheet ends, then its model ends.
    pub(crate) type TestLine = ((f64, f64), (f64, f64), [f64; 3], [f64; 3]);

    /// A view of straight edges.
    pub(crate) fn lines_view(lines: &[TestLine]) -> EngineViewData {
        let mut curves = Vec::new();
        let mut points = Vec::new();
        for (i, &(a, b, ma, mb)) in lines.iter().enumerate() {
            curves.push(ViewCurve {
                origin: CurveOrigin::Silhouette {
                    body: 0,
                    face: cw_topology::FaceId::new(0),
                },
                shape: CurveShape::Line {
                    start: Point2::new(a.0, a.1),
                    end: Point2::new(b.0, b.1),
                },
                model: EdgeCurve3::Line { start: ma, end: mb },
                visible: true,
                center: None,
                feature: None,
            });
            for (q, role) in [(a, PointRole::Start), (b, PointRole::End)] {
                points.push(ViewPoint {
                    position: [q.0, q.1, 0.0],
                    curve: i,
                    role,
                    vertex: None,
                });
            }
        }
        let ev = EngineView {
            view: crate::drawing::ViewId(1),
            children: Vec::new(),
            curves,
            points,
            direction: Vector3::new(0.0, 0.0, -1.0),
            features: std::collections::BTreeMap::new(),
            frame: crate::ade::identity_frame().0,
            placement: crate::ade::identity_frame().1,
            extent_cache: Default::default(),
        };
        let dims: Vec<DimensionPoint> = crate::ade::dimension_points(&ev);
        EngineViewData {
            view: ev,
            parent: None,
            dims,
            loops: None,
            sections: Vec::new(),
        }
    }

    fn along_x(views: &[EngineViewData], r: &mut DimensionRecipe, a: usize, b: usize) -> usize {
        let c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: a },
            end: PointRef { view: 0, point: b },
            direction: LinearDirection::X,
        }));
        r.add_dimension(views, c, None).unwrap();
        r.constraints.len() - 1
    }

    #[test]
    fn a_dimension_along_a_foreshortened_edge_goes_red() {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0, 0.0, 0.0], [10.0, 0.0, 5.0]),
            ((0.0, 5.0), (10.0, 5.0), [0.0, 5.0, 0.0], [10.0, 5.0, 0.0]),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let short = along_x(&views, &mut r, 0, 1);
        let full = along_x(&views, &mut r, 2, 3);
        run_projected_3d_length_check(&views, &mut r);
        assert_eq!(r.constraints[short].zone, ZONE_GREEN | ZONE_RED);
        assert_eq!(r.constraints[short].footprint[0], LENGTH_CHECK_FOOTPRINT);
        assert_eq!(r.constraints[full].zone, ZONE_GREEN);
        assert_eq!(r.constraints[full].footprint[0], 0);
    }

    /// An `x` dimension between the dimension points at two positions of the tangency view.
    fn x_between(
        views: &[EngineViewData],
        r: &mut DimensionRecipe,
        a: (f64, f64),
        b: (f64, f64),
    ) -> usize {
        let point = |q: (f64, f64)| {
            views[0]
                .view
                .points
                .iter()
                .position(|p| {
                    (p.position[0] - q.0).abs() < 1e-9 && (p.position[1] - q.1).abs() < 1e-9
                })
                .unwrap()
        };
        along_x(views, r, point(a), point(b))
    }

    #[test]
    fn a_dimension_to_a_tangency_point_along_its_tangent_goes_red() {
        let views = vec![crate::ade_linear::tangency_tests::view()];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let to_tangency = x_between(&views, &mut r, (0.0, 0.0), (5.0, 0.0));
        let across_tangent = x_between(&views, &mut r, (0.0, 0.0), (10.0, 5.0));
        run_tangency_point_priority(&views, &mut r, false);
        assert_eq!(r.constraints[to_tangency].zone, ZONE_GREEN | ZONE_RED);
        assert_eq!(
            r.constraints[to_tangency].footprint[0],
            TANGENCY_PRIORITY_FOOTPRINT
        );
        assert_eq!(r.constraints[across_tangent].zone, ZONE_GREEN);

        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let c = x_between(&views, &mut r, (0.0, 0.0), (5.0, 0.0));
        run_tangency_point_priority(&views, &mut r, true);
        assert_eq!(r.constraints[c].zone, ZONE_GREEN | ZONE_YELLOW);
    }

    #[test]
    fn an_ordinate_recipe_checks_only_the_dimension_s_end() {
        let views = vec![crate::ade_linear::tangency_tests::view()];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        r.is_ordinate = true;
        let from_tangency = x_between(&views, &mut r, (5.0, 0.0), (0.0, 8.0));
        run_tangency_point_priority(&views, &mut r, false);
        assert_eq!(r.constraints[from_tangency].zone, ZONE_GREEN);

        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let from_tangency = x_between(&views, &mut r, (5.0, 0.0), (0.0, 8.0));
        run_tangency_point_priority(&views, &mut r, false);
        assert_eq!(r.constraints[from_tangency].zone, ZONE_GREEN | ZONE_RED);
    }

    #[test]
    fn an_overall_dimension_to_a_free_form_edge_s_tangency_point_is_kept() {
        let mut views = vec![crate::ade_linear::tangency_tests::view()];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let c = x_between(&views, &mut r, (0.0, 0.0), (5.0, 0.0));
        r.constraints[c].set_footprint(&[OVERALL_FOOTPRINT, 0, 0, 0]);
        run_tangency_point_priority(&views, &mut r, false);
        assert_eq!(r.constraints[c].zone, ZONE_GREEN | ZONE_RED);

        for curve in &mut views[0].view.curves {
            curve.model = EdgeCurve3::Other {
                start: [0.0; 3],
                end: [0.0; 3],
            };
        }
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let c = x_between(&views, &mut r, (0.0, 0.0), (5.0, 0.0));
        r.constraints[c].set_footprint(&[OVERALL_FOOTPRINT, 0, 0, 0]);
        run_tangency_point_priority(&views, &mut r, false);
        assert_eq!(r.constraints[c].zone, ZONE_GREEN);
    }

    /// A view of circles and arcs: (centre x, radius, full circle).
    fn circles_view(shapes: &[(f64, f64, bool)]) -> EngineViewData {
        let mut v = lines_view(&[]);
        for (i, &(x, r, closed)) in shapes.iter().enumerate() {
            let start = Point2::new(x + r, 0.0);
            let end = if closed { start } else { Point2::new(x, r) };
            v.view.curves.push(ViewCurve {
                origin: CurveOrigin::Silhouette {
                    body: 0,
                    face: cw_topology::FaceId::new(i as u32),
                },
                shape: CurveShape::CircArc {
                    center: Point2::new(x, 0.0),
                    radius: r,
                    start,
                    end,
                    closed,
                },
                model: EdgeCurve3::Other {
                    start: [0.0; 3],
                    end: [0.0; 3],
                },
                visible: true,
                center: None,
                feature: None,
            });
        }
        v
    }

    #[test]
    fn circles_and_arcs_of_one_size_become_one_group_each() {
        let views = vec![circles_view(&[
            (0.0, 2.0, true),
            (10.0, 3.0, true),
            (20.0, 2.0, false),
            (30.0, 2.0 + 1e-7, true),
            (40.0, 2.0, false),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        for curve in 0..5 {
            let c = FungibleConstraint::new(ConstraintKind::Circular(
                crate::ade_constraint::CircularDimension::new(&views, 0, curve),
            ));
            r.add_dimension(&views, c, None).unwrap();
        }
        run_same_circular_fungibility(&views, &mut r, 1e-6);
        assert_eq!(r.groups.len(), 3);
        assert_eq!(r.groups[0].members, vec![0, 3]);
        assert_eq!(r.groups[1].members, vec![1]);
        assert_eq!(r.groups[2].members, vec![2, 4]);
        for (g, group) in r.groups.iter().enumerate() {
            for &m in &group.members {
                assert_eq!(r.constraints[m].group, Some(g));
            }
        }
    }

    #[test]
    fn the_strategy_step_moves_the_kind_that_does_not_suit_the_recipe_to_red() {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0; 3], [10.0, 0.0, 0.0]),
            ((0.0, 5.0), (20.0, 5.0), [0.0, 5.0, 0.0], [20.0, 5.0, 0.0]),
            ((0.0, 9.0), (30.0, 9.0), [0.0, 9.0, 0.0], [30.0, 9.0, 0.0]),
        ])];
        let run = |flags: u32| {
            let mut r = DimensionRecipe::new(RecipeSettings {
                flags,
                ..RecipeSettings::default()
            });
            let chain = along_x(&views, &mut r, 0, 1);
            let baseline = along_x(&views, &mut r, 2, 3);
            let both = along_x(&views, &mut r, 4, 5);
            r.constraints[chain].footprint[0] = HORIZONTAL_CHAIN.footprint | LENGTH_CHECK_FOOTPRINT;
            r.constraints[baseline].footprint[0] = HORIZONTAL_BASELINE.footprint;
            r.constraints[both].footprint[0] =
                HORIZONTAL_CHAIN.footprint | HORIZONTAL_BASELINE.footprint;
            run_priority_by_strategy(&mut r);
            for c in &r.constraints {
                assert!(c.footprint[0] & STRATEGY_PRIORITY_FOOTPRINT != 0);
            }
            [chain, baseline, both].map(|c| r.constraints[c].is_in_zone(ZONE_RED))
        };
        assert_eq!(run(0x1_0001), [false, true, false]);
        assert_eq!(run(0x2_0002), [true, false, false]);
        assert_eq!(run(0x2_0003), [true, true, false]);
    }

    /// Give a view one loop holding all its dimension points, with the given symmetry bits.
    pub(crate) fn one_loop(view: &mut EngineViewData, symmetry: u8) {
        view.loops = Some(crate::ade_loops::LoopData {
            resolution: 1.0,
            cellmaps: Vec::new(),
            loops: vec![crate::ade_loops::EngineLoop {
                curves: (0..view.view.curves.len()).collect(),
                points: (0..view.dims.len()).collect(),
                shape: crate::ade_loops::CanonicalShapeType::Unknown,
                datum: None,
            }],
            same_loops: vec![vec![0]],
            symmetry: vec![symmetry],
        });
    }

    #[test]
    fn a_small_dimension_goes_yellow_unless_it_is_a_chamfer_s() {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (0.2, 0.0), [0.0; 3], [0.2, 0.0, 0.0]),
            ((0.0, 5.0), (0.2, 5.0), [0.0, 5.0, 0.0], [0.2, 5.0, 0.0]),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let small = along_x(&views, &mut r, 0, 1);
        let chamfer = along_x(&views, &mut r, 2, 3);
        r.constraints[chamfer].footprint[0] = CHAMFER_FOOTPRINT;
        run_small_dimension_priority(&views, &mut r);
        assert_eq!(r.constraints[small].zone, ZONE_GREEN | ZONE_YELLOW);
        assert_eq!(r.constraints[small].footprint[0], SMALL_DIM_FOOTPRINT);
        assert_eq!(r.constraints[chamfer].zone, ZONE_GREEN);
    }

    #[test]
    fn a_baseline_dimension_close_to_its_neighbour_goes_yellow() {
        let mut views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0; 3], [10.0, 0.0, 0.0]),
            ((10.2, 0.0), (20.0, 0.0), [10.2, 0.0, 0.0], [20.0, 0.0, 0.0]),
        ])];
        one_loop(&mut views[0], 0);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let to = [1, 2, 3].map(|p| {
            let c = along_x(&views, &mut r, 0, p);
            r.constraints[c].footprint[0] = HORIZONTAL_BASELINE.footprint;
            c
        });
        run_small_dimension_priority(&views, &mut r);
        let zones = to.map(|c| r.constraints[c].zone);
        assert_eq!(zones, [ZONE_GREEN, ZONE_GREEN | ZONE_YELLOW, ZONE_GREEN]);
    }

    #[test]
    fn a_symmetric_dimension_close_to_the_one_outside_it_goes_yellow() {
        let mut views = vec![lines_view(&[
            ((0.0, 0.0), (0.2, 0.0), [0.0; 3], [0.2, 0.0, 0.0]),
            ((9.8, 0.0), (10.0, 0.0), [9.8, 0.0, 0.0], [10.0, 0.0, 0.0]),
        ])];
        one_loop(&mut views[0], 2);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let outer = along_x(&views, &mut r, 0, 3);
        let inner = along_x(&views, &mut r, 1, 2);
        for c in [outer, inner] {
            r.constraints[c].footprint[0] = SYMMETRIC_FOOTPRINT;
        }
        run_small_dimension_priority(&views, &mut r);
        assert_eq!(r.constraints[outer].zone, ZONE_GREEN);
        assert_eq!(r.constraints[inner].zone, ZONE_GREEN | ZONE_YELLOW);
    }

    #[test]
    fn mirrored_dimensions_across_a_vertical_axis_become_one_group() {
        let mut views = vec![lines_view(&[
            ((1.0, 0.0), (2.0, 0.0), [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
            ((8.0, 0.0), (9.0, 0.0), [8.0, 0.0, 0.0], [9.0, 0.0, 0.0]),
            ((1.0, 4.0), (2.0, 4.0), [1.0, 4.0, 0.0], [2.0, 4.0, 0.0]),
            ((0.0, 2.0), (10.0, 2.0), [0.0, 2.0, 0.0], [10.0, 2.0, 0.0]),
        ])];
        one_loop(&mut views[0], 2);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let a = along_x(&views, &mut r, 0, 1);
        let b = along_x(&views, &mut r, 2, 3);
        let c = along_x(&views, &mut r, 4, 5);
        run_symmetry_fungibility(&views, &mut r);
        assert_eq!(r.groups.len(), 1);
        assert_eq!(r.groups[0].members, vec![c, a, b]);
        for m in [a, b, c] {
            assert_eq!(r.constraints[m].group, Some(0));
            assert_eq!(
                r.constraints[m].footprint[0],
                SYMMETRY_FUNGIBILITY_FOOTPRINT
            );
        }
    }

    #[test]
    fn a_dimension_whose_ends_do_not_line_up_loses_priority() {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 5.0), [0.0; 3], [10.0, 5.0, 0.0]),
            ((0.0, 8.0), (10.0, 8.0), [0.0, 8.0, 0.0], [10.0, 8.0, 0.0]),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let offset = along_x(&views, &mut r, 0, 1);
        let level = along_x(&views, &mut r, 2, 3);
        run_different_xy(&views, &mut r, DIFFERENT_XY_PRIORITY);
        assert_eq!(r.constraints[offset].priority, 1 - DIFFERENT_XY_PRIORITY);
        assert_eq!(r.constraints[offset].footprint[0], DIFFERENT_XY_FOOTPRINT);
        assert_eq!(r.constraints[level].priority, 1);
        assert_eq!(r.constraints[level].footprint[0], 0);
    }

    #[test]
    fn a_dimension_off_its_loop_s_repeating_part_goes_yellow() {
        let mut views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0; 3], [10.0, 0.0, 0.0]),
            ((0.0, 5.0), (10.0, 5.0), [0.0, 5.0, 0.0], [10.0, 5.0, 0.0]),
        ])];
        one_loop(&mut views[0], 0);
        let bottom: Vec<usize> = [0, 1]
            .map(|point| dimension_point_of(&views, PointRef { view: 0, point }).unwrap())
            .to_vec();
        views[0].sections = vec![vec![(
            SectionDirection::Horizontal,
            crate::ade_sections::UniqueSection {
                sections: vec![bottom.clone()],
                points: bottom,
            },
        )]];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let on = along_x(&views, &mut r, 0, 1);
        let off = along_x(&views, &mut r, 2, 3);
        run_unique_section_priority(&views, &mut r, UNIQUE_SECTION_PRIORITY);
        assert_eq!(r.constraints[on].zone, ZONE_GREEN);
        assert_eq!(r.constraints[on].priority, 1);
        assert_eq!(r.constraints[off].zone, ZONE_GREEN | ZONE_YELLOW);
        assert_eq!(r.constraints[off].priority, 1 - UNIQUE_SECTION_PRIORITY);
        assert_eq!(r.constraints[off].footprint[0], UNIQUE_SECTION_FOOTPRINT);
    }

    /// A straight edge from `a` to `b` lying in the sheet plane.
    fn flat(a: (f64, f64), b: (f64, f64)) -> TestLine {
        (a, b, [a.0, a.1, 0.0], [b.0, b.1, 0.0])
    }

    /// The view point at the given end of a test line.
    fn line_point(views: &[EngineViewData], line: usize, end: bool) -> usize {
        let role = if end {
            PointRole::End
        } else {
            PointRole::Start
        };
        curve_end_point(&views[0], line, role).unwrap()
    }

    #[test]
    fn a_dimension_to_one_chamfer_goes_red() {
        let views = vec![lines_view(&[
            flat((0.0, 0.0), (10.0, 0.0)),
            flat((10.0, 0.0), (12.0, 2.0)),
            flat((12.0, 2.0), (12.0, 12.0)),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let (a, b) = (line_point(&views, 0, false), line_point(&views, 0, true));
        let d = along_x(&views, &mut r, a, b);
        run_chamfer_dim_priority(&views, &mut r, CHAMFER_DIM_PRIORITY);
        assert_eq!(r.constraints[d].zone, ZONE_GREEN | ZONE_RED);
        assert_eq!(r.constraints[d].footprint[0], CHAMFER_PRIORITY_FOOTPRINT);
    }

    #[test]
    fn a_dimension_between_two_chamfers_joins_the_one_between_their_far_ends() {
        let views = vec![lines_view(&[
            flat((0.0, 12.0), (0.0, 2.0)),
            flat((0.0, 2.0), (2.0, 0.0)),
            flat((2.0, 0.0), (10.0, 0.0)),
            flat((10.0, 0.0), (12.0, 2.0)),
            flat((12.0, 2.0), (12.0, 12.0)),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let near = along_x(
            &views,
            &mut r,
            line_point(&views, 2, false),
            line_point(&views, 2, true),
        );
        let far = along_x(
            &views,
            &mut r,
            line_point(&views, 1, false),
            line_point(&views, 3, true),
        );
        run_chamfer_dim_priority(&views, &mut r, CHAMFER_DIM_PRIORITY);
        assert_eq!(r.constraints[near].zone, ZONE_GREEN | ZONE_YELLOW);
        assert_eq!(r.constraints[near].footprint[0], CHAMFER_PRIORITY_FOOTPRINT);
        assert_eq!(r.constraints[far].priority, 1 - CHAMFER_DIM_PRIORITY);
        assert_eq!(r.constraints[far].zone, ZONE_GREEN);
        assert_eq!(r.groups.len(), 1);
        assert_eq!(r.constraints[near].group, r.constraints[far].group);
    }

    #[test]
    fn chamfer_dimensions_go_yellow() {
        let views = vec![lines_view(&[flat((0.0, 0.0), (10.0, 0.0))])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let chamfer = along_x(&views, &mut r, 0, 1);
        r.constraints[chamfer].footprint[0] = CHAMFER_FOOTPRINT;
        run_move_chamfers_to_yellow(&mut r);
        assert_eq!(r.constraints[chamfer].zone, ZONE_GREEN | ZONE_YELLOW);
        assert_eq!(r.constraints[chamfer].footprint[1], MOVE_CHAMFER_FOOTPRINT);
    }

    #[test]
    fn a_tiny_dimension_whose_ends_do_not_line_up_goes_yellow() {
        let views = vec![lines_view(&[
            flat((0.0, 0.0), (100.0, 0.0)),
            flat((0.0, 10.0), (2.0, 11.0)),
            flat((0.0, 20.0), (2.0, 20.0)),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let long = along_x(&views, &mut r, 0, 1);
        let offset = along_x(&views, &mut r, 2, 3);
        let level = along_x(&views, &mut r, 4, 5);
        run_relatively_small(&views, &mut r);
        assert_eq!(r.constraints[long].zone, ZONE_GREEN);
        assert_eq!(r.constraints[offset].zone, ZONE_GREEN | ZONE_YELLOW);
        assert_eq!(
            r.constraints[offset].footprint[0],
            RELATIVELY_SMALL_FOOTPRINT
        );
        assert_eq!(r.constraints[level].zone, ZONE_GREEN);
    }
}

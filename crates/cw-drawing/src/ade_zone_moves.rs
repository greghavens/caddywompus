//! The last priority steps: dimensions with nothing in common moved to the yellow zone,
//! radius dimensions on short arcs moved to the yellow zone, angles of one size in a loop
//! joined into one group, and dimensions the user deleted moved to the red zone.

use crate::ade::CurveShape;
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, ZONE_RED, ZONE_YELLOW, dimension_point_of,
};
use crate::ade_engine::EngineViewData;
use crate::ade_interloop::INTER_LOOP_FOOTPRINT;
use crate::ade_modifiers::{edge_shared_by, linear_of};
use crate::ade_overall::OVERALL_FOOTPRINT;

/// The no-common-edge step's footprint bit.
pub const NO_COMMON_EDGE_FOOTPRINT: u64 = 0x400_0000_0000;

/// The short-arc step's footprint bit.
pub const SMALL_ARC_FOOTPRINT: u64 = 0x4000_0000_0000;

/// The user-deleted step's footprint bit (second word).
pub const USER_DELETED_FOOTPRINT: u64 = 0x2_0000_0000;

/// How close two angles of one size are (radians), by default.
pub const ANGLE_TOLERANCE: f64 = 1e-4;

const DEPTH_TOLERANCE: f64 = 1e-6;
const VECTOR_TOLERANCE: f64 = 1e-10;

fn is_parallel(a: [f64; 3], b: [f64; 3]) -> bool {
    let la = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let lb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    if la == 0.0 || lb == 0.0 {
        return false;
    }
    let (a, b) = (
        [a[0] / la, a[1] / la, a[2] / la],
        [b[0] / lb, b[1] / lb, b[2] / lb],
    );
    let c = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt() <= VECTOR_TOLERANCE
}

/// Whether no point at a dimension's end lies at the depth of any point at its start (false
/// when its start has no dimension point).
fn ends_at_other_depths(
    views: &[EngineViewData],
    start: (usize, Option<usize>),
    end: (usize, Option<usize>),
) -> bool {
    let Some(s) = start.1 else {
        return false;
    };
    let depths: Vec<f64> = views[start.0].dims[s]
        .points
        .iter()
        .map(|&p| views[start.0].view.points[p].position[2])
        .collect();
    if depths.is_empty() {
        return false;
    }
    let Some(e) = end.1 else {
        return true;
    };
    !views[end.0].dims[e].points.iter().any(|&p| {
        let z = views[end.0].view.points[p].position[2];
        depths.iter().any(|d| (d - z).abs() <= DEPTH_TOLERANCE)
    })
}

/// The no-common-edge step: a horizontal or vertical dimension whose ends share no edge and
/// lie at different depths goes to the yellow zone, unless it is an overall or an inter-loop
/// dimension.
pub fn run_no_common_edge(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for g in 0..recipe.groups.len() {
        for i in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[i];
            let Some(l) = linear_of(recipe, m) else {
                continue;
            };
            let d = l.direction(views);
            if !is_parallel(d, [1.0, 0.0, 0.0]) && !is_parallel(d, [0.0, 1.0, 0.0]) {
                continue;
            }
            let s = dimension_point_of(views, l.start);
            let e = dimension_point_of(views, l.end);
            let shared = match (s, e) {
                (Some(a), Some(b)) if l.start.view == l.end.view => {
                    edge_shared_by(&views[l.start.view], a, b)
                }
                _ => None,
            };
            if shared.is_some() {
                continue;
            }
            let c = &recipe.constraints[m];
            if c.has_footprint_of(&[OVERALL_FOOTPRINT, 0, 0, 0])
                || !ends_at_other_depths(views, (l.start.view, s), (l.end.view, e))
                || c.has_footprint_of(&[INTER_LOOP_FOOTPRINT, 0, 0, 0])
            {
                continue;
            }
            let c = &mut recipe.constraints[m];
            c.set_zone(ZONE_YELLOW);
            c.set_footprint(&[NO_COMMON_EDGE_FOOTPRINT, 0, 0, 0]);
        }
    }
}

/// The short-arc step: a radius dimension on an arc shorter than the recipe's long-edge
/// threshold, or sweeping less than its sweep threshold, goes to the yellow zone.
pub fn run_small_arcs(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let (shortest, sweep) = (
        recipe.settings.long_threshold,
        recipe.settings.sweep_threshold,
    );
    for g in 0..recipe.groups.len() {
        for i in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[i];
            let ConstraintKind::Circular(c) = &recipe.constraints[m].kind else {
                continue;
            };
            if !c.radial {
                continue;
            }
            let curve = &views[c.view].view.curves[c.curve];
            if let CurveShape::CircArc { closed: true, .. } = curve.shape {
                continue;
            }
            let Some((_, radius, _, angle)) = curve.arc_sweep() else {
                continue;
            };
            let length = radius * angle;
            if length < shortest || length / radius * 57.29577951308232 < sweep {
                let k = &mut recipe.constraints[m];
                k.set_zone(ZONE_YELLOW);
                k.set_footprint(&[SMALL_ARC_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

/// The angle-merging step: per loop of a view, angles of one size between edges of the loop
/// join one group.
pub fn run_angle_merging(views: &[EngineViewData], recipe: &mut DimensionRecipe, tolerance: f64) {
    for (v, view) in views.iter().enumerate() {
        let mut pending: Vec<usize> = Vec::new();
        for g in &recipe.groups {
            for &m in &g.members {
                if let ConstraintKind::Angular(a) = &recipe.constraints[m].kind
                    && a.view == v
                {
                    pending.push(m);
                }
            }
        }
        if pending.is_empty() {
            continue;
        }
        let Some(loops) = &view.loops else {
            continue;
        };
        for lp in &loops.loops {
            // Angles by size: a size stands for every size within the tolerance of it.
            let mut sizes: Vec<(f64, Vec<usize>)> = Vec::new();
            pending.retain(|&m| {
                let ConstraintKind::Angular(a) = &recipe.constraints[m].kind else {
                    return true;
                };
                if !(lp.curves.contains(&a.first) && lp.curves.contains(&a.second)) {
                    return true;
                }
                let angle = a.measuring_angle(views);
                let less = |x: f64, y: f64| tolerance < (x - y).abs() && x < y;
                let k = sizes
                    .iter()
                    .position(|(key, _)| !less(*key, angle))
                    .unwrap_or(sizes.len());
                if k < sizes.len() && !less(angle, sizes[k].0) {
                    sizes[k].1.push(m);
                } else {
                    sizes.insert(k, (angle, vec![m]));
                }
                false
            });
            for (_, dims) in sizes {
                if dims.len() < 2 {
                    continue;
                }
                let mut groups: Vec<usize> = dims
                    .iter()
                    .filter_map(|&m| recipe.constraints[m].group)
                    .collect();
                groups.sort_unstable();
                groups.dedup();
                if groups.len() < 2 {
                    continue;
                }
                // Merging moves later groups down; follow each by a member.
                let reps: Vec<usize> = groups
                    .iter()
                    .filter_map(|&g| recipe.groups[g].members.first().copied())
                    .collect();
                for &r in &reps[1..] {
                    if let (Some(a), Some(b)) = (
                        recipe.constraints[reps[0]].group,
                        recipe.constraints[r].group,
                    ) {
                        recipe.merge(a, b);
                    }
                }
            }
        }
    }
}

/// The user-deleted step: dimensions equal to one the user deleted go to the red zone (a
/// locked one ends in no zone at all).
pub fn run_user_deleted(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for m in recipe.user_deleted_constraints(views) {
        let c = &mut recipe.constraints[m];
        c.set_zone(ZONE_RED);
        c.zone &= !crate::ade_constraint::ZONE_LOCKED;
        c.set_footprint(&[0, USER_DELETED_FOOTPRINT, 0, 0]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, PointRef, RecipeSettings, ZONE_GREEN,
    };
    use crate::ade_modifiers::tests::lines_view;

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
    fn ends_on_no_common_edge_at_other_depths_go_yellow() {
        // Two separate edges; the second lies deeper.
        let mut v = lines_view(&[
            ((0.0, 0.0), (0.0, 5.0), [0.0; 3], [0.0, 5.0, 0.0]),
            (
                (10.0, 0.0),
                (10.0, 5.0),
                [10.0, 0.0, -3.0],
                [10.0, 5.0, -3.0],
            ),
        ]);
        for p in &mut v.view.points[2..4] {
            p.position[2] = -3.0;
        }
        v.dims = crate::ade::dimension_points(&v.view);
        let views = vec![v];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let across = along_x(&views, &mut r, 0, 2);
        // Along the first edge's own ends: they share it.
        let own = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: 0 },
            end: PointRef { view: 0, point: 1 },
            direction: LinearDirection::Y,
        }));
        r.add_dimension(&views, own, None).unwrap();
        run_no_common_edge(&views, &mut r);
        assert!(r.constraints[across].is_in_zone(ZONE_YELLOW));
        assert_eq!(r.constraints[across].footprint[0], NO_COMMON_EDGE_FOOTPRINT);
        assert_eq!(r.constraints[1].zone, ZONE_GREEN);
    }

    #[test]
    fn a_dimension_the_user_deleted_goes_red() {
        let views = vec![lines_view(&[(
            (0.0, 0.0),
            (5.0, 0.0),
            [0.0; 3],
            [5.0, 0.0, 0.0],
        )])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let m = along_x(&views, &mut r, 0, 1);
        let deleted = r.constraints[m].clone();
        r.record_user_deleted(&deleted);
        run_user_deleted(&views, &mut r);
        assert!(r.constraints[m].is_in_zone(ZONE_RED));
        assert_eq!(r.constraints[m].footprint[1], USER_DELETED_FOOTPRINT);
    }
}

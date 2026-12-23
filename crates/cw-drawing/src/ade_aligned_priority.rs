//! Two steps on aligned dimensions within a loop: aligned dimensions that repeat one another
//! join one group, so only one of them is placed.

use crate::ade_constraint::{DimensionRecipe, dimension_point_of};
use crate::ade_engine::EngineViewData;
use crate::ade_modifiers::{dimensions_per_loop, linear_of};

/// The footprint of the same-direction-and-length step.
pub const DIR_AND_LENGTH_FOOTPRINT: u64 = 0x100_0000_0000;

/// The footprint of the same-length-with-ends-in-line step.
pub const END_POINTS_IN_LINE_FOOTPRINT: u64 = 0x200_0000_0000;

const LENGTH_TOLERANCE: f64 = 1e-6;
const VECTOR_TOLERANCE: f64 = 1e-10;
const POINT_TOLERANCE: f64 = 1e-10;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn length(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn unit(a: V3) -> V3 {
    let l = length(a);
    if l == 0.0 {
        a
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

fn is_zero(a: V3) -> bool {
    length(a) <= VECTOR_TOLERANCE
}

fn is_parallel(a: V3, b: V3) -> bool {
    length(cross(unit(a), unit(b))) <= VECTOR_TOLERANCE
}

const X: V3 = [1.0, 0.0, 0.0];
const Y: V3 = [0.0, 1.0, 0.0];

/// A vector across `v`, by the arbitrary-axis rule: the up axis crossed with `v` when `v`
/// runs nearly along the depth, otherwise the depth axis crossed with `v`.
fn perp_vector(v: V3) -> V3 {
    if v[0].abs() < 1.0 / 64.0 && v[1].abs() < 1.0 / 64.0 {
        cross(Y, v)
    } else {
        cross([0.0, 0.0, 1.0], v)
    }
}

/// Whether a point lies on the line through `origin` along `dir`.
fn on_line(origin: V3, dir: V3, p: V3) -> bool {
    let d = unit(dir);
    let w = sub(p, origin);
    length(cross(w, d)) <= POINT_TOLERANCE
}

fn is_aligned(views: &[EngineViewData], recipe: &DimensionRecipe, m: usize) -> bool {
    linear_of(recipe, m).is_some_and(|l| {
        let d = l.direction(views);
        !is_parallel(d, X) && !is_parallel(d, Y)
    })
}

/// The positions of a dimension's start and end dimension points, when both have one.
fn ends(views: &[EngineViewData], recipe: &DimensionRecipe, m: usize) -> Option<(V3, V3)> {
    let l = linear_of(recipe, m)?;
    let s = dimension_point_of(views, l.start)?;
    let e = dimension_point_of(views, l.end)?;
    Some((
        views[l.start.view].dims[s].position,
        views[l.end.view].dims[e].position,
    ))
}

fn on_view(views: &[EngineViewData], recipe: &DimensionRecipe, view: usize) -> Vec<usize> {
    let mut out = Vec::new();
    for g in &recipe.groups {
        for &m in &g.members {
            if DimensionRecipe::is_valid_constraint(views, &recipe.constraints[m])
                && recipe.constraints[m].view() == view
            {
                out.push(m);
            }
        }
    }
    out
}

fn merge_groups(recipe: &mut DimensionRecipe, into: usize, from: usize) {
    if let (Some(a), Some(b)) = (
        recipe.constraints[into].group,
        recipe.constraints[from].group,
    ) {
        recipe.merge(a, b);
    }
}

/// Whether `b` repeats `a`: one length and direction, and each end of `a` lined up, across
/// the direction, with an end of `b`.
fn repeats(views: &[EngineViewData], recipe: &DimensionRecipe, a: usize, b: usize) -> bool {
    let (Some(la), Some(lb)) = (linear_of(recipe, a), linear_of(recipe, b)) else {
        return false;
    };
    let da = unit(la.direction(views));
    let db = unit(lb.direction(views));
    if (lb.measuring_distance(views) - la.measuring_distance(views)).abs() > LENGTH_TOLERANCE
        || !is_parallel(da, db)
    {
        return false;
    }
    let (Some((a1, a2)), Some((b1, b2))) = (ends(views, recipe, a), ends(views, recipe, b)) else {
        return false;
    };
    let across = perp_vector(da);
    (on_line(a1, across, b1) || on_line(a1, across, b2))
        && (on_line(a2, across, b1) || on_line(a2, across, b2))
}

/// The same-direction-and-length step: per loop of a view, aligned dimensions that repeat
/// the first of a class join its group.
pub fn run_aligned_dir_and_length(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for view in 0..views.len() {
        let dims = on_view(views, recipe, view);
        for list in dimensions_per_loop(views, recipe, view, &dims) {
            let mut classes: Vec<Vec<usize>> = Vec::new();
            for &m in &list {
                if !is_aligned(views, recipe, m) {
                    continue;
                }
                match classes.iter_mut().find(|c| repeats(views, recipe, m, c[0])) {
                    Some(c) => c.push(m),
                    None => classes.push(vec![m]),
                }
            }
            for class in classes.iter().filter(|c| c.len() > 1) {
                let bits = [DIR_AND_LENGTH_FOOTPRINT, 0, 0, 0];
                recipe.constraints[class[0]].set_footprint(&bits);
                for &m in &class[1..] {
                    recipe.constraints[m].set_footprint(&bits);
                    merge_groups(recipe, class[0], m);
                }
            }
        }
    }
}

/// Whether the steps from one pair of points to the other are nothing, or run in one line
/// along `x` or along `y`.
fn in_line(a1: V3, a2: V3, b1: V3, b2: V3) -> bool {
    let u = sub(a1, b1);
    let v = sub(a2, b2);
    if is_zero(u) || is_zero(v) {
        return true;
    }
    is_parallel(u, v)
        && ((is_parallel(u, X) && is_parallel(v, X)) || (is_parallel(u, Y) && is_parallel(v, Y)))
}

/// The same-length-with-ends-in-line step: per loop of a view, an aligned dimension and the
/// first dimension of the loop of the same length whose ends sit straight across from its
/// own join one group.
pub fn run_aligned_end_points_in_line(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for view in 0..views.len() {
        let dims = on_view(views, recipe, view);
        for list in dimensions_per_loop(views, recipe, view, &dims) {
            let mut pairs: Vec<(usize, usize)> = Vec::new();
            for &d in &list {
                if !is_aligned(views, recipe, d) {
                    continue;
                }
                let Some((p1, p2)) = ends(views, recipe, d) else {
                    continue;
                };
                let length = linear_of(recipe, d).map_or(0.0, |l| l.measuring_distance(views));
                let found = list.iter().copied().find(|&e| {
                    if e == d {
                        return false;
                    }
                    let Some((q1, q2)) = ends(views, recipe, e) else {
                        return false;
                    };
                    let le = linear_of(recipe, e).map_or(0.0, |l| l.measuring_distance(views));
                    (length - le).abs() <= LENGTH_TOLERANCE
                        && (in_line(q1, q2, p1, p2) || in_line(q1, q2, p2, p1))
                });
                if let Some(e) = found
                    && !pairs.contains(&(d, e))
                    && !pairs.contains(&(e, d))
                {
                    pairs.push((d, e));
                }
            }
            for (a, b) in pairs {
                let bits = [END_POINTS_IN_LINE_FOOTPRINT, 0, 0, 0];
                recipe.constraints[a].set_footprint(&bits);
                recipe.constraints[b].set_footprint(&bits);
                merge_groups(recipe, a, b);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade_constraint::{
        ConstraintKind, FungibleConstraint, LinearDimension, LinearDirection, PointRef,
        RecipeSettings,
    };
    use crate::ade_modifiers::tests::{TestLine, lines_view, one_loop};

    fn outline(corners: [(f64, f64); 4]) -> Vec<EngineViewData> {
        let lines: Vec<TestLine> = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                (a, b, [a.0, a.1, 0.0], [b.0, b.1, 0.0])
            })
            .collect();
        let mut v = lines_view(&lines);
        one_loop(&mut v, 0);
        vec![v]
    }

    fn aligned(views: &[EngineViewData], r: &mut DimensionRecipe, a: usize, b: usize) -> usize {
        let c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: a },
            end: PointRef { view: 0, point: b },
            direction: LinearDirection::Aligned,
        }));
        r.add_dimension(views, c, None).unwrap();
        r.constraints.len() - 1
    }

    #[test]
    fn opposite_sides_of_a_turned_rectangle_join_their_groups() {
        // Sheet points: side i runs from point 2i to point 2i + 1.
        let views = outline([(0.0, 0.0), (3.0, 4.0), (-1.0, 7.0), (-4.0, 3.0)]);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let d1 = aligned(&views, &mut r, 0, 1);
        let d3 = aligned(&views, &mut r, 2, 3);
        let d2 = aligned(&views, &mut r, 5, 4);
        let d4 = aligned(&views, &mut r, 7, 6);
        assert_eq!(r.groups.len(), 4);
        run_aligned_dir_and_length(&views, &mut r);
        assert_eq!(r.groups.len(), 2);
        assert_eq!(r.constraints[d1].group, r.constraints[d2].group);
        assert_eq!(r.constraints[d3].group, r.constraints[d4].group);
        assert_ne!(r.constraints[d1].group, r.constraints[d3].group);
        for m in [d1, d2, d3, d4] {
            assert_eq!(r.constraints[m].footprint[0], DIR_AND_LENGTH_FOOTPRINT);
        }
        // Their ends are not straight across in x or y, so the other step leaves them.
        let mut r2 = DimensionRecipe::new(RecipeSettings::default());
        aligned(&views, &mut r2, 0, 1);
        aligned(&views, &mut r2, 5, 4);
        run_aligned_end_points_in_line(&views, &mut r2);
        assert_eq!(r2.groups.len(), 2);
    }

    #[test]
    fn sides_of_a_parallelogram_shifted_along_x_join_their_groups() {
        let views = outline([(0.0, 0.0), (2.0, 3.0), (6.0, 3.0), (4.0, 0.0)]);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let a = aligned(&views, &mut r, 0, 1);
        let b = aligned(&views, &mut r, 5, 4);
        run_aligned_dir_and_length(&views, &mut r);
        assert_eq!(r.groups.len(), 2);
        run_aligned_end_points_in_line(&views, &mut r);
        assert_eq!(r.groups.len(), 1);
        assert_eq!(r.constraints[a].footprint[0], END_POINTS_IN_LINE_FOOTPRINT);
        assert_eq!(r.constraints[b].footprint[0], END_POINTS_IN_LINE_FOOTPRINT);
    }
}

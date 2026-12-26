//! The three-edges step: where three or more straight edges meet at a corner and more of
//! them run one way than the other, dimensions along that way from the corner rank lower.

use crate::ade::{CurveShape, PointRole};
use crate::ade_chamfer::edge_direction;
use crate::ade_constraint::{ConstraintKind, DimensionRecipe, dimension_point_of};
use crate::ade_engine::EngineViewData;

/// The step's footprint bit.
pub const THREE_EDGES_FOOTPRINT: u64 = 0x4_0000_0000;

/// The priority the step takes off by default.
pub const THREE_EDGES_PRIORITY: i64 = 40;

const VECTOR_TOLERANCE: f64 = 1e-10;

type V3 = [f64; 3];

fn length(a: V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn is_parallel(a: V3, b: V3) -> bool {
    let (la, lb) = (length(a), length(b));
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
    length(c) <= VECTOR_TOLERANCE
}

fn is_equal(a: V3, b: V3) -> bool {
    length([a[0] - b[0], a[1] - b[1], a[2] - b[2]]) <= VECTOR_TOLERANCE
}

const X: V3 = [1.0, 0.0, 0.0];
const Y: V3 = [0.0, 1.0, 0.0];

/// The corners of a view where three or more straight edges meet and more of them run along
/// one axis than the other, each with that axis. A dimension point that is the centre of a
/// curve is never one.
fn corners(view: &EngineViewData) -> Vec<(usize, V3)> {
    let mut out = Vec::new();
    for (d, dp) in view.dims.iter().enumerate() {
        if dp
            .points
            .iter()
            .any(|&p| view.view.points[p].role == PointRole::Center)
        {
            continue;
        }
        let edges: Vec<usize> = dp
            .points
            .iter()
            .map(|&p| view.view.points[p].curve)
            .collect();
        if edges.len() < 3 {
            continue;
        }
        let (mut along_x, mut along_y) = (0, 0);
        for &c in &edges {
            if !matches!(view.view.curves[c].shape, CurveShape::Line { .. }) {
                continue;
            }
            let dir = edge_direction(view, c);
            if is_parallel(dir, X) {
                along_x += 1;
            } else if is_parallel(dir, Y) {
                along_y += 1;
            }
        }
        if along_x != along_y && along_x + along_y >= 3 {
            out.push((d, if along_y < along_x { X } else { Y }));
        }
    }
    out
}

/// Run the step with the priority to take off.
pub fn run_three_edges(views: &[EngineViewData], recipe: &mut DimensionRecipe, by: i64) {
    for (v, view) in views.iter().enumerate() {
        let found = corners(view);
        let axis_at =
            |d: Option<usize>| d.and_then(|d| found.iter().find(|(c, _)| *c == d).map(|(_, a)| *a));
        for g in 0..recipe.groups.len() {
            for i in 0..recipe.groups[g].members.len() {
                let m = recipe.groups[g].members[i];
                let ConstraintKind::Linear(l) = &recipe.constraints[m].kind else {
                    continue;
                };
                let at = |p: crate::ade_constraint::PointRef| {
                    if p.view == v {
                        dimension_point_of(views, p)
                    } else {
                        None
                    }
                };
                let start = axis_at(at(l.start));
                let end = axis_at(at(l.end));
                let Some(axis) = end.or(start) else {
                    continue;
                };
                if is_equal(l.direction(views), axis) {
                    recipe.constraints[m].decrease_priority(by);
                    recipe.constraints[m].set_footprint(&[THREE_EDGES_FOOTPRINT, 0, 0, 0]);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, PointRef, RecipeSettings,
    };
    use crate::ade_modifiers::tests::lines_view;

    #[test]
    fn a_corner_of_three_edges_lowers_dimensions_along_its_main_way() {
        // Two edges along x and one along y meet at the origin.
        let views = vec![lines_view(&[
            ((0.0, 0.0), (5.0, 0.0), [0.0; 3], [5.0, 0.0, 0.0]),
            ((-5.0, 0.0), (0.0, 0.0), [-5.0, 0.0, 0.0], [0.0; 3]),
            ((0.0, 0.0), (0.0, 5.0), [0.0; 3], [0.0, 5.0, 0.0]),
        ])];
        assert_eq!(corners(&views[0]).len(), 1);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        // Along x from the corner (point 0) to (5, 0) (point 1).
        let along = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: 0 },
            end: PointRef { view: 0, point: 1 },
            direction: LinearDirection::X,
        }));
        r.add_dimension(&views, along, None).unwrap();
        // Along y from the corner to (0, 5) (point 5).
        let across = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: 0 },
            end: PointRef { view: 0, point: 5 },
            direction: LinearDirection::Y,
        }));
        r.add_dimension(&views, across, None).unwrap();
        let before = [r.constraints[0].priority, r.constraints[1].priority];
        run_three_edges(&views, &mut r, THREE_EDGES_PRIORITY);
        assert_eq!(r.constraints[0].priority, before[0] - THREE_EDGES_PRIORITY);
        assert_eq!(r.constraints[0].footprint[0], THREE_EDGES_FOOTPRINT);
        assert_eq!(r.constraints[1].priority, before[1]);
    }
}

//! The dimension engine's modifiers: the steps that run after every generator of a recipe,
//! reranking, moving between zones or merging the dimensions proposed.

use cw_math::{Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_aligned::ALIGNED_FOOTPRINT;
use crate::ade_angular::ANGULAR_FOOTPRINT;
use crate::ade_chamfer::CHAMFER_FOOTPRINT;
use crate::ade_circular::CIRCULAR_FOOTPRINT;
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, ZONE_LOCKED, ZONE_RED, ZONE_YELLOW, dimension_point_of,
};
use crate::ade_engine::EngineViewData;
use crate::ade_hole_note::HOLE_NOTE_FOOTPRINT;
use crate::ade_interloop::INTER_LOOP_FOOTPRINT;
use crate::ade_linear::{
    EDGE_FOOTPRINT, HORIZONTAL_BASELINE, HORIZONTAL_CHAIN, TANGENCY_HORIZONTAL, VERTICAL_BASELINE,
    VERTICAL_CHAIN,
};
use crate::ade_linear::{curve_end_point, dimension_point_edges, tangency_point};
use crate::ade_ordinate::{ORDINATE_FOOTPRINT, SYMMETRIC_ORDINATE_FOOTPRINT};
use crate::ade_overall::OVERALL_FOOTPRINT;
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
    for view in 0..views.len() {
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
                let curve = &views[view].view.curves[c.curve];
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
}

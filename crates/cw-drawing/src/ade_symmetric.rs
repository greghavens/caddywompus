//! The symmetric-dimensions step: across each symmetric loop, a full-width dimension
//! between each pair of mirrored coordinates.

use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{AxisAlignedHelper, sort_dimension_points};

/// The symmetric step's footprint bit.
pub const SYMMETRIC_FOOTPRINT: u64 = 0x8_0000;

/// The symmetric step's default priority.
pub const SYMMETRIC_PRIORITY: i64 = 100;

/// How the symmetric step dimensions a symmetric loop.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SymmetricStrategy {
    /// Between mirrored coordinates, outermost pair first.
    #[default]
    EndToEnd,
    /// From the end to the centre line.
    EndToCenter,
    /// From the centre line to the end.
    CenterToEnd,
    /// From the centre line to the end, with a symmetry constraint.
    CenterToEndWithSymmetryConstraint,
}

/// The symmetric step's settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SymmetricSettings {
    /// Whether the step runs.
    pub enabled: bool,
    /// The priority its dimensions get.
    pub priority: i64,
    /// The strategy.
    pub strategy: SymmetricStrategy,
}

impl Default for SymmetricSettings {
    fn default() -> SymmetricSettings {
        SymmetricSettings {
            enabled: true,
            priority: SYMMETRIC_PRIORITY,
            strategy: SymmetricStrategy::EndToEnd,
        }
    }
}

/// End to end across one loop along `axis` (0 for dimensions along x): the loop's
/// coordinates paired first with last, second with second to last, and so on; the middle
/// coordinate of an odd count is left out.
pub(crate) fn end_to_end(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    points: &[usize],
    axis: usize,
    footprint: u64,
    priority: i64,
) {
    let nodes = sort_dimension_points(&views[view], axis, points);
    if nodes.len() < 2 {
        return;
    }
    let helper = AxisAlignedHelper::new(views, view, axis, [footprint, 0, 0, 0], priority);
    for i in 0..nodes.len() / 2 {
        let front = &nodes[i].1;
        let back = &nodes[nodes.len() - 1 - i].1;
        if !front.is_empty() && !back.is_empty() {
            helper.create_and_add(views, recipe, front, back);
        }
        if recipe.is_limit_reached() {
            break;
        }
    }
}

/// Run the symmetric step on every view until the recipe is full. For the first loop of
/// each group of same loops: when it is symmetric about a horizontal axis, vertical
/// dimensions; when about a vertical axis, horizontal ones.
pub fn run_symmetric_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    settings: SymmetricSettings,
) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let Some(loops) = &views[v].loops else {
            continue;
        };
        if loops.loops.is_empty() {
            continue;
        }
        for group in &loops.same_loops {
            let Some(&first) = group.first() else {
                continue;
            };
            let Some(lp) = loops.loops.get(first) else {
                continue;
            };
            let symmetry = loops.symmetry.get(first).copied().unwrap_or(0);
            for (bit, axis) in [(1u8, 1usize), (2, 0)] {
                if symmetry & bit == 0 {
                    continue;
                }
                if settings.strategy == SymmetricStrategy::EndToEnd {
                    end_to_end(
                        views,
                        recipe,
                        v,
                        &lp.points,
                        axis,
                        SYMMETRIC_FOOTPRINT,
                        settings.priority,
                    );
                }
            }
        }
    }
}

/// The symmetric-with-baseline step's footprint bit.
pub const SYMMETRIC_BASELINE_FOOTPRINT: u64 = 0x1_0000_0000;

/// The symmetric-with-baseline step's default priority.
pub const SYMMETRIC_BASELINE_PRIORITY: i64 = 100;

/// Run the symmetric-with-baseline step on every view until the recipe is full. On a view
/// whose every loop has its symmetry known, for the first loop of each group of same
/// loops: across a symmetric direction the loop is dimensioned end to end; along a
/// direction it is not symmetric in, the whole view gets a baseline from the datum (at
/// priority 100, marked as both this step and the axis's baseline step).
pub fn run_symmetric_with_baseline_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    priority: i64,
) {
    use crate::ade_linear::{AxisStep, generate_view_dimensions};
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let point = recipe
            .fixed_point(v)
            .map(|d| views[v].dims[d].position)
            .unwrap_or([0.0; 3]);
        let Some(loops) = &views[v].loops else {
            continue;
        };
        if loops.loops.is_empty()
            || loops.symmetry.is_empty()
            || loops.loops.len() != loops.symmetry.len()
        {
            continue;
        }
        for group in &loops.same_loops {
            let Some(&first) = group.first() else {
                continue;
            };
            let Some(lp) = loops.loops.get(first) else {
                continue;
            };
            for (bit, horizontal, baseline_bit) in [(1u8, false, 0x10u64), (2, true, 0x4)] {
                if loops.symmetry[first] & bit == 0 {
                    let step = AxisStep {
                        horizontal,
                        chain: false,
                        footprint: SYMMETRIC_BASELINE_FOOTPRINT | baseline_bit,
                        tangency: false,
                        fixed_point: true,
                    };
                    generate_view_dimensions(views, recipe, v, step, point, 100);
                } else {
                    end_to_end(
                        views,
                        recipe,
                        v,
                        &lp.points,
                        usize::from(!horizontal),
                        SYMMETRIC_BASELINE_FOOTPRINT,
                        priority,
                    );
                }
            }
        }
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

    fn block_front_engine() -> DimensionEngine {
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
    fn a_symmetric_block_gets_its_full_width_and_height() {
        let e = block_front_engine();
        assert_eq!(e.views[0].loops.as_ref().unwrap().symmetry[0], 3);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_symmetric_step(&e.views, &mut r, SymmetricSettings::default());
        let got: Vec<(bool, f64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [SYMMETRIC_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, SYMMETRIC_PRIORITY);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (
                    matches!(l.direction, LinearDirection::X),
                    l.measuring_distance(&e.views),
                )
            })
            .collect();
        assert_eq!(got, vec![(false, 60.0), (true, 100.0)]);
    }

    #[test]
    fn symmetric_with_baseline_dimensions_a_doubly_symmetric_block_end_to_end() {
        let e = block_front_engine();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_symmetric_with_baseline_step(&e.views, &mut r, 7);
        let got: Vec<(bool, f64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [SYMMETRIC_BASELINE_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, 7);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (
                    matches!(l.direction, LinearDirection::X),
                    l.measuring_distance(&e.views),
                )
            })
            .collect();
        assert_eq!(got, vec![(false, 60.0), (true, 100.0)]);
    }

    #[test]
    fn symmetric_with_baseline_falls_back_to_a_baseline_where_a_loop_is_not_symmetric() {
        let mut e = block_front_engine();
        e.views[0].loops.as_mut().unwrap().symmetry[0] = 1;
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_symmetric_with_baseline_step(&e.views, &mut r, 7);
        let footprints: Vec<(u64, i64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                (c.footprint[0], c.priority)
            })
            .collect();
        assert!(footprints.contains(&(SYMMETRIC_BASELINE_FOOTPRINT, 7)));
        assert!(footprints.contains(&(SYMMETRIC_BASELINE_FOOTPRINT | 0x4, 100)));
        assert!(!footprints.iter().any(|f| f.0 & 0x10 != 0));
    }
}

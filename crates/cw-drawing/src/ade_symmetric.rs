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
fn end_to_end(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    points: &[usize],
    axis: usize,
    priority: i64,
) {
    let nodes = sort_dimension_points(&views[view], axis, points);
    if nodes.len() < 2 {
        return;
    }
    let helper =
        AxisAlignedHelper::new(views, view, axis, [SYMMETRIC_FOOTPRINT, 0, 0, 0], priority);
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
                    end_to_end(views, recipe, v, &lp.points, axis, settings.priority);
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

    #[test]
    fn a_symmetric_block_gets_its_full_width_and_height() {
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
}

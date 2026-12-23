//! The overall step: on each view, one dimension along x and one along y from the lowest
//! coordinate to the highest.

use crate::ade_constraint::{DimensionRecipe, view_extents};
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{AxisAlignedHelper, sort_dimension_points};

/// The overall step's footprint bit.
pub const OVERALL_FOOTPRINT: u64 = 0x10_0000;

/// The overall step's settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverallSettings {
    /// Whether the step runs.
    pub enabled: bool,
    /// The priority its dimensions get.
    pub priority: i64,
    /// The priority a dimension spanning the whole view gets when the recipe asks for it.
    pub extent_priority: i64,
    /// How near the view's box the ends must be to span it.
    pub tolerance: f64,
}

impl Default for OverallSettings {
    fn default() -> OverallSettings {
        OverallSettings {
            enabled: true,
            priority: 4000,
            extent_priority: 1,
            tolerance: 1e-6,
        }
    }
}

/// The overall dimension of one view along `axis` (0 for x).
fn overall_along(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    axis: usize,
    settings: &OverallSettings,
) {
    let all: Vec<usize> = (0..views[view].dims.len()).collect();
    let nodes = sort_dimension_points(&views[view], axis, &all);
    if nodes.len() < 2 {
        return;
    }
    let mut helper = AxisAlignedHelper::new(
        views,
        view,
        axis,
        [OVERALL_FOOTPRINT, 0, 0, 0],
        settings.priority,
    );
    let (first, last) = (&nodes[0], &nodes[nodes.len() - 1]);
    if recipe.settings.overall_extent_priority {
        let (lo, hi) = view_extents(views, view);
        if (lo[axis] - first.0).abs() <= settings.tolerance
            && (hi[axis] - last.0).abs() <= settings.tolerance
        {
            helper.priority = settings.extent_priority;
        }
    }
    if !first.1.is_empty() && !last.1.is_empty() {
        helper.create_and_add(views, recipe, &first.1, &last.1);
    }
}

/// Run the overall step on every view that has dimension points: along x, then along y.
pub fn run_overall_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    settings: OverallSettings,
) {
    for v in 0..views.len() {
        if views[v].dims.is_empty() {
            continue;
        }
        overall_along(views, recipe, v, 0, &settings);
        overall_along(views, recipe, v, 1, &settings);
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

    fn run(extent: bool) -> Vec<(f64, i64, usize)> {
        let e = boss_front_engine();
        let mut r = DimensionRecipe::new(RecipeSettings {
            overall_extent_priority: extent,
            ..RecipeSettings::default()
        });
        run_overall_step(&e.views, &mut r, OverallSettings::default());
        r.groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [OVERALL_FOOTPRINT, 0, 0, 0]);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (l.measuring_distance(&e.views), c.priority, g.members.len())
            })
            .collect()
    }

    #[test]
    fn each_view_gets_its_overall_width_and_height() {
        assert_eq!(run(false), vec![(100.0, 4000, 2), (60.0, 4000, 2)]);
    }

    #[test]
    fn a_dimension_spanning_the_view_takes_the_extent_priority_when_asked() {
        assert_eq!(run(true), vec![(100.0, 1, 2), (60.0, 1, 2)]);
    }
}

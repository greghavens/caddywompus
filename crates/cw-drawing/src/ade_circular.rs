//! The engine's circular step: a radius or diameter dimension on every circle and arc.

use crate::ade::{CurveShape, GeometryType};
use crate::ade_constraint::{
    CircularDimension, ConstraintKind, DimensionRecipe, FungibleConstraint,
};
use crate::ade_engine::EngineViewData;

/// The circular step's footprint bit.
pub const CIRCULAR_FOOTPRINT: u64 = 0x20;

/// What the circular step is set to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CircularSettings {
    /// The priority of a dimension on an open arc.
    pub arc_priority: i64,
    /// The priority of a dimension on a full circle.
    pub circle_priority: i64,
}

impl Default for CircularSettings {
    fn default() -> CircularSettings {
        CircularSettings {
            arc_priority: 2000,
            circle_priority: 3000,
        }
    }
}

/// Run the circular step over every view until the recipe is full. With hole notes on, a
/// curve of a hole or thread gets no dimension here.
pub fn run_circular_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    settings: CircularSettings,
) {
    let hole_notes = recipe.settings.hole_notes;
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            return;
        }
        for (i, c) in views[v].view.curves.iter().enumerate() {
            if !matches!(c.shape, CurveShape::CircArc { .. })
                || c.geometry_type() != GeometryType::CircArc
            {
                continue;
            }
            if hole_notes && c.feature.is_some() {
                continue;
            }
            let priority = if c.is_closed() {
                settings.circle_priority
            } else {
                settings.arc_priority
            };
            let mut fc = FungibleConstraint::new(ConstraintKind::Circular(CircularDimension::new(
                views, v, i,
            )));
            fc.priority = priority;
            fc.set_footprint(&[CIRCULAR_FOOTPRINT, 0, 0, 0]);
            recipe.add_dimension(views, fc, None);
            if recipe.is_limit_reached() {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_constraint::RecipeSettings;
    use crate::ade_engine::DimensionEngine;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    #[test]
    fn every_circle_gets_a_diameter_at_the_circle_priority() {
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
        let circles = e.views[0]
            .view
            .curves
            .iter()
            .filter(|c| matches!(c.shape, CurveShape::CircArc { .. }))
            .count();
        assert!(circles > 0);
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_circular_step(&e.views, &mut r, CircularSettings::default());
        assert_eq!(r.groups.len(), circles);
        for c in &r.constraints {
            let ConstraintKind::Circular(cd) = &c.kind else {
                panic!("not circular");
            };
            let closed = e.views[0].view.curves[cd.curve].is_closed();
            assert_eq!(cd.radial, !closed);
            assert_eq!(c.priority, if closed { 3000 } else { 2000 });
            assert_eq!(c.footprint, [CIRCULAR_FOOTPRINT, 0, 0, 0]);
        }
        let mut again = r.clone();
        run_circular_step(&e.views, &mut again, CircularSettings::default());
        assert_eq!(again.groups.len(), circles, "the same curve merges");
    }
}

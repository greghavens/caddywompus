//! The dimension engine: the views it works on, the data each step leaves on them, and the
//! steps run before any recipe.

use crate::ade::{DimensionPoint, EngineView, dimension_points};
use crate::ade_loops::{LOOP_MASK, LoopData, generate_loops, masked_view_cellmap, view_resolution};
use crate::ade_sections::{SectionDirection, UniqueSection, generate_unique_sections};
use crate::cellmap::{Cell, CellSize, MapStrategy, Resolution};
use crate::cellmap_utils::is_symmetric;

/// The recipes the drawing command sets up, in the order it creates them (their ids).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdeRecipe {
    /// Ordinate dimensions.
    Ordinate = 0,
    /// Symmetric dimensions with ordinate dimensions.
    SymmetricWithOrdinate = 1,
    /// Baseline dimensions.
    Baseline = 2,
    /// Chain dimensions.
    Chain = 3,
    /// Symmetric dimensions.
    Symmetric = 4,
    /// Symmetric dimensions with baseline dimensions.
    SymmetricWithBaseline = 5,
    /// Overall dimensions only.
    Overall = 6,
    /// Baseline dimensions from centre marks.
    CentermarkBaseline = 7,
    /// Chain dimensions from centre marks.
    CentermarkChain = 8,
}

/// What the engine keeps for one view.
#[derive(Clone, Debug)]
pub struct EngineViewData {
    /// The view (its child views are separate entries).
    pub view: EngineView,
    /// The entry of the view it was projected from.
    pub parent: Option<usize>,
    /// The dimension points.
    pub dims: Vec<DimensionPoint>,
    /// The loops, once found.
    pub loops: Option<LoopData>,
    /// The repeating sections of each loop, once found.
    pub sections: Vec<Vec<(SectionDirection, UniqueSection)>>,
}

/// The engine for one base view and the views projected from it.
#[derive(Clone, Debug)]
pub struct DimensionEngine {
    /// The views, the base view first and then breadth first.
    pub views: Vec<EngineViewData>,
    /// The recipe whose result is offered first.
    pub default_recipe: AdeRecipe,
}

/// The views of a chain, breadth first from the base view, each with its parent's entry.
#[must_use]
pub fn view_chain(base: &EngineView) -> Vec<(EngineView, Option<usize>)> {
    let mut out: Vec<(EngineView, Option<usize>)> = Vec::new();
    let mut queue: std::collections::VecDeque<(&EngineView, Option<usize>)> =
        std::collections::VecDeque::from([(base, None)]);
    while let Some((v, parent)) = queue.pop_front() {
        let mut flat = v.clone();
        flat.children.clear();
        out.push((flat, parent));
        let me = out.len() - 1;
        for c in &v.children {
            queue.push_back((c, Some(me)));
        }
    }
    out
}

impl DimensionEngine {
    /// An engine for a base view's chain, with the default recipe the command starts from.
    #[must_use]
    pub fn new(base: &EngineView) -> DimensionEngine {
        let views = view_chain(base)
            .into_iter()
            .map(|(view, parent)| EngineViewData {
                view,
                parent,
                dims: Vec::new(),
                loops: None,
                sections: Vec::new(),
            })
            .collect();
        DimensionEngine {
            views,
            default_recipe: AdeRecipe::Ordinate,
        }
    }

    /// The steps run before any recipe: dimension points, loops, unique sections and the
    /// symmetric recipe choice.
    pub fn initialize(&mut self) {
        for vd in &mut self.views {
            vd.dims = dimension_points(&vd.view);
        }
        for vd in &mut self.views {
            vd.loops = Some(generate_loops(&vd.view, &vd.dims));
        }
        for vd in &mut self.views {
            if let Some(loops) = &vd.loops {
                vd.sections = generate_unique_sections(&vd.view, &vd.dims, loops);
            }
        }
        self.set_symmetric_recipe();
    }

    /// The base view's outline is symmetric about either axis: the chain recipe becomes the
    /// default.
    fn set_symmetric_recipe(&mut self) {
        let Some(vd) = self.views.iter().find(|v| v.parent.is_none()) else {
            return;
        };
        let res = Resolution::new(
            view_resolution(&vd.view, CellSize::Optimal),
            MapStrategy::Round,
            0,
        );
        let Some(map) = masked_view_cellmap(res, &vd.view, Cell(LOOP_MASK)) else {
            return;
        };
        if let Ok((s, _)) = is_symmetric(&map, false)
            && (1..=3).contains(&s)
        {
            self.default_recipe = AdeRecipe::Chain;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    #[test]
    fn a_symmetric_block_makes_chain_the_default_recipe() {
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
        let ev = engine_view(&d, v).unwrap().unwrap();
        let mut engine = DimensionEngine::new(&ev);
        assert_eq!(engine.views.len(), 1);
        assert_eq!(engine.default_recipe, AdeRecipe::Ordinate);
        engine.initialize();
        assert_eq!(engine.views[0].dims.len(), 4);
        assert_eq!(engine.default_recipe, AdeRecipe::Chain);
    }
}

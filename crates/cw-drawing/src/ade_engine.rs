//! The dimension engine: the views it works on, the data each step leaves on them, and the
//! steps run before any recipe.

use crate::ade::{DimensionPoint, EngineView, dimension_points};
use crate::ade_algos::{Algo, AlgoOverrides, run_recipe_step, settings_for};
use crate::ade_constraint::{DimensionRecipe, RecipeSettings};
use crate::ade_loops::{LOOP_MASK, LoopData, generate_loops, masked_view_cellmap, view_resolution};
use crate::ade_sections::{SectionDirection, UniqueSection, generate_unique_sections};
use crate::cellmap::{Cell, CellSize, MapStrategy, Resolution};
use crate::cellmap_utils::is_symmetric;

/// A dimensioning strategy: what each recipe the drawing command sets up stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Strategy {
    /// Baseline dimensions.
    Baseline = 0,
    /// Chain dimensions.
    Chain = 1,
    /// Symmetric dimensions.
    Symmetric = 2,
    /// Symmetric dimensions with baseline dimensions.
    SymmetricWithBaseline = 3,
    /// Overall dimensions only.
    Overall = 4,
    /// Baseline dimensions from centre marks.
    CentermarkBaseline = 5,
    /// Chain dimensions from centre marks.
    CentermarkChain = 6,
    /// Ordinate dimensions.
    Ordinate = 7,
    /// Symmetric dimensions with ordinate dimensions.
    SymmetricWithOrdinate = 8,
}

impl Strategy {
    /// The strategies in the order the drawing command creates their recipes.
    pub const CREATION_ORDER: [Strategy; 9] = [
        Strategy::Ordinate,
        Strategy::SymmetricWithOrdinate,
        Strategy::Baseline,
        Strategy::Chain,
        Strategy::Symmetric,
        Strategy::SymmetricWithBaseline,
        Strategy::Overall,
        Strategy::CentermarkBaseline,
        Strategy::CentermarkChain,
    ];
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

/// The automation settings a dimensioning run reads (the drawing's dimension preferences and
/// those of the kind of design being dimensioned).
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionRunSettings {
    /// The most dimensions a recipe offers.
    pub max_dimensions: u64,
    /// How many dimensions the slider offers.
    pub slider: u64,
    /// The datum corner: bottom left 0, bottom right 1, top left 2, top right 3.
    pub datum: i32,
    /// Millimetres per drawing unit: the engine works in paper millimetres, the length
    /// thresholds below are in drawing units (inches when the measurement is English).
    pub unit_mm: f64,
    /// The small-dimension threshold (paper units of the drawing).
    pub small_threshold: f64,
    /// The edge length below which slanted edges get no angle (paper units).
    pub angular_edge_threshold: f64,
    /// The arc length below which arcs leave the green zone (paper units).
    pub radial_arc_length_threshold: f64,
    /// The arc sweep below which arcs leave the green zone (degrees).
    pub radial_arc_angle_threshold: f64,
    /// Whether holes and threads get notes rather than dimensions.
    pub prefer_hole_notes: bool,
    /// Whether dimensions that lost their geometry are removed.
    pub remove_disassociated: bool,
    /// Whether circular patterns of centre marks are dimensioned.
    pub circular_pattern_dimensions: bool,
    /// The names of the steps the user turned off.
    pub disabled_algorithms: Vec<String>,
}

impl DimensionRunSettings {
    /// The defaults of a drawing in millimetres (`metric`) or inches.
    #[must_use]
    pub fn defaults(metric: bool) -> DimensionRunSettings {
        let small = if metric { 1.0 } else { 1.0 / 25.4 };
        DimensionRunSettings {
            max_dimensions: 35,
            slider: 10,
            datum: 0,
            unit_mm: if metric { 1.0 } else { 25.4 },
            small_threshold: small,
            angular_edge_threshold: small,
            radial_arc_length_threshold: small,
            radial_arc_angle_threshold: 45.0,
            prefer_hole_notes: true,
            remove_disassociated: true,
            circular_pattern_dimensions: true,
            disabled_algorithms: vec![
                Algo::UniqueSectionGenerator.name().to_owned(),
                Algo::UniqueSectionPriorityReducing.name().to_owned(),
            ],
        }
    }

    /// The steps the user turned off, turned off.
    fn disabled_overrides(&self) -> AlgoOverrides {
        self.disabled_algorithms
            .iter()
            .filter_map(|n| Algo::from_name(n))
            .map(|a| (a, a.turn_off()))
            .collect()
    }

    /// The circular-pattern steps turned off when circular patterns are not dimensioned.
    fn circular_pattern_overrides(&self, out: &mut AlgoOverrides) {
        if !self.circular_pattern_dimensions {
            for a in [
                Algo::CircularCenterMarkPatternDimGen,
                Algo::CircularCenterMarkPatternPriorityModifier,
                Algo::DimPointModifier,
            ] {
                out.insert(a, a.turn_off());
            }
        }
    }
}

/// A recipe the engine runs: the dimensions it proposes and the steps it overrides.
#[derive(Clone, Debug)]
pub struct EngineRecipe {
    /// The strategy the recipe stands for.
    pub strategy: Strategy,
    /// The recipe.
    pub recipe: DimensionRecipe,
    /// The settings of steps that differ from the engine's.
    pub overrides: AlgoOverrides,
}

/// The settings a recipe starts from: the engine's defaults with the run's values.
fn recipe_settings(run: &DimensionRunSettings, flags: u32) -> RecipeSettings {
    RecipeSettings {
        maximum: run.max_dimensions,
        slider: run.slider,
        datum: run.datum,
        flags,
        small_threshold: run.small_threshold * run.unit_mm,
        slant_threshold: run.angular_edge_threshold * run.unit_mm,
        long_threshold: run.radial_arc_length_threshold * run.unit_mm,
        sweep_threshold: run.radial_arc_angle_threshold,
        hole_notes: run.prefer_hole_notes,
        remove_disassociated: run.remove_disassociated,
        ..RecipeSettings::default()
    }
}

/// Turn on the listed generators and turn off every other one.
fn only_generators(out: &mut AlgoOverrides, on: &[Algo]) {
    for a in Algo::ALL {
        if a.is_generator() {
            let s = if on.contains(&a) {
                a.turn_on()
            } else {
                a.turn_off()
            };
            out.insert(a, s);
        }
    }
}

/// The recipe of a strategy, as the drawing command sets it up.
#[must_use]
pub fn create_recipe(strategy: Strategy, run: &DimensionRunSettings) -> EngineRecipe {
    let (baseline, ordinate, flags) = match strategy {
        Strategy::Ordinate | Strategy::SymmetricWithOrdinate => (true, true, 0x2_0002),
        Strategy::Baseline | Strategy::SymmetricWithBaseline | Strategy::CentermarkBaseline => {
            (true, false, 0x2_0002)
        }
        Strategy::Chain | Strategy::CentermarkChain => (false, false, 0x1_0001),
        Strategy::Symmetric => (false, false, 0x2_0001),
        Strategy::Overall => (false, false, 0x2_0002),
    };
    let mut recipe = DimensionRecipe::new(recipe_settings(run, flags));
    recipe.is_baseline = baseline;
    recipe.is_ordinate = ordinate;
    let mut o = run.disabled_overrides();
    let off = |o: &mut AlgoOverrides, list: &[Algo]| {
        for a in list {
            o.insert(*a, a.turn_off());
        }
    };
    let mut circular_patterns = true;
    match strategy {
        Strategy::Ordinate => {
            only_generators(
                &mut o,
                &[
                    Algo::OrdinateDimGen,
                    Algo::CircularDimGen,
                    Algo::AngularDimGen,
                    Algo::HoleAndThreadNoteGenerator,
                ],
            );
            off(&mut o, &[Algo::SymmetryDimFungibility]);
        }
        Strategy::SymmetricWithOrdinate => {
            only_generators(
                &mut o,
                &[
                    Algo::SymmetricWithOrdinateDimGen,
                    Algo::CircularDimGen,
                    Algo::AngularDimGen,
                    Algo::HoleAndThreadNoteGenerator,
                ],
            );
            off(&mut o, &[Algo::SymmetryDimFungibility]);
        }
        Strategy::Baseline => off(
            &mut o,
            &[
                Algo::EdgeDimGen,
                Algo::SymmetryDimFungibility,
                Algo::CenterMarkDimGen,
                Algo::SymmetricDimsGenerator,
                Algo::SymmetricWithBaselineDimsGenerator,
                Algo::OrdinateDimGen,
                Algo::SymmetricWithOrdinateDimGen,
            ],
        ),
        Strategy::Chain => off(
            &mut o,
            &[
                Algo::SymmetryDimFungibility,
                Algo::CenterMarkDimGen,
                Algo::SymmetricWithBaselineDimsGenerator,
                Algo::OrdinateDimGen,
                Algo::SymmetricWithOrdinateDimGen,
            ],
        ),
        Strategy::Symmetric => off(
            &mut o,
            &[
                Algo::EdgeDimGen,
                Algo::VerticalChainDimGen,
                Algo::VerticalBaseLineDimGen,
                Algo::HorizontalChainDimGen,
                Algo::HorizontalBaseLineDimGen,
                Algo::CenterMarkDimGen,
                Algo::ChamferDimGen,
                Algo::SymmetricWithBaselineDimsGenerator,
                Algo::OrdinateDimGen,
                Algo::SymmetricWithOrdinateDimGen,
            ],
        ),
        Strategy::SymmetricWithBaseline => off(
            &mut o,
            &[
                Algo::EdgeDimGen,
                Algo::VerticalChainDimGen,
                Algo::VerticalBaseLineDimGen,
                Algo::HorizontalChainDimGen,
                Algo::HorizontalBaseLineDimGen,
                Algo::CenterMarkDimGen,
                Algo::ChamferDimGen,
                Algo::SymmetricDimsGenerator,
                Algo::OrdinateDimGen,
                Algo::SymmetricWithOrdinateDimGen,
            ],
        ),
        Strategy::Overall => {
            for a in Algo::ALL {
                if a.is_generator() && a != Algo::OverallDimsGenerator {
                    o.insert(a, a.turn_off());
                }
            }
            recipe.settings.slider = 20;
            off(&mut o, &[Algo::CircularCenterMarkPatternDimGen]);
            circular_patterns = false;
        }
        Strategy::CentermarkBaseline | Strategy::CentermarkChain => {
            only_generators(
                &mut o,
                &[
                    Algo::CenterMarkDimGen,
                    Algo::CircularDimGen,
                    Algo::HoleAndThreadNoteGenerator,
                ],
            );
            if strategy == Strategy::CentermarkBaseline {
                off(&mut o, &[Algo::SymmetryDimFungibility]);
            } else {
                off(&mut o, &[Algo::SymmetricWithOrdinateDimGen]);
            }
            circular_patterns = false;
        }
    }
    if circular_patterns {
        run.circular_pattern_overrides(&mut o);
    }
    EngineRecipe {
        strategy,
        recipe,
        overrides: o,
    }
}

/// The engine for one base view and the views projected from it.
#[derive(Clone, Debug)]
pub struct DimensionEngine {
    /// The views, the base view first and then breadth first.
    pub views: Vec<EngineViewData>,
    /// The strategy whose recipe is offered when the user asks for an automatic choice.
    pub default_strategy: Strategy,
    /// The settings of steps that differ from their defaults for every recipe.
    pub overrides: AlgoOverrides,
    /// The dimensions found on the sheet before the run, as locked groups.
    pub engine_level_recipe: DimensionRecipe,
    /// The recipes, in creation order.
    pub recipes: Vec<EngineRecipe>,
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
    /// An engine for a base view's chain, with the default strategy the command starts from
    /// and the run's engine-wide overrides.
    #[must_use]
    pub fn new(base: &EngineView, run: &DimensionRunSettings) -> DimensionEngine {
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
        let mut overrides = run.disabled_overrides();
        run.circular_pattern_overrides(&mut overrides);
        DimensionEngine {
            views,
            default_strategy: Strategy::Baseline,
            overrides,
            engine_level_recipe: DimensionRecipe::new(RecipeSettings::default()),
            recipes: Vec::new(),
        }
    }

    /// Set up the recipe of every strategy, in the command's order.
    pub fn create_recipes(&mut self, run: &DimensionRunSettings) {
        self.recipes = Strategy::CREATION_ORDER
            .iter()
            .map(|s| create_recipe(*s, run))
            .collect();
    }

    fn enabled(&self, algo: Algo) -> bool {
        settings_for(algo, &AlgoOverrides::new(), &self.overrides).enabled
    }

    /// The steps run before any recipe, in phase order, each when it is on: dimension points,
    /// loops, unique sections and the symmetric strategy choice.
    pub fn initialize(&mut self) {
        self.initialize_on(None);
    }

    /// [`initialize`](Self::initialize) for views on a drawing: the dimensions already on the
    /// views also enter the engine-level recipe, as locked groups.
    pub fn initialize_on(&mut self, drawing: Option<&crate::drawing::Drawing>) {
        if self.enabled(Algo::DimensionPointGenerator) {
            for vd in &mut self.views {
                vd.dims = dimension_points(&vd.view);
            }
        }
        if self.enabled(Algo::CellMapBasedLoopGenerator) {
            for vd in &mut self.views {
                vd.loops = Some(generate_loops(&vd.view, &vd.dims));
            }
        }
        if self.enabled(Algo::UniqueSectionGenerator) {
            for vd in &mut self.views {
                if let Some(loops) = &vd.loops {
                    vd.sections = generate_unique_sections(&vd.view, &vd.dims, loops);
                }
            }
        }
        if let Some(drawing) = drawing
            && self.enabled(Algo::CenterMarkDataPopulator)
        {
            crate::ade_center_mark::run_center_mark_data_step(drawing, &mut self.views);
        }
        if let Some(drawing) = drawing
            && self.enabled(Algo::ExistingDimGenerator)
        {
            crate::ade_existing::run_existing_dimension_step(
                drawing,
                &self.views,
                &mut self.engine_level_recipe,
            );
        }
        if self.enabled(Algo::SymmetricRecipeSetting) {
            self.set_symmetric_recipe();
        }
    }

    /// Run every recipe: the dimensions found before the run first, then each per-recipe
    /// step that is on, in the engine's order; the groups are sorted at the end.
    pub fn execute(&mut self) {
        for i in 0..self.recipes.len() {
            self.execute_one(i);
        }
    }

    /// Run one recipe (entry `i`): the dimensions found before the run, then each per-recipe
    /// step that is on, then the sort.
    pub fn execute_one(&mut self, i: usize) {
        {
            let mut r = std::mem::replace(
                &mut self.recipes[i].recipe,
                DimensionRecipe::new(RecipeSettings::default()),
            );
            r.constraints
                .extend(self.engine_level_recipe.constraints.iter().cloned());
            r.groups
                .extend(self.engine_level_recipe.groups.iter().cloned());
            for algo in Algo::ALL {
                if algo.phase() <= 0xc {
                    continue;
                }
                let s = settings_for(algo, &self.recipes[i].overrides, &self.overrides);
                if s.enabled {
                    run_recipe_step(algo, s, &self.views, &mut r);
                }
            }
            r.sort_dimensions(&self.views);
            self.recipes[i].recipe = r;
        }
    }

    /// The recipe of a strategy.
    #[must_use]
    pub fn recipe(&self, strategy: Strategy) -> Option<&DimensionRecipe> {
        self.recipes
            .iter()
            .find(|r| r.strategy == strategy)
            .map(|r| &r.recipe)
    }

    /// The base view's outline is symmetric about either axis: symmetric dimensions with a
    /// baseline become the default.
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
            self.default_strategy = Strategy::SymmetricWithBaseline;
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
    fn a_symmetric_block_makes_symmetric_with_baseline_the_default() {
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
        let mut engine = DimensionEngine::new(&ev, &DimensionRunSettings::defaults(true));
        assert_eq!(engine.views.len(), 1);
        assert_eq!(engine.default_strategy, Strategy::Baseline);
        engine.initialize();
        assert_eq!(engine.views[0].dims.len(), 4);
        assert_eq!(engine.default_strategy, Strategy::SymmetricWithBaseline);
    }
}

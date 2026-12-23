//! The dimensioning commands on top of the engine: the interactive command the API runs
//! (every recipe set up, one chosen, as many of its dimensions kept as its slider shows) and
//! the quick command automatic drawing creation runs (one recipe per base view, its leading
//! dimensions placed).

use std::collections::BTreeSet;

use crate::ade::engine_view;
use crate::ade_constraint::{DimensionRecipe, ZONE_RED, ZONE_YELLOW};
use crate::ade_engine::{DimensionEngine, DimensionRunSettings, Strategy, create_recipe};
use crate::ade_output::{OutputContext, created_dimension};
use crate::auto_dimension::AutoDimensionModelType;
use crate::dimension::DimensionStyle;
use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{DimensionStrategyTypes, DrawingStandardTypes};
use crate::error::DrawingResult;

/// The recipe a dimensioning strategy stands for; none for the automatic choice.
#[must_use]
pub fn strategy_of(t: DimensionStrategyTypes) -> Option<Strategy> {
    match t {
        DimensionStrategyTypes::Overall => Some(Strategy::Overall),
        DimensionStrategyTypes::Automatic => None,
        DimensionStrategyTypes::Baseline => Some(Strategy::Baseline),
        DimensionStrategyTypes::Chain => Some(Strategy::Chain),
        DimensionStrategyTypes::Ordinate => Some(Strategy::Ordinate),
        DimensionStrategyTypes::Symmetric => Some(Strategy::Symmetric),
        DimensionStrategyTypes::SymmetricWithBaseline => Some(Strategy::SymmetricWithBaseline),
        DimensionStrategyTypes::SymmetricWithOrdinate => Some(Strategy::SymmetricWithOrdinate),
    }
}

/// The number of leading groups whose best dimension lies below `zone`; with `live`, the
/// number of their dimensions that have a drawing dimension instead.
fn count_groups(
    drawing: &Drawing,
    engine: &DimensionEngine,
    recipe: &DimensionRecipe,
    zone: u8,
    live: bool,
) -> u64 {
    let mut n = 0;
    for g in 0..recipe.groups.len() {
        let Some(best) = recipe.best_of(&engine.views, g) else {
            continue;
        };
        if zone <= recipe.constraints[best].zone {
            return n;
        }
        if live {
            n += recipe.groups[g]
                .members
                .iter()
                .filter(|&&m| is_live(drawing, recipe.constraints[m].entity))
                .count() as u64;
        } else {
            n += 1;
        }
    }
    n
}

fn is_live(drawing: &Drawing, id: Option<EntityId>) -> bool {
    id.is_some_and(|id| drawing.dimension(id).is_ok())
}

/// The drawing dimensions of a recipe's dimensions, group by group, and how many of them
/// are second or later ones in their group.
fn live_entities(drawing: &Drawing, recipe: &DimensionRecipe) -> (Vec<EntityId>, u64) {
    let mut out = Vec::new();
    let mut extra = 0;
    for g in &recipe.groups {
        let mut first = true;
        for &m in &g.members {
            let Some(id) = recipe.constraints[m].entity else {
                continue;
            };
            if !is_live(drawing, Some(id)) {
                continue;
            }
            if first {
                first = false;
            } else {
                extra += 1;
            }
            out.push(id);
        }
    }
    (out, extra)
}

impl Drawing {
    /// Whether lengths are metric (ISO) rather than inches (ASME).
    fn metric(&self) -> bool {
        self.standard() == DrawingStandardTypes::Iso
    }

    /// The run settings of a kind of design: the defaults with the kind's switches.
    fn dimension_run_settings(&self, kind: AutoDimensionModelType) -> DimensionRunSettings {
        let mut run = DimensionRunSettings::defaults(self.metric());
        let prefs = self.automation.auto_dimension_preferences_for(kind);
        run.circular_pattern_dimensions = prefs.is_circular_pattern_dimensions_included;
        run
    }

    fn output_context(&self, recipe: &DimensionRecipe) -> OutputContext {
        OutputContext {
            datum: recipe.settings.datum,
            spacing: DimensionStyle::of(self.standard()).spacing(0.0),
            metric: self.metric(),
        }
    }

    /// Give the leading `count` groups of recipe entry `ri` a drawing dimension each, for
    /// the best dimension of a group that has none, then (when the recipe says so) remove
    /// the sheet's dimensions that lost their geometry.
    fn create_group_entities(
        &mut self,
        sheet: SheetId,
        engine: &mut DimensionEngine,
        ri: usize,
        count: u64,
    ) -> DrawingResult<()> {
        let ctx = self.output_context(&engine.recipes[ri].recipe);
        let groups = engine.recipes[ri].recipe.groups.len();
        for g in 0..groups.min(usize::try_from(count).unwrap_or(usize::MAX)) {
            let recipe = &engine.recipes[ri].recipe;
            let Some(best) = recipe.best_of(&engine.views, g) else {
                continue;
            };
            if is_live(self, recipe.constraints[best].entity) {
                continue;
            }
            let Some(made) = created_dimension(self, &engine.views, recipe, best, ctx) else {
                continue;
            };
            let id = self.push_dimension(sheet, made.view, made.kind, made.placement, true)?;
            if let Some(t) = made.text {
                self.dimension_mut(id)?.text_override = Some(t);
            }
            engine.recipes[ri].recipe.constraints[best].entity = Some(id);
        }
        if engine.recipes[ri].recipe.settings.remove_disassociated {
            let gone: Vec<EntityId> = self
                .sheet(sheet)?
                .content
                .dimensions
                .iter()
                .filter(|d| self.measure(d).is_none())
                .map(|d| d.id)
                .collect();
            self.sheet_mut(sheet)?
                .content
                .dimensions
                .retain(|d| !gone.contains(&d.id));
        }
        Ok(())
    }

    /// The engine for a base view's chain with every recipe run, or none when the view
    /// cannot be dimensioned.
    fn dimensioned_engine(
        &self,
        base: ViewId,
        kind: AutoDimensionModelType,
        only: Option<Strategy>,
    ) -> DrawingResult<Option<DimensionEngine>> {
        let Some(view) = engine_view(self, base)? else {
            return Ok(None);
        };
        let run = self.dimension_run_settings(kind);
        let mut e = DimensionEngine::new(&view, &run);
        match only {
            Some(s) => e.recipes = vec![create_recipe(s, &run)],
            None => e.create_recipes(&run),
        }
        e.initialize_on(Some(self));
        e.execute();
        if kind == AutoDimensionModelType::FlatPattern && only.is_none() {
            e.default_strategy = Strategy::Ordinate;
        }
        Ok(Some(e))
    }

    /// The interactive dimensioning command on a base view's chain: every recipe is run,
    /// the kind's strategy (or `change`) is chosen, `datum` (when given) reruns it from that
    /// corner, and of its dimensions those already on the sheet and as many new ones as its
    /// slider shows are kept.
    pub(crate) fn run_auto_dimension_command(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        change: Option<Strategy>,
        datum: Option<i32>,
    ) -> DrawingResult<()> {
        let kind = self.view_model_type(base)?;
        let before: BTreeSet<EntityId> = self
            .sheet(sheet)?
            .content
            .dimensions
            .iter()
            .map(|d| d.id)
            .collect();
        let Some(mut e) = self.dimensioned_engine(base, kind, None)? else {
            return Ok(());
        };
        let preferred = self
            .automation
            .auto_dimension_preferences_for(kind)
            .dimension_strategy_type;
        let chosen = change
            .or_else(|| strategy_of(preferred))
            .unwrap_or(e.default_strategy);
        let Some(ri) = e.recipes.iter().position(|r| r.strategy == chosen) else {
            return Ok(());
        };
        if let Some(d) = datum {
            let r = &mut e.recipes[ri].recipe;
            r.settings.datum = d;
            r.clear_dimensions();
            e.execute_one(ri);
        }
        let recipe = &e.recipes[ri].recipe;
        let n = count_groups(self, &e, recipe, ZONE_RED, false).min(recipe.settings.maximum);
        self.create_group_entities(sheet, &mut e, ri, n)?;
        // What the slider shows: the dimensions that were on the sheet, then new ones in
        // group order while the slider allows.
        let recipe = &e.recipes[ri].recipe;
        let (ids, extra) = live_entities(self, recipe);
        let live = count_groups(self, &e, recipe, ZONE_YELLOW, true);
        let offered = if live <= extra { live } else { live - extra };
        let k = offered.min(recipe.settings.slider) as i64;
        let existing = ids.iter().filter(|id| before.contains(id)).count() as i64;
        let shown = extra as i64 + k - existing;
        let mut new_index = 0i64;
        let mut hidden = Vec::new();
        for id in ids {
            if before.contains(&id) {
                continue;
            }
            if new_index >= shown {
                hidden.push(id);
            }
            new_index += 1;
        }
        self.sheet_mut(sheet)?
            .content
            .dimensions
            .retain(|d| !hidden.contains(&d.id));
        Ok(())
    }

    /// The quick dimensioning command on one base view: one recipe (overall for an
    /// assembly, baseline when the kind's strategy is baseline, chain otherwise), its
    /// leading locked and green groups up to the slider placed.
    pub(crate) fn run_quick_auto_dimension(
        &mut self,
        sheet: SheetId,
        base: ViewId,
    ) -> DrawingResult<()> {
        let kind = self.view_model_type(base)?;
        let strategy = if matches!(
            kind,
            AutoDimensionModelType::MainAssembly | AutoDimensionModelType::SubAssembly
        ) {
            Strategy::Overall
        } else if self
            .automation
            .auto_dimension_preferences_for(kind)
            .dimension_strategy_type
            == DimensionStrategyTypes::Baseline
        {
            Strategy::Baseline
        } else {
            Strategy::Chain
        };
        let Some(mut e) = self.dimensioned_engine(base, kind, Some(strategy))? else {
            return Ok(());
        };
        let recipe = &e.recipes[0].recipe;
        let n1 = count_groups(self, &e, recipe, ZONE_YELLOW, false).min(recipe.settings.slider);
        let n2 = count_groups(self, &e, recipe, ZONE_RED, false).min(recipe.settings.maximum);
        self.create_group_entities(sheet, &mut e, 0, n1.min(n2))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::auto_dimension::AutoDimensionInput;
    use crate::enums::{DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    /// A 10 x 6 x 2 cm block's front view at 1:1, and a second view of it elsewhere when
    /// `second`.
    fn block(second: bool) -> (Drawing, SheetId, ViewId) {
        let model = StaticModel::new("Part").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(10.0, 6.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut v = None;
        for (i, at) in [(150.0, 150.0), (320.0, 150.0)].iter().enumerate() {
            if i == 1 && !second {
                break;
            }
            let mut input = d.create_base_view_input();
            input.placement_point = Some(DrawingPoint::create(Point2::new(at.0, at.1)));
            input
                .view_parameters
                .set_orientation(ViewOrientationTypes::Front)
                .unwrap();
            input.view_parameters.set_scale_value(1.0).unwrap();
            let id = d.add_base_view(s, &input).unwrap();
            v.get_or_insert(id);
        }
        (d, s, v.unwrap())
    }

    fn values(d: &Drawing, s: SheetId) -> Vec<f64> {
        let mut out: Vec<f64> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions
            .iter()
            .map(|x| d.dimension_value(x.id).unwrap())
            .collect();
        out.sort_by(f64::total_cmp);
        out
    }

    fn input(
        d: &Drawing,
        s: SheetId,
        v: Option<ViewId>,
        t: DimensionStrategyTypes,
    ) -> AutoDimensionInput {
        let mut i = d.create_auto_dimension_input(s).unwrap();
        if v.is_some() {
            i.set_view(v).unwrap();
        }
        i.set_dimension_strategy(t);
        i
    }

    #[test]
    fn the_overall_strategy_gives_the_width_and_the_height() {
        let (mut d, s, v) = block(false);
        let i = input(&d, s, Some(v), DimensionStrategyTypes::Overall);
        assert!(d.auto_dimension(s, Some(&i)).unwrap());
        let got = values(&d, s);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(
            (got[0] - 60.0).abs() < 1e-6 && (got[1] - 100.0).abs() < 1e-6,
            "{got:?}"
        );
    }

    #[test]
    fn a_second_run_keeps_the_first_runs_dimensions_and_adds_none() {
        let (mut d, s, v) = block(false);
        let i = input(&d, s, Some(v), DimensionStrategyTypes::Overall);
        d.auto_dimension(s, Some(&i)).unwrap();
        let first: Vec<EntityId> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions
            .iter()
            .map(|x| x.id)
            .collect();
        d.auto_dimension(s, Some(&i)).unwrap();
        let second: Vec<EntityId> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions
            .iter()
            .map(|x| x.id)
            .collect();
        assert_eq!(first, second);
    }

    #[test]
    fn without_a_view_a_sheet_of_two_chains_gets_nothing() {
        let (mut d, s, _) = block(true);
        let i = input(&d, s, None, DimensionStrategyTypes::Overall);
        assert!(d.auto_dimension(s, Some(&i)).unwrap());
        assert!(values(&d, s).is_empty());
        // With one chain the sheet's chain is taken.
        let (mut d, s, _) = block(false);
        let i = input(&d, s, None, DimensionStrategyTypes::Overall);
        d.auto_dimension(s, Some(&i)).unwrap();
        assert_eq!(values(&d, s).len(), 2);
    }

    #[test]
    fn a_chain_run_keeps_no_more_new_dimensions_than_the_slider() {
        let (mut d, s, v) = block(false);
        let i = input(&d, s, Some(v), DimensionStrategyTypes::Chain);
        d.auto_dimension(s, Some(&i)).unwrap();
        let n = values(&d, s).len();
        assert!((2..=10).contains(&n), "{n}");
    }
}

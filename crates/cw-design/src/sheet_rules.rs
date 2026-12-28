//! Document-owned rule definitions. Each read opens a detached kernel collection.
//! Only successful edits reach the journal. Handles use serials so a rename
//! preserves identity and removing a sibling never retargets a handle.
use crate::assets::AssetOp;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::FeatureGeometry;
use crate::journal::{Op, ParamEdit};
use crate::params::ParamOwner;
use crate::sheet_metal::{SheetDefaults, rule_name};
use cw_sheetmetal::rules::RuleBinding;
pub use cw_sheetmetal::{
    error::SheetMetalError,
    rules::{RuleLibraryStore, SheetMetalRule, SheetMetalRuleValue, SheetMetalRules},
};

fn invalid(e: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(e.to_string())
}

/// Point-in-time view of the rules stored in a design.
#[derive(Debug)]
pub struct SheetRuleSet {
    collection: SheetMetalRules,
    serials: Vec<u64>,
    bindings: Vec<RuleBinding>,
}
impl SheetRuleSet {
    /// The collection in creation order.
    pub fn collection(&self) -> &SheetMetalRules {
        &self.collection
    }
    /// Identity of an item by position.
    pub fn serial(&self, index: usize) -> Option<u64> {
        self.serials.get(index).copied()
    }
    /// Find the handle for a stored definition.
    pub fn get(&self, serial: u64) -> Option<SheetMetalRule> {
        self.serials
            .iter()
            .position(|&id| id == serial)
            .and_then(|i| self.collection.item(i))
    }
    /// Find a rule by its displayed name.
    pub fn find(&self, name: &str) -> Option<(u64, SheetMetalRule)> {
        self.serials.iter().enumerate().find_map(|(i, &id)| {
            let rule = self.collection.item(i)?;
            (rule.name() == name).then_some((id, rule))
        })
    }
    fn save(self, renamed: Option<(String, String)>) -> DesignResult<Op> {
        Ok(Op::Asset(AssetOp::SheetRules {
            serials: self.serials,
            record: self.collection.design_record().map_err(invalid)?,
            renamed,
        }))
    }
    fn bind(&mut self, name: &str) {
        if let Some(rule) = self.collection.item_by_name(name) {
            let mut binding = RuleBinding::default();
            binding.set(Some(rule));
            self.bindings.push(binding);
        }
    }
}

impl Design {
    /// Component and folded sheet assignments count as uses, even if the
    /// component has since selected another preset for future flanges.
    ///
    /// # Errors
    /// Damaged rule data in the design history.
    pub fn sheet_rules(&self) -> DesignResult<SheetRuleSet> {
        let assets = &self.state.assets;
        let name = self.component_name(self.root_component_key())?;
        let collection = match &assets.sheet_rules {
            Some(record) => SheetMetalRules::restore_design(&name, record).map_err(invalid)?,
            None => SheetMetalRules::design(&name),
        };
        let mut set = SheetRuleSet {
            collection,
            serials: assets.rule_ids.clone(),
            bindings: Vec::new(),
        };
        if set.collection.count() != set.serials.len() {
            return Err(invalid("invalid sheet rule index"));
        }
        for rule in assets.sheet_metal.values() {
            set.bind(rule);
        }
        for name in self.state.feature_geometry.values().filter_map(rule_name) {
            set.bind(name);
        }
        Ok(set)
    }

    /// Add an independent copy of a design or local-library definition.
    ///
    /// # Errors
    /// A duplicate name, invalid rule, or a design that cannot be edited.
    pub fn copy_sheet_rule(&mut self, source: &SheetMetalRule, name: &str) -> DesignResult<u64> {
        api(|| {
            let mut set = self.sheet_rules()?;
            let id = self.state_revision();
            set.collection.add_by_copy(source, name).map_err(invalid)?;
            set.serials.push(id);
            self.commit("copy sheet metal rule", true, vec![set.save(None)?])?;
            Ok(id)
        })
    }

    pub(crate) fn sheet_assignment(&self, c: u64, name: &str) -> DesignResult<Vec<Op>> {
        self.assign_from(c, name, &SheetMetalRules::library())
    }

    /// Import the selected library rule once and assign the local copy.
    ///
    /// # Errors
    /// Stale component, missing preset or failed document edit.
    pub fn assign_sheet_preset(
        &mut self,
        component: crate::types::ComponentKey,
        name: &str,
        library: &SheetMetalRules,
    ) -> DesignResult<()> {
        api(|| {
            let c = self.component_index(component)?;
            if self.sheet_rules()?.find(name).is_none() && library.item_by_name(name).is_none() {
                return Err(invalid("missing sheet metal rule"));
            }
            let ops = self.assign_from(c, name, library)?;
            self.commit("sheet metal rule", true, ops)
        })
    }
    fn assign_from(&self, c: u64, name: &str, library: &SheetMetalRules) -> DesignResult<Vec<Op>> {
        let mut ops = Vec::new();
        let mut set = self.sheet_rules()?;
        if set.collection.item_by_name(name).is_none()
            && let Some(rule) = library.item_by_name(name)
        {
            set.collection.add_by_copy(&rule, name).map_err(invalid)?;
            set.serials.push(self.state_revision());
            ops.push(set.save(None)?);
        }
        ops.push(Op::Asset(AssetOp::SheetMetalRule(c, name.to_owned())));
        Ok(ops)
    }

    pub(crate) fn sheet_seed_ops(&self, spec: &FeatureGeometry) -> DesignResult<Vec<Op>> {
        if let Some(name) = rule_name(spec) {
            let c = self.component_index(self.active_component())?;
            if !self.state.assets.sheet_metal.contains_key(&c) {
                return self.sheet_assignment(c, name);
            }
        }
        Ok(Vec::new())
    }

    /// Commit a change to one rule and its driven model dimensions together.
    ///
    /// # Errors
    /// A stale handle, invalid rule edit, or a failed model update.
    pub fn edit_sheet_rule(
        &mut self,
        id: u64,
        edit: impl FnOnce(&SheetMetalRule) -> Result<(), SheetMetalError>,
    ) -> DesignResult<()> {
        api(|| {
            let mut set = self.sheet_rules()?;
            let rule = set.get(id).ok_or_else(|| invalid("missing sheet rule"))?;
            let before = SheetDefaults::from_template(&rule)?;
            edit(&rule).map_err(invalid)?;
            let mut ops = Vec::new();
            let mut renamed = None;
            if set.collection.count() < set.serials.len() {
                set.serials.retain(|&key| key != id);
            } else {
                let after = SheetDefaults::from_template(&rule)?;
                let mut edits = Vec::new();
                for (&entry, spec) in &self.state.feature_geometry {
                    if rule_name(spec) != Some(before.name.as_str()) {
                        continue;
                    }
                    for i in self.state.params.owned_by(entry) {
                        let Some(ParamOwner::Model { role, .. }) =
                            self.state.params.record(i).map(|r| &r.owner)
                        else {
                            continue;
                        };
                        let Some((old, new)) = before.change(&after, role) else {
                            continue;
                        };
                        if old != new
                            && self.state.params.dependencies(i).is_empty()
                            && self
                                .state
                                .params
                                .value(i)
                                .is_some_and(|v| (v - old).abs() < 1e-9)
                        {
                            edits.push((i, ParamEdit::Value(new)));
                        }
                    }
                }
                if !edits.is_empty() {
                    ops.push(Op::ModifyParameters(edits));
                }
                if before.name != after.name {
                    renamed = Some((before.name, after.name));
                }
            }
            ops.push(set.save(renamed)?);
            self.commit("edit sheet metal rule", true, ops)
        })
    }
}

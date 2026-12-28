//! Local plastic presets and document definitions. Names are display labels:
//! two copies may share one label and still drive different components.
use crate::assets::AssetOp;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::types::ComponentKey;
use cw_sheetmetal::plastic::PlasticRuleBinding;
pub use cw_sheetmetal::{
    error::SheetMetalError,
    plastic::{MaterialRef, PlasticRule, PlasticRuleLibraryStore, PlasticRuleValue, PlasticRules},
};
fn bad(e: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(e.to_string())
}

/// A detached view with the current component bindings. A definition's
/// serial survives insertion, rename, history playback and archive reload.
#[derive(Debug)]
pub struct PlasticRuleSet {
    data: PlasticRules,
    ids: Vec<u64>,
    users: Vec<PlasticRuleBinding>,
}
impl PlasticRuleSet {
    /// Access to the ordered kernel definitions.
    pub fn collection(&self) -> &PlasticRules {
        &self.data
    }
    /// Find the script identity for a position.
    pub fn serial(&self, index: usize) -> Option<u64> {
        self.ids.get(index).copied()
    }
    /// Lookup by identity, including when several rules share a label.
    pub fn get(&self, id: u64) -> Option<PlasticRule> {
        self.ids
            .iter()
            .position(|&key| key == id)
            .and_then(|i| self.data.item(i))
    }
    /// Resolve an item with the collection's native duplicate-name ordering.
    pub fn find(&self, name: &str) -> Option<(u64, PlasticRule)> {
        let rule = self.data.item_by_name(name).ok()?;
        let index = (0..self.data.count())
            .find(|&i| self.data.item(i).is_some_and(|r| r.same_rule(&rule)))?;
        Some((self.serial(index)?, rule))
    }
    fn save(self, renamed: Option<(u64, String)>) -> DesignResult<Op> {
        let text = self.data.design_record().map_err(bad)?;
        Ok(Op::Asset(AssetOp::PlasticRules {
            serials: self.ids,
            record: text,
            renamed,
        }))
    }
    fn copy(&mut self, source: &PlasticRule, name: &str, id: u64) -> DesignResult<()> {
        self.data.add_by_copy(Some(source), name).map_err(bad)?;
        self.ids.push(id);
        Ok(())
    }
}
impl Design {
    /// Open a snapshot for reading rules and their usage.
    ///
    /// # Errors
    /// A damaged record or a stale document root.
    pub fn plastic_rules(&self) -> DesignResult<PlasticRuleSet> {
        let assets = &self.state.assets;
        let name = self.component_name(self.root_component_key())?;
        let data = match &assets.plastic_rules {
            None => PlasticRules::design(&name),
            Some(record) => PlasticRules::restore_design(&name, record).map_err(bad)?,
        };
        let mut book = PlasticRuleSet {
            data,
            ids: assets.plastic_ids.clone(),
            users: Vec::new(),
        };
        if book.data.count() != book.ids.len() {
            return Err(bad("invalid plastic rule index"));
        }
        for &id in assets.plastic_assignments.values() {
            if let Some(rule) = book.get(id) {
                let mut link = PlasticRuleBinding::default();
                link.set(Some(rule));
                book.users.push(link);
            }
        }
        Ok(book)
    }
    /// Copy a definition independently into this document.
    ///
    /// # Errors
    /// Invalid source or destination name.
    pub fn copy_plastic_rule(&mut self, source: &PlasticRule, name: &str) -> DesignResult<u64> {
        api(|| {
            let mut book = self.plastic_rules()?;
            let key = self.state_revision();
            book.copy(source, name, key)?;
            self.commit("copy plastic rule", true, vec![book.save(None)?])?;
            Ok(key)
        })
    }
    /// Stable identity of the assigned component definition.
    ///
    /// # Errors
    /// A component from a previous design.
    pub fn active_plastic_rule(&self, component: ComponentKey) -> DesignResult<Option<u64>> {
        let owner = self.component_index(component)?;
        Ok(self.state.assets.plastic_assignments.get(&owner).copied())
    }
    /// Bind an existing document rule to a component.
    ///
    /// # Errors
    /// A missing rule or a stale component.
    pub fn assign_plastic_rule(&mut self, component: ComponentKey, id: u64) -> DesignResult<()> {
        api(|| {
            let owner = self.component_index(component)?;
            let rule = self
                .plastic_rules()?
                .get(id)
                .ok_or_else(|| bad("missing plastic rule"))?;
            self.commit(
                "assign plastic rule",
                true,
                vec![Op::Asset(AssetOp::PlasticAssignment(
                    owner,
                    id,
                    rule.name(),
                ))],
            )
        })
    }
    /// Copy a profile preset and make it the active rule in one undo step.
    ///
    /// # Errors
    /// A deleted preset or an invalid component.
    pub fn import_plastic_preset(
        &mut self,
        component: ComponentKey,
        rule: &PlasticRule,
    ) -> DesignResult<u64> {
        api(|| {
            let owner = self.component_index(component)?;
            let mut book = self.plastic_rules()?;
            let id = self.state_revision();
            let name = rule.name();
            book.copy(rule, &name, id)?;
            self.commit(
                "assign plastic rule",
                true,
                vec![
                    book.save(None)?,
                    Op::Asset(AssetOp::PlasticAssignment(owner, id, name)),
                ],
            )?;
            Ok(id)
        })
    }
    /// Edit a rule and every component that names that definition, atomically.
    ///
    /// # Errors
    /// A stale definition, an invalid edit or deletion of an assigned rule.
    pub fn edit_plastic_rule(
        &mut self,
        id: u64,
        change: impl FnOnce(&PlasticRule) -> Result<(), SheetMetalError>,
    ) -> DesignResult<()> {
        api(|| {
            let mut book = self.plastic_rules()?;
            let item = book.get(id).ok_or_else(|| bad("missing plastic rule"))?;
            let old = item.name();
            change(&item).map_err(bad)?;
            let updated = if item.is_valid() {
                let name = item.name();
                (old != name).then_some((id, name))
            } else {
                book.ids.retain(|&key| key != id);
                None
            };
            self.commit("edit plastic rule", true, vec![book.save(updated)?])
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::{export_f3d_bytes, import_f3d_bytes};

    #[test]
    fn duplicate_labels_do_not_retarget_a_component_when_an_earlier_copy_goes_away()
    -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let owner = d.root_component_key();
        let lib = PlasticRules::library(&PlasticRuleLibraryStore::new(), "Housing");
        let reference = lib.item(0).unwrap();
        let a = d.copy_plastic_rule(&reference, "Panel")?;
        let b = d.copy_plastic_rule(&lib.item(1).unwrap(), "Panel")?;
        d.assign_plastic_rule(owner, b)?;
        assert_eq!(d.active_plastic_rule(owner)?, Some(b));
        let book = d.plastic_rules()?;
        assert!(!book.get(a).unwrap().is_used());
        assert!(book.get(b).unwrap().is_used());
        assert!(d.edit_plastic_rule(b, |r| r.delete_me().map(drop)).is_err());
        d.edit_plastic_rule(a, |r| r.delete_me().map(drop))?;
        d.edit_plastic_rule(b, |r| {
            r.set_name("Enclosure")?;
            r.set_material(Some(MaterialRef {
                id: "custom".into(),
                name: "Housing resin".into(),
            }))?;
            r.set_minimum_draft_angle(0.06)
        })?;
        assert_eq!(
            d.component_plastic_rule(owner)?.as_deref(),
            Some("Enclosure")
        );
        assert!(d.edit_plastic_rule(b, |r| r.set_name("bad\nend")).is_err());
        d.undo()?;
        assert_eq!(d.component_plastic_rule(owner)?.as_deref(), Some("Panel"));
        d.redo()?;
        let reopened = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let link = reopened
            .active_plastic_rule(reopened.root_component_key())?
            .unwrap();
        let book = reopened.plastic_rules()?;
        assert_eq!(book.serial(0), Some(link));
        let source = book.get(link).unwrap();
        assert_eq!(source.material().unwrap().id, "custom");
        assert_eq!(source.minimum_draft_angle(), 0.06);
        assert!(source.is_used());
        assert_eq!(source.name(), "Enclosure");
        assert_eq!(
            source.thickness().expression(),
            lib.item(1).unwrap().thickness().expression()
        );
        Ok(())
    }

    #[test]
    fn importing_and_binding_a_preset_is_one_history_step() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let owner = d.root_component_key();
        let lib = PlasticRules::library(&PlasticRuleLibraryStore::new(), "Housing");
        let id = d.import_plastic_preset(owner, &lib.item(0).unwrap())?;
        assert!(d.plastic_rules()?.get(id).unwrap().is_used());
        d.undo()?;
        assert_eq!(d.active_plastic_rule(owner)?, None);
        assert!(d.plastic_rules()?.get(id).is_none());
        Ok(())
    }
}

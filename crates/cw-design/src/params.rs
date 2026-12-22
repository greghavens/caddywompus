//! The design parameter store (design-structure.md §6): one parameter table holding the
//! model parameters of every timeline object and the user parameters, so expressions can
//! reference any parameter of the design by name.
//!
//! Names: every parameter consumes one number of the root component's parameter counter
//! (`d1`, `d2`, ...); model parameters keep the generated `d<n>` name, user parameters take
//! their requested name but still consume a number. Numbers are never reused, and the
//! counter is part of the design's history, so undo rolls it back.
//!
//! The table enforces the expression rules: valid names, unique names, unit dimensions,
//! no cycles (a cyclic reference is code 3 like every other failure), and every edit is
//! all-or-nothing. A model parameter whose owner is deleted while other parameters still
//! reference it stays in the table without an owner; it becomes deletable once nothing
//! references it.

use std::collections::{BTreeMap, HashMap};

use cw_expr::{
    ParamId as TableId, Parameter, ParameterEdit, ParameterError, ParameterKind, ParameterTable,
    ParameterUnit,
};
use cw_units::UnitContext;

use crate::error::DesignError;
use crate::journal::{ParamEdit, UserParamSource};

/// Who owns a design parameter.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum ParamOwner {
    /// A user parameter.
    User,
    /// A model parameter created by a timeline object.
    Model {
        /// The owning entry index; `None` once the owner was deleted.
        entry: Option<u64>,
        /// The role the creating object attached.
        role: String,
        /// The mirror in the feature layer's parameter registry, when the parameter was
        /// allocated there.
        registry: Option<cw_features::ParamId>,
    },
}

/// One design parameter's bookkeeping.
#[derive(Clone, Debug)]
pub(crate) struct ParamRecord {
    /// The id in the parameter table.
    pub table_id: TableId,
    /// The owner.
    pub owner: ParamOwner,
    /// The parameter number the name allocation consumed.
    pub number: u64,
    /// The unit the parameter was created with when it differs from the unit its value
    /// is kept in: a user parameter created with empty units from an expression with a
    /// unit reports empty units while its value keeps the expression's unit.
    pub declared_unit: Option<String>,
}

/// The parameter table plus the design's records, keyed by parameter index (creation
/// order).
#[derive(Clone, Debug)]
pub(crate) struct ParamStore {
    table: ParameterTable,
    records: BTreeMap<u64, ParamRecord>,
    by_table: HashMap<TableId, u64>,
}

/// Maps a parameter-table failure to the design error the API reports: always code 3
/// with the failure's text, for the setters (a cyclic reference included) as for the
/// creation and batch requests.
pub(crate) fn request_error(e: &ParameterError) -> DesignError {
    DesignError::bad_call(e.to_string())
}

impl ParamStore {
    /// An empty store reading expressions in `context`.
    pub fn new(context: UnitContext) -> Self {
        Self {
            table: ParameterTable::new(context),
            records: BTreeMap::new(),
            by_table: HashMap::new(),
        }
    }

    /// The parameter table.
    pub const fn table(&self) -> &ParameterTable {
        &self.table
    }

    /// The record of parameter `index`.
    pub fn record(&self, index: u64) -> Option<&ParamRecord> {
        self.records.get(&index)
    }

    /// The table parameter of `index`.
    pub fn param(&self, index: u64) -> Option<&Parameter> {
        self.records
            .get(&index)
            .and_then(|r| self.table.get(r.table_id))
    }

    /// Every live parameter index, in creation order.
    pub fn indices(&self) -> impl Iterator<Item = u64> + '_ {
        self.records.keys().copied()
    }

    /// The parameter index of a table id.
    pub fn index_of(&self, id: TableId) -> Option<u64> {
        self.by_table.get(&id).copied()
    }

    /// The parameter index with this exact name.
    pub fn index_by_name(&self, name: &str) -> Option<u64> {
        self.table.id_by_name(name).and_then(|id| self.index_of(id))
    }

    /// The model parameters owned by entry `entry`, in creation order.
    pub fn owned_by(&self, entry: u64) -> Vec<u64> {
        self.records
            .iter()
            .filter(
                |(_, r)| matches!(r.owner, ParamOwner::Model { entry: Some(e), .. } if e == entry),
            )
            .map(|(i, _)| *i)
            .collect()
    }

    /// The value of a numeric parameter in internal units.
    pub fn value(&self, index: u64) -> Option<f64> {
        let r = self.records.get(&index)?;
        self.table.value(r.table_id).ok()
    }

    /// The parameter indices `index` references directly.
    pub fn dependencies(&self, index: u64) -> Vec<u64> {
        self.param(index)
            .map(|p| {
                p.dependencies()
                    .iter()
                    .filter_map(|id| self.index_of(*id))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The parameter indices that reference `index` directly.
    pub fn dependents(&self, index: u64) -> Vec<u64> {
        self.records.get(&index).map_or_else(Vec::new, |r| {
            self.table
                .dependents(r.table_id)
                .into_iter()
                .filter_map(|id| self.index_of(id))
                .collect()
        })
    }

    /// Whether nothing references `index`.
    pub fn is_unreferenced(&self, index: u64) -> bool {
        self.records
            .get(&index)
            .is_some_and(|r| self.table.is_deletable(r.table_id))
    }

    fn insert(&mut self, index: u64, table_id: TableId, owner: ParamOwner, number: u64) {
        self.by_table.insert(table_id, index);
        self.records.insert(
            index,
            ParamRecord {
                table_id,
                owner,
                number,
                declared_unit: None,
            },
        );
    }

    /// The unit text a parameter reports: the unit it was created with.
    pub fn unit_text(&self, index: u64) -> Option<String> {
        let r = self.records.get(&index)?;
        if let Some(declared) = &r.declared_unit {
            return Some(declared.clone());
        }
        self.table.get(r.table_id).map(|p| p.unit_text().to_owned())
    }

    /// Adds a user parameter.
    pub fn add_user(
        &mut self,
        index: u64,
        number: u64,
        name: &str,
        source: &UserParamSource,
        unit: &str,
        comment: &str,
    ) -> Result<(), ParameterError> {
        let (id, declared) = match source {
            UserParamSource::Expression(e) => match self.table.add(name, e, unit, comment) {
                Ok(id) => (id, None),
                // Empty units set no unit expectation: an expression with a length unit
                // (a bare number standardized with the default length unit) is kept as a
                // length while the parameter reports empty units.
                Err(ParameterError::Expression(err)) if unit.is_empty() => {
                    let mut length = String::new();
                    let _ = self.table.context().length.write_canonical(&mut length);
                    match self.table.add(name, e, &length, comment) {
                        Ok(id) => (id, Some(String::new())),
                        Err(_) => return Err(ParameterError::Expression(err)),
                    }
                }
                Err(err) => return Err(err),
            },
            UserParamSource::Value(v) => (self.table.add_value(name, *v, unit, comment)?, None),
        };
        self.insert(index, id, ParamOwner::User, number);
        if let Some(r) = self.records.get_mut(&index) {
            r.declared_unit = declared;
        }
        Ok(())
    }

    /// Adds a model parameter owned by an entry.
    #[allow(clippy::too_many_arguments)]
    pub fn add_model(
        &mut self,
        index: u64,
        number: u64,
        name: &str,
        expression: &str,
        unit: &str,
        entry: u64,
        role: &str,
        registry: Option<cw_features::ParamId>,
    ) -> Result<(), ParameterError> {
        let id = self
            .table
            .add_with_kind(ParameterKind::Model, name, expression, unit, "")?;
        self.insert(
            index,
            id,
            ParamOwner::Model {
                entry: Some(entry),
                role: role.to_owned(),
                registry,
            },
            number,
        );
        Ok(())
    }

    /// Applies a batch of edits all-or-nothing (an empty batch only recomputes). An edited
    /// parameter that does not evaluate (a non-finite result included) fails the batch; a
    /// dependent that no longer evaluates keeps its last value.
    pub fn modify(&mut self, edits: &[(u64, ParamEdit)]) -> Result<(), ParameterError> {
        let mut batch = Vec::with_capacity(edits.len());
        for (index, edit) in edits {
            let r = self.records.get(index).ok_or(ParameterError::NotFound)?;
            batch.push((
                r.table_id,
                match edit {
                    ParamEdit::Expression(e) => ParameterEdit::Expression(e.clone()),
                    ParamEdit::Value(v) => ParameterEdit::Value(*v),
                    ParamEdit::Text(t) => ParameterEdit::TextValue(t.clone()),
                },
            ));
        }
        self.table.modify_keeping_failed_dependents(&batch)
    }

    /// Re-evaluates every parameter in evaluation order (the parameter step of a
    /// recompute). Returns the number of parameters that failed to evaluate.
    pub fn recompute_all(&mut self) -> usize {
        self.table.recompute_all()
    }

    /// Renames a parameter; references follow.
    pub fn rename(&mut self, index: u64, name: &str) -> Result<(), ParameterError> {
        let r = self.records.get(&index).ok_or(ParameterError::NotFound)?;
        self.table.rename(r.table_id, name)
    }

    /// Sets the comment.
    pub fn set_comment(&mut self, index: u64, comment: &str) -> Result<(), ParameterError> {
        let r = self.records.get(&index).ok_or(ParameterError::NotFound)?;
        self.table.set_comment(r.table_id, comment)
    }

    /// Sets the favorite flag.
    pub fn set_favorite(&mut self, index: u64, favorite: bool) -> Result<(), ParameterError> {
        let r = self.records.get(&index).ok_or(ParameterError::NotFound)?;
        self.table.set_favorite(r.table_id, favorite)
    }

    /// Deletes a parameter nothing references.
    pub fn delete(&mut self, index: u64) -> Result<(), ParameterError> {
        let r = self.records.get(&index).ok_or(ParameterError::NotFound)?;
        let id = r.table_id;
        self.table.delete(id)?;
        self.records.remove(&index);
        self.by_table.remove(&id);
        Ok(())
    }

    /// Detaches the model parameters of a deleted entry: unreferenced ones are deleted,
    /// referenced ones stay without an owner. Returns the deleted indices.
    pub fn release_owner(&mut self, entry: u64) -> Vec<u64> {
        let owned = self.owned_by(entry);
        // Delete dependents-first so a parameter referenced only by a sibling of the same
        // owner goes with it.
        let mut deleted = Vec::new();
        let mut pending = owned;
        loop {
            let before = pending.len();
            pending.retain(|&i| {
                if self.is_unreferenced(i) {
                    let _ = self.delete(i);
                    deleted.push(i);
                    false
                } else {
                    true
                }
            });
            if pending.is_empty() || pending.len() == before {
                break;
            }
        }
        for i in pending {
            if let Some(ParamRecord {
                owner: ParamOwner::Model { entry, .. },
                ..
            }) = self.records.get_mut(&i)
            {
                *entry = None;
            }
        }
        deleted
    }

    /// Rebuilds the table in a new unit context: every parameter is re-added in
    /// evaluation order with its stored expression, unit, comment and flags, so bare
    /// numbers of later edits are read in the new context.
    pub fn set_context(&mut self, context: UnitContext) -> Result<(), ParameterError> {
        let mut table = ParameterTable::new(context);
        let mut by_table = HashMap::new();
        let mut new_ids = HashMap::new();
        for &old in self.table.evaluation_order() {
            let Some(p) = self.table.get(old) else {
                continue;
            };
            let id = table.add_with_kind(
                p.kind(),
                p.name(),
                p.expression(),
                p.unit_text(),
                p.comment(),
            )?;
            table.set_favorite(id, p.is_favorite())?;
            table.set_configured(id, p.is_configured())?;
            new_ids.insert(old, id);
        }
        for (index, r) in &mut self.records {
            if let Some(&id) = new_ids.get(&r.table_id) {
                r.table_id = id;
                by_table.insert(id, *index);
            }
        }
        self.table = table;
        self.by_table = by_table;
        Ok(())
    }
}

/// Whether a parameter is a text parameter.
pub(crate) fn is_text(p: &Parameter) -> bool {
    p.unit() == ParameterUnit::Text
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_units::UnitSystem;

    fn store() -> ParamStore {
        ParamStore::new(UnitContext::for_system(UnitSystem::MillimeterGram))
    }

    #[test]
    fn owned_parameters_release_unreferenced_and_keep_referenced() {
        let mut s = store();
        s.add_model(1, 1, "d1", "10 mm", "mm", 7, "AlongDistance", None)
            .unwrap();
        s.add_model(2, 2, "d2", "2 deg", "deg", 7, "TaperAngle", None)
            .unwrap();
        s.add_user(
            3,
            3,
            "width",
            &UserParamSource::Expression("d1 * 2".into()),
            "mm",
            "",
        )
        .unwrap();
        assert_eq!(s.owned_by(7), vec![1, 2]);
        let deleted = s.release_owner(7);
        assert_eq!(deleted, vec![2]);
        // d1 stays, without an owner, because width references it.
        assert!(matches!(
            s.record(1).unwrap().owner,
            ParamOwner::Model { entry: None, .. }
        ));
        assert!(!s.is_unreferenced(1));
        s.delete(3).unwrap();
        assert!(s.is_unreferenced(1));
    }

    #[test]
    fn context_rebuild_keeps_values_and_reads_new_bare_numbers() {
        let mut s = store();
        s.add_user(
            1,
            1,
            "a",
            &UserParamSource::Expression("5".into()),
            "mm",
            "c",
        )
        .unwrap();
        s.add_user(
            2,
            2,
            "b",
            &UserParamSource::Expression("a * 2".into()),
            "mm",
            "",
        )
        .unwrap();
        s.set_favorite(2, true).unwrap();
        assert!((s.value(2).unwrap() - 1.0).abs() < 1e-12);
        s.set_context(UnitContext::for_system(UnitSystem::InchOunce))
            .unwrap();
        assert!((s.value(2).unwrap() - 1.0).abs() < 1e-12);
        assert!(s.param(2).unwrap().is_favorite());
        assert_eq!(s.param(1).unwrap().comment(), "c");
        assert_eq!(s.index_by_name("b"), Some(2));
        // A bare number of a later edit of a user parameter is read in the parameter's own
        // millimetre unit, whatever the design's default length unit.
        s.modify(&[(1, ParamEdit::Expression("10".into()))])
            .unwrap();
        assert!((s.value(1).unwrap() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn every_parameter_failure_is_code_3() {
        let mut s = store();
        s.add_user(
            1,
            1,
            "a",
            &UserParamSource::Expression("1".into()),
            "mm",
            "",
        )
        .unwrap();
        let e = s
            .modify(&[(1, ParamEdit::Expression("a + 1".into()))])
            .unwrap_err();
        // A cyclic reference is code 3 like every other parameter failure.
        assert_eq!(
            request_error(&e).code(),
            crate::error::ErrorCode::BadApiCall
        );
    }
}

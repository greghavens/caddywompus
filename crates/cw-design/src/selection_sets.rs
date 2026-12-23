//! Named selection sets (`SelectionSets` / `SelectionSet`): sets of entities, kept with
//! the design, with no timeline node. Each edit is one undoable document change.
//!
//! A set holds its entities as entity tokens, in the order they were given. Its name
//! is the name the user gave it or, when none was stored, the default name: the text
//! `Selection Set` followed directly by the set's creation index. The creation index
//! comes from a counter of the design's set collection, which counts up from 1 and is
//! never reused. A name that another set already carries (exact, case-sensitive
//! comparison) is made unique by appending a space and `(n)` for the first `n` from 1
//! to 8192 that is free.

use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;

/// The text of a default set name, before the creation index.
pub const DEFAULT_NAME_PREFIX: &str = "Selection Set";

/// The highest counter tried when a name is made unique.
const MAX_UNIQUE_COUNTER: u32 = 8192;

/// One selection set.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SelectionSetDef {
    /// The creation index, from the collection's counter.
    pub creation_index: u32,
    /// The name the user gave, or `None` while the set has its default name.
    pub user_name: Option<String>,
    /// The entities, as entity tokens.
    pub entities: Vec<String>,
}

impl SelectionSetDef {
    /// The set's name: the user name, or the default name.
    #[must_use]
    pub fn name(&self) -> String {
        self.user_name
            .clone()
            .unwrap_or_else(|| format!("{DEFAULT_NAME_PREFIX}{}", self.creation_index))
    }
}

/// A selection-set operation.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SelectionSetOp {
    /// Appends a set; the collection's counter moves on to its creation index.
    Add(SelectionSetDef),
    /// Stores a set's user name.
    Rename {
        /// The set's position in the collection.
        index: usize,
        /// The new user name.
        name: String,
    },
    /// Replaces a set's entities.
    SetEntities {
        /// The set's position in the collection.
        index: usize,
        /// The new entities, as entity tokens.
        entities: Vec<String>,
    },
    /// Removes a set.
    Delete {
        /// The set's position in the collection.
        index: usize,
    },
}

/// The design's selection sets and the collection's creation counter.
#[derive(Debug, Default)]
pub(crate) struct SelectionSetStore {
    pub(crate) sets: Vec<SelectionSetDef>,
    pub(crate) next_id: u32,
}

impl SelectionSetStore {
    /// Whether no set other than the one at `except` carries `name`.
    fn is_unique(&self, name: &str, except: Option<usize>) -> bool {
        self.sets
            .iter()
            .enumerate()
            .all(|(i, s)| Some(i) == except || s.name() != name)
    }

    /// `name`, or the first free `name (n)` when another set carries `name`. When every
    /// counter up to the limit is taken, the counter is replaced by a fresh UUID.
    fn unique_name(&self, name: &str, except: Option<usize>) -> String {
        if self.is_unique(name, except) {
            return name.to_owned();
        }
        (1..=MAX_UNIQUE_COUNTER)
            .map(|n| format!("{name} ({n})"))
            .find(|candidate| self.is_unique(candidate, except))
            .unwrap_or_else(|| format!("{name} ({})", uuid::Uuid::new_v4()))
    }
}

impl State {
    pub(crate) fn apply_selection_set_op(&mut self, op: &SelectionSetOp) -> DesignResult<()> {
        let store = &mut self.selection_sets;
        let check = |index: usize, len: usize| {
            if index < len {
                Ok(())
            } else {
                Err(DesignError::internal("a selection-set change for no set"))
            }
        };
        match op {
            SelectionSetOp::Add(def) => {
                store.next_id = store.next_id.max(def.creation_index);
                store.sets.push(def.clone());
            }
            SelectionSetOp::Rename { index, name } => {
                check(*index, store.sets.len())?;
                store.sets[*index].user_name = Some(name.clone());
            }
            SelectionSetOp::SetEntities { index, entities } => {
                check(*index, store.sets.len())?;
                store.sets[*index].entities.clone_from(entities);
            }
            SelectionSetOp::Delete { index } => {
                check(*index, store.sets.len())?;
                store.sets.remove(*index);
            }
        }
        Ok(())
    }
}

impl Design {
    /// `SelectionSets.count`.
    #[must_use]
    pub fn selection_set_count(&self) -> usize {
        self.state.selection_sets.sets.len()
    }

    /// `SelectionSets.item`: the set at `index`, in creation order.
    ///
    /// # Errors
    /// Code 3 for an index past the end.
    pub fn selection_set(&self, index: usize) -> DesignResult<SelectionSetDef> {
        api(|| {
            self.state
                .selection_sets
                .sets
                .get(index)
                .cloned()
                .ok_or_else(|| DesignError::bad_call("selection set index out of range"))
        })
    }

    /// `SelectionSets.itemByName`: the position of the first set named `name`.
    #[must_use]
    pub fn selection_set_by_name(&self, name: &str) -> Option<usize> {
        self.state
            .selection_sets
            .sets
            .iter()
            .position(|s| s.name() == name)
    }

    /// `SelectionSets.add`: a new set of `entities` named `name` (made unique), or with
    /// the default name when `name` is empty. Returns the new set's position.
    ///
    /// # Errors
    /// Code 3 when `entities` is empty.
    pub fn add_selection_set(&mut self, entities: &[String], name: &str) -> DesignResult<usize> {
        api(|| {
            if entities.is_empty() {
                return Err(DesignError::bad_call("a selection set needs entities"));
            }
            let store = &self.state.selection_sets;
            let user_name = (!name.is_empty()).then(|| store.unique_name(name, None));
            let def = SelectionSetDef {
                creation_index: store.next_id + 1,
                user_name,
                entities: entities.to_vec(),
            };
            let index = store.sets.len();
            self.commit(
                "create selection set",
                true,
                vec![Op::SelectionSet(SelectionSetOp::Add(def))],
            )?;
            Ok(index)
        })
    }

    /// `SelectionSet.name` setter: nothing changes when `name` is the current name;
    /// a name another set carries is made unique.
    ///
    /// # Errors
    /// Code 3 for an empty name or an index past the end.
    pub fn rename_selection_set(&mut self, index: usize, name: &str) -> DesignResult<()> {
        api(|| {
            let current = self.selection_set(index)?;
            if name.is_empty() {
                return Err(DesignError::bad_call(
                    "a selection set name cannot be empty",
                ));
            }
            if current.name() == name {
                return Ok(());
            }
            let name = self.state.selection_sets.unique_name(name, Some(index));
            self.commit(
                "rename selection set",
                true,
                vec![Op::SelectionSet(SelectionSetOp::Rename { index, name })],
            )
        })
    }

    /// `SelectionSet.entities` setter.
    ///
    /// # Errors
    /// Code 3 for no entities or an index past the end.
    pub fn set_selection_set_entities(
        &mut self,
        index: usize,
        entities: &[String],
    ) -> DesignResult<()> {
        api(|| {
            self.selection_set(index)?;
            if entities.is_empty() {
                return Err(DesignError::bad_call("a selection set needs entities"));
            }
            self.commit(
                "update selection set",
                true,
                vec![Op::SelectionSet(SelectionSetOp::SetEntities {
                    index,
                    entities: entities.to_vec(),
                })],
            )
        })
    }

    /// `SelectionSet.deleteMe`.
    ///
    /// # Errors
    /// Code 3 for an index past the end.
    pub fn delete_selection_set(&mut self, index: usize) -> DesignResult<()> {
        api(|| {
            self.selection_set(index)?;
            self.commit(
                "delete selection set",
                true,
                vec![Op::SelectionSet(SelectionSetOp::Delete { index })],
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NewDesignOptions;

    fn tokens(names: &[&str]) -> Vec<String> {
        names.iter().map(|n| (*n).to_owned()).collect()
    }

    #[test]
    fn a_taken_name_gets_the_first_free_counter() {
        let mut d = Design::new(NewDesignOptions::default());
        for _ in 0..3 {
            d.add_selection_set(&tokens(&["a"]), "sample").unwrap();
        }
        let names: Vec<String> = (0..3).map(|i| d.selection_set(i).unwrap().name()).collect();
        assert_eq!(names, ["sample", "sample (1)", "sample (2)"]);
        // Case-sensitive: a name differing only in case is free.
        let i = d.add_selection_set(&tokens(&["a"]), "Sample").unwrap();
        assert_eq!(d.selection_set(i).unwrap().name(), "Sample");
    }

    #[test]
    fn an_empty_name_gives_the_default_name_from_the_counter() {
        let mut d = Design::new(NewDesignOptions::default());
        d.add_selection_set(&tokens(&["a"]), "x").unwrap();
        d.delete_selection_set(0).unwrap();
        let i = d.add_selection_set(&tokens(&["a"]), "").unwrap();
        let set = d.selection_set(i).unwrap();
        assert_eq!(set.user_name, None);
        // The counter is not reused after a delete.
        assert_eq!(set.name(), "Selection Set2");
    }

    #[test]
    fn rename_keeps_the_same_name_and_uniquifies_a_taken_one() {
        let mut d = Design::new(NewDesignOptions::default());
        d.add_selection_set(&tokens(&["a"]), "A").unwrap();
        d.add_selection_set(&tokens(&["b"]), "B").unwrap();
        d.rename_selection_set(1, "B").unwrap();
        assert_eq!(d.selection_set(1).unwrap().name(), "B");
        d.rename_selection_set(1, "A").unwrap();
        assert_eq!(d.selection_set(1).unwrap().name(), "A (1)");
        assert!(d.rename_selection_set(1, "").is_err());
    }

    #[test]
    fn each_edit_is_one_undo_step() {
        let mut d = Design::new(NewDesignOptions::default());
        d.add_selection_set(&tokens(&["a"]), "S").unwrap();
        d.set_selection_set_entities(0, &tokens(&["a", "b"]))
            .unwrap();
        assert_eq!(d.selection_set(0).unwrap().entities, tokens(&["a", "b"]));
        assert!(d.undo().unwrap());
        assert_eq!(d.selection_set(0).unwrap().entities, tokens(&["a"]));
        assert!(d.undo().unwrap());
        assert_eq!(d.selection_set_count(), 0);
        assert!(d.add_selection_set(&[], "S").is_err());
    }
}

//! Contact sets (design-structure.md §12.5).
//!
//! A contact set is a design-level object of the root component, not a timeline entry:
//! it maps occurrences and bodies (in the root context) for contact analysis. Creating,
//! editing, renaming, suppressing and deleting a set each run as one undoable transaction.
//! The design flags decide which contacts are analysed: none when contact analysis is
//! off; only within contact sets when it is on and contact-set analysis is on; between all
//! bodies when it is on and contact-set analysis is off.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;
use crate::types::{BodyKey, OccurrencePath};

/// A contact set of a design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ContactSetKey {
    pub(crate) design: u64,
    pub(crate) index: u64,
}

impl ContactSetKey {
    /// The index within the design.
    #[must_use]
    pub const fn index(self) -> u64 {
        self.index
    }
}

/// A member of a contact set.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ContactMember {
    /// An occurrence in the root context.
    Occurrence(OccurrencePath),
    /// A body, natively or seen through an occurrence path.
    Body {
        /// The body.
        body: BodyKey,
        /// The occurrence path.
        context: Option<OccurrencePath>,
    },
}

/// The stored form of a member.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum StoredMember {
    /// An occurrence path.
    Occurrence(Vec<u64>),
    /// A body by source and ordinal with its occurrence path.
    Body(u64, u32, Vec<u64>),
}

/// One contact set.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ContactSetRecord {
    pub name: String,
    pub members: Vec<StoredMember>,
    pub suppressed: bool,
}

/// The contact sets and flags of a design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct ContactStore {
    pub sets: BTreeMap<u64, ContactSetRecord>,
    /// `Design.isContactAnalysisEnabled`.
    pub analysis_enabled: bool,
    /// `Design.isContactSetAnalysis`.
    pub set_analysis: bool,
    /// The last number used in a default name.
    pub counter: u64,
}

/// The contact-set operations of the history.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ContactOp {
    /// Creates a set.
    Add(Vec<StoredMember>),
    /// Rewrites a set's members in place.
    SetMembers(u64, Vec<StoredMember>),
    /// Renames a set.
    Rename(u64, String),
    /// Suppresses or unsuppresses a set.
    Suppress(u64, bool),
    /// Deletes a set.
    Delete(u64),
    /// Sets `isContactAnalysisEnabled`.
    SetAnalysisEnabled(bool),
    /// Sets `isContactSetAnalysis`.
    SetSetAnalysis(bool),
}

/// The base of default contact-set names.
pub const BASE_NAME: &str = "ContactSet";

/// The fewest occurrences and bodies a set holds.
const MIN_MEMBERS: usize = 2;

impl State {
    pub(crate) fn apply_contact(&mut self, op: &ContactOp) -> DesignResult<()> {
        let missing = || DesignError::internal("the contact set does not exist");
        match op {
            ContactOp::Add(members) => {
                let index = self.alloc();
                // The contact sets have their own counter; numbers are never reused.
                self.contacts.counter += 1;
                let n = format!("{BASE_NAME}{}", self.contacts.counter);
                self.contacts.sets.insert(
                    index,
                    ContactSetRecord {
                        name: n,
                        members: members.clone(),
                        suppressed: false,
                    },
                );
            }
            ContactOp::SetMembers(i, m) => {
                self.contacts.sets.get_mut(i).ok_or_else(missing)?.members = m.clone();
            }
            ContactOp::Rename(i, n) => {
                self.contacts.sets.get_mut(i).ok_or_else(missing)?.name = n.clone();
            }
            ContactOp::Suppress(i, s) => {
                self.contacts.sets.get_mut(i).ok_or_else(missing)?.suppressed = *s;
            }
            ContactOp::Delete(i) => {
                self.contacts.sets.remove(i).ok_or_else(missing)?;
            }
            ContactOp::SetAnalysisEnabled(v) => self.contacts.analysis_enabled = *v,
            ContactOp::SetSetAnalysis(v) => self.contacts.set_analysis = *v,
        }
        Ok(())
    }
}

impl Design {
    fn contact_key(&self, index: u64) -> ContactSetKey {
        ContactSetKey {
            design: self.state().uid,
            index,
        }
    }

    fn contact_record(&self, k: ContactSetKey) -> DesignResult<&ContactSetRecord> {
        if k.design != self.state().uid {
            return Err(DesignError::bad_call("the contact set belongs to another design"));
        }
        self.state()
            .contacts
            .sets
            .get(&k.index)
            .ok_or_else(|| DesignError::deleted("the contact set was deleted"))
    }

    fn stored_members(&self, members: &[ContactMember]) -> DesignResult<Vec<StoredMember>> {
        let mut out = Vec::new();
        for m in members {
            out.push(match m {
                ContactMember::Occurrence(p) => StoredMember::Occurrence(self.path_indices(p)?),
                ContactMember::Body { body, context } => {
                    self.body_check(*body)?;
                    StoredMember::Body(
                        body.source,
                        body.ordinal,
                        match context {
                            Some(p) => self.path_indices(p)?,
                            None => Vec::new(),
                        },
                    )
                }
            });
        }
        if out.len() < MIN_MEMBERS {
            return Err(DesignError::internal(
                "a contact set needs at least two occurrences or bodies",
            ));
        }
        Ok(out)
    }

    /// `ContactSets.add(occurrencesAndBodies)`.
    ///
    /// # Errors
    /// Code 3 for a member of another design or one that does not exist; code 2 for fewer
    /// than two members.
    pub fn add_contact_set(&mut self, members: &[ContactMember]) -> DesignResult<ContactSetKey> {
        api(|| {
            let stored = self.stored_members(members)?;
            let index = self.state().next_index;
            self.commit(
                "Contact Set",
                true,
                vec![Op::Contact(ContactOp::Add(stored))],
            )?;
            Ok(self.contact_key(index))
        })
    }

    /// The contact sets, in creation order.
    #[must_use]
    pub fn contact_sets(&self) -> Vec<ContactSetKey> {
        self.state()
            .contacts
            .sets
            .keys()
            .map(|i| self.contact_key(*i))
            .collect()
    }

    /// `ContactSets.itemByName` (`None` when absent).
    #[must_use]
    pub fn contact_set_by_name(&self, name: &str) -> Option<ContactSetKey> {
        self.state()
            .contacts
            .sets
            .iter()
            .find(|(_, s)| s.name == name)
            .map(|(i, _)| self.contact_key(*i))
    }

    /// `ContactSet.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn contact_set_name(&self, k: ContactSetKey) -> DesignResult<String> {
        api(|| Ok(self.contact_record(k)?.name.clone()))
    }

    /// `ContactSet.name` setter.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted set.
    pub fn set_contact_set_name(&mut self, k: ContactSetKey, name: &str) -> DesignResult<bool> {
        api(|| {
            if self.contact_record(k)?.name == name {
                return Ok(true);
            }
            if name.trim().is_empty() {
                return Err(DesignError::bad_call("the name is not valid"));
            }
            self.commit(
                "Rename",
                true,
                vec![Op::Contact(ContactOp::Rename(k.index, name.to_owned()))],
            )?;
            Ok(true)
        })
    }

    /// `ContactSet.occurencesAndBodies`: the members that exist now.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn contact_set_members(&self, k: ContactSetKey) -> DesignResult<Vec<ContactMember>> {
        api(|| {
            let uid = self.state().uid;
            Ok(self
                .contact_record(k)?
                .members
                .iter()
                .filter_map(|m| match m {
                    StoredMember::Occurrence(p) => self
                        .state()
                        .path_context(p)
                        .map(|_| ContactMember::Occurrence(self.path_handle(p.clone()))),
                    StoredMember::Body(s, o, ctx) => {
                        let live = self
                            .state()
                            .bodies()
                            .iter()
                            .any(|b| b.source == *s && b.ordinal == *o);
                        live.then(|| ContactMember::Body {
                            body: BodyKey {
                                design: uid,
                                source: *s,
                                ordinal: *o,
                            },
                            context: (!ctx.is_empty()).then(|| self.path_handle(ctx.clone())),
                        })
                    }
                })
                .collect())
        })
    }

    /// `ContactSet.occurencesAndBodies` setter: rewrites the members in place.
    ///
    /// # Errors
    /// As [`Design::add_contact_set`]; code 4 for a deleted set.
    pub fn set_contact_set_members(
        &mut self,
        k: ContactSetKey,
        members: &[ContactMember],
    ) -> DesignResult<bool> {
        api(|| {
            self.contact_record(k)?;
            let stored = self.stored_members(members)?;
            self.commit(
                "Edit Contact Set",
                true,
                vec![Op::Contact(ContactOp::SetMembers(k.index, stored))],
            )?;
            Ok(true)
        })
    }

    /// `ContactSet.isSuppressed`.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn contact_set_is_suppressed(&self, k: ContactSetKey) -> DesignResult<bool> {
        api(|| Ok(self.contact_record(k)?.suppressed))
    }

    /// `ContactSet.isSuppressed` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn set_contact_set_suppressed(&mut self, k: ContactSetKey, v: bool) -> DesignResult<bool> {
        api(|| {
            if self.contact_record(k)?.suppressed == v {
                return Ok(true);
            }
            self.commit(
                if v { "Suppress" } else { "Unsuppress" },
                true,
                vec![Op::Contact(ContactOp::Suppress(k.index, v))],
            )?;
            Ok(true)
        })
    }

    /// `ContactSet.deleteMe`.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn delete_contact_set(&mut self, k: ContactSetKey) -> DesignResult<bool> {
        api(|| {
            self.contact_record(k)?;
            self.commit("Delete", true, vec![Op::Contact(ContactOp::Delete(k.index))])?;
            Ok(true)
        })
    }

    /// `Design.isContactAnalysisEnabled`.
    #[must_use]
    pub fn is_contact_analysis_enabled(&self) -> bool {
        self.state().contacts.analysis_enabled
    }

    /// `Design.isContactAnalysisEnabled` setter.
    ///
    /// # Errors
    /// As the commit.
    pub fn set_contact_analysis_enabled(&mut self, v: bool) -> DesignResult<bool> {
        api(|| {
            if self.state().contacts.analysis_enabled != v {
                self.commit(
                    "Contact Analysis",
                    true,
                    vec![Op::Contact(ContactOp::SetAnalysisEnabled(v))],
                )?;
            }
            Ok(true)
        })
    }

    /// `Design.isContactSetAnalysis`.
    #[must_use]
    pub fn is_contact_set_analysis(&self) -> bool {
        self.state().contacts.set_analysis
    }

    /// `Design.isContactSetAnalysis` setter.
    ///
    /// # Errors
    /// As the commit.
    pub fn set_contact_set_analysis(&mut self, v: bool) -> DesignResult<bool> {
        api(|| {
            if self.state().contacts.set_analysis != v {
                self.commit(
                    "Contact Analysis",
                    true,
                    vec![Op::Contact(ContactOp::SetSetAnalysis(v))],
                )?;
            }
            Ok(true)
        })
    }

    /// Whether contact between two members is analysed under the design flags: never with
    /// contact analysis off; only when both are in one unsuppressed set with contact-set
    /// analysis on; always otherwise.
    #[must_use]
    pub fn contact_analysed(&self, a: &ContactMember, b: &ContactMember) -> bool {
        let c = &self.state().contacts;
        if !c.analysis_enabled {
            return false;
        }
        if !c.set_analysis {
            return true;
        }
        let (Ok(sa), Ok(sb)) = (
            self.stored_member(a),
            self.stored_member(b),
        ) else {
            return false;
        };
        c.sets
            .values()
            .any(|s| !s.suppressed && s.members.contains(&sa) && s.members.contains(&sb))
    }

    fn stored_member(&self, m: &ContactMember) -> DesignResult<StoredMember> {
        Ok(match m {
            ContactMember::Occurrence(p) => StoredMember::Occurrence(self.path_indices(p)?),
            ContactMember::Body { body, context } => StoredMember::Body(
                body.source,
                body.ordinal,
                match context {
                    Some(p) => self.path_indices(p)?,
                    None => Vec::new(),
                },
            ),
        })
    }
}

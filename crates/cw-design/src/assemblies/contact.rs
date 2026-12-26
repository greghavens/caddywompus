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
                self.contacts
                    .sets
                    .get_mut(i)
                    .ok_or_else(missing)?
                    .suppressed = *s;
            }
            ContactOp::Delete(i) => {
                self.contacts.sets.remove(i).ok_or_else(missing)?;
            }
            ContactOp::SetAnalysisEnabled(v) => {
                self.contacts.analysis_enabled = *v;
                // Enabling contact analysis switches to contact-set mode.
                if *v {
                    self.contacts.set_analysis = true;
                }
            }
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
            return Err(DesignError::bad_call(
                "the contact set belongs to another design",
            ));
        }
        self.state()
            .contacts
            .sets
            .get(&k.index)
            .ok_or_else(|| DesignError::deleted("the contact set was deleted"))
    }

    /// The stored members of an input. Members are counted by distinct occurrence path:
    /// every body of one occurrence (or of the root component) counts once, an occurrence
    /// with a body inside it counts once, and listing every body of an occurrence means
    /// the whole occurrence.
    fn stored_members(&self, members: &[ContactMember]) -> DesignResult<Vec<StoredMember>> {
        if members.is_empty() {
            return Err(DesignError::bad_call(
                "invalid argument occurrencesAndBodies",
            ));
        }
        let mut out: Vec<StoredMember> = Vec::new();
        for m in members {
            let stored = match m {
                ContactMember::Occurrence(p) => StoredMember::Occurrence(self.path_indices(p)?),
                ContactMember::Body { body, context } => {
                    self.body_check(*body)?;
                    let path = match context {
                        Some(p) => self.path_indices(p).map_err(|_| {
                            DesignError::internal("the body's path does not resolve")
                        })?,
                        None => Vec::new(),
                    };
                    StoredMember::Body(body.source, body.ordinal, path)
                }
            };
            if !out.contains(&stored) {
                out.push(stored);
            }
        }
        // An occurrence absorbs the bodies listed inside it.
        let occurrences: Vec<Vec<u64>> = out
            .iter()
            .filter_map(|m| match m {
                StoredMember::Occurrence(p) => Some(p.clone()),
                StoredMember::Body(..) => None,
            })
            .collect();
        out.retain(|m| match m {
            StoredMember::Body(_, _, p) => !occurrences.contains(p),
            StoredMember::Occurrence(_) => true,
        });
        // Every body of an occurrence listed means the whole occurrence.
        let paths: std::collections::BTreeSet<Vec<u64>> = out
            .iter()
            .filter_map(|m| match m {
                StoredMember::Body(_, _, p) if !p.is_empty() => Some(p.clone()),
                _ => None,
            })
            .collect();
        for path in paths {
            let component = self.state().occurrences[&path[path.len() - 1]].component;
            let all: Vec<(u64, u32)> = self
                .state()
                .bodies()
                .into_iter()
                .filter(|b| b.component == component)
                .map(|b| (b.source, b.ordinal))
                .collect();
            let listed = all
                .iter()
                .all(|(s, o)| out.contains(&StoredMember::Body(*s, *o, path.clone())));
            if listed && !all.is_empty() {
                let first = out
                    .iter()
                    .position(|m| matches!(m, StoredMember::Body(_, _, p) if *p == path))
                    .unwrap_or(out.len());
                out.retain(|m| !matches!(m, StoredMember::Body(_, _, p) if *p == path));
                out.insert(first.min(out.len()), StoredMember::Occurrence(path));
            }
        }
        let distinct: std::collections::BTreeSet<Vec<u64>> = out
            .iter()
            .map(|m| match m {
                StoredMember::Occurrence(p) | StoredMember::Body(_, _, p) => p.clone(),
            })
            .collect();
        if distinct.len() < MIN_MEMBERS {
            return Err(DesignError::bad_call(
                "a contact set needs at least two occurrences or bodies",
            ));
        }
        Ok(out)
    }

    /// `ContactSets.add(occurrencesAndBodies)`.
    ///
    /// # Errors
    /// Code 3 for an empty list, a member of another design or one that does not exist,
    /// or fewer than two distinct occurrence paths; code 2 for a body whose path does not
    /// resolve.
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
            if name.is_empty() {
                return Err(DesignError::bad_call("the name is not valid"));
            }
            if self.contact_record(k)?.name == name {
                return Ok(true);
            }
            // A name another set uses gets the first free " (n)" suffix.
            let taken = |n: &str| {
                self.state()
                    .contacts
                    .sets
                    .iter()
                    .any(|(i, s)| *i != k.index && s.name == n)
            };
            let unique = if taken(name) {
                (1..)
                    .map(|n| format!("{name} ({n})"))
                    .find(|n| !taken(n))
                    .unwrap_or_default()
            } else {
                name.to_owned()
            };
            self.commit(
                "Rename",
                true,
                vec![Op::Contact(ContactOp::Rename(k.index, unique))],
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
            self.commit(
                "Delete",
                true,
                vec![Op::Contact(ContactOp::Delete(k.index))],
            )?;
            Ok(true)
        })
    }

    /// `Design.isContactAnalysisEnabled`.
    #[must_use]
    pub fn is_contact_analysis_enabled(&self) -> bool {
        self.state().contacts.analysis_enabled
    }

    /// `Design.isContactAnalysisEnabled` setter: enabling switches to contact-set mode;
    /// the current value changes nothing.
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

    /// `Design.isContactSetAnalysis` setter: one transaction even for the current value.
    ///
    /// # Errors
    /// Code 3 while contact analysis is off.
    pub fn set_contact_set_analysis(&mut self, v: bool) -> DesignResult<bool> {
        api(|| {
            if !self.state().contacts.analysis_enabled {
                return Err(DesignError::bad_call("contact analysis is off"));
            }
            self.commit(
                "Contact Analysis",
                true,
                vec![Op::Contact(ContactOp::SetSetAnalysis(v))],
            )?;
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
        let (Ok(sa), Ok(sb)) = (self.stored_member(a), self.stored_member(b)) else {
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

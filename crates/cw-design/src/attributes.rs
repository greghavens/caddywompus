//! Attributes: named string values that a program attaches to design objects
//! (`Attributes` / `Attribute`).
//!
//! An attribute has a group name, a name and a value; within one owner the pair of group
//! and name is unique, so adding an existing pair replaces its value. Attributes are not
//! timeline features. Adding, editing and deleting each run as one undoable transaction,
//! and the attributes are saved with the design. An attribute keeps its record while its
//! owner is gone (deleted or rolled back); its parent then reads as none.
//!
//! A B-Rep face or edge is named by a product-data naming tag, and its attributes are kept
//! under that name. When the compute tracks naming, the tag is the one it reports for the
//! entity, and the attributes belong to every entity whose reported tag matches it (the
//! same entries, one for one): the pieces of a split entity all carry them, the first
//! being the parent and the rest the other parents, while a merged entity, whose tag
//! holds the entries of both, carries neither's. Otherwise the tag is made from the body,
//! the entity's id within it and whether it is a face or an edge. Attributes read as
//! parentless while no entity carries their name.
//!
//! [`Design::find_attributes`] searches the attributes of the objects inside the design
//! (not those on the design itself). Each pattern is either an exact, case-sensitive
//! match of the whole name, or, after a `re:` prefix, a regular expression that must
//! match the whole name; `\re:` stands for a literal leading `re:`; an empty pattern
//! matches every name.

use serde::{Deserialize, Serialize};

use crate::assemblies::api::AssemblyKey;
use crate::assemblies::constraint_api::ConstraintKey;
use crate::assemblies::contact::ContactSetKey;
use crate::assemblies::input::JointOriginKey;
use crate::assemblies::store::AssemblyKind;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;
use crate::types::{BodyKey, ComponentKey, EntryKey, OccurrenceKey};

/// An object that can carry attributes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AttributeTarget {
    /// The design itself.
    Design,
    /// A component.
    Component(ComponentKey),
    /// A timeline entry or the feature, sketch or other object behind it.
    Entry(EntryKey),
    /// An occurrence.
    Occurrence(OccurrenceKey),
    /// A joint origin.
    JointOrigin(JointOriginKey),
    /// A joint, as-built joint, rigid group, motion link, tangent relationship or
    /// assembly constraint set (a proxy carries the attributes of its native object).
    Assembly(AssemblyKey),
    /// A contact set.
    ContactSet(ContactSetKey),
    /// An assembly constraint.
    Constraint(ConstraintKey),
    /// A native body, shared by all of its occurrences.
    Body(BodyKey),
    /// A B-Rep face of a body, by its id within the body (a face seen through an
    /// occurrence carries the attributes of its native face).
    Face {
        /// The body.
        body: BodyKey,
        /// The face's id within the body.
        id: u32,
    },
    /// A B-Rep edge of a body, by its id within the body.
    Edge {
        /// The body.
        body: BodyKey,
        /// The edge's id within the body.
        id: u32,
    },
}

/// A handle to an attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct AttributeKey {
    design: u64,
    id: u64,
}

/// The stored owner of an attribute.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum StoredOwner {
    /// The design.
    Design,
    /// A component, by index.
    Component(u64),
    /// A timeline entry, by index.
    Entry(u64),
    /// An occurrence, by index.
    Occurrence(u64),
    /// A joint origin, by index.
    JointOrigin(u64),
    /// An assembly object, by index.
    Assembly(u64),
    /// A contact set, by index.
    ContactSet(u64),
    /// An assembly constraint: its set and its id.
    Constraint(u64, u64),
    /// The source entry and ordinal of a native body.
    Body(u64, u32),
    /// A B-Rep face or edge: the saved naming tag that names it.
    Topology(Vec<u8>),
    /// A B-Rep face or edge of a body whose compute tracks naming: whether it is an edge,
    /// and the saved naming tag the compute reported for it. The attribute belongs to
    /// every entity whose reported tag matches this one.
    Tracked { edge: bool, tag: Vec<u8> },
}

/// One attribute.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct AttributeRecord {
    pub id: u64,
    pub owner: StoredOwner,
    pub group: String,
    pub name: String,
    pub value: String,
}

/// One entity value: a keyed text the design's own tools keep on an object. Unlike an
/// attribute it is not listed among the object's attributes.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct EntityValueRecord {
    pub owner: StoredOwner,
    pub key: String,
    pub value: String,
}

/// The attributes of a design, in creation order, and its entity values.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct AttributeStore {
    pub items: Vec<AttributeRecord>,
    pub counter: u64,
    pub values: Vec<EntityValueRecord>,
}

/// The attribute operations of the history.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AttributeOp {
    /// Adds an attribute (the next id), or replaces the value of the owner's attribute
    /// with the same group and name.
    Add {
        /// The owner.
        owner: StoredOwner,
        /// The group name.
        group: String,
        /// The name.
        name: String,
        /// The value.
        value: String,
    },
    /// Sets an attribute's value.
    SetValue(u64, String),
    /// Deletes an attribute.
    Delete(u64),
    /// Sets an object's entity value under a key, or removes it.
    SetEntityValue {
        /// The owner.
        owner: StoredOwner,
        /// The key.
        key: String,
        /// The value; `None` removes it.
        value: Option<String>,
    },
}

impl State {
    pub(crate) fn apply_attribute(&mut self, op: &AttributeOp) -> DesignResult<()> {
        let missing = || DesignError::internal("the attribute does not exist");
        let store = &mut self.attributes;
        match op {
            AttributeOp::Add {
                owner,
                group,
                name,
                value,
            } => {
                if let Some(a) = store
                    .items
                    .iter_mut()
                    .find(|a| a.owner == *owner && a.group == *group && a.name == *name)
                {
                    a.value.clone_from(value);
                } else {
                    store.counter += 1;
                    store.items.push(AttributeRecord {
                        id: store.counter,
                        owner: owner.clone(),
                        group: group.clone(),
                        name: name.clone(),
                        value: value.clone(),
                    });
                }
            }
            AttributeOp::SetValue(id, value) => {
                store
                    .items
                    .iter_mut()
                    .find(|a| a.id == *id)
                    .ok_or_else(missing)?
                    .value
                    .clone_from(value);
            }
            AttributeOp::Delete(id) => {
                let i = store
                    .items
                    .iter()
                    .position(|a| a.id == *id)
                    .ok_or_else(missing)?;
                store.items.remove(i);
            }
            AttributeOp::SetEntityValue { owner, key, value } => {
                let at = store
                    .values
                    .iter()
                    .position(|v| v.key == *key && same_owner(&v.owner, owner));
                match (at, value) {
                    (Some(i), Some(value)) => store.values[i].value.clone_from(value),
                    (Some(i), None) => {
                        store.values.remove(i);
                    }
                    (None, Some(value)) => store.values.push(EntityValueRecord {
                        owner: owner.clone(),
                        key: key.clone(),
                        value: value.clone(),
                    }),
                    (None, None) => {}
                }
            }
        }
        Ok(())
    }
}

/// One name pattern of [`Design::find_attributes`].
enum Pattern {
    All,
    Exact(String),
    Regex(fancy_regex::Regex),
}

impl Pattern {
    fn parse(text: &str) -> DesignResult<Self> {
        if text.is_empty() {
            return Ok(Self::All);
        }
        if let Some(literal) = text.strip_prefix('\\').filter(|t| t.starts_with("re:")) {
            return Ok(Self::Exact(literal.to_owned()));
        }
        let Some(source) = text.strip_prefix("re:") else {
            return Ok(Self::Exact(text.to_owned()));
        };
        // The expressions follow ECMAScript, which has no lookbehind.
        if source.contains("(?<=") || source.contains("(?<!") {
            return Err(DesignError::bad_call(
                "the regular expression uses lookbehind, which is not supported",
            ));
        }
        fancy_regex::Regex::new(&format!("^(?:{source})$"))
            .map(Self::Regex)
            .map_err(|e| DesignError::bad_call(format!("invalid regular expression: {e}")))
    }

    fn matches(&self, name: &str) -> DesignResult<bool> {
        match self {
            Self::All => Ok(true),
            Self::Exact(s) => Ok(s == name),
            Self::Regex(r) => r
                .is_match(name)
                .map_err(|e| DesignError::bad_call(format!("the search failed: {e}"))),
        }
    }
}

/// The approach ids of the naming entries: a face or an edge.
const FACE: i32 = 0;
const EDGE: i32 = 1;

/// The naming tag of a face or edge, saved: one naming entry whose primary id names the
/// body, whose secondary id is the entity's id within the body, whose operation is the
/// body's source and whose approach tells a face from an edge.
fn naming_tag(body: BodyKey, id: u32, kind: i32) -> DesignResult<Vec<u8>> {
    let primary = format!("body-{}-{}", body.source, body.ordinal).into_bytes();
    let entry = cw_pim::tags::TagData {
        primary_id_len: i32::try_from(primary.len()).unwrap_or(i32::MAX),
        primary_id: primary,
        secondary_id: i32::try_from(id).map_err(|_| bad("the entity id is too large"))?,
        operation_ids: vec![i32::try_from(body.source).unwrap_or(i32::MAX)],
        approach_id: kind,
        ..cw_pim::tags::TagData::default()
    };
    let mut tag = cw_pim::tags::GenericTagAttribDef {
        tag_info: vec![entry].into(),
        ..cw_pim::tags::GenericTagAttribDef::default()
    };
    tag.generate_shared_string();
    let mut w = cw_pim::tags::TagWriter::new();
    tag.save(&mut w)
        .map_err(|_| DesignError::internal("the naming tag could not be written"))?;
    Ok(w.into_bytes())
}

/// The body source, ordinal, entity id and approach a saved naming tag names.
fn named_entity(bytes: &[u8]) -> Option<(u64, u32, u32, i32)> {
    let mut r = cw_pim::tags::TagReader::new(bytes);
    let tag = cw_pim::tags::GenericTagAttribDef::restore(
        &mut r,
        cw_pim::tags::GENERIC_TAG_ATTRIB_DEF_VERSION,
    )
    .ok()?;
    let entry = tag.tag_info.first()?;
    let text = std::str::from_utf8(&entry.primary_id).ok()?;
    let mut parts = text.strip_prefix("body-")?.split('-');
    let source = parts.next()?.parse().ok()?;
    let ordinal = parts.next()?.parse().ok()?;
    Some((
        source,
        ordinal,
        u32::try_from(entry.secondary_id).ok()?,
        entry.approach_id,
    ))
}

/// The saved bytes of a reported naming tag.
fn saved_tag(tag: &cw_pim::tags::GenericTagAttribDef) -> DesignResult<Vec<u8>> {
    let mut w = cw_pim::tags::TagWriter::new();
    tag.save(&mut w)
        .map_err(|_| DesignError::internal("the naming tag could not be written"))?;
    Ok(w.into_bytes())
}

/// A saved naming tag read back.
fn restored_tag(bytes: &[u8]) -> Option<cw_pim::tags::GenericTagAttribDef> {
    let mut r = cw_pim::tags::TagReader::new(bytes);
    cw_pim::tags::GenericTagAttribDef::restore(&mut r, cw_pim::tags::GENERIC_TAG_ATTRIB_DEF_VERSION)
        .ok()
}

/// Two naming entries name the same thing: the same primary id, secondary id, approach
/// and operation ids.
fn same_entry(a: &cw_pim::tags::TagData, b: &cw_pim::tags::TagData) -> bool {
    a.primary_id == b.primary_id
        && a.secondary_id == b.secondary_id
        && a.approach_id == b.approach_id
        && a.operation_ids == b.operation_ids
}

/// Two naming tags name the same entity: every entry of each matches its own entry of
/// the other, so both hold the same number of entries and all of them match. The pieces
/// of a split entity carry copies of its tag and match it; a merged entity's tag holds
/// the entries of both and matches neither.
fn same_naming(
    a: &cw_pim::tags::GenericTagAttribDef,
    b: &cw_pim::tags::GenericTagAttribDef,
) -> bool {
    if a.tag_info.len() != b.tag_info.len() {
        return false;
    }
    let mut used = vec![false; b.tag_info.len()];
    a.tag_info.iter().all(|x| {
        match (0..b.tag_info.len()).find(|&j| !used[j] && same_entry(x, &b.tag_info[j])) {
            Some(j) => {
                used[j] = true;
                true
            }
            None => false,
        }
    })
}

/// The order of names in the attribute tables: by UTF-16 code units.
fn utf16_cmp(a: &str, b: &str) -> std::cmp::Ordering {
    a.encode_utf16().cmp(b.encode_utf16())
}

fn bad(message: &str) -> DesignError {
    DesignError::bad_call(message)
}

impl Design {
    fn attribute_key(&self, id: u64) -> AttributeKey {
        AttributeKey {
            design: self.state().uid,
            id,
        }
    }

    /// The stored owner of a live target.
    fn stored_owner(&self, target: &AttributeTarget) -> DesignResult<StoredOwner> {
        let invalid = |_| bad("the owner of the attributes is no longer valid");
        Ok(match target {
            AttributeTarget::Design => StoredOwner::Design,
            AttributeTarget::Component(c) => {
                StoredOwner::Component(self.component_index(*c).map_err(invalid)?)
            }
            AttributeTarget::Entry(e) => StoredOwner::Entry(self.entry_index(*e).map_err(invalid)?),
            AttributeTarget::Occurrence(o) => {
                StoredOwner::Occurrence(self.occurrence_index(*o).map_err(invalid)?)
            }
            AttributeTarget::JointOrigin(o) => {
                StoredOwner::JointOrigin(self.origin_index(*o).map_err(invalid)?)
            }
            AttributeTarget::Assembly(a) => StoredOwner::Assembly(
                self.assembly_index(
                    a,
                    &[
                        AssemblyKind::Joint,
                        AssemblyKind::AsBuiltJoint,
                        AssemblyKind::RigidGroup,
                        AssemblyKind::MotionLink,
                        AssemblyKind::TangentRelationship,
                        AssemblyKind::ConstraintSet,
                    ],
                )
                .map_err(invalid)?,
            ),
            AttributeTarget::ContactSet(s) => {
                if s.design != self.state().uid
                    || !self.state().contacts.sets.contains_key(&s.index)
                {
                    return Err(bad("the owner of the attributes is no longer valid"));
                }
                StoredOwner::ContactSet(s.index)
            }
            AttributeTarget::Body(body) => {
                self.body_check(*body).map_err(invalid)?;
                StoredOwner::Body(body.source(), body.ordinal())
            }
            AttributeTarget::Face { body, id } => {
                self.body_check(*body).map_err(invalid)?;
                match self.reported_tag(*body, false, *id) {
                    Some(tag) => StoredOwner::Tracked {
                        edge: false,
                        tag: saved_tag(tag)?,
                    },
                    None => StoredOwner::Topology(naming_tag(*body, *id, FACE)?),
                }
            }
            AttributeTarget::Edge { body, id } => {
                self.body_check(*body).map_err(invalid)?;
                match self.reported_tag(*body, true, *id) {
                    Some(tag) => StoredOwner::Tracked {
                        edge: true,
                        tag: saved_tag(tag)?,
                    },
                    None => StoredOwner::Topology(naming_tag(*body, *id, EDGE)?),
                }
            }
            AttributeTarget::Constraint(c) => {
                let live = c.design == self.state().uid
                    && self
                        .state()
                        .assemblies
                        .sets
                        .get(&c.set)
                        .is_some_and(|s| s.constraints.iter().any(|x| x.id == c.id));
                if !live {
                    return Err(bad("the owner of the attributes is no longer valid"));
                }
                StoredOwner::Constraint(c.set, c.id)
            }
        })
    }

    /// The target of a stored owner, when the owner is still there.
    fn owner_target(&self, owner: &StoredOwner) -> Option<AttributeTarget> {
        let state = self.state();
        match owner {
            StoredOwner::Design => Some(AttributeTarget::Design),
            StoredOwner::Component(i) => {
                let k = self.component_key(*i);
                self.component_index(k)
                    .ok()
                    .map(|_| AttributeTarget::Component(k))
            }
            StoredOwner::Entry(i) => {
                let k = state.entry_key(*i);
                self.entry_index(k).ok().map(|_| AttributeTarget::Entry(k))
            }
            StoredOwner::Occurrence(i) => {
                let k = state.occurrence_key(*i);
                self.occurrence_index(k)
                    .ok()
                    .map(|_| AttributeTarget::Occurrence(k))
            }
            StoredOwner::JointOrigin(i) => (state.assemblies.kind(*i)
                == Some(AssemblyKind::JointOrigin))
            .then(|| AttributeTarget::JointOrigin(self.origin_key(*i))),
            StoredOwner::Assembly(i) => state
                .assemblies
                .kind(*i)
                .map(|_| AttributeTarget::Assembly(self.assembly_key(*i))),
            StoredOwner::ContactSet(i) => {
                state
                    .contacts
                    .sets
                    .contains_key(i)
                    .then_some(AttributeTarget::ContactSet(ContactSetKey {
                        design: state.uid,
                        index: *i,
                    }))
            }
            StoredOwner::Body(source, ordinal) => {
                let body = self.body_key(*source, *ordinal);
                self.body_check(body).ok()?;
                Some(AttributeTarget::Body(body))
            }
            StoredOwner::Topology(tag) => {
                let (source, ordinal, id, kind) = named_entity(tag)?;
                let body = self.body_key(source, ordinal);
                self.body_check(body).ok()?;
                Some(if kind == FACE {
                    AttributeTarget::Face { body, id }
                } else {
                    AttributeTarget::Edge { body, id }
                })
            }
            StoredOwner::Constraint(set, id) => state
                .assemblies
                .sets
                .get(set)
                .is_some_and(|s| s.constraints.iter().any(|x| x.id == *id))
                .then_some(AttributeTarget::Constraint(ConstraintKey {
                    design: state.uid,
                    set: *set,
                    id: *id,
                })),
            StoredOwner::Tracked { edge, tag } => {
                self.tracked_holders(*edge, tag).into_iter().next()
            }
        }
    }

    /// The naming tag the compute reported for a face or edge, when it tracks them.
    fn reported_tag(
        &self,
        body: BodyKey,
        edge: bool,
        id: u32,
    ) -> Option<&cw_pim::tags::GenericTagAttribDef> {
        self.state()
            .results
            .get(&body.source)?
            .naming
            .get(body.ordinal as usize)?
            .iter()
            .find(|n| n.edge == edge && n.id == id)
            .map(|n| &n.tag)
    }

    /// Every live face or edge whose reported naming tag matches a saved one, in body
    /// order and then in the order the compute reported them: the pieces of a split
    /// entity. The first is the parent; the rest are the other parents.
    fn tracked_holders(&self, edge: bool, saved: &[u8]) -> Vec<AttributeTarget> {
        let Some(wanted) = restored_tag(saved) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for b in self.state().bodies() {
            let Some(list) = self
                .state()
                .results
                .get(&b.source)
                .and_then(|r| r.naming.get(b.ordinal as usize))
            else {
                continue;
            };
            let body = self.body_key(b.source, b.ordinal);
            for n in list {
                if n.edge == edge && same_naming(&n.tag, &wanted) {
                    out.push(if edge {
                        AttributeTarget::Edge { body, id: n.id }
                    } else {
                        AttributeTarget::Face { body, id: n.id }
                    });
                }
            }
        }
        out
    }

    fn attribute_record(&self, k: AttributeKey) -> DesignResult<&AttributeRecord> {
        if k.design != self.state().uid {
            return Err(bad("the attribute belongs to another design"));
        }
        self.state()
            .attributes
            .items
            .iter()
            .find(|a| a.id == k.id)
            .ok_or_else(|| bad("the attribute was deleted"))
    }

    fn owned_attributes(&self, owner: &StoredOwner) -> impl Iterator<Item = &AttributeRecord> {
        let owner = owner.clone();
        self.state()
            .attributes
            .items
            .iter()
            .filter(move |a| same_owner(&a.owner, &owner))
    }

    /// `Attributes`: an object's attributes, in creation order (`count` and `item`).
    ///
    /// # Errors
    /// Code 3 for an owner that is no longer valid.
    pub fn attributes(&self, target: &AttributeTarget) -> DesignResult<Vec<AttributeKey>> {
        api(|| {
            let owner = self.stored_owner(target)?;
            Ok(self
                .owned_attributes(&owner)
                .map(|a| self.attribute_key(a.id))
                .collect())
        })
    }

    /// `Attributes.item`.
    ///
    /// # Errors
    /// Code 3 for an index out of range or an owner that is no longer valid.
    pub fn attribute_item(
        &self,
        target: &AttributeTarget,
        index: usize,
    ) -> DesignResult<AttributeKey> {
        api(|| {
            self.attributes(target)?
                .get(index)
                .copied()
                .ok_or_else(|| bad("the index is out of range"))
        })
    }

    /// `Attributes.itemByName(groupName, name)` (`None` when missing; empty names are
    /// looked up as given).
    ///
    /// # Errors
    /// Code 3 for an owner that is no longer valid.
    pub fn attribute_by_name(
        &self,
        target: &AttributeTarget,
        group: &str,
        name: &str,
    ) -> DesignResult<Option<AttributeKey>> {
        api(|| {
            let owner = self.stored_owner(target)?;
            Ok(self
                .owned_attributes(&owner)
                .find(|a| a.group == group && a.name == name)
                .map(|a| self.attribute_key(a.id)))
        })
    }

    /// `Attributes.itemsByGroup(groupName)`: an unknown or empty group gives none.
    ///
    /// # Errors
    /// Code 3 for an owner that is no longer valid.
    pub fn attributes_by_group(
        &self,
        target: &AttributeTarget,
        group: &str,
    ) -> DesignResult<Vec<AttributeKey>> {
        api(|| {
            let owner = self.stored_owner(target)?;
            Ok(self
                .owned_attributes(&owner)
                .filter(|a| a.group == group)
                .map(|a| self.attribute_key(a.id))
                .collect())
        })
    }

    /// `Attributes.groupNames`, each once, sorted (by UTF-16 code units).
    ///
    /// # Errors
    /// Code 3 for an owner that is no longer valid.
    pub fn attribute_group_names(&self, target: &AttributeTarget) -> DesignResult<Vec<String>> {
        api(|| {
            let owner = self.stored_owner(target)?;
            let mut out: Vec<String> = Vec::new();
            for a in self.owned_attributes(&owner) {
                if !out.contains(&a.group) {
                    out.push(a.group.clone());
                }
            }
            out.sort_by(|a, b| utf16_cmp(a, b));
            Ok(out)
        })
    }

    /// `Attributes.add(groupName, name, value)`: adds an attribute, or replaces the value
    /// of the one with the same group and name and returns it. There is no size limit on
    /// the value.
    ///
    /// # Errors
    /// Code 3 for an empty group name, an empty name or an owner that is no longer valid.
    pub fn add_attribute(
        &mut self,
        target: &AttributeTarget,
        group: &str,
        name: &str,
        value: &str,
    ) -> DesignResult<AttributeKey> {
        api(|| {
            if group.is_empty() {
                return Err(bad("the group name is empty"));
            }
            if name.is_empty() {
                return Err(bad("the name is empty"));
            }
            let owner = self.stored_owner(target)?;
            let existing = self
                .owned_attributes(&owner)
                .find(|a| a.group == group && a.name == name)
                .map(|a| a.id);
            let id = existing.unwrap_or(self.state().attributes.counter + 1);
            self.commit(
                "Add Attribute",
                true,
                vec![Op::Attribute(AttributeOp::Add {
                    owner,
                    group: group.to_owned(),
                    name: name.to_owned(),
                    value: value.to_owned(),
                })],
            )?;
            Ok(self.attribute_key(id))
        })
    }

    /// `Attribute.groupName`.
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn attribute_group_name(&self, k: AttributeKey) -> DesignResult<String> {
        api(|| Ok(self.attribute_record(k)?.group.clone()))
    }

    /// `Attribute.name`.
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn attribute_name(&self, k: AttributeKey) -> DesignResult<String> {
        api(|| Ok(self.attribute_record(k)?.name.clone()))
    }

    /// `Attribute.value`.
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn attribute_value(&self, k: AttributeKey) -> DesignResult<String> {
        api(|| Ok(self.attribute_record(k)?.value.clone()))
    }

    /// Sets `Attribute.value`.
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn set_attribute_value(&mut self, k: AttributeKey, value: &str) -> DesignResult<bool> {
        api(|| {
            self.attribute_record(k)?;
            self.commit(
                "Edit Attribute",
                true,
                vec![Op::Attribute(AttributeOp::SetValue(k.id, value.to_owned()))],
            )?;
            Ok(true)
        })
    }

    /// `Attribute.deleteMe`.
    ///
    /// # Errors
    /// Code 3 for an attribute already deleted.
    pub fn delete_attribute(&mut self, k: AttributeKey) -> DesignResult<bool> {
        api(|| {
            self.attribute_record(k)?;
            self.commit(
                "Delete Attribute",
                true,
                vec![Op::Attribute(AttributeOp::Delete(k.id))],
            )?;
            Ok(true)
        })
    }

    /// `Attribute.parent`: the owner, or `None` while the owner is gone (deleted or
    /// rolled back past).
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn attribute_parent(&self, k: AttributeKey) -> DesignResult<Option<AttributeTarget>> {
        api(|| {
            let owner = self.attribute_record(k)?.owner.clone();
            Ok(self.owner_target(&owner))
        })
    }

    /// `Attribute.otherParents`: the other pieces of a split face or edge, after the
    /// parent. Other owners do not split, so their list is empty.
    ///
    /// # Errors
    /// Code 3 for a deleted attribute.
    pub fn attribute_other_parents(&self, k: AttributeKey) -> DesignResult<Vec<AttributeTarget>> {
        api(|| {
            Ok(match &self.attribute_record(k)?.owner {
                StoredOwner::Tracked { edge, tag } => self
                    .tracked_holders(*edge, tag)
                    .into_iter()
                    .skip(1)
                    .collect(),
                _ => Vec::new(),
            })
        })
    }

    /// `Product.findAttributes(groupName, attributeName)`: the attributes of the objects
    /// inside the design whose group and name match, ordered by group, then name (each by
    /// UTF-16 code units), then creation.
    ///
    /// # Errors
    /// Code 3 for an invalid regular expression.
    pub fn find_attributes(&self, group: &str, name: &str) -> DesignResult<Vec<AttributeKey>> {
        api(|| {
            let (gp, np) = (Pattern::parse(group)?, Pattern::parse(name)?);
            let mut found: Vec<&AttributeRecord> = Vec::new();
            for a in &self.state().attributes.items {
                if a.owner != StoredOwner::Design && gp.matches(&a.group)? && np.matches(&a.name)? {
                    found.push(a);
                }
            }
            found.sort_by(|a, b| {
                utf16_cmp(&a.group, &b.group)
                    .then_with(|| utf16_cmp(&a.name, &b.name))
                    .then(a.id.cmp(&b.id))
            });
            Ok(found
                .into_iter()
                .map(|a| self.attribute_key(a.id))
                .collect())
        })
    }

    /// An object's entity value under `key`, when it has one.
    ///
    /// # Errors
    /// Code 3 for an object that is no longer valid.
    pub fn entity_value(
        &self,
        target: &AttributeTarget,
        key: &str,
    ) -> DesignResult<Option<String>> {
        api(|| {
            let owner = self.stored_owner(target)?;
            Ok(self
                .state()
                .attributes
                .values
                .iter()
                .find(|v| v.key == key && same_owner(&v.owner, &owner))
                .map(|v| v.value.clone()))
        })
    }

    /// Sets an object's entity value under `key` (`None` removes it), as one undo step
    /// named `label`. Nothing is committed when the value would not change.
    ///
    /// # Errors
    /// Code 3 for an object that is no longer valid or an empty key.
    pub fn set_entity_value(
        &mut self,
        label: &str,
        target: &AttributeTarget,
        key: &str,
        value: Option<&str>,
    ) -> DesignResult<()> {
        api(|| {
            if key.is_empty() {
                return Err(bad("the key is empty"));
            }
            let owner = self.stored_owner(target)?;
            let stored = self
                .state()
                .attributes
                .values
                .iter()
                .find(|v| v.key == key && same_owner(&v.owner, &owner))
                .map(|v| v.value.as_str());
            if stored == value {
                return Ok(());
            }
            self.commit(
                label,
                true,
                vec![Op::Attribute(AttributeOp::SetEntityValue {
                    owner,
                    key: key.to_owned(),
                    value: value.map(str::to_owned),
                })],
            )
        })
    }

    /// The live objects holding an entity value under `key`, in the order the values were
    /// first set; a tracked face or edge that was split is held by each of its pieces.
    #[must_use]
    pub fn entity_value_holders(&self, key: &str) -> Vec<AttributeTarget> {
        let mut found = Vec::new();
        for v in self
            .state()
            .attributes
            .values
            .iter()
            .filter(|v| v.key == key)
        {
            match &v.owner {
                StoredOwner::Tracked { edge, tag } => {
                    found.extend(self.tracked_holders(*edge, tag));
                }
                owner => found.extend(self.owner_target(owner)),
            }
        }
        found
    }
}

/// Whether two stored owners name the same object: equal, or tracked tags that name the
/// same entity.
fn same_owner(a: &StoredOwner, b: &StoredOwner) -> bool {
    match (a, b) {
        (
            StoredOwner::Tracked { edge: e1, tag: t1 },
            StoredOwner::Tracked { edge: e2, tag: t2 },
        ) => {
            e1 == e2
                && (t1 == t2
                    || matches!(
                        (restored_tag(t1), restored_tag(t2)),
                        (Some(x), Some(y)) if same_naming(&x, &y)
                    ))
        }
        (a, b) => a == b,
    }
}

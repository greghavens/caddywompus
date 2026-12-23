//! The duplicate-tag manager: while it is active it keeps every naming tag registered
//! through splits, copies, edits and rolls, grouped by naming information, and on request
//! makes the tags that share their naming information distinct again by giving the first
//! entry of each a fresh random secondary id.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::match_context::TagInfoKey;
use crate::tag_info::TagInfo;
use crate::tags::GenericTagAttribDef;
use crate::topology::{AttributeSet, EntityId, TagNotifications};

thread_local! {
    /// The state of the C runtime's random number generator; each thread starts at 1.
    static RAND_STATE: Cell<u32> = const { Cell::new(1) };
}

/// The C runtime's `rand`: the next number from 0 to 32767 of this thread's sequence.
pub fn crt_rand() -> i32 {
    RAND_STATE.with(|s| {
        let next = s.get().wrapping_mul(214_013).wrapping_add(2_531_011);
        s.set(next);
        ((next >> 16) & 0x7fff) as i32
    })
}

/// The C runtime's `srand`: restarts this thread's sequence from `seed`.
pub fn crt_srand(seed: u32) {
    RAND_STATE.with(|s| s.set(seed));
}

/// Where the manager finds the attributes of an entity to edit.
pub trait AttributeStore {
    /// The attributes on `entity`, if it has any.
    fn attributes_mut(&mut self, entity: EntityId) -> Option<&mut AttributeSet>;
}

impl AttributeStore for BTreeMap<EntityId, AttributeSet> {
    fn attributes_mut(&mut self, entity: EntityId) -> Option<&mut AttributeSet> {
        self.get_mut(&entity)
    }
}

impl AttributeStore for HashMap<EntityId, AttributeSet> {
    fn attributes_mut(&mut self, entity: EntityId) -> Option<&mut AttributeSet> {
        self.get_mut(&entity)
    }
}

/// The registry of naming tags the manager watches.
#[derive(Clone, Debug, Default)]
pub struct DuplicateTagManager {
    /// The registered entities for each naming information.
    by_info: BTreeMap<TagInfoKey, BTreeSet<EntityId>>,
    /// Whether registrations are taken.
    active: bool,
    /// Every registered entity still in the model.
    all: BTreeSet<EntityId>,
}

impl DuplicateTagManager {
    /// An inactive manager with nothing registered.
    pub fn new() -> Self {
        Self::default()
    }

    /// Forgets everything registered and turns registration on or off.
    pub fn activate_tag_manager(&mut self, on: bool) {
        self.by_info.clear();
        self.all.clear();
        self.active = on;
    }

    /// Whether registrations are taken.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Registers `entity` with its naming tag `tag`, when active.
    pub fn register(&mut self, entity: EntityId, tag: &GenericTagAttribDef) {
        if !self.active {
            return;
        }
        self.all.insert(entity);
        self.by_info
            .entry(TagInfoKey(tag.tag_info.clone()))
            .or_default()
            .insert(entity);
    }

    /// Takes `entity`, whose naming tag is now `tag`, out of the registry, when active.
    pub fn unregister(&mut self, entity: EntityId, tag: &GenericTagAttribDef) {
        if !self.active {
            return;
        }
        self.all.remove(&entity);
        if let Some(set) = self.by_info.get_mut(&TagInfoKey(tag.tag_info.clone())) {
            set.remove(&entity);
        }
    }

    /// For each naming information registered for more than one entity, in the order of
    /// naming information: the information and those of its entities still in the model.
    pub fn duplicates(&self) -> Vec<(TagInfo, BTreeSet<EntityId>)> {
        let mut groups = Vec::new();
        for (info, set) in &self.by_info {
            if set.len() > 1 {
                let live: BTreeSet<EntityId> = set
                    .iter()
                    .copied()
                    .filter(|e| self.all.contains(e))
                    .collect();
                groups.push((info.0.clone(), live));
            }
        }
        groups
    }

    /// When active: turns registration off, then gives the naming tag of every entity in
    /// each group of duplicates a fresh random secondary id on its first entry, keeping the
    /// other entries, and puts it back on the entity as an edit (reported to `notify`).
    pub fn manage_dupicate_tags(
        &mut self,
        store: &mut dyn AttributeStore,
        mut notify: Option<&mut dyn TagNotifications>,
    ) {
        if !self.active {
            return;
        }
        self.active = false;
        for (_, set) in self.duplicates() {
            if set.len() < 2 {
                continue;
            }
            for entity in set {
                let Some(attrs) = store.attributes_mut(entity) else {
                    continue;
                };
                let Some(old) = attrs.naming() else {
                    continue;
                };
                let mut new = old.clone();
                let entries = new.tag_info.get_tag_data_list();
                new.tag_info.empty_tag_data();
                for (i, mut entry) in entries.into_iter().enumerate() {
                    if i == 0 {
                        entry.set_secondary_id(crt_rand());
                    }
                    new.tag_info.add_tag_data(entry, true);
                }
                attrs.reset_def_for_edit(entity, new, notify.as_deref_mut());
            }
        }
    }
}

impl TagNotifications for DuplicateTagManager {
    fn naming_registered(&mut self, entity: EntityId, tag: &GenericTagAttribDef) {
        self.register(entity, tag);
    }

    fn naming_unregistered(&mut self, entity: EntityId, tag: &GenericTagAttribDef) {
        self.unregister(entity, tag);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::{CustomAttribute, TagData};
    use crate::topology::{Duplication, NamingLookup};

    fn naming(primary: &str) -> GenericTagAttribDef {
        GenericTagAttribDef {
            tag_info: vec![
                TagData::new(primary.as_bytes(), 0, vec![1], 0),
                TagData::new(b"second", 0, vec![2], 0),
            ]
            .into(),
            ..GenericTagAttribDef::default()
        }
    }

    fn with_naming(primary: &str) -> AttributeSet {
        let mut set = AttributeSet::new();
        set.attributes
            .push(CustomAttribute::GenericTag(naming(primary)));
        set
    }

    #[test]
    fn the_runtime_sequence_starts_like_the_c_runtime() {
        crt_srand(1);
        assert_eq!([crt_rand(), crt_rand(), crt_rand()], [41, 18467, 6334]);
        crt_srand(1);
        assert_eq!(crt_rand(), 41);
    }

    #[test]
    fn an_inactive_manager_takes_no_registrations() {
        let mut m = DuplicateTagManager::new();
        m.register(1, &naming("a"));
        assert!(m.duplicates().is_empty());
        m.activate_tag_manager(true);
        m.register(1, &naming("a"));
        m.register(2, &naming("a"));
        assert_eq!(m.duplicates()[0].1.len(), 2);
        m.activate_tag_manager(true);
        assert!(m.duplicates().is_empty());
    }

    #[test]
    fn a_split_makes_duplicates_that_are_made_distinct() {
        crt_srand(1);
        let mut store = BTreeMap::new();
        store.insert(1, with_naming("a"));
        let mut manager = DuplicateTagManager::new();
        manager.activate_tag_manager(true);
        let copy = store[&1].split_owner(1, 2, Duplication::Split, Some(&mut manager));
        store.insert(2, copy);
        assert_eq!(manager.duplicates()[0].1.len(), 2);
        let mut lookup = NamingLookup::new();
        manager.manage_dupicate_tags(&mut store, Some(&mut lookup));
        assert!(!manager.is_active());
        let first = store[&1].naming().unwrap();
        let second = store[&2].naming().unwrap();
        assert_eq!(first.tag_info[0].secondary_id, 41);
        assert_eq!(second.tag_info[0].secondary_id, 18467);
        // The other entries are kept as they were.
        assert_eq!(first.tag_info[1].secondary_id, 0);
        assert_eq!(first.tag_info.get_number_of_tag_data(), 2);
        // The edits are reported as new registrations.
        assert!(lookup.contains(1) && lookup.contains(2));
        // Asked again, nothing happens: the manager is off.
        manager.manage_dupicate_tags(&mut store, None);
        assert_eq!(store[&1].naming().unwrap().tag_info[0].secondary_id, 41);
    }

    #[test]
    fn a_lost_owner_is_no_longer_a_duplicate() {
        let mut manager = DuplicateTagManager::new();
        manager.activate_tag_manager(true);
        let a = with_naming("a");
        let copy = a.split_owner(1, 2, Duplication::Split, Some(&mut manager));
        // Once the copy is gone, only one tag has that naming information.
        copy.lose_owner(2, Some(&mut manager));
        assert!(manager.duplicates().is_empty());
        let mut store = BTreeMap::new();
        store.insert(1, a);
        manager.manage_dupicate_tags(&mut store, None);
        assert_eq!(store[&1].naming().unwrap().tag_info[0].secondary_id, 0);
    }
}

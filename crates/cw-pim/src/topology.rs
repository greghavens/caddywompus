//! What happens to tags when the modeling kernel changes topology, and the operations that
//! put material and pattern tags on faces.
//!
//! The feature-face, pattern and material tags stay as they are through local operations,
//! transforms and replacement of the underlying geometry; only splitting, merging, losing an
//! owner and rolling history change them. The rules below act on the attributes of one
//! entity ([`AttributeSet`]). Naming tags follow the kernel's naming framework, whose only
//! rule here is the quick-lookup table kept across roll back and roll forward
//! ([`NamingLookup`]).

use std::collections::HashMap;

use crate::tags::{
    CustomAttribute, GenericTagAttribDef, MaterialAttribDef, PATTERN_ATTRIB_DEF_NEW_VERSION,
    PatternAttribDef, PatternEntry,
};

/// An entity (face, edge or body) of a body file.
pub type EntityId = u64;

/// Receivers of the material tag notifications. The most recently installed receiver is
/// the only one notified.
pub trait MaterialCallbacks {
    /// A material tag appeared: on restore, copy (with no entity), roll forward, create and
    /// when a body's faces are registered.
    fn appeared(&mut self, entity: Option<EntityId>, guid: &str);
    /// A material tag went away: on roll back and when its owner is lost.
    fn went_away(&mut self, entity: EntityId, guid: &str);
}

/// The kind of history roll the kernel reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Roll {
    /// Roll back (code 0).
    Back,
    /// Replacement by another state of the entity (code 1).
    Replace,
    /// Roll forward (code 2).
    Forward,
}

impl Roll {
    /// The roll for a kernel code; `None` for any other code.
    pub fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::Back),
            1 => Some(Self::Replace),
            2 => Some(Self::Forward),
            _ => None,
        }
    }
}

/// The custom attributes on one entity, in attachment order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AttributeSet {
    /// The attributes.
    pub attributes: Vec<CustomAttribute>,
}

impl AttributeSet {
    /// An empty set.
    pub fn new() -> Self {
        Self::default()
    }

    fn position(&self, pred: impl Fn(&CustomAttribute) -> bool) -> Option<usize> {
        self.attributes.iter().position(pred)
    }

    fn feature_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Feature(_)))
    }

    fn pattern_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Pattern(_)))
    }

    fn material_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Material(_)))
    }

    /// The first pattern tag.
    pub fn pattern(&self) -> Option<&PatternAttribDef> {
        self.attributes.iter().find_map(|a| match a {
            CustomAttribute::Pattern(p) => Some(p),
            _ => None,
        })
    }

    /// The first material tag.
    pub fn material(&self) -> Option<&MaterialAttribDef> {
        self.attributes.iter().find_map(|a| match a {
            CustomAttribute::Material(m) => Some(m),
            _ => None,
        })
    }

    /// The GUID of the first material tag.
    pub fn material_guid(&self) -> Option<&str> {
        self.material().and_then(|m| m.guid.as_deref())
    }

    /// Whether the entity has a material tag and, when `guid` is given, whether the first
    /// tag's GUID equals it exactly (case-sensitive).
    pub fn has_material(&self, guid: Option<&str>) -> bool {
        match (self.material(), guid) {
            (None, _) => false,
            (Some(_), None) => true,
            (Some(m), Some(g)) => m.guid.as_deref() == Some(g),
        }
    }

    /// Splitting or copying the owner: the new owner gets identical copies of the
    /// feature-face, pattern and material tags (each its own copy). The material receiver
    /// is told a tag appeared, with no entity.
    pub fn split_owner(&self, callbacks: Option<&mut dyn MaterialCallbacks>) -> AttributeSet {
        let copies: Vec<CustomAttribute> = self
            .attributes
            .iter()
            .filter(|a| {
                matches!(
                    a,
                    CustomAttribute::Feature(_)
                        | CustomAttribute::Pattern(_)
                        | CustomAttribute::Material(_)
                )
            })
            .cloned()
            .collect();
        if let Some(cb) = callbacks {
            for a in &copies {
                if let CustomAttribute::Material(m) = a {
                    cb.appeared(None, m.guid.as_deref().unwrap_or(""));
                }
            }
        }
        AttributeSet { attributes: copies }
    }

    /// Merging this (dying) entity into `survivor`. Nothing happens unless the kernel
    /// marks the merge as one that carries attributes (`carries_attributes`). Then a
    /// feature-face or material tag moves to the survivor when it has none of that kind and
    /// is dropped otherwise; a pattern tag moves when the survivor has none, and otherwise
    /// the entries merge: occurrence ids of an existing pattern id are merged without
    /// duplicates and new pattern ids are added.
    pub fn merge_owner_into(&mut self, survivor: &mut AttributeSet, carries_attributes: bool) {
        if !carries_attributes {
            return;
        }
        let mut kept = Vec::new();
        for attribute in std::mem::take(&mut self.attributes) {
            match attribute {
                CustomAttribute::Feature(_) => {
                    if survivor.feature_index().is_none() {
                        survivor.attributes.push(attribute);
                    }
                }
                CustomAttribute::Material(_) => {
                    if survivor.material_index().is_none() {
                        survivor.attributes.push(attribute);
                    }
                }
                CustomAttribute::Pattern(dying) => match survivor.pattern_index() {
                    None => survivor.attributes.push(CustomAttribute::Pattern(dying)),
                    Some(i) => {
                        let CustomAttribute::Pattern(target) = &mut survivor.attributes[i] else {
                            unreachable!("index found by kind");
                        };
                        for entry in dying.entries() {
                            match target.entry_mut(entry.pattern_id) {
                                Some(existing) => {
                                    for id in &entry.occurrence_ids {
                                        existing.merge_occurrence_id(*id);
                                    }
                                }
                                None => {
                                    target.insert_if_absent(entry.clone());
                                }
                            }
                        }
                    }
                },
                other => kept.push(other),
            }
        }
        self.attributes = kept;
    }

    /// Losing the owner: the material receiver is told each material tag went away. The
    /// feature-face and pattern tags change nothing persistent.
    pub fn lose_owner(&self, entity: EntityId, callbacks: Option<&mut dyn MaterialCallbacks>) {
        if let Some(cb) = callbacks {
            for a in &self.attributes {
                if let CustomAttribute::Material(m) = a {
                    cb.went_away(entity, m.guid.as_deref().unwrap_or(""));
                }
            }
        }
    }

    /// A history roll for this entity's material tags: roll back reports them gone, roll
    /// forward reports them appeared, replacement does nothing. An unknown roll code is
    /// refused (returns false); the feature-face and pattern tags accept every roll.
    pub fn roll_notify(
        &self,
        entity: EntityId,
        roll_code: i32,
        callbacks: Option<&mut dyn MaterialCallbacks>,
    ) -> bool {
        let has_material = self.material_index().is_some();
        let Some(roll) = Roll::from_code(roll_code) else {
            return !has_material;
        };
        if let Some(cb) = callbacks {
            for a in &self.attributes {
                if let CustomAttribute::Material(m) = a {
                    let guid = m.guid.as_deref().unwrap_or("");
                    match roll {
                        Roll::Back => cb.went_away(entity, guid),
                        Roll::Forward => cb.appeared(Some(entity), guid),
                        Roll::Replace => {}
                    }
                }
            }
        }
        true
    }

    /// Puts a material on a face: removes every material tag, then attaches one holding
    /// `guid`, and tells the receiver it appeared.
    pub fn create_material(
        &mut self,
        entity: EntityId,
        guid: &str,
        callbacks: Option<&mut dyn MaterialCallbacks>,
    ) {
        self.attributes
            .retain(|a| !matches!(a, CustomAttribute::Material(_)));
        self.attributes
            .push(CustomAttribute::Material(MaterialAttribDef::new(guid)));
        if let Some(cb) = callbacks {
            cb.appeared(Some(entity), guid);
        }
    }

    /// Changes a face's material: edits the first material tag in place (keeping its place
    /// for undo), or behaves like [`create_material`](Self::create_material) when there is
    /// none.
    pub fn update_material(
        &mut self,
        entity: EntityId,
        guid: &str,
        callbacks: Option<&mut dyn MaterialCallbacks>,
    ) {
        match self.material_index() {
            Some(i) => {
                self.attributes[i] = CustomAttribute::Material(MaterialAttribDef::new(guid));
            }
            None => self.create_material(entity, guid, callbacks),
        }
    }

    /// Removes the first material tag; returns whether one was removed.
    pub fn strip_material(&mut self) -> bool {
        match self.material_index() {
            Some(i) => {
                self.attributes.remove(i);
                true
            }
            None => false,
        }
    }

    /// Tags a face as a pattern instance. Without a pattern tag, a new one at the creation
    /// version gets the pattern type and one entry. With one, an existing entry for the
    /// pattern id has its occurrences replaced by the single `occurrence` and its face
    /// association overwritten; otherwise a new entry is added. Other entries are kept.
    pub fn tag_pattern_face(
        &mut self,
        pattern_id: i32,
        pattern_type: i32,
        occurrence: i32,
        face_association_id: i32,
    ) {
        let entry = PatternEntry {
            pattern_id,
            face_association_id,
            occurrence_ids: vec![occurrence],
        };
        match self.pattern_index() {
            None => {
                let mut def = PatternAttribDef::new(PATTERN_ATTRIB_DEF_NEW_VERSION);
                def.pattern_type = pattern_type;
                def.insert_if_absent(entry);
                self.attributes.push(CustomAttribute::Pattern(def));
            }
            Some(i) => {
                let CustomAttribute::Pattern(def) = &mut self.attributes[i] else {
                    unreachable!("index found by kind");
                };
                match def.entry_mut(pattern_id) {
                    Some(existing) => {
                        existing.set_occurrence_id(occurrence);
                        existing.face_association_id = face_association_id;
                    }
                    None => {
                        def.insert_if_absent(entry);
                    }
                }
            }
        }
    }
}

/// The faces of a body that carry any material tag, in face order.
pub fn faces_with_any_material<'a>(
    faces: impl IntoIterator<Item = (EntityId, &'a AttributeSet)>,
) -> Vec<EntityId> {
    faces
        .into_iter()
        .filter(|(_, a)| a.material().is_some())
        .map(|(id, _)| id)
        .collect()
}

/// The faces of a body whose first material tag holds exactly `guid`, in face order.
pub fn faces_with_material<'a>(
    faces: impl IntoIterator<Item = (EntityId, &'a AttributeSet)>,
    guid: &str,
) -> Vec<EntityId> {
    faces
        .into_iter()
        .filter(|(_, a)| a.material_guid() == Some(guid))
        .map(|(id, _)| id)
        .collect()
}

/// Tells the receiver about every material-tagged face of a body.
pub fn register_body_faces<'a>(
    faces: impl IntoIterator<Item = (EntityId, &'a AttributeSet)>,
    callbacks: &mut dyn MaterialCallbacks,
) {
    for (id, attributes) in faces {
        if let Some(guid) = attributes.material_guid() {
            callbacks.appeared(Some(id), guid);
        }
    }
}

/// The quick-lookup table of naming tags, kept in step with history rolls.
#[derive(Clone, Debug, Default)]
pub struct NamingLookup {
    table: HashMap<EntityId, GenericTagAttribDef>,
}

impl NamingLookup {
    /// An empty table.
    pub fn new() -> Self {
        Self::default()
    }

    /// The naming tag registered for an entity.
    pub fn get(&self, entity: EntityId) -> Option<&GenericTagAttribDef> {
        self.table.get(&entity)
    }

    /// The number of registered entities.
    pub fn len(&self) -> usize {
        self.table.len()
    }

    /// Whether the table is empty.
    pub fn is_empty(&self) -> bool {
        self.table.is_empty()
    }

    /// Applies a roll: roll back removes the entity; replacement removes it and registers it
    /// again with the other state's tag; roll forward registers it with `tag`. Any other
    /// code leaves the table unchanged.
    pub fn roll_notify(
        &mut self,
        entity: EntityId,
        roll_code: i32,
        tag: &GenericTagAttribDef,
        other_state_tag: Option<&GenericTagAttribDef>,
    ) {
        match Roll::from_code(roll_code) {
            Some(Roll::Back) => {
                self.table.remove(&entity);
            }
            Some(Roll::Replace) => {
                self.table.remove(&entity);
                if let Some(other) = other_state_tag {
                    self.table.insert(entity, other.clone());
                }
            }
            Some(Roll::Forward) => {
                self.table.insert(entity, tag.clone());
            }
            None => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::{FeatureAttribDef, FeatureData, FeaturePayload, TagData};

    #[derive(Default)]
    struct Log(Vec<String>);

    impl MaterialCallbacks for Log {
        fn appeared(&mut self, entity: Option<EntityId>, guid: &str) {
            self.0.push(format!("+{entity:?}:{guid}"));
        }
        fn went_away(&mut self, entity: EntityId, guid: &str) {
            self.0.push(format!("-{entity}:{guid}"));
        }
    }

    fn feature(id: i32) -> CustomAttribute {
        CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::Feature(
            FeatureData::new(id, 1, 4, 1),
        )))
    }

    fn naming(id: &str) -> GenericTagAttribDef {
        GenericTagAttribDef {
            tag_info: vec![TagData {
                primary_id: id.into(),
                ..Default::default()
            }],
            ..Default::default()
        }
    }

    fn pattern_set(entries: &[(i32, i32, &[i32])]) -> AttributeSet {
        let mut def = PatternAttribDef::new(1);
        def.pattern_type = 0x400;
        for (pid, assoc, occ) in entries {
            def.insert_if_absent(PatternEntry {
                pattern_id: *pid,
                face_association_id: *assoc,
                occurrence_ids: occ.to_vec(),
            });
        }
        AttributeSet {
            attributes: vec![CustomAttribute::Pattern(def)],
        }
    }

    #[test]
    fn split_copies_the_three_fusion_tags_and_reports_material_without_entity() {
        let mut source = pattern_set(&[(1, 2, &[3])]);
        source.attributes.push(feature(7));
        source
            .attributes
            .push(CustomAttribute::GenericTag(naming("4")));
        source.create_material(9, "M1", None);
        let mut log = Log::default();
        let copy = source.split_owner(Some(&mut log));
        assert_eq!(copy.attributes.len(), 3);
        assert_eq!(copy.material_guid(), Some("M1"));
        assert_eq!(copy.pattern(), source.pattern());
        assert_eq!(log.0, vec!["+None:M1"]);
    }

    #[test]
    fn merge_moves_into_an_untagged_survivor_and_drops_otherwise() {
        let mut dying = AttributeSet {
            attributes: vec![feature(1)],
        };
        dying.create_material(1, "A", None);
        let mut empty = AttributeSet::new();
        dying.clone().merge_owner_into(&mut empty, true);
        assert_eq!(empty.attributes.len(), 2);

        let mut tagged = AttributeSet {
            attributes: vec![feature(2)],
        };
        tagged.create_material(2, "B", None);
        let before = tagged.clone();
        dying.merge_owner_into(&mut tagged, true);
        assert_eq!(tagged, before);
        assert!(dying.attributes.is_empty());
    }

    #[test]
    fn merge_without_the_carry_flag_does_nothing() {
        let mut dying = AttributeSet {
            attributes: vec![feature(1)],
        };
        let mut survivor = AttributeSet::new();
        dying.merge_owner_into(&mut survivor, false);
        assert!(survivor.attributes.is_empty());
        assert_eq!(dying.attributes.len(), 1);
    }

    #[test]
    fn merging_pattern_tags_merges_entries() {
        let mut dying = pattern_set(&[(1, 5, &[3, 4]), (2, 6, &[8])]);
        let mut survivor = pattern_set(&[(1, 9, &[4, 1])]);
        dying.merge_owner_into(&mut survivor, true);
        let p = survivor.pattern().unwrap();
        assert_eq!(p.entry(1).unwrap().occurrence_ids, vec![4, 1, 3]);
        assert_eq!(p.face_association_id(1), Some(9));
        assert_eq!(p.entry(2).unwrap().occurrence_ids, vec![8]);
    }

    #[test]
    fn lose_owner_and_rolls_report_material_changes() {
        let mut face = AttributeSet::new();
        face.create_material(5, "M", None);
        let mut log = Log::default();
        face.lose_owner(5, Some(&mut log));
        assert!(face.roll_notify(5, 0, Some(&mut log)));
        assert!(face.roll_notify(5, 1, Some(&mut log)));
        assert!(face.roll_notify(5, 2, Some(&mut log)));
        assert!(!face.roll_notify(5, 7, Some(&mut log)));
        assert_eq!(log.0, vec!["-5:M", "-5:M", "+Some(5):M"]);
        // Without a material tag every roll is accepted.
        assert!(AttributeSet::new().roll_notify(5, 7, None));
    }

    #[test]
    fn material_create_update_strip_and_queries() {
        let mut face = AttributeSet {
            attributes: vec![feature(1)],
        };
        let mut log = Log::default();
        face.create_material(3, "A", Some(&mut log));
        face.attributes
            .push(CustomAttribute::Material(MaterialAttribDef::new("B")));
        face.create_material(3, "C", Some(&mut log));
        assert_eq!(face.attributes.len(), 2);
        assert_eq!(face.material_guid(), Some("C"));
        face.update_material(3, "D", Some(&mut log));
        assert_eq!(face.material_guid(), Some("D"));
        assert_eq!(log.0, vec!["+Some(3):A", "+Some(3):C"]);
        assert!(face.has_material(None));
        assert!(face.has_material(Some("D")));
        assert!(!face.has_material(Some("d")));
        assert!(face.strip_material());
        assert!(!face.strip_material());
        let mut bare = AttributeSet::new();
        bare.update_material(4, "E", Some(&mut log));
        assert_eq!(bare.material_guid(), Some("E"));
        assert_eq!(log.0.last().unwrap(), "+Some(4):E");
    }

    #[test]
    fn body_face_material_searches() {
        let mut a = AttributeSet::new();
        a.create_material(1, "X", None);
        let b = AttributeSet::new();
        let mut c = AttributeSet::new();
        c.create_material(3, "Y", None);
        let faces = [(1, &a), (2, &b), (3, &c)];
        assert_eq!(faces_with_any_material(faces), vec![1, 3]);
        assert_eq!(faces_with_material(faces, "Y"), vec![3]);
        let mut log = Log::default();
        register_body_faces(faces, &mut log);
        assert_eq!(log.0, vec!["+Some(1):X", "+Some(3):Y"]);
    }

    #[test]
    fn tagging_pattern_faces_creates_then_retags() {
        let mut face = AttributeSet::new();
        face.tag_pattern_face(1, 0x800, 3, 7);
        let p = face.pattern().unwrap();
        assert_eq!(p.version, 1);
        assert_eq!(p.pattern_type, 0x800);
        assert_eq!(p.entry(1).unwrap().occurrence_ids, vec![3]);

        let mut retag = pattern_set(&[(1, 7, &[3, 4]), (2, 1, &[9])]);
        retag.tag_pattern_face(1, 0x800, 5, 8);
        retag.tag_pattern_face(4, 0x800, 6, 2);
        let p = retag.pattern().unwrap();
        assert_eq!(p.pattern_type, 0x400);
        assert_eq!(p.entry(1).unwrap().occurrence_ids, vec![5]);
        assert_eq!(p.face_association_id(1), Some(8));
        assert_eq!(p.entry(2).unwrap().occurrence_ids, vec![9]);
        assert_eq!(p.entry(4).unwrap().occurrence_ids, vec![6]);
    }

    #[test]
    fn naming_lookup_follows_rolls() {
        let mut table = NamingLookup::new();
        table.roll_notify(1, 2, &naming("a"), None);
        assert_eq!(table.get(1).unwrap().tag_info[0].primary_id, "a");
        table.roll_notify(1, 1, &naming("a"), Some(&naming("b")));
        assert_eq!(table.get(1).unwrap().tag_info[0].primary_id, "b");
        table.roll_notify(1, 9, &naming("c"), None);
        assert_eq!(table.len(), 1);
        table.roll_notify(1, 0, &naming("b"), None);
        assert!(table.is_empty());
    }
}

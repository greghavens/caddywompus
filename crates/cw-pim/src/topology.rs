//! What happens to tags when the modeling kernel changes topology, and the operations that
//! put material and pattern tags on faces.
//!
//! The tags stay as they are through local operations, transforms and replacement of the
//! underlying geometry; only splitting or copying, merging, losing an owner and rolling
//! history change them. The rules below act on the attributes of one entity
//! ([`AttributeSet`]) and report what happened to an installed receiver
//! ([`TagNotifications`]): material tags, naming tags (the quick-lookup table, of which
//! [`NamingLookup`] is a plain implementation) and tracked tags.

use std::collections::{BTreeMap, HashMap};

use crate::tags::{
    AssociationAttribDef, CustomAttribute, GenericTagAttribDef, MaterialAttribDef,
    PATTERN_ATTRIB_DEF_NEW_VERSION, PatternAttribDef, PatternEntry, TagData, TimestampAttribDef,
    TrackedAttribDef,
};

/// An entity (face, edge or body) of a body file.
pub type EntityId = u64;

/// The receiver of tag notifications. Every method does nothing by default; with no
/// receiver installed nothing is reported.
pub trait TagNotifications {
    /// A material tag appeared: on restore, split or copy (with no entity), roll forward,
    /// create and when a body's faces are registered. `guid` is the tag's GUID, `None` when
    /// cleared.
    fn material_appeared(&mut self, _entity: Option<EntityId>, _guid: Option<&[u8]>) {}
    /// A material tag went away: on roll back and when its owner is lost.
    fn material_went_away(&mut self, _entity: EntityId, _guid: Option<&[u8]>) {}
    /// A naming tag was registered for an entity. The definition is absent when the
    /// registration comes from a roll forward.
    fn naming_added(&mut self, _entity: EntityId, _tag: Option<&GenericTagAttribDef>) {}
    /// An entity's naming tag was unregistered.
    fn naming_removed(&mut self, _entity: EntityId) {}
    /// An entity's naming tag joined the duplicate-tag registry, with `tag` as it is now.
    fn naming_registered(&mut self, _entity: EntityId, _tag: &GenericTagAttribDef) {}
    /// An entity's naming tag left the duplicate-tag registry, with `tag` as it is now.
    fn naming_unregistered(&mut self, _entity: EntityId, _tag: &GenericTagAttribDef) {}
    /// A tracked tag appeared; `entity` is absent on split, copy and merge.
    fn tracked_appeared(&mut self, _tag_id: i32, _entity: Option<EntityId>) {}
    /// A tracked tag went away (lose owner and roll back).
    fn tracked_gone(&mut self, _tag_id: i32, _entity: EntityId) {}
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

/// Whether a topology change copies an owner or splits it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Duplication {
    /// The owner is split in two.
    Split,
    /// The owner is copied. `copy_tracked` is the process-wide switch that lets tracked
    /// tags travel with a copy.
    Copy {
        /// Whether tracked tags are copied.
        copy_tracked: bool,
    },
}

/// Whether two primary ids are the same: equal stored length and equal bytes.
fn same_primary_id(a: &TagData, b: &TagData) -> bool {
    a.primary_id_len == b.primary_id_len && a.primary_id == b.primary_id
}

/// Two naming entries count as the same when their primary ids, secondary id, approach id
/// and operation ids are all equal.
fn same_naming_entry(a: &TagData, b: &TagData) -> bool {
    same_primary_id(a, b)
        && a.secondary_id == b.secondary_id
        && a.approach_id == b.approach_id
        && a.operation_ids == b.operation_ids
}

/// The compute that is merging naming tags, as far as the merge mode depends on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NamingMergeOperation {
    /// Combine.
    Combine,
    /// Split Body.
    SplitBody,
    /// A pattern.
    Pattern,
    /// Mirror.
    Mirror,
    /// Any other compute.
    Other,
}

/// How dying naming entries are merged into the survivor's naming tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NamingMergeMode {
    /// Append every entry not already present.
    Plain,
    /// Also fold entries whose operation lists extend or negate a survivor entry's.
    Optimised {
        /// The compute is a pattern or mirror, which adds the partial-match rule.
        pattern: bool,
    },
}

/// The settings that pick the naming merge mode. None is saved with a design.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NamingMergeSettings {
    /// The master switch of optimised tagging; on by default.
    pub new_tagging: bool,
    /// The design option that lets patterns and mirrors merge optimised; off by default.
    pub pattern_tag_optimization: bool,
    /// The design option that forces optimised merging for the four computes that support
    /// it; off by default.
    pub force_new_tagging: bool,
}

impl Default for NamingMergeSettings {
    fn default() -> Self {
        Self {
            new_tagging: true,
            pattern_tag_optimization: false,
            force_new_tagging: false,
        }
    }
}

/// The naming merge mode for one compute at a tagging version (compared unsigned).
/// Optimised needs the master switch and the compute's own condition: Combine above
/// version 4, Split Body above 7, Pattern and Mirror from version 3 with the pattern
/// option on; any of the four with the forcing option on.
pub fn naming_merge_mode(
    operation: NamingMergeOperation,
    tagging_version: u32,
    settings: NamingMergeSettings,
) -> NamingMergeMode {
    use NamingMergeOperation as O;
    let own = match operation {
        O::Combine => tagging_version > 4 || settings.force_new_tagging,
        O::SplitBody => tagging_version > 7 || settings.force_new_tagging,
        O::Pattern | O::Mirror => {
            (tagging_version >= 3 && settings.pattern_tag_optimization)
                || settings.force_new_tagging
        }
        O::Other => false,
    };
    if settings.new_tagging && own {
        NamingMergeMode::Optimised {
            pattern: matches!(operation, O::Pattern | O::Mirror),
        }
    } else {
        NamingMergeMode::Plain
    }
}

/// Adds minus the magnitude of `id` (32-bit wrapping) to `ops` unless already present.
fn append_negated(ops: &mut Vec<i32>, id: i32) {
    let value = id.wrapping_abs().wrapping_neg();
    if !ops.contains(&value) {
        ops.push(value);
    }
}

/// The optimised rules for one incoming entry against one survivor entry with the same
/// primary id and secondary id. Returns whether the incoming entry is consumed.
fn fold_optimised(existing: &mut TagData, incoming: &TagData, pattern: bool) -> bool {
    let (e, i) = (&existing.operation_ids, &incoming.operation_ids);
    // One-longer extension.
    if !e.is_empty() && i.len() == e.len() + 1 && e[..] == i[..e.len()] {
        let last = i[i.len() - 1];
        append_negated(&mut existing.operation_ids, last);
        return true;
    }
    // Negation matches.
    if let (Some(&el), Some(&il)) = (e.last(), i.last()) {
        if e.len() == i.len()
            && e[..e.len() - 1] == i[..i.len() - 1]
            && el < 0
            && il == el.wrapping_neg()
        {
            return true;
        }
        if il < 0 && el == il.wrapping_neg() {
            return true;
        }
    }
    // Partial match, patterns only.
    if pattern {
        let strip = |v: &[i32]| v.len() - v.iter().rev().take_while(|&&x| x < 0).count();
        let (a, b) = (strip(e), strip(i));
        if a == b && a >= 3 && e[..a - 1] == i[..a - 1] {
            let k = a - 1;
            let tail: Vec<i32> = i[k..].to_vec();
            for id in tail {
                append_negated(&mut existing.operation_ids, id);
            }
            existing.partial_matching = true;
            return true;
        }
    }
    false
}

/// The custom attributes on one entity, in attachment order, and the attributes each of
/// them owns (an attribute can own attributes; naming tags can sit on a naming tag).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AttributeSet {
    /// The attributes.
    pub attributes: Vec<CustomAttribute>,
    /// The attributes owned by the attribute at each index.
    pub owned: BTreeMap<usize, AttributeSet>,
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

    fn material_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Material(_)))
    }

    fn naming_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::GenericTag(_)))
    }

    fn association_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Association(_)))
    }

    fn timestamp_index(&self) -> Option<usize> {
        self.position(|a| matches!(a, CustomAttribute::Timestamp(_)))
    }

    fn has_tracked(&self, tag_id: i32) -> bool {
        self.attributes
            .iter()
            .any(|a| matches!(a, CustomAttribute::Tracked(t) if t.tag_id == tag_id))
    }

    fn has_any_pattern(&self) -> bool {
        self.attributes
            .iter()
            .any(|a| matches!(a, CustomAttribute::Pattern(_)))
    }

    /// The first pattern tag.
    pub fn pattern(&self) -> Option<&PatternAttribDef> {
        self.patterns().next()
    }

    /// Every pattern tag, in attachment order.
    pub fn patterns(&self) -> impl Iterator<Item = &PatternAttribDef> {
        self.attributes.iter().filter_map(|a| match a {
            CustomAttribute::Pattern(p) => Some(p),
            _ => None,
        })
    }

    /// The first pattern tag of a pattern type.
    pub fn pattern_of_type(&self, pattern_type: i32) -> Option<&PatternAttribDef> {
        self.patterns().find(|p| p.pattern_type == pattern_type)
    }

    /// The first material tag.
    pub fn material(&self) -> Option<&MaterialAttribDef> {
        self.attributes.iter().find_map(|a| match a {
            CustomAttribute::Material(m) => Some(m),
            _ => None,
        })
    }

    /// The GUID of the first material tag.
    pub fn material_guid(&self) -> Option<&[u8]> {
        self.material().and_then(|m| m.guid.as_deref())
    }

    /// The first naming tag.
    pub fn naming(&self) -> Option<&GenericTagAttribDef> {
        self.attributes.iter().find_map(|a| match a {
            CustomAttribute::GenericTag(g) => Some(g),
            _ => None,
        })
    }

    /// The first timestamp tag.
    pub fn timestamp(&self) -> Option<&TimestampAttribDef> {
        self.attributes.iter().find_map(|a| match a {
            CustomAttribute::Timestamp(t) => Some(t),
            _ => None,
        })
    }

    /// Whether the entity has a material tag and, when `guid` is given, whether the first
    /// tag's GUID equals it exactly (byte for byte).
    pub fn has_material(&self, guid: Option<&[u8]>) -> bool {
        match (self.material(), guid) {
            (None, _) => false,
            (Some(_), None) => true,
            (Some(m), Some(g)) => m.guid.as_deref() == Some(g),
        }
    }

    /// Splitting or copying the owner into `new_owner`. The new owner gets an exact copy of
    /// every feature-face, pattern, material, naming, timestamp and association tag. A
    /// tracked tag is copied on a split, and on a copy only while the copy switch is on.
    ///
    /// Reported: each copied material tag appeared (no entity); for each naming tag, the
    /// tag on `owner` and its copy on the new owner join the duplicate-tag registry and the
    /// copy is registered for the new owner; each copied tracked tag appeared (no entity).
    /// Unregistered attributes are not copied.
    pub fn split_owner(
        &self,
        owner: EntityId,
        new_owner: EntityId,
        duplication: Duplication,
        mut notify: Option<&mut dyn TagNotifications>,
    ) -> AttributeSet {
        let mut copies = Vec::new();
        let mut owned = BTreeMap::new();
        for (index, a) in self.attributes.iter().enumerate() {
            match a {
                CustomAttribute::Feature(_)
                | CustomAttribute::Pattern(_)
                | CustomAttribute::Timestamp(_)
                | CustomAttribute::Association(_) => copies.push(a.clone()),
                CustomAttribute::Material(m) => {
                    copies.push(a.clone());
                    if let Some(n) = notify.as_deref_mut() {
                        n.material_appeared(None, m.guid.as_deref());
                    }
                }
                CustomAttribute::GenericTag(g) => {
                    copies.push(a.clone());
                    if let Some(n) = notify.as_deref_mut() {
                        n.naming_registered(owner, g);
                        n.naming_registered(new_owner, g);
                        n.naming_added(new_owner, Some(g));
                    }
                    // The naming tags this tag owns: the first goes onto the copy, which
                    // owns none yet, and is registered.
                    if let Some(nested) = self.owned.get(&index).and_then(AttributeSet::naming) {
                        let nested = nested.clone();
                        if let Some(n) = notify.as_deref_mut() {
                            n.naming_added(new_owner, Some(&nested));
                        }
                        owned.insert(
                            copies.len() - 1,
                            AttributeSet {
                                attributes: vec![CustomAttribute::GenericTag(nested)],
                                owned: BTreeMap::new(),
                            },
                        );
                    }
                }
                CustomAttribute::Tracked(t) => {
                    let travels = match duplication {
                        Duplication::Split => true,
                        Duplication::Copy { copy_tracked } => copy_tracked,
                    };
                    if travels {
                        copies.push(a.clone());
                        if let Some(n) = notify.as_deref_mut() {
                            n.tracked_appeared(t.tag_id, None);
                        }
                    }
                }
                CustomAttribute::Unregistered { .. } => {}
            }
        }
        AttributeSet {
            attributes: copies,
            owned,
        }
    }

    /// Removes the attribute at `index` with what it owns, keeping the other attributes'
    /// ownership in place.
    fn remove_at(&mut self, index: usize) -> CustomAttribute {
        let removed = self.attributes.remove(index);
        self.owned.remove(&index);
        self.owned = std::mem::take(&mut self.owned)
            .into_iter()
            .map(|(k, v)| (if k > index { k - 1 } else { k }, v))
            .collect();
        removed
    }

    /// Attaches an attribute at the end, with what it owns.
    fn push_owned(&mut self, attribute: CustomAttribute, owned: Option<AttributeSet>) {
        if let Some(o) = owned {
            self.owned.insert(self.attributes.len(), o);
        }
        self.attributes.push(attribute);
    }

    /// Merges one dying pattern tag into the survivor. Returns the tag when it stays on
    /// the dying entity.
    fn merge_pattern(&mut self, dying: PatternAttribDef) -> Option<PatternAttribDef> {
        if !self.has_any_pattern() {
            self.attributes.push(CustomAttribute::Pattern(dying));
            return None;
        }
        let mut merged = false;
        let targets: Vec<usize> = self
            .attributes
            .iter()
            .enumerate()
            .filter(|(_, a)| matches!(a, CustomAttribute::Pattern(p) if p.pattern_type == dying.pattern_type))
            .map(|(i, _)| i)
            .collect();
        for i in targets {
            let CustomAttribute::Pattern(target) = &self.attributes[i] else {
                unreachable!("index found by kind");
            };
            let mut copy = target.clone();
            match dying.entries().first() {
                None => {
                    if !merged {
                        self.attributes.push(CustomAttribute::Pattern(dying));
                        return None;
                    }
                    continue;
                }
                Some(first) => match copy.entry_mut(first.pattern_id) {
                    Some(existing) => {
                        for id in &first.occurrence_ids {
                            existing.merge_occurrence_id(*id);
                        }
                    }
                    None => {
                        copy.insert_if_absent(first.clone());
                    }
                },
            }
            self.attributes[i] = CustomAttribute::Pattern(copy);
            merged = true;
        }
        Some(dying)
    }

    /// Merges one dying naming tag into the survivor: into the survivor's naming tag when
    /// it has one (its base part kept, entries merged by [`merge_naming_entries`]),
    /// otherwise as a new tag that is registered for the survivor.
    fn merge_naming(
        &mut self,
        survivor: EntityId,
        dying: &GenericTagAttribDef,
        mode: NamingMergeMode,
        notify: Option<&mut (dyn TagNotifications + '_)>,
    ) {
        match self.naming_index() {
            Some(i) => {
                let CustomAttribute::GenericTag(target) = &mut self.attributes[i] else {
                    unreachable!("index found by kind");
                };
                merge_naming_entries(&mut target.tag_info, &dying.tag_info, mode);
            }
            None => {
                let copy = dying.clone();
                if let Some(n) = notify {
                    n.naming_added(survivor, Some(&copy));
                }
                self.attributes.push(CustomAttribute::GenericTag(copy));
            }
        }
    }

    /// Merging this (dying) entity into `survivor`. `carries_attributes` is the kernel's
    /// mark that the merge carries attributes. With the mark:
    ///
    /// - feature-face and material tags move to the survivor when it has none of that kind
    ///   and are dropped otherwise;
    /// - each pattern tag moves whole when the survivor has no pattern tag at all.
    ///   Otherwise its first (lowest pattern id) entry is merged into every survivor tag of
    ///   the same pattern type (occurrence ids appended without duplicates; a missing
    ///   pattern id inserted whole). A tag without entries moves when such a tag exists and
    ///   nothing was merged yet. A tag with no same-type target stays on the dying entity;
    /// - each naming tag merges into the survivor's naming tag in the given mode;
    /// - an association tag moves when the survivor has none and stays otherwise;
    /// - a timestamp tag is copied when the survivor has none; otherwise the survivor keeps
    ///   the larger stamp.
    ///
    /// With or without the mark, a tracked tag whose id the survivor lacks is copied to it
    /// and reported as appeared (no entity).
    pub fn merge_owner_into(
        &mut self,
        survivor: &mut AttributeSet,
        survivor_entity: EntityId,
        carries_attributes: bool,
        naming_mode: NamingMergeMode,
        mut notify: Option<&mut dyn TagNotifications>,
    ) {
        let mut kept = AttributeSet::new();
        let mut owned = std::mem::take(&mut self.owned);
        for (index, attribute) in std::mem::take(&mut self.attributes).into_iter().enumerate() {
            let own = owned.remove(&index);
            if let CustomAttribute::Tracked(t) = &attribute {
                if !survivor.has_tracked(t.tag_id) {
                    survivor.attributes.push(attribute.clone());
                    if let Some(n) = notify.as_deref_mut() {
                        n.tracked_appeared(t.tag_id, None);
                    }
                }
                kept.push_owned(attribute, own);
                continue;
            }
            if !carries_attributes {
                kept.push_owned(attribute, own);
                continue;
            }
            match attribute {
                CustomAttribute::Feature(_) => {
                    if survivor.feature_index().is_none() {
                        survivor.push_owned(attribute, own);
                    }
                }
                CustomAttribute::Material(_) => {
                    if survivor.material_index().is_none() {
                        survivor.push_owned(attribute, own);
                    }
                }
                CustomAttribute::Pattern(dying) => {
                    if let Some(stays) = survivor.merge_pattern(dying) {
                        kept.push_owned(CustomAttribute::Pattern(stays), own);
                    }
                }
                CustomAttribute::GenericTag(ref dying) => {
                    survivor.merge_naming(
                        survivor_entity,
                        dying,
                        naming_mode,
                        notify.as_deref_mut(),
                    );
                    kept.push_owned(attribute, own);
                }
                CustomAttribute::Association(_) => {
                    if survivor.association_index().is_none() {
                        survivor.push_owned(attribute, own);
                    } else {
                        kept.push_owned(attribute, own);
                    }
                }
                CustomAttribute::Timestamp(dying) => {
                    match survivor.timestamp_index() {
                        None => survivor.attributes.push(CustomAttribute::Timestamp(dying)),
                        Some(i) => {
                            let CustomAttribute::Timestamp(target) = &mut survivor.attributes[i]
                            else {
                                unreachable!("index found by kind");
                            };
                            target.stamp = target.stamp.max(dying.stamp);
                        }
                    }
                    kept.push_owned(CustomAttribute::Timestamp(dying), own);
                }
                other => kept.push_owned(other, own),
            }
        }
        *self = kept;
    }

    /// Losing the owner: each material tag went away, each naming tag is unregistered and
    /// each tracked tag is gone. The other tags change nothing persistent.
    pub fn lose_owner(&self, entity: EntityId, notify: Option<&mut dyn TagNotifications>) {
        let Some(n) = notify else { return };
        for a in &self.attributes {
            match a {
                CustomAttribute::Material(m) => n.material_went_away(entity, m.guid.as_deref()),
                CustomAttribute::GenericTag(g) => {
                    n.naming_unregistered(entity, g);
                    n.naming_removed(entity);
                }
                CustomAttribute::Tracked(t) => n.tracked_gone(t.tag_id, entity),
                _ => {}
            }
        }
    }

    /// Replacing the definition of the entity's first naming tag with `new` (an edit of the
    /// attribute): the old tag leaves the duplicate-tag registry and is unregistered, then
    /// the new one joins the registry and is registered. Returns whether there was a
    /// naming tag to replace.
    pub fn reset_def_for_edit(
        &mut self,
        entity: EntityId,
        new: GenericTagAttribDef,
        mut notify: Option<&mut (dyn TagNotifications + '_)>,
    ) -> bool {
        let Some(slot) = self.attributes.iter_mut().find_map(|a| match a {
            CustomAttribute::GenericTag(g) => Some(g),
            _ => None,
        }) else {
            return false;
        };
        if let Some(n) = notify.as_deref_mut() {
            n.naming_unregistered(entity, slot);
            n.naming_removed(entity);
        }
        *slot = new;
        if let Some(n) = notify {
            n.naming_registered(entity, slot);
            n.naming_added(entity, Some(slot));
        }
        true
    }

    /// A history roll for this entity's material and tracked tags: roll back reports them
    /// gone, roll forward reports them appeared (with the entity), replacement does nothing.
    /// An unknown roll code is refused (returns false) when the entity has a material or
    /// tracked tag; every other tag accepts every roll. Naming tags follow
    /// [`naming_roll`].
    pub fn roll_notify(
        &self,
        entity: EntityId,
        roll_code: i32,
        notify: Option<&mut dyn TagNotifications>,
    ) -> bool {
        let Some(roll) = Roll::from_code(roll_code) else {
            return !self.attributes.iter().any(|a| {
                matches!(
                    a,
                    CustomAttribute::Material(_) | CustomAttribute::Tracked(_)
                )
            });
        };
        let Some(n) = notify else { return true };
        for a in &self.attributes {
            match (a, roll) {
                (CustomAttribute::Material(m), Roll::Back) => {
                    n.material_went_away(entity, m.guid.as_deref())
                }
                (CustomAttribute::Material(m), Roll::Forward) => {
                    n.material_appeared(Some(entity), m.guid.as_deref())
                }
                (CustomAttribute::Tracked(t), Roll::Back) => n.tracked_gone(t.tag_id, entity),
                (CustomAttribute::Tracked(t), Roll::Forward) => {
                    n.tracked_appeared(t.tag_id, Some(entity))
                }
                _ => {}
            }
        }
        true
    }

    /// Puts a material on a face: removes every material tag, then attaches one holding
    /// `guid`, and reports it appeared.
    pub fn create_material(
        &mut self,
        entity: EntityId,
        guid: &[u8],
        notify: Option<&mut dyn TagNotifications>,
    ) {
        while let Some(i) = self.material_index() {
            self.remove_at(i);
        }
        self.attributes
            .push(CustomAttribute::Material(MaterialAttribDef::new(guid)));
        if let Some(n) = notify {
            n.material_appeared(Some(entity), Some(guid));
        }
    }

    /// Changes a face's material: edits the first material tag in place (keeping its place
    /// for undo), or behaves like [`create_material`](Self::create_material) when there is
    /// none.
    pub fn update_material(
        &mut self,
        entity: EntityId,
        guid: &[u8],
        notify: Option<&mut dyn TagNotifications>,
    ) {
        match self.material_index() {
            Some(i) => {
                self.attributes[i] = CustomAttribute::Material(MaterialAttribDef::new(guid));
            }
            None => self.create_material(entity, guid, notify),
        }
    }

    /// Removes the first material tag; returns whether one was removed.
    pub fn strip_material(&mut self) -> bool {
        match self.material_index() {
            Some(i) => {
                self.remove_at(i);
                true
            }
            None => false,
        }
    }

    /// Adds an association tag.
    pub fn add_association(&mut self, tag: AssociationAttribDef) {
        self.attributes.push(CustomAttribute::Association(tag));
    }

    /// Adds a tracked tag.
    pub fn add_tracked(&mut self, tag: TrackedAttribDef) {
        self.attributes.push(CustomAttribute::Tracked(tag));
    }

    /// Tags a face as a pattern instance of the manager's pattern type. Without a pattern
    /// tag of that type, a new one at the creation version gets the type and one entry.
    /// With one, an existing entry for the pattern id has its occurrences replaced by the
    /// single `occurrence` and its face association overwritten; otherwise a new entry is
    /// added. Other entries and tags of other types are kept.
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
        let found = self.position(
            |a| matches!(a, CustomAttribute::Pattern(p) if p.pattern_type == pattern_type),
        );
        match found {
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

/// Merges dying naming entries into a survivor's entries.
///
/// Both modes first skip an incoming entry equal (primary id, secondary id, approach id and
/// operation ids) to one the survivor had before the merge or to an incoming entry already
/// processed. In plain mode every other entry is appended. In optimised mode each other
/// entry is checked, in order, against the survivor's current entries with the same
/// primary id and secondary id:
///
/// 1. the incoming operation list is one longer than the survivor's (non-empty) list and
///    starts with it: minus the magnitude of the incoming last id is added to the
///    survivor's list (unless present) and the entry is consumed;
/// 2. the lists are equally long, equal but for the last id, the survivor's last id is
///    negative and the incoming last id is its negation; or the incoming last id is
///    negative and the survivor's last id is its negation: the entry is skipped;
/// 3. pattern and mirror only: with trailing negative ids stripped from both lists, equal
///    lengths of at least 3 whose ids match up to the last: minus the magnitude of every
///    incoming id from that position on is added to the survivor's list and the entry is
///    consumed.
///
/// An entry no survivor entry consumes is appended.
pub fn merge_naming_entries(
    target: &mut Vec<TagData>,
    incoming: &[TagData],
    mode: NamingMergeMode,
) {
    let mut seen: Vec<TagData> = target.clone();
    for entry in incoming {
        if seen.iter().any(|e| same_naming_entry(e, entry)) {
            continue;
        }
        seen.push(entry.clone());
        let consumed = match mode {
            NamingMergeMode::Plain => false,
            NamingMergeMode::Optimised { pattern } => target.iter_mut().any(|existing| {
                same_primary_id(existing, entry)
                    && existing.secondary_id == entry.secondary_id
                    && fold_optimised(existing, entry, pattern)
            }),
        };
        if !consumed {
            target.push(entry.clone());
        }
    }
}

/// A history roll for an entity's naming registration: roll back takes `own_tag` out of
/// the duplicate-tag registry and unregisters the entity; roll forward puts
/// `other_state_tag` (the state rolled to) into the registry and registers the entity with
/// no definition; replacement takes `own_tag` out and unregisters it, then puts the other
/// state's tag in and registers the entity with it. Any other code does nothing.
pub fn naming_roll(
    entity: EntityId,
    roll_code: i32,
    own_tag: &GenericTagAttribDef,
    other_state_tag: &GenericTagAttribDef,
    notify: &mut dyn TagNotifications,
) {
    match Roll::from_code(roll_code) {
        Some(Roll::Back) => {
            notify.naming_unregistered(entity, own_tag);
            notify.naming_removed(entity);
        }
        Some(Roll::Forward) => {
            notify.naming_registered(entity, other_state_tag);
            notify.naming_added(entity, None);
        }
        Some(Roll::Replace) => {
            notify.naming_unregistered(entity, own_tag);
            notify.naming_removed(entity);
            notify.naming_registered(entity, other_state_tag);
            notify.naming_added(entity, Some(other_state_tag));
        }
        None => {}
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
    guid: &[u8],
) -> Vec<EntityId> {
    faces
        .into_iter()
        .filter(|(_, a)| a.material_guid() == Some(guid))
        .map(|(id, _)| id)
        .collect()
}

/// Reports every material-tagged face of a body (its first material tag, whatever its
/// GUID, a cleared one included).
pub fn register_body_faces<'a>(
    faces: impl IntoIterator<Item = (EntityId, &'a AttributeSet)>,
    notify: &mut dyn TagNotifications,
) {
    for (id, attributes) in faces {
        if let Some(m) = attributes.material() {
            notify.material_appeared(Some(id), m.guid.as_deref());
        }
    }
}

/// A plain naming-registration receiver: entity to registered definition (absent when it
/// was registered by a roll forward).
#[derive(Clone, Debug, Default)]
pub struct NamingLookup {
    table: HashMap<EntityId, Option<GenericTagAttribDef>>,
}

impl NamingLookup {
    /// An empty table.
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether an entity is registered.
    pub fn contains(&self, entity: EntityId) -> bool {
        self.table.contains_key(&entity)
    }

    /// The definition an entity was registered with.
    pub fn get(&self, entity: EntityId) -> Option<&GenericTagAttribDef> {
        self.table.get(&entity).and_then(Option::as_ref)
    }

    /// The number of registered entities.
    pub fn len(&self) -> usize {
        self.table.len()
    }

    /// Whether the table is empty.
    pub fn is_empty(&self) -> bool {
        self.table.is_empty()
    }
}

impl TagNotifications for NamingLookup {
    fn naming_added(&mut self, entity: EntityId, tag: Option<&GenericTagAttribDef>) {
        self.table.insert(entity, tag.cloned());
    }

    fn naming_removed(&mut self, entity: EntityId) {
        self.table.remove(&entity);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::{FeatureAttribDef, FeatureData, FeaturePayload};

    #[derive(Default)]
    struct Log(Vec<String>);

    fn text(guid: Option<&[u8]>) -> String {
        guid.map_or("<none>".into(), |g| String::from_utf8_lossy(g).into_owned())
    }

    impl TagNotifications for Log {
        fn material_appeared(&mut self, entity: Option<EntityId>, guid: Option<&[u8]>) {
            self.0.push(format!("+{entity:?}:{}", text(guid)));
        }
        fn material_went_away(&mut self, entity: EntityId, guid: Option<&[u8]>) {
            self.0.push(format!("-{entity}:{}", text(guid)));
        }
        fn naming_added(&mut self, entity: EntityId, tag: Option<&GenericTagAttribDef>) {
            self.0.push(format!("N+{entity}:{}", tag.is_some()));
        }
        fn naming_removed(&mut self, entity: EntityId) {
            self.0.push(format!("N-{entity}"));
        }
        fn tracked_appeared(&mut self, tag_id: i32, entity: Option<EntityId>) {
            self.0.push(format!("T+{tag_id}:{entity:?}"));
        }
        fn tracked_gone(&mut self, tag_id: i32, entity: EntityId) {
            self.0.push(format!("T-{tag_id}:{entity}"));
        }
    }

    fn feature(id: i32) -> CustomAttribute {
        CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::Feature(
            FeatureData::new(id, 1, 4, 1),
        )))
    }

    fn naming(ids: &[&str]) -> GenericTagAttribDef {
        GenericTagAttribDef {
            tag_info: ids
                .iter()
                .map(|id| TagData::new(id.as_bytes(), 0, vec![1], 0))
                .collect(),
            ..Default::default()
        }
    }

    fn pattern(pattern_type: i32, entries: &[(i32, i32, &[i32])]) -> PatternAttribDef {
        let mut def = PatternAttribDef::new(1);
        def.pattern_type = pattern_type;
        for (pid, assoc, occ) in entries {
            def.insert_if_absent(PatternEntry {
                pattern_id: *pid,
                face_association_id: *assoc,
                occurrence_ids: occ.to_vec(),
            });
        }
        def
    }

    fn set(attributes: Vec<CustomAttribute>) -> AttributeSet {
        AttributeSet {
            attributes,
            owned: BTreeMap::new(),
        }
    }

    #[test]
    fn split_copies_every_registered_tag_and_reports_them() {
        let mut source = set(vec![
            CustomAttribute::Pattern(pattern(0x400, &[(1, 2, &[3])])),
            feature(7),
            CustomAttribute::GenericTag(naming(&["4"])),
            CustomAttribute::Timestamp(TimestampAttribDef { stamp: 5 }),
            CustomAttribute::Tracked(TrackedAttribDef { tag_id: 8 }),
            CustomAttribute::Association(AssociationAttribDef::new([1, 2, 3, 4])),
            CustomAttribute::Unregistered {
                name: b"x".to_vec(),
                items: vec![],
            },
        ]);
        source.create_material(9, b"M1", None);
        let mut log = Log::default();
        let copy = source.split_owner(0, 20, Duplication::Split, Some(&mut log));
        assert_eq!(copy.attributes.len(), 7);
        assert_eq!(copy.material_guid(), Some(&b"M1"[..]));
        assert_eq!(copy.naming(), source.naming());
        assert_eq!(log.0, vec!["N+20:true", "T+8:None", "+None:M1"]);
    }

    #[test]
    fn copy_takes_tracked_tags_only_with_the_switch() {
        let source = set(vec![CustomAttribute::Tracked(TrackedAttribDef {
            tag_id: 3,
        })]);
        let off = source.split_owner(
            0,
            1,
            Duplication::Copy {
                copy_tracked: false,
            },
            None,
        );
        assert!(off.attributes.is_empty());
        let on = source.split_owner(0, 1, Duplication::Copy { copy_tracked: true }, None);
        assert_eq!(on.attributes.len(), 1);
    }

    #[test]
    fn merge_moves_into_an_untagged_survivor_and_drops_otherwise() {
        let mut dying = set(vec![feature(1)]);
        dying.create_material(1, b"A", None);
        let mut empty = AttributeSet::new();
        dying
            .clone()
            .merge_owner_into(&mut empty, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(empty.attributes.len(), 2);

        let mut tagged = set(vec![feature(2)]);
        tagged.create_material(2, b"B", None);
        let before = tagged.clone();
        dying.merge_owner_into(&mut tagged, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(tagged, before);
        assert!(dying.attributes.is_empty());
    }

    #[test]
    fn merge_without_the_carry_flag_moves_only_tracked_tags() {
        let mut dying = set(vec![
            feature(1),
            CustomAttribute::Tracked(TrackedAttribDef { tag_id: 4 }),
        ]);
        let mut survivor = AttributeSet::new();
        let mut log = Log::default();
        dying.merge_owner_into(
            &mut survivor,
            2,
            false,
            NamingMergeMode::Plain,
            Some(&mut log),
        );
        assert_eq!(
            survivor.attributes,
            vec![CustomAttribute::Tracked(TrackedAttribDef { tag_id: 4 })]
        );
        assert_eq!(dying.attributes.len(), 2);
        assert_eq!(log.0, vec!["T+4:None"]);
        // A survivor already holding that id gets nothing.
        let mut again = set(vec![CustomAttribute::Tracked(TrackedAttribDef {
            tag_id: 4,
        })]);
        dying.merge_owner_into(&mut again, 2, false, NamingMergeMode::Plain, None);
        assert_eq!(again.attributes.len(), 1);
    }

    #[test]
    fn merging_a_pattern_tag_merges_only_its_first_entry_into_same_type_tags() {
        let mut dying = set(vec![CustomAttribute::Pattern(pattern(
            0x400,
            &[(2, 6, &[8]), (1, 5, &[3, 4])],
        ))]);
        let mut survivor = set(vec![
            CustomAttribute::Pattern(pattern(0x400, &[(1, 9, &[4, 1])])),
            CustomAttribute::Pattern(pattern(0x800, &[(1, 9, &[7])])),
            CustomAttribute::Pattern(pattern(0x400, &[(5, 1, &[2])])),
        ]);
        dying.merge_owner_into(&mut survivor, 2, true, NamingMergeMode::Plain, None);
        let tags: Vec<_> = survivor.patterns().collect();
        // First entry of the dying tag is pattern id 1 (lowest).
        assert_eq!(tags[0].entry(1).unwrap().occurrence_ids, vec![4, 1, 3]);
        assert_eq!(tags[0].face_association_id(1), Some(9));
        assert!(tags[0].entry(2).is_none());
        assert_eq!(tags[1].entry(1).unwrap().occurrence_ids, vec![7]);
        assert_eq!(tags[2].entry(1).unwrap().occurrence_ids, vec![3, 4]);
        assert_eq!(tags[2].face_association_id(1), Some(5));
        // The dying tag stays on the dying entity.
        assert_eq!(dying.attributes.len(), 1);
    }

    #[test]
    fn pattern_merge_moves_whole_or_stays_by_survivor_tags() {
        let dying = set(vec![CustomAttribute::Pattern(pattern(
            0x400,
            &[(1, 1, &[1])],
        ))]);
        let mut bare = AttributeSet::new();
        dying
            .clone()
            .merge_owner_into(&mut bare, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(bare.patterns().count(), 1);

        let mut other_type = set(vec![CustomAttribute::Pattern(pattern(0x800, &[]))]);
        let mut d = dying.clone();
        d.merge_owner_into(&mut other_type, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(other_type.patterns().count(), 1);
        assert_eq!(d.attributes.len(), 1);

        let mut empty_dying = set(vec![CustomAttribute::Pattern(pattern(0x400, &[]))]);
        let mut same_type = set(vec![CustomAttribute::Pattern(pattern(
            0x400,
            &[(3, 1, &[1])],
        ))]);
        empty_dying.merge_owner_into(&mut same_type, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(same_type.patterns().count(), 2);
        assert!(empty_dying.attributes.is_empty());
    }

    #[test]
    fn naming_merge_appends_missing_entries_or_adds_and_registers() {
        let mut dying = set(vec![CustomAttribute::GenericTag(naming(&["a", "b"]))]);
        let mut survivor = set(vec![CustomAttribute::GenericTag(GenericTagAttribDef {
            base_tag_id: 9,
            ..naming(&["b", "c"])
        })]);
        let mut log = Log::default();
        dying.merge_owner_into(
            &mut survivor,
            2,
            true,
            NamingMergeMode::Plain,
            Some(&mut log),
        );
        let n = survivor.naming().unwrap();
        assert_eq!(n.base_tag_id, 9);
        let ids: Vec<_> = n.tag_info.iter().map(|t| t.primary_id.clone()).collect();
        assert_eq!(ids, vec![b"b".to_vec(), b"c".to_vec(), b"a".to_vec()]);
        assert!(log.0.is_empty());

        let mut bare = AttributeSet::new();
        dying.merge_owner_into(&mut bare, 3, true, NamingMergeMode::Plain, Some(&mut log));
        assert_eq!(bare.naming(), Some(&naming(&["a", "b"])));
        assert_eq!(log.0, vec!["N+3:true"]);
    }

    #[test]
    fn association_and_timestamp_merges() {
        let assoc = CustomAttribute::Association(AssociationAttribDef::new([1, 2, 3, 4]));
        let mut dying = set(vec![
            assoc.clone(),
            CustomAttribute::Timestamp(TimestampAttribDef { stamp: 1 << 63 }),
        ]);
        let mut bare = AttributeSet::new();
        dying
            .clone()
            .merge_owner_into(&mut bare, 2, true, NamingMergeMode::Plain, None);
        assert_eq!(bare.attributes.len(), 2);

        let mut survivor = set(vec![
            CustomAttribute::Association(AssociationAttribDef::with_version(7)),
            CustomAttribute::Timestamp(TimestampAttribDef { stamp: 5 }),
        ]);
        dying.merge_owner_into(&mut survivor, 2, true, NamingMergeMode::Plain, None);
        // Unsigned compare: the top-bit stamp is the larger one.
        assert_eq!(survivor.timestamp().unwrap().stamp, 1 << 63);
        assert_eq!(survivor.attributes.len(), 2);
        assert_eq!(dying.attributes[0], assoc);
    }

    #[test]
    fn lose_owner_and_rolls_report_changes() {
        let mut face = set(vec![
            CustomAttribute::GenericTag(naming(&["a"])),
            CustomAttribute::Tracked(TrackedAttribDef { tag_id: 6 }),
        ]);
        face.create_material(5, b"M", None);
        let mut log = Log::default();
        face.lose_owner(5, Some(&mut log));
        assert_eq!(log.0, vec!["N-5", "T-6:5", "-5:M"]);
        log.0.clear();
        assert!(face.roll_notify(5, 0, Some(&mut log)));
        assert!(face.roll_notify(5, 1, Some(&mut log)));
        assert!(face.roll_notify(5, 2, Some(&mut log)));
        assert!(!face.roll_notify(5, 7, Some(&mut log)));
        assert_eq!(log.0, vec!["T-6:5", "-5:M", "T+6:Some(5)", "+Some(5):M"]);
        let tracked_only = set(vec![CustomAttribute::Tracked(TrackedAttribDef {
            tag_id: 1,
        })]);
        assert!(!tracked_only.roll_notify(5, 3, None));
        assert!(set(vec![feature(1)]).roll_notify(5, 7, None));
    }

    #[test]
    fn material_create_update_strip_and_queries() {
        let mut face = set(vec![feature(1)]);
        let mut log = Log::default();
        face.create_material(3, b"A", Some(&mut log));
        face.attributes
            .push(CustomAttribute::Material(MaterialAttribDef::new(b"B")));
        face.create_material(3, b"C", Some(&mut log));
        assert_eq!(face.attributes.len(), 2);
        assert_eq!(face.material_guid(), Some(&b"C"[..]));
        face.update_material(3, b"D", Some(&mut log));
        assert_eq!(face.material_guid(), Some(&b"D"[..]));
        assert_eq!(log.0, vec!["+Some(3):A", "+Some(3):C"]);
        assert!(face.has_material(None));
        assert!(face.has_material(Some(b"D")));
        assert!(!face.has_material(Some(b"d")));
        assert!(face.strip_material());
        assert!(!face.strip_material());
        let mut bare = AttributeSet::new();
        bare.update_material(4, b"E", Some(&mut log));
        assert_eq!(bare.material_guid(), Some(&b"E"[..]));
        assert_eq!(log.0.last().unwrap(), "+Some(4):E");
    }

    #[test]
    fn body_face_material_searches_and_registration() {
        let mut a = AttributeSet::new();
        a.create_material(1, b"X", None);
        let b = AttributeSet::new();
        let mut c = AttributeSet::new();
        c.create_material(3, b"Y", None);
        let d = set(vec![CustomAttribute::Material(MaterialAttribDef {
            guid: None,
        })]);
        let faces = [(1, &a), (2, &b), (3, &c), (4, &d)];
        assert_eq!(faces_with_any_material(faces), vec![1, 3, 4]);
        assert_eq!(faces_with_material(faces, b"Y"), vec![3]);
        let mut log = Log::default();
        register_body_faces(faces, &mut log);
        assert_eq!(log.0, vec!["+Some(1):X", "+Some(3):Y", "+Some(4):<none>"]);
    }

    #[test]
    fn tagging_pattern_faces_is_per_pattern_type() {
        let mut face = AttributeSet::new();
        face.tag_pattern_face(1, 0x800, 3, 7);
        let p = face.pattern().unwrap();
        assert_eq!(p.version, 1);
        assert_eq!(p.pattern_type, 0x800);
        assert_eq!(p.entry(1).unwrap().occurrence_ids, vec![3]);

        let mut retag = set(vec![CustomAttribute::Pattern(pattern(
            0x400,
            &[(1, 7, &[3, 4]), (2, 1, &[9])],
        ))]);
        retag.tag_pattern_face(1, 0x400, 5, 8);
        retag.tag_pattern_face(4, 0x400, 6, 2);
        let p = retag.pattern_of_type(0x400).unwrap();
        assert_eq!(p.entry(1).unwrap().occurrence_ids, vec![5]);
        assert_eq!(p.face_association_id(1), Some(8));
        assert_eq!(p.entry(2).unwrap().occurrence_ids, vec![9]);
        assert_eq!(p.entry(4).unwrap().occurrence_ids, vec![6]);
        // A different type gets its own tag.
        retag.tag_pattern_face(1, 0x800, 5, 8);
        assert_eq!(retag.patterns().count(), 2);
        assert_eq!(retag.pattern_of_type(0x800).unwrap().version, 1);
    }

    #[test]
    fn naming_registration_follows_rolls() {
        let mut table = NamingLookup::new();
        naming_roll(1, 2, &naming(&["a"]), &naming(&["a"]), &mut table);
        assert!(table.contains(1));
        assert!(table.get(1).is_none());
        naming_roll(1, 1, &naming(&["a"]), &naming(&["b"]), &mut table);
        assert_eq!(table.get(1).unwrap().tag_info[0].primary_id, b"b");
        naming_roll(1, 9, &naming(&["a"]), &naming(&["c"]), &mut table);
        assert_eq!(table.len(), 1);
        naming_roll(1, 0, &naming(&["a"]), &naming(&["b"]), &mut table);
        assert!(table.is_empty());

        let source = set(vec![CustomAttribute::GenericTag(naming(&["z"]))]);
        source.split_owner(0, 4, Duplication::Split, Some(&mut table));
        assert!(table.get(4).is_some());
        source.lose_owner(4, Some(&mut table));
        assert!(table.is_empty());
    }

    fn entry(id: &str, secondary: i32, ops: &[i32]) -> TagData {
        TagData::new(id.as_bytes(), secondary, ops.to_vec(), 0)
    }

    fn ops(entries: &[TagData]) -> Vec<Vec<i32>> {
        entries.iter().map(|e| e.operation_ids.clone()).collect()
    }

    #[test]
    fn naming_merge_mode_rules() {
        use NamingMergeOperation as O;
        let d = NamingMergeSettings::default();
        let opt = NamingMergeMode::Optimised { pattern: false };
        let pat = NamingMergeMode::Optimised { pattern: true };
        assert_eq!(naming_merge_mode(O::Combine, 5, d), opt);
        assert_eq!(naming_merge_mode(O::Combine, 4, d), NamingMergeMode::Plain);
        assert_eq!(naming_merge_mode(O::SplitBody, 8, d), opt);
        assert_eq!(
            naming_merge_mode(O::SplitBody, 7, d),
            NamingMergeMode::Plain
        );
        assert_eq!(naming_merge_mode(O::Pattern, 9, d), NamingMergeMode::Plain);
        let with_pattern = NamingMergeSettings {
            pattern_tag_optimization: true,
            ..d
        };
        assert_eq!(naming_merge_mode(O::Mirror, 3, with_pattern), pat);
        assert_eq!(
            naming_merge_mode(O::Mirror, 2, with_pattern),
            NamingMergeMode::Plain
        );
        let forced = NamingMergeSettings {
            force_new_tagging: true,
            ..d
        };
        assert_eq!(naming_merge_mode(O::SplitBody, 1, forced), opt);
        assert_eq!(
            naming_merge_mode(O::Other, 99, forced),
            NamingMergeMode::Plain
        );
        let master_off = NamingMergeSettings {
            new_tagging: false,
            ..forced
        };
        assert_eq!(
            naming_merge_mode(O::Combine, 9, master_off),
            NamingMergeMode::Plain
        );
    }

    #[test]
    fn plain_merge_skips_exact_repeats_only() {
        let mut target = vec![entry("1", 0, &[5])];
        let incoming = [
            entry("1", 0, &[5]),
            entry("1", 0, &[5, 6]),
            entry("1", 0, &[5, 6]),
        ];
        merge_naming_entries(&mut target, &incoming, NamingMergeMode::Plain);
        assert_eq!(ops(&target), vec![vec![5], vec![5, 6]]);
    }

    #[test]
    fn optimised_merge_folds_extensions_and_negations() {
        let opt = NamingMergeMode::Optimised { pattern: false };
        // One-longer extension: minus the magnitude of the last id is added.
        let mut target = vec![entry("1", 0, &[5])];
        merge_naming_entries(&mut target, &[entry("1", 0, &[5, 7])], opt);
        assert_eq!(ops(&target), vec![vec![5, -7]]);
        // Different secondary id: no match, appended.
        merge_naming_entries(&mut target, &[entry("1", 1, &[5, 8])], opt);
        assert_eq!(target.len(), 2);
        // Negation of the survivor's negative last id: skipped.
        let mut target = vec![entry("2", 0, &[3, -4])];
        merge_naming_entries(&mut target, &[entry("2", 0, &[3, 4])], opt);
        assert_eq!(ops(&target), vec![vec![3, -4]]);
        // Incoming negative last id negating the survivor's last id: skipped, whatever
        // the lengths.
        let mut target = vec![entry("2", 0, &[9])];
        merge_naming_entries(&mut target, &[entry("2", 0, &[1, 2, -9])], opt);
        assert_eq!(ops(&target), vec![vec![9]]);
        // The same primary id bytes with a different stored length do not match.
        let mut longer = entry("2", 0, &[9, 1]);
        longer.primary_id_len = 5;
        let mut target = vec![entry("2", 0, &[9])];
        merge_naming_entries(&mut target, &[longer], opt);
        assert_eq!(target.len(), 2);
    }

    #[test]
    fn partial_matches_fold_only_for_patterns() {
        let incoming = [entry("3", 0, &[1, 2, 8, -4])];
        let mut plain = vec![entry("3", 0, &[1, 2, 6])];
        merge_naming_entries(
            &mut plain,
            &incoming,
            NamingMergeMode::Optimised { pattern: false },
        );
        assert_eq!(plain.len(), 2);
        let mut pattern = vec![entry("3", 0, &[1, 2, 6])];
        merge_naming_entries(
            &mut pattern,
            &incoming,
            NamingMergeMode::Optimised { pattern: true },
        );
        assert_eq!(ops(&pattern), vec![vec![1, 2, 6, -8, -4]]);
        assert!(pattern[0].partial_matching, "the survivor entry is marked");
        assert!(!plain[0].partial_matching);
        assert!(!plain[1].partial_matching);
    }

    #[test]
    fn extensions_and_negations_leave_the_partial_mark_clear() {
        let mut survivors = vec![entry("3", 0, &[1, 2])];
        merge_naming_entries(
            &mut survivors,
            &[entry("3", 0, &[1, 2, 5])],
            NamingMergeMode::Optimised { pattern: true },
        );
        assert_eq!(ops(&survivors), vec![vec![1, 2, -5]]);
        assert!(!survivors[0].partial_matching);
    }

    #[test]
    fn split_carries_the_first_naming_tag_a_naming_tag_owns() {
        let mut source = set(vec![
            feature(1),
            CustomAttribute::GenericTag(naming(&["a"])),
        ]);
        source.owned.insert(
            1,
            set(vec![
                CustomAttribute::GenericTag(naming(&["n1"])),
                CustomAttribute::GenericTag(naming(&["n2"])),
            ]),
        );
        let mut log = Log::default();
        let copy = source.split_owner(0, 7, Duplication::Split, Some(&mut log));
        assert_eq!(log.0, vec!["N+7:true", "N+7:true"]);
        let nested = copy.owned.get(&1).unwrap();
        assert_eq!(nested.attributes.len(), 1);
        assert_eq!(nested.naming(), Some(&naming(&["n1"])));
        // Removing an earlier attribute keeps the ownership with its attribute.
        let mut face = copy.clone();
        face.attributes
            .insert(0, CustomAttribute::Material(MaterialAttribDef::new(b"M")));
        face.owned = face.owned.into_iter().map(|(k, v)| (k + 1, v)).collect();
        assert!(face.strip_material());
        assert_eq!(face.owned.keys().copied().collect::<Vec<_>>(), vec![1]);
    }
}

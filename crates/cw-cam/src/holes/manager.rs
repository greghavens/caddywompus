//! The Hole Manager engine (`HoleManagerData` over `RecognizedHolesData`): the document-wide
//! list of recognised hole groups with their actions, templates and threads, the staged group
//! edits (merge, split, split by orientation, segment removal and restore, turning the holes
//! round), user approval of holes, and the commit of all of it into the document's hole-group
//! mapping.
//!
//! The engine works on the groups the host recognises ([`HoleManagerHost`]); every edit is
//! applied to the groups at once and also kept as a [`HoleGroupsModification`], so that the
//! committed mapping can replay it after the holes are recognised again.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use super::hole_group::{HoleGroup, HoleGroupAction, HoleTemplate};
use super::hole_signature::HoleMatchingOptions;
use super::machining_mapping::{
    HoleMachiningActionMapping, HoleMachiningStatus, HoleStatusEntry, MachiningTree, UserApproval,
};
use super::mapping::{HoleGroupActionMapping, HoleGroupEntry, ModelSelectionMode};
use super::modification::{
    HoleGroupsModification, ModificationKind, OriginalSignatures, SplitHole,
    default_original_signatures, group_instances, group_signature_of,
};
use super::pmi::BadOptionalAccess;
use super::template_store::DocumentTemplateStore;

/// The tolerance by which a group's largest diameter may exceed the diameter limit.
const DIAMETER_LIMIT_TOLERANCE: f64 = 1e-5;

/// The Hole Manager options (the `HoleManager` parameter table).
#[derive(Clone, Debug, PartialEq)]
pub struct HoleManagerOptions {
    /// `includePartialHoles`.
    pub include_partial_holes: bool,
    /// `templateLibraryLocation`: the template folder URL (empty = every folder).
    pub template_library_location: String,
    /// `onlyIncludeTemplatesWithPriority`.
    pub only_include_templates_with_priority: bool,
    /// `machiningTypes`: bit mask of the template machining types that take part (1 three-axis,
    /// 2 four-axis, 4 five-axis).
    pub machining_types: i32,
    /// `limitHoleDiameter`.
    pub limit_hole_diameter: bool,
    /// `maximumHoleDiameter` (mm).
    pub maximum_hole_diameter: f64,
    /// `displayTemplateColors`.
    pub display_template_colors: bool,
}

impl Default for HoleManagerOptions {
    fn default() -> Self {
        HoleManagerOptions {
            include_partial_holes: false,
            template_library_location: String::new(),
            only_include_templates_with_priority: false,
            machining_types: 7,
            limit_hole_diameter: false,
            maximum_hole_diameter: 50.0,
            display_template_colors: true,
        }
    }
}

impl HoleManagerOptions {
    /// `isGroupExcludedByOptions`: a partial group while partial holes are left out, or a group
    /// whose largest diameter exceeds the limit while the limit is on.
    #[must_use]
    pub fn is_group_excluded(&self, group: &HoleGroup) -> bool {
        if group.is_partial() && !self.include_partial_holes {
            return true;
        }
        self.limit_hole_diameter
            && group.max_diameter() - self.maximum_hole_diameter > DIAMETER_LIMIT_TOLERANCE
    }
}

/// What the engine needs from the document.
pub trait HoleManagerHost {
    /// The groups recognised in the bodies the selection names (`extractHoleGroupsFromDocument`
    /// over `getAllRecognizedBodies`), grouped, ordered and named.
    fn recognize(&self, selection: &BodySelection) -> Vec<HoleGroup>;
    /// The hole templates in the template library location (`getHoleTemplates`; every location
    /// when the location is empty).
    fn library_hole_templates(&self, location: &str) -> Vec<Arc<HoleTemplate>>;
    /// Whether the library template at a URL exists and is up to date.
    fn library_template_is_current(&self, url: &str) -> bool;
    /// The current time as the document stores it.
    fn now(&self) -> String;
    /// The current user's approval stamp (user name and time).
    fn current_user_approval(&self) -> UserApproval;
    /// The document's operations and setups, for the machining status.
    fn tree(&self) -> &dyn MachiningTree;
}

/// Which bodies are recognised.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct BodySelection {
    /// The mode.
    pub mode: ModelSelectionMode,
    /// The bodies of `SelectedModels` (body references).
    pub bodies: Vec<String>,
    /// The manufacturing model (empty = the base design).
    pub manufacturing_model: String,
}

/// Why an edit was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EditRefusal {
    /// The group id is not a group of the manager.
    InvalidGroup,
    /// The action cannot be set this way.
    InvalidAction,
    /// The template index is out of range.
    TemplateIndex,
    /// The template is not one of the group's matching templates.
    TemplateNotMatching,
    /// The template does not fit the group.
    TemplateIncompatible,
    /// The thread is empty or not one the template allows.
    Thread,
    /// The group cannot be approved.
    CannotApprove,
    /// The group is not approved.
    NotApproved,
    /// No holes were given.
    NoHoles,
    /// None of the given holes belongs to the group.
    HolesNotFound,
    /// The group has one orientation only.
    SingleOrientation,
    /// The holes cannot be turned round.
    CannotSwap,
    /// No segment can be removed.
    CannotRemoveSegment,
    /// Nothing to restore.
    CannotRestore,
    /// The groups cannot be merged.
    CannotMerge,
    /// The engine refused the edit.
    Failed,
}

impl EditRefusal {
    /// The message of the refusal.
    #[must_use]
    pub fn message(self) -> &'static str {
        match self {
            EditRefusal::InvalidGroup => "The hole group is no longer valid.",
            EditRefusal::InvalidAction => {
                "Only the simple drill and manual actions can be set; use the template setters for a hole template."
            }
            EditRefusal::TemplateIndex => "The template index is out of range.",
            EditRefusal::TemplateNotMatching => "The template does not match the hole group.",
            EditRefusal::TemplateIncompatible => {
                "The template is not compatible with the hole group."
            }
            EditRefusal::Thread => "The thread is not one of the matching threads.",
            EditRefusal::CannotApprove => "The hole group cannot be approved.",
            EditRefusal::NotApproved => "The hole group is not approved.",
            EditRefusal::NoHoles => "No holes were given.",
            EditRefusal::HolesNotFound => "None of the holes belongs to the hole group.",
            EditRefusal::SingleOrientation => "The hole group has a single orientation.",
            EditRefusal::CannotSwap => "The hole sides cannot be swapped.",
            EditRefusal::CannotRemoveSegment => "The segment cannot be removed.",
            EditRefusal::CannotRestore => "There are no removed segments to restore.",
            EditRefusal::CannotMerge => "The hole groups cannot be merged.",
            EditRefusal::Failed => "The edit failed.",
        }
    }
}

/// The Hole Manager engine.
#[derive(Clone, Debug)]
pub struct HoleManagerData {
    /// The groups, in order.
    pub groups: Vec<HoleGroup>,
    /// Per group and hole, the hole before segments were removed or it was turned round.
    pub originals: OriginalSignatures,
    /// The staged edits, in order.
    pub modifications: Vec<HoleGroupsModification>,
    /// The bodies recognised.
    pub selection: BodySelection,
    /// The options.
    pub options: HoleManagerOptions,
    /// Approvals and the toolpaths that machine each hole.
    pub machining: HoleMachiningActionMapping,
    /// The machining status of each hole.
    statuses: BTreeMap<u32, HoleStatusEntry>,
    /// The hole templates the groups are matched against.
    pub templates: Arc<Vec<Arc<HoleTemplate>>>,
    /// The document's template copies.
    pub store: DocumentTemplateStore,
}

/// The options edits and merges match groups with.
fn group_matching_options() -> HoleMatchingOptions {
    HoleMatchingOptions {
        color: true,
        symmetric: true,
        check_split_face: true,
        ..HoleMatchingOptions::default()
    }
}

impl HoleManagerData {
    /// The engine over a document (`HoleManagerData(document, …)`): the stored mapping's model
    /// selection, bodies and options, the groups recognised in them with the stored actions and
    /// edits applied, and the machining status of every hole.
    pub fn new(
        host: &dyn HoleManagerHost,
        mapping: &HoleGroupActionMapping,
        store: DocumentTemplateStore,
        machining: HoleMachiningActionMapping,
    ) -> Result<Self, BadOptionalAccess> {
        let selection = BodySelection {
            mode: mapping.model_selection.unwrap_or_default(),
            bodies: mapping.model_bodies.clone(),
            manufacturing_model: mapping.manufacturing_model.clone(),
        };
        let mut data = HoleManagerData {
            groups: Vec::new(),
            originals: Vec::new(),
            modifications: mapping.modifications.clone(),
            options: mapping.options.clone().unwrap_or_default(),
            selection,
            machining,
            statuses: BTreeMap::new(),
            templates: Arc::new(Vec::new()),
            store,
        };
        data.templates = data.load_hole_templates(host);
        data.extract(host);
        let store = data.store.clone();
        data.apply_mapping(mapping, &store)?;
        data.update_machining_status(host);
        Ok(data)
    }

    /// `loadHoleTemplates`: the library's hole templates that pass [`Self::filter_template`].
    pub fn load_hole_templates(&self, host: &dyn HoleManagerHost) -> Arc<Vec<Arc<HoleTemplate>>> {
        Arc::new(
            host.library_hole_templates(&self.options.template_library_location)
                .into_iter()
                .filter(|t| self.filter_template(t))
                .collect(),
        )
    }

    /// `filterTemplate`: with only priority templates, a template without a priority is left
    /// out; a template whose highest machining type is not among the selected types is left
    /// out.
    #[must_use]
    pub fn filter_template(&self, t: &HoleTemplate) -> bool {
        if self.options.only_include_templates_with_priority && t.template.priority.is_none() {
            return false;
        }
        let highest = t.highest_machining_type();
        highest == 0 || highest & self.options.machining_types != 0
    }

    fn extract(&mut self, host: &dyn HoleManagerHost) {
        self.groups = host.recognize(&self.selection);
        self.originals = default_original_signatures(&self.groups);
    }

    /// `applyHoleGroupMapping`: the stored edits are replayed; every group may then match
    /// templates turned round, is given the templates, includes simple drill unless only
    /// priority templates take part, starts with its initial action and has no thread diameter
    /// tolerance; finally the stored actions are loaded onto the groups
    /// ([`Self::load_template_mapping`]).
    fn apply_mapping(
        &mut self,
        mapping: &HoleGroupActionMapping,
        store: &DocumentTemplateStore,
    ) -> Result<(), BadOptionalAccess> {
        self.originals = default_original_signatures(&self.groups);
        for m in &mapping.modifications {
            m.apply(&mut self.groups, &mut self.originals)?;
        }
        let include_simple_drill = !self.options.only_include_templates_with_priority;
        for g in &mut self.groups {
            g.allow_match_reverse = true;
            g.set_templates(self.templates.clone());
            g.include_simple_drill = include_simple_drill;
            g.initialize_action(false, true, true);
            g.set_thread_diameter_tolerance(0.0);
        }
        Self::load_template_mapping(&mut self.groups, mapping, store)
    }

    /// `loadTemplateMappingOntoHoleGroups`: for each group, the stored entries whose signature
    /// fits every hole of the group (turned round where needed) are found; the group takes the
    /// k-th of them, where k counts the earlier groups every hole of which fits this group's
    /// first hole. A template action takes the stored document template when one of the
    /// group's matching templates is the same document, and the stored thread when the group
    /// allows it; when the template is missing or no longer matches, the group is ignored
    /// (combine and template indices cleared) with its threads matched again. Any other
    /// stored action is set as it is.
    pub fn load_template_mapping(
        groups: &mut [HoleGroup],
        mapping: &HoleGroupActionMapping,
        store: &DocumentTemplateStore,
    ) -> Result<(), BadOptionalAccess> {
        let opts = group_matching_options();
        for i in 0..groups.len() {
            let indices = mapping.matching_group_indices(&groups[i])?;
            if indices.is_empty() || groups[i].is_empty() {
                continue;
            }
            let mut k = 0usize;
            {
                let front = groups[i].front();
                for earlier in &groups[..i] {
                    let mut all = true;
                    for h in &earlier.holes {
                        if !super::group_signature::HoleGroupSignature::matches(
                            front,
                            &h.signature,
                            &opts,
                        )? {
                            all = false;
                            break;
                        }
                    }
                    if all {
                        k += 1;
                    }
                }
            }
            let Some(&entry_index) = indices.get(k) else {
                continue;
            };
            let entry = &mapping.entries[entry_index];
            if entry.action != HoleGroupAction::HoleTemplate {
                groups[i].set_action(entry.action);
                continue;
            }
            let found = entry
                .template
                .filter(|&id| id != 0)
                .and_then(|id| store.get(id))
                .and_then(|stored| {
                    groups[i]
                        .matching_templates
                        .iter()
                        .position(|t| HoleTemplate::same_document(t, stored))
                });
            let g = &mut groups[i];
            match found {
                Some(t) => {
                    g.set_action_to_template(t as i32);
                    if let Some(th) = entry.thread.as_deref().filter(|t| !t.is_empty()) {
                        for (ti, t) in g.matching_threads.clone().iter().enumerate() {
                            if t.as_ref().is_some_and(|t| t.designation == th) {
                                g.thread_index = i32::try_from(ti).unwrap_or(-1);
                            }
                        }
                    }
                }
                None => {
                    g.action = HoleGroupAction::Ignore;
                    g.combine_index = -1;
                    g.template_index = -1;
                    g.match_threads();
                }
            }
        }
        Ok(())
    }

    /// `refreshHoleGroups`: the current state is committed into a fresh mapping and template
    /// store (the staged edits stay staged), the holes are recognised again and the mapping is
    /// applied back.
    pub fn refresh(&mut self, host: &dyn HoleManagerHost) -> Result<(), BadOptionalAccess> {
        let mut store = DocumentTemplateStore::default();
        let mut mapping = HoleGroupActionMapping {
            model_bodies: self.selection.bodies.clone(),
            ..HoleGroupActionMapping::default()
        };
        self.commit_mapping(host, &mut mapping, &mut store)?;
        self.extract(host);
        self.apply_mapping(&mapping, &store)?;
        self.update_machining_status(host);
        Ok(())
    }

    /// `commitHoleGroupActionMapping`: the model selection mode; the bodies for
    /// `SelectedModels`; for any mode but `SetupModels` the manufacturing model (`default` when
    /// none is set); reversed groups turned back; one entry per group (`commitHoleGroupActions`:
    /// a template action stores the selected template in `store` and keeps its id and the
    /// selected thread); unused template copies dropped; the staged edits and the options.
    pub fn commit_mapping(
        &mut self,
        host: &dyn HoleManagerHost,
        mapping: &mut HoleGroupActionMapping,
        store: &mut DocumentTemplateStore,
    ) -> Result<(), BadOptionalAccess> {
        mapping.model_selection = Some(self.selection.mode);
        if self.selection.mode == ModelSelectionMode::SelectedModels {
            mapping.model_bodies = self.selection.bodies.clone();
        }
        if self.selection.mode != ModelSelectionMode::SetupModels {
            mapping.manufacturing_model = if self.selection.manufacturing_model.is_empty() {
                "default".to_string()
            } else {
                self.selection.manufacturing_model.clone()
            };
        }
        self.standardize_reversed_groups();
        mapping.entries.clear();
        let now = host.now();
        for g in &self.groups {
            if g.is_empty() {
                continue;
            }
            let mut template = None;
            let mut thread = None;
            if g.action == HoleGroupAction::HoleTemplate {
                template = g.selected_template().map(|t| store.add(t.clone(), &now));
                thread = Some(g.selected_thread_name());
            }
            mapping.entries.push(HoleGroupEntry {
                signature: group_signature_of(g.front()),
                action: g.action,
                template,
                thread,
            });
        }
        Self::remove_unused_document_templates(host, mapping, store);
        mapping.modifications = self.modifications.clone();
        mapping.options = Some(self.options.clone());
        Ok(())
    }

    /// `removeUnusedDocumentTemplates`: a stored copy no entry uses is dropped when it came
    /// from a library URL whose template still exists there and is up to date.
    pub fn remove_unused_document_templates(
        host: &dyn HoleManagerHost,
        mapping: &HoleGroupActionMapping,
        store: &mut DocumentTemplateStore,
    ) {
        let used: BTreeSet<u64> = mapping
            .entries
            .iter()
            .filter(|e| e.action == HoleGroupAction::HoleTemplate)
            .filter_map(|e| e.template)
            .collect();
        let drop: Vec<u64> = store
            .templates
            .iter()
            .filter(|(id, _)| !used.contains(id))
            .filter(|(_, t)| {
                t.original_url
                    .as_deref()
                    .is_some_and(|u| host.library_template_is_current(u))
            })
            .map(|(id, _)| *id)
            .collect();
        for id in drop {
            store.remove(id);
        }
    }

    /// `standardizeReversedGroups`.
    pub fn standardize_reversed_groups(&mut self) {
        for i in 0..self.groups.len() {
            self.standardize_reversed_group(i);
        }
    }

    /// `standardizeReversedGroup`: a group turned round to fit its template is turned back.
    pub fn standardize_reversed_group(&mut self, index: usize) {
        if let Some(g) = self.groups.get_mut(index)
            && g.reversed
        {
            g.reverse_holes();
            g.standardize_current_direction();
        }
    }

    /// The index of the group with an id (`getGroupIndexFromId`).
    #[must_use]
    pub fn group_index(&self, id: u32) -> Option<usize> {
        self.groups
            .iter()
            .position(|g| !g.is_empty() && g.group_id() == id)
    }

    /// `isValidGroupId`.
    #[must_use]
    pub fn is_valid_group_id(&self, id: u32) -> bool {
        self.group_index(id).is_some()
    }

    /// The group with an id (`getGroupWithId`).
    #[must_use]
    pub fn group(&self, id: u32) -> Option<&HoleGroup> {
        self.group_index(id).map(|i| &self.groups[i])
    }

    /// The ids of the groups, in order (`getGroupIds`).
    #[must_use]
    pub fn group_ids(&self) -> Vec<u32> {
        self.groups
            .iter()
            .filter(|g| !g.is_empty())
            .map(HoleGroup::group_id)
            .collect()
    }

    /// The ids of the groups the options do not exclude (`getNonExcludedGroupIds`).
    #[must_use]
    pub fn non_excluded_group_ids(&self) -> Vec<u32> {
        self.groups
            .iter()
            .filter(|g| !g.is_empty() && !self.options.is_group_excluded(g))
            .map(HoleGroup::group_id)
            .collect()
    }

    /// The hole ids of a group (`getHoleIdsForGroup`).
    #[must_use]
    pub fn hole_ids(&self, group: u32) -> Vec<u32> {
        self.group(group)
            .map(|g| g.holes.iter().map(|h| h.id).collect())
            .unwrap_or_default()
    }

    /// The group of a hole (`getGroupForHole`).
    #[must_use]
    pub fn group_for_hole(&self, hole: u32) -> Option<u32> {
        self.groups
            .iter()
            .find(|g| g.holes.iter().any(|h| h.id == hole))
            .map(HoleGroup::group_id)
    }

    /// `canMergeHoleGroups`: at least two groups, and the first hole of every other group fits
    /// every hole of the first group (turned round where needed).
    pub fn can_merge(&self, ids: &BTreeSet<u32>) -> Result<bool, BadOptionalAccess> {
        if ids.len() < 2 {
            return Ok(false);
        }
        let mut idx: Vec<usize> = Vec::new();
        for id in ids {
            match self.group_index(*id) {
                Some(i) => idx.push(i),
                None => return Ok(false),
            }
        }
        idx.sort_unstable();
        let first = &self.groups[idx[0]];
        let opts = group_matching_options();
        for &i in &idx[1..] {
            if !first.matches_signature(self.groups[i].front(), &opts, true)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// `mergeHoleGroups`: the groups are merged into the lowest one; returns the merged group's
    /// id.
    pub fn merge(&mut self, ids: &BTreeSet<u32>) -> Result<Option<u32>, BadOptionalAccess> {
        let mut idx: Vec<usize> = ids.iter().filter_map(|id| self.group_index(*id)).collect();
        for &i in &idx {
            self.standardize_reversed_group(i);
        }
        idx.sort_unstable();
        let Some(&first) = idx.first() else {
            return Ok(None);
        };
        let sig = group_signature_of(self.groups[first].front());
        let instances = group_instances(&sig, &self.groups, &idx)?;
        let m = HoleGroupsModification::new(
            sig,
            instances[0],
            ModificationKind::Merge(instances[1..].to_vec()),
        );
        if !m.apply(&mut self.groups, &mut self.originals)? {
            return Ok(None);
        }
        self.modifications.push(m);
        Ok(Some(self.groups[first].group_id()))
    }

    fn stage(&mut self, index: usize, kind: ModificationKind) -> Result<bool, BadOptionalAccess> {
        let sig = group_signature_of(self.groups[index].front());
        let inst = group_instances(&sig, &self.groups, &[index])?[0];
        let m = HoleGroupsModification::new(sig, inst, kind);
        if !m.apply(&mut self.groups, &mut self.originals)? {
            return Ok(false);
        }
        self.modifications.push(m);
        Ok(true)
    }

    /// `splitHoleGroup`: the given holes move out of the group into a new group after it.
    pub fn split(&mut self, group: u32, holes: &[u32]) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        self.standardize_reversed_group(i);
        let picked: Vec<SplitHole> = self.groups[i]
            .holes
            .iter()
            .filter(|h| holes.contains(&h.id))
            .map(|h| SplitHole {
                top: h.signature.top,
                normal: h.signature.normal,
            })
            .collect();
        if picked.is_empty() {
            return Ok(false);
        }
        self.stage(i, ModificationKind::Split(picked))
    }

    /// `groupContainsMultipleOrientations`.
    #[must_use]
    pub fn group_contains_multiple_orientations(&self, group: u32) -> bool {
        self.group(group)
            .is_some_and(|g| g.orientation_count(&BTreeSet::new()) > 1)
    }

    /// `splitGroupByOrientation`.
    pub fn split_by_orientation(&mut self, group: u32) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        self.standardize_reversed_group(i);
        self.stage(i, ModificationKind::SplitByOrientation)
    }

    /// `canRemoveSegment`: the group's first hole shows more than one segment.
    #[must_use]
    pub fn can_remove_segment(&self, group: u32) -> bool {
        self.group(group)
            .is_some_and(|g| !g.is_empty() && g.front().signature.segment_display_count() > 1)
    }

    /// `removeTopSegment` / `removeBottomSegment`.
    pub fn remove_segment(&mut self, group: u32, top: bool) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        self.standardize_reversed_group(i);
        self.stage(
            i,
            if top {
                ModificationKind::RemoveTopSegment
            } else {
                ModificationKind::RemoveBottomSegment
            },
        )
    }

    /// `canRestoreRemovedSegments`: every hole of the group has its original kept, and the
    /// last of the originals after the first matches the first.
    pub fn can_restore_removed_segments(&self, group: u32) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        let orig = &self.originals[i];
        if orig.iter().any(Option::is_none) {
            return Ok(false);
        }
        let Some(Some(first)) = orig.first() else {
            return Ok(false);
        };
        let opts = HoleMatchingOptions {
            color: true,
            symmetric: true,
            check_split_face: true,
            ..HoleMatchingOptions::default()
        };
        let mut result = true;
        for o in orig.iter().skip(1).flatten() {
            result = super::group_signature::HoleGroupSignature::matches(
                &o.signature,
                &first.signature,
                &opts,
            )?;
        }
        Ok(result)
    }

    /// `restoreRemovedSegments`.
    pub fn restore_removed_segments(&mut self, group: u32) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        self.stage(i, ModificationKind::RestoreRemovedSegments)
    }

    /// `canSwapHoleSides`: the group has holes and its template matches both directions.
    #[must_use]
    pub fn can_swap_hole_sides(&self, group: u32) -> bool {
        self.group(group)
            .is_some_and(|g| !g.is_empty() && g.selected_template_matches_both_directions())
    }

    /// `swapHoleSides`.
    pub fn swap_hole_sides(&mut self, group: u32) -> Result<bool, BadOptionalAccess> {
        let Some(i) = self.group_index(group) else {
            return Ok(false);
        };
        self.stage(i, ModificationKind::ReverseHoles)
    }

    /// `setGroupAction`.
    pub fn set_group_action(&mut self, group: u32, action: HoleGroupAction) {
        if let Some(i) = self.group_index(group) {
            self.groups[i].set_action(action);
        }
    }

    /// `setGroupActionToTemplate`.
    pub fn set_group_action_to_template(&mut self, group: u32, index: i32) {
        if let Some(i) = self.group_index(group) {
            self.groups[i].set_action_to_template(index);
        }
    }

    /// `setGroupThread`.
    pub fn set_group_thread(&mut self, group: u32, index: i32) {
        if let Some(i) = self.group_index(group) {
            self.groups[i].set_thread(index);
        }
    }

    /// The machining status of a hole (Unmachined when none is known).
    #[must_use]
    pub fn hole_status(&self, hole: u32) -> HoleMachiningStatus {
        self.statuses
            .get(&hole)
            .map_or(HoleMachiningStatus::Unmachined, |e| e.status)
    }

    /// `canUserApproveHole`: no toolpath is generating for it, and either the group is ignored
    /// and the hole unmachined, or the hole is in an issue state other than one side machined.
    #[must_use]
    pub fn can_user_approve_hole(&self, host: &dyn HoleManagerHost, hole: u32) -> bool {
        let status = self.hole_status(hole);
        let ignored_unmachined = self
            .group_for_hole(hole)
            .and_then(|g| self.group(g))
            .is_some_and(|g| g.action == HoleGroupAction::Ignore)
            && status == HoleMachiningStatus::Unmachined;
        let issue =
            status.is_issues_state() && status != HoleMachiningStatus::IssuesHoleOneSideMachined;
        !self
            .machining
            .hole_has_generating_toolpaths(hole, host.tree())
            && (ignored_unmachined || issue)
    }

    /// `canRemoveUserApprovalFromHole`.
    #[must_use]
    pub fn can_remove_user_approval_from_hole(&self, hole: u32) -> bool {
        self.hole_status(hole) == HoleMachiningStatus::UserApproved
    }

    /// `canUserApproveGroup`: every hole is approved already or can be approved, and at least
    /// one hole is not approved yet.
    #[must_use]
    pub fn can_user_approve_group(&self, host: &dyn HoleManagerHost, group: u32) -> bool {
        let ids = self.hole_ids(group);
        for &h in &ids {
            if !self.can_user_approve_hole(host, h)
                && self.hole_status(h) != HoleMachiningStatus::UserApproved
            {
                return false;
            }
        }
        ids.iter()
            .any(|&h| self.hole_status(h) != HoleMachiningStatus::UserApproved)
    }

    /// `canRemoveUserApprovalFromGroup`: every hole is approved.
    #[must_use]
    pub fn can_remove_user_approval_from_group(&self, group: u32) -> bool {
        self.hole_ids(group)
            .iter()
            .all(|&h| self.hole_status(h) == HoleMachiningStatus::UserApproved)
    }

    /// `setGroupAsUserApproved`: every hole gets the current user's approval.
    pub fn set_group_as_user_approved(&mut self, host: &dyn HoleManagerHost, group: u32) {
        let approval = host.current_user_approval();
        for h in self.hole_ids(group) {
            self.machining.user_approve_hole(h, approval.clone());
        }
        self.update_machining_status(host);
    }

    /// `removeUserApprovalFromGroup`.
    pub fn remove_user_approval_from_group(&mut self, host: &dyn HoleManagerHost, group: u32) {
        for h in self.hole_ids(group) {
            self.machining.remove_user_approval(h);
        }
        self.update_machining_status(host);
    }

    /// `setHoleAsUserApproved`.
    pub fn set_hole_as_user_approved(&mut self, host: &dyn HoleManagerHost, hole: u32) {
        self.machining
            .user_approve_hole(hole, host.current_user_approval());
        self.update_machining_status(host);
    }

    /// `removeUserApprovalFromHole`.
    pub fn remove_user_approval_from_hole(&mut self, host: &dyn HoleManagerHost, hole: u32) {
        self.machining.remove_user_approval(hole);
        self.update_machining_status(host);
    }

    /// `updateMachiningStatus`: every hole's status evaluated again from the machining mapping
    /// (`HoleMachiningActionMapping::evaluateMachiningStatus`).
    pub fn update_machining_status(&mut self, host: &dyn HoleManagerHost) {
        let holes: Vec<u32> = self
            .groups
            .iter()
            .flat_map(|g| g.holes.iter().map(|h| h.id))
            .collect();
        self.statuses = self
            .machining
            .evaluate_machining_status(&holes, host.tree());
    }

    /// `updateMachiningStatusForHoles`: the statuses of some holes evaluated again.
    pub fn update_machining_status_for_holes(&mut self, host: &dyn HoleManagerHost, holes: &[u32]) {
        let fresh = self.machining.evaluate_machining_status(holes, host.tree());
        self.statuses.extend(fresh);
    }

    /// The setups whose toolpaths machine a hole (`getMachiningSetups`).
    #[must_use]
    pub fn hole_setups(&self, hole: u32) -> BTreeSet<i32> {
        self.statuses
            .get(&hole)
            .map(|e| e.setups.clone())
            .unwrap_or_default()
    }

    /// The machining status of a group (`getMachiningStatusForGroup`): the statuses of its
    /// holes that have one, combined (see [`HoleMachiningStatus::combine`]).
    #[must_use]
    pub fn group_status(&self, group: u32) -> HoleMachiningStatus {
        HoleMachiningStatus::combine(
            self.hole_ids(group)
                .iter()
                .filter_map(|h| self.statuses.get(h).map(|e| e.status)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holes::machining_mapping::{MachiningObject, MachiningTree};
    use crate::holes::modification::tests::{bore, group};

    struct Host {
        groups: Vec<HoleGroup>,
        objects: BTreeMap<i32, MachiningObject>,
    }

    impl MachiningTree for Host {
        fn object(&self, id: i32) -> Option<MachiningObject> {
            self.objects.get(&id).cloned()
        }
        fn setup_of(&self, _id: i32) -> Option<i32> {
            Some(1)
        }
    }

    impl HoleManagerHost for Host {
        fn recognize(&self, _selection: &BodySelection) -> Vec<HoleGroup> {
            self.groups.clone()
        }
        fn library_hole_templates(&self, _location: &str) -> Vec<Arc<HoleTemplate>> {
            Vec::new()
        }
        fn library_template_is_current(&self, _url: &str) -> bool {
            true
        }
        fn now(&self) -> String {
            "now".into()
        }
        fn current_user_approval(&self) -> UserApproval {
            UserApproval {
                user_name: "u".into(),
                approval_time: 1,
            }
        }
        fn tree(&self) -> &dyn MachiningTree {
            self
        }
    }

    fn host() -> Host {
        Host {
            groups: vec![
                group(
                    vec![
                        bore(3.0, 0.0, [0.0, 0.0, 1.0], 1),
                        bore(3.0, 10.0, [0.0, 0.0, 1.0], 2),
                        bore(3.0, 20.0, [0.0, 0.0, 1.0], 3),
                    ],
                    "A",
                ),
                group(vec![bore(3.0, 30.0, [0.0, 0.0, 1.0], 4)], "B"),
            ],
            objects: BTreeMap::new(),
        }
    }

    fn data(h: &Host) -> HoleManagerData {
        HoleManagerData::new(
            h,
            &HoleGroupActionMapping::default(),
            DocumentTemplateStore::default(),
            HoleMachiningActionMapping::default(),
        )
        .unwrap()
    }

    #[test]
    fn new_data_has_every_hole_unmachined() {
        let h = host();
        let d = data(&h);
        assert_eq!(d.group_ids().len(), 2);
        for hole in 1..=4 {
            assert_eq!(d.hole_status(hole), HoleMachiningStatus::Unmachined);
        }
        let g = d.group_ids()[0];
        assert_eq!(d.group_status(g), HoleMachiningStatus::Unmachined);
    }

    #[test]
    fn split_and_merge_are_staged_and_survive_a_refresh() {
        let h = host();
        let mut d = data(&h);
        let a = d.group_ids()[0];
        assert!(d.split(a, &[3]).unwrap());
        assert_eq!(d.group_ids().len(), 3);
        assert_eq!(d.modifications.len(), 1);
        let ids: BTreeSet<u32> = d.group_ids().into_iter().collect();
        assert!(d.can_merge(&ids).unwrap());
        assert!(d.merge(&ids).unwrap().is_some());
        assert_eq!(d.group_ids().len(), 1);
        assert_eq!(d.modifications.len(), 2);
        d.refresh(&h).unwrap();
        assert_eq!(d.group_ids().len(), 1);
        assert_eq!(d.hole_ids(d.group_ids()[0]).len(), 4);
    }

    #[test]
    fn commit_writes_one_entry_per_group_and_the_edits() {
        let h = host();
        let mut d = data(&h);
        let a = d.group_ids()[0];
        d.set_group_action(a, HoleGroupAction::SimpleDrill);
        let mut mapping = HoleGroupActionMapping::default();
        let mut store = DocumentTemplateStore::default();
        d.commit_mapping(&h, &mut mapping, &mut store).unwrap();
        assert_eq!(mapping.entries.len(), 2);
        assert_eq!(mapping.entries[0].action, HoleGroupAction::SimpleDrill);
        assert_eq!(
            mapping.model_selection,
            Some(ModelSelectionMode::SetupModels)
        );
        assert!(mapping.options.is_some());
        let again =
            HoleManagerData::new(&h, &mapping, store, HoleMachiningActionMapping::default())
                .unwrap();
        let first = again.group(again.group_ids()[0]).unwrap();
        assert_eq!(first.action, HoleGroupAction::SimpleDrill);
    }

    #[test]
    fn machined_holes_and_approval() {
        let mut h = host();
        h.objects.insert(
            9,
            MachiningObject {
                is_toolpath: true,
                is_valid: true,
                has_movement: true,
                ..MachiningObject::default()
            },
        );
        let mut machining = HoleMachiningActionMapping::default();
        machining
            .entries
            .push(super::super::machining_mapping::HoleMachiningEntry {
                signature: None,
                side: 0,
                double_sided: false,
                holes: vec![1, 2, 3],
                machining_id: 5,
                toolpaths: vec![9],
            });
        let mut d = HoleManagerData::new(
            &h,
            &HoleGroupActionMapping::default(),
            DocumentTemplateStore::default(),
            machining,
        )
        .unwrap();
        let a = d.group_ids()[0];
        let b = d.group_ids()[1];
        assert_eq!(d.group_status(a), HoleMachiningStatus::Machined);
        assert_eq!(d.hole_setups(1), [1].into());
        assert_eq!(d.group_status(b), HoleMachiningStatus::Unmachined);
        d.set_group_action(b, HoleGroupAction::Ignore);
        assert!(d.can_user_approve_group(&h, b));
        d.set_group_as_user_approved(&h, b);
        assert_eq!(d.group_status(b), HoleMachiningStatus::UserApproved);
        assert!(d.can_remove_user_approval_from_group(b));
        d.remove_user_approval_from_group(&h, b);
        assert_eq!(d.group_status(b), HoleMachiningStatus::Unmachined);
    }
}

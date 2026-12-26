//! The Hole Manager API layer (`HoleManager`, `HoleManagerOptions`,
//! `HoleManagerRecognizedHoleGroups`, `HoleManagerRecognizedHoleGroup`,
//! `HoleManagerRecognizedHoles`, `HoleManagerRecognizedHole`, `HoleGroupEditResult`).
//!
//! Group edits never fail through the last error: each checks that the group id is still
//! valid, then the edit's own condition, and reports a refusal in the returned
//! [`HoleGroupEditResult`]. A successful single-group edit returns the edited group; a merge
//! returns the merged group. The message is empty on success, and the group list is filled only
//! on success.

use std::collections::BTreeSet;

use super::hole_group::HoleGroupAction;
use super::machining_mapping::HoleMachiningStatus;
use super::manager::{EditRefusal, HoleManagerData, HoleManagerHost};
use super::mapping::ModelSelectionMode;
use crate::error::{CamError, CamResult};

/// The API group actions (`HoleManagerGroupActions`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleManagerGroupAction {
    /// 0: a hole template is assigned.
    HoleTemplate = 0,
    /// 1: simple drill.
    SimpleDrill = 1,
    /// 2: machined manually.
    Manual = 2,
}

impl HoleManagerGroupAction {
    /// The API value of a native action: a template, simple drill, or manual for anything else.
    #[must_use]
    pub fn of(action: HoleGroupAction) -> Self {
        match action {
            HoleGroupAction::HoleTemplate => HoleManagerGroupAction::HoleTemplate,
            HoleGroupAction::SimpleDrill => HoleManagerGroupAction::SimpleDrill,
            _ => HoleManagerGroupAction::Manual,
        }
    }
}

/// The API machining statuses (`HoleMachiningStatuses`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApiMachiningStatus {
    /// 0.
    Machined = 0,
    /// 1.
    UserApproved = 1,
    /// 2.
    Issues = 2,
    /// 3.
    Unmachined = 3,
}

/// The API machining issues (`MachiningStatusIssues`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApiMachiningIssue {
    /// 0: no issue.
    None = 0,
    /// 1.
    DeletedToolpath = 1,
    /// 2.
    HasError = 2,
    /// 3.
    OutOfDate = 3,
    /// 4.
    Invalidated = 4,
    /// 5.
    HoleUnmachined = 5,
    /// 6.
    PartiallyMachined = 6,
    /// 7.
    ToolpathEmpty = 7,
    /// 8.
    MachinedOneSideOnly = 8,
}

/// The API status and issue of a native status.
#[must_use]
pub fn api_status(s: HoleMachiningStatus) -> (ApiMachiningStatus, ApiMachiningIssue) {
    use HoleMachiningStatus as N;
    match s {
        N::Machined => (ApiMachiningStatus::Machined, ApiMachiningIssue::None),
        N::UserApproved => (ApiMachiningStatus::UserApproved, ApiMachiningIssue::None),
        N::Unmachined => (ApiMachiningStatus::Unmachined, ApiMachiningIssue::None),
        N::Issues => (ApiMachiningStatus::Issues, ApiMachiningIssue::None),
        N::IssuesHoleOneSideMachined => (
            ApiMachiningStatus::Issues,
            ApiMachiningIssue::MachinedOneSideOnly,
        ),
        N::IssuesToolpathInvalidated => {
            (ApiMachiningStatus::Issues, ApiMachiningIssue::Invalidated)
        }
        N::IssuesToolpathEmpty => (ApiMachiningStatus::Issues, ApiMachiningIssue::ToolpathEmpty),
        N::IssuesHolePartiallyMachined => (
            ApiMachiningStatus::Issues,
            ApiMachiningIssue::PartiallyMachined,
        ),
        N::IssuesHoleUnmachined => (
            ApiMachiningStatus::Issues,
            ApiMachiningIssue::HoleUnmachined,
        ),
        N::IssuesToolpathOutOfDate => (ApiMachiningStatus::Issues, ApiMachiningIssue::OutOfDate),
        N::IssuesToolpathError => (ApiMachiningStatus::Issues, ApiMachiningIssue::HasError),
        N::IssuesToolpathDeleted => (
            ApiMachiningStatus::Issues,
            ApiMachiningIssue::DeletedToolpath,
        ),
    }
}

/// The result of a group edit (`HoleGroupEditResult`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HoleGroupEditResult {
    /// `isSuccessful`.
    pub is_successful: bool,
    /// `errorMessage`: empty on success.
    pub error_message: String,
    /// `updatedGroups`: the edited group ids, only on success.
    pub updated_groups: Option<Vec<u32>>,
}

impl HoleGroupEditResult {
    fn ok(groups: Vec<u32>) -> Self {
        HoleGroupEditResult {
            is_successful: true,
            error_message: String::new(),
            updated_groups: Some(groups),
        }
    }

    fn refused(r: EditRefusal) -> Self {
        HoleGroupEditResult {
            is_successful: false,
            error_message: r.message().to_string(),
            updated_groups: None,
        }
    }
}

fn wrap<F>(data: &mut HoleManagerData, group: u32, f: F) -> HoleGroupEditResult
where
    F: FnOnce(&mut HoleManagerData) -> Result<(), EditRefusal>,
{
    if !data.is_valid_group_id(group) {
        return HoleGroupEditResult::refused(EditRefusal::InvalidGroup);
    }
    match f(data) {
        Ok(()) => {
            let id = if data.is_valid_group_id(group) {
                group
            } else {
                data.groups
                    .iter()
                    .find(|g| !g.is_empty())
                    .map_or(group, super::hole_group::HoleGroup::group_id)
            };
            HoleGroupEditResult::ok(vec![id])
        }
        Err(r) => HoleGroupEditResult::refused(r),
    }
}

/// The Hole Manager of a document (`HoleManager`).
#[derive(Clone, Debug)]
pub struct HoleManager {
    /// The engine.
    pub data: HoleManagerData,
    /// The document the manager was taken from.
    pub document: String,
}

/// The length factor between the engine's length unit (mm) and the API's (cm).
const MM_PER_CM: f64 = 10.0;

impl HoleManager {
    /// `HoleManagerOptions.maximumHoleDiameter` in centimetres.
    #[must_use]
    pub fn maximum_hole_diameter(&self) -> f64 {
        self.data.options.maximum_hole_diameter / MM_PER_CM
    }

    /// Sets the maximum diameter (centimetres) and recognises again.
    pub fn set_maximum_hole_diameter(&mut self, host: &dyn HoleManagerHost, cm: f64) -> bool {
        self.data.options.maximum_hole_diameter = cm * MM_PER_CM;
        self.data.refresh(host).is_ok()
    }

    /// `modelSelectionMode`.
    #[must_use]
    pub fn model_selection_mode(&self) -> i32 {
        self.data.selection.mode as i32
    }

    /// Sets the model selection: 0, 1 and 2 map straight through, any other value becomes 0;
    /// the holes are recognised again.
    pub fn set_model_selection_mode(&mut self, host: &dyn HoleManagerHost, mode: i32) -> bool {
        self.data.selection.mode = match mode {
            1 => ModelSelectionMode::SelectedModels,
            2 => ModelSelectionMode::AllModels,
            _ => ModelSelectionMode::SetupModels,
        };
        self.data.refresh(host).is_ok()
    }

    /// The groups, in order (`holeGroups`).
    #[must_use]
    pub fn hole_groups(&self) -> Vec<u32> {
        self.data.group_ids()
    }

    /// `HoleManagerRecognizedHoleGroups.item`.
    ///
    /// # Errors
    /// Code 3 for an index past the count.
    pub fn group_item(&self, index: usize) -> CamResult<u32> {
        self.data
            .group_ids()
            .get(index)
            .copied()
            .ok_or_else(|| CamError::bad_call(format!("there is no hole group {index}")))
    }

    /// `HoleManagerRecognizedHoleGroups.itemById`: none for an unknown id.
    #[must_use]
    pub fn group_by_id(&self, id: u32) -> Option<u32> {
        self.data.is_valid_group_id(id).then_some(id)
    }

    /// `mergeHoleGroups`: refused unless every group can merge; on success the merged group.
    pub fn merge_hole_groups(&mut self, groups: &[u32]) -> HoleGroupEditResult {
        let ids: BTreeSet<u32> = groups.iter().copied().collect();
        if ids.iter().any(|id| !self.data.is_valid_group_id(*id)) {
            return HoleGroupEditResult::refused(EditRefusal::InvalidGroup);
        }
        match self.data.can_merge(&ids) {
            Ok(true) => {}
            _ => return HoleGroupEditResult::refused(EditRefusal::CannotMerge),
        }
        match self.data.merge(&ids) {
            Ok(Some(id)) => HoleGroupEditResult::ok(vec![id]),
            _ => HoleGroupEditResult::refused(EditRefusal::Failed),
        }
    }

    /// `getCurrentAction`.
    #[must_use]
    pub fn current_action(&self, group: u32) -> Option<HoleManagerGroupAction> {
        self.data
            .group(group)
            .map(|g| HoleManagerGroupAction::of(g.action))
    }

    /// `isActionAvailable`: a template needs a matching template, simple drill needs a
    /// simple-drillable group; manual is always available.
    #[must_use]
    pub fn is_action_available(&self, group: u32, action: HoleManagerGroupAction) -> bool {
        let Some(g) = self.data.group(group) else {
            return false;
        };
        match action {
            HoleManagerGroupAction::HoleTemplate => !g.matching_templates.is_empty(),
            HoleManagerGroupAction::SimpleDrill => g.can_simple_drill(),
            HoleManagerGroupAction::Manual => true,
        }
    }

    /// `setHoleGroupAction`: simple drill maps to the native simple drill and manual to the
    /// native ignore; a template action is refused (use the template setters).
    pub fn set_hole_group_action(
        &mut self,
        group: u32,
        action: HoleManagerGroupAction,
    ) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            let native = match action {
                HoleManagerGroupAction::SimpleDrill => HoleGroupAction::SimpleDrill,
                HoleManagerGroupAction::Manual => HoleGroupAction::Ignore,
                HoleManagerGroupAction::HoleTemplate => return Err(EditRefusal::InvalidAction),
            };
            d.set_group_action(group, native);
            Ok(())
        })
    }

    /// `setCurrentTemplateIndex`: an index into the matching templates.
    pub fn set_current_template_index(&mut self, group: u32, index: i64) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            let n = d.group(group).map_or(0, |g| g.matching_templates.len());
            if index < 0 || index as usize >= n {
                return Err(EditRefusal::TemplateIndex);
            }
            d.set_group_action_to_template(group, index as i32);
            Ok(())
        })
    }

    /// `setThreadDesignation`: one of the matching threads.
    pub fn set_thread_designation(&mut self, group: u32, thread: &str) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if thread.is_empty() {
                return Err(EditRefusal::Thread);
            }
            let idx = d.group(group).and_then(|g| {
                g.matching_threads
                    .iter()
                    .position(|t| t.as_ref().is_some_and(|t| t.designation == thread))
            });
            let Some(idx) = idx else {
                return Err(EditRefusal::Thread);
            };
            d.set_group_thread(group, idx as i32);
            Ok(())
        })
    }

    /// `getSelectedThread`: empty when none.
    #[must_use]
    pub fn selected_thread(&self, group: u32) -> String {
        self.data
            .group(group)
            .and_then(|g| g.selected_thread().map(|t| t.designation.clone()))
            .unwrap_or_default()
    }

    /// `setUserApproved`.
    pub fn set_user_approved(
        &mut self,
        host: &dyn HoleManagerHost,
        group: u32,
        approved: bool,
    ) -> HoleGroupEditResult {
        if !self.data.is_valid_group_id(group) {
            return HoleGroupEditResult::refused(EditRefusal::InvalidGroup);
        }
        if approved {
            if !self.data.can_user_approve_group(host, group) {
                return HoleGroupEditResult::refused(EditRefusal::CannotApprove);
            }
            self.data.set_group_as_user_approved(host, group);
        } else {
            if !self.data.can_remove_user_approval_from_group(group) {
                return HoleGroupEditResult::refused(EditRefusal::NotApproved);
            }
            self.data.remove_user_approval_from_group(host, group);
        }
        HoleGroupEditResult::ok(vec![group])
    }

    /// `isUserApproved`: every hole is approved.
    #[must_use]
    pub fn is_user_approved(&self, group: u32) -> bool {
        let ids = self.data.hole_ids(group);
        !ids.is_empty()
            && ids
                .iter()
                .all(|&h| self.data.hole_status(h) == HoleMachiningStatus::UserApproved)
    }

    /// `split`: refused for an empty list or when none of the holes is in the group; holes of
    /// other groups are skipped.
    pub fn split(&mut self, group: u32, holes: &[u32]) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if holes.is_empty() {
                return Err(EditRefusal::NoHoles);
            }
            let mine = d.hole_ids(group);
            let picked: Vec<u32> = holes.iter().copied().filter(|h| mine.contains(h)).collect();
            if picked.is_empty() {
                return Err(EditRefusal::HolesNotFound);
            }
            match d.split(group, &picked) {
                Ok(true) => Ok(()),
                _ => Err(EditRefusal::Failed),
            }
        })
    }

    /// `splitByOrientation`: refused for a group of one orientation.
    pub fn split_by_orientation(&mut self, group: u32) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if !d.group_contains_multiple_orientations(group) {
                return Err(EditRefusal::SingleOrientation);
            }
            match d.split_by_orientation(group) {
                Ok(true) => Ok(()),
                _ => Err(EditRefusal::Failed),
            }
        })
    }

    /// `removeTopSegment` / `removeBottomSegment`.
    pub fn remove_segment(&mut self, group: u32, top: bool) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if !d.can_remove_segment(group) {
                return Err(EditRefusal::CannotRemoveSegment);
            }
            match d.remove_segment(group, top) {
                Ok(true) => Ok(()),
                _ => Err(EditRefusal::Failed),
            }
        })
    }

    /// `restoreRemovedSegments`.
    pub fn restore_removed_segments(&mut self, group: u32) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if !d.can_restore_removed_segments(group).unwrap_or(false) {
                return Err(EditRefusal::CannotRestore);
            }
            match d.restore_removed_segments(group) {
                Ok(true) => Ok(()),
                _ => Err(EditRefusal::Failed),
            }
        })
    }

    /// `swapHoleSides`.
    pub fn swap_hole_sides(&mut self, group: u32) -> HoleGroupEditResult {
        wrap(&mut self.data, group, |d| {
            if !d.can_swap_hole_sides(group) {
                return Err(EditRefusal::CannotSwap);
            }
            match d.swap_hole_sides(group) {
                Ok(true) => Ok(()),
                _ => Err(EditRefusal::Failed),
            }
        })
    }
}

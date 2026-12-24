//! Which toolpaths machine which holes, and the holes users approved
//! (`HoleMachiningActionMapping`), with the machining status of a hole
//! (`HoleMachiningStatus`).

use std::collections::{BTreeMap, BTreeSet};

use super::hole_signature::HoleSignature;
use super::pmi::BadOptionalAccess;
use super::segment::{TemplateError, stoi, stoul};
use crate::xml::Element;

/// The machining status of a hole (`HoleMachiningStatus`), in native order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum HoleMachiningStatus {
    /// 0.
    Machined = 0,
    /// 1.
    UserApproved = 1,
    /// 2.
    Issues = 2,
    /// 3.
    IssuesHoleOneSideMachined = 3,
    /// 4.
    IssuesToolpathInvalidated = 4,
    /// 5.
    IssuesToolpathEmpty = 5,
    /// 6.
    IssuesHolePartiallyMachined = 6,
    /// 7.
    IssuesHoleUnmachined = 7,
    /// 8.
    IssuesToolpathOutOfDate = 8,
    /// 9.
    IssuesToolpathError = 9,
    /// 10.
    IssuesToolpathDeleted = 10,
    /// 11.
    Unmachined = 11,
}

impl HoleMachiningStatus {
    /// Every status, in order.
    pub const ALL: [HoleMachiningStatus; 12] = [
        HoleMachiningStatus::Machined,
        HoleMachiningStatus::UserApproved,
        HoleMachiningStatus::Issues,
        HoleMachiningStatus::IssuesHoleOneSideMachined,
        HoleMachiningStatus::IssuesToolpathInvalidated,
        HoleMachiningStatus::IssuesToolpathEmpty,
        HoleMachiningStatus::IssuesHolePartiallyMachined,
        HoleMachiningStatus::IssuesHoleUnmachined,
        HoleMachiningStatus::IssuesToolpathOutOfDate,
        HoleMachiningStatus::IssuesToolpathError,
        HoleMachiningStatus::IssuesToolpathDeleted,
        HoleMachiningStatus::Unmachined,
    ];

    /// The persisted token (`holeMachiningStatusToWstring`).
    #[must_use]
    pub fn token(self) -> &'static str {
        match self {
            HoleMachiningStatus::Machined => "Machined",
            HoleMachiningStatus::UserApproved => "UserApproved",
            HoleMachiningStatus::Issues => "Issues",
            HoleMachiningStatus::IssuesHoleOneSideMachined => "IssuesHoleOneSideMachined",
            HoleMachiningStatus::IssuesToolpathInvalidated => "IssuesToolpathInvalidated",
            HoleMachiningStatus::IssuesToolpathEmpty => "IssuesToolpathEmpty",
            HoleMachiningStatus::IssuesHolePartiallyMachined => "IssuesHolePartiallyMachined",
            HoleMachiningStatus::IssuesHoleUnmachined => "IssuesHoleUnmachined",
            HoleMachiningStatus::IssuesToolpathOutOfDate => "IssuesToolpathOutOfDate",
            HoleMachiningStatus::IssuesToolpathError => "IssuesToolpathError",
            HoleMachiningStatus::IssuesToolpathDeleted => "IssuesToolpathDeleted",
            HoleMachiningStatus::Unmachined => "Unmachined",
        }
    }

    /// The status of a token.
    #[must_use]
    pub fn from_token(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|v| v.token() == s)
    }

    /// The status of a group from its holes' (`getMachiningStatusForGroup`): unmachined when
    /// there are no holes or any is unmachined, else the generic issue state when any hole has
    /// an issue, else approved when any is approved, else machined.
    pub fn combine(statuses: impl IntoIterator<Item = HoleMachiningStatus>) -> Self {
        let all: Vec<HoleMachiningStatus> = statuses.into_iter().collect();
        if all.is_empty() || all.contains(&HoleMachiningStatus::Unmachined) {
            return HoleMachiningStatus::Unmachined;
        }
        if all.iter().any(|s| s.is_issues_state()) {
            return HoleMachiningStatus::Issues;
        }
        if all.contains(&HoleMachiningStatus::UserApproved) {
            return HoleMachiningStatus::UserApproved;
        }
        HoleMachiningStatus::Machined
    }

    /// `isIssuesState`: any of the issue states (2 to 10).
    #[must_use]
    pub fn is_issues_state(self) -> bool {
        (self as u32).wrapping_sub(2) < 9
    }
}

/// Who approved a hole and when (`UserApproval`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UserApproval {
    /// `UserName`.
    pub user_name: String,
    /// `ApprovalTime`: Unix time in seconds.
    pub approval_time: i64,
}

/// The holes one hole-machining operation machines on one side with its toolpaths (one
/// `HoleMachiningAction`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HoleMachiningEntry {
    /// The signature of the holes.
    pub signature: Option<HoleSignature>,
    /// `Side`: the template side the toolpaths machine (0 top, 1 bottom).
    pub side: i32,
    /// `IsDoubleSided`: the holes are machined from both sides.
    pub double_sided: bool,
    /// `HolesMachined`: the hole ids.
    pub holes: Vec<u32>,
    /// `HoleMachiningId`: the hole-machining operation that made the toolpaths.
    pub machining_id: i32,
    /// `ToolpathIds`.
    pub toolpaths: Vec<i32>,
}

/// What a drilling operation reports about the recognised holes (`DrillingResult`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DrillingResult {
    /// The holes it leaves unmachined.
    pub unmachined: Vec<u32>,
    /// The holes it machines in part.
    pub partially_machined: Vec<u32>,
}

/// The state of a document object the status evaluation reads.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MachiningObject {
    /// The object is a toolpath operation (`isToolpathStrategy`).
    pub is_toolpath: bool,
    /// The operation is a drilling strategy (`isDrillingStrategy`).
    pub is_drilling_strategy: bool,
    /// The number of errors.
    pub errors: usize,
    /// `isValid`: the toolpath is up to date.
    pub is_valid: bool,
    /// `hasMovement`.
    pub has_movement: bool,
    /// `isGeneratingToolpath`.
    pub is_generating: bool,
    /// For a drilling operation, its result over the recognised holes.
    pub drilling: Option<DrillingResult>,
    /// For a drilling operation, the operations it references (`getReferencedOperations`).
    pub referenced_operations: Vec<i32>,
}

/// The document objects the evaluation reads (`IronObjectTree`).
pub trait MachiningTree {
    /// The object with an id.
    fn object(&self, id: i32) -> Option<MachiningObject>;
    /// The id of the setup an object belongs to.
    fn setup_of(&self, id: i32) -> Option<i32>;
}

/// The evaluated status of a hole and the setups whose toolpaths machine it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HoleStatusEntry {
    /// The status.
    pub status: HoleMachiningStatus,
    /// The setup ids.
    pub setups: BTreeSet<i32>,
}

/// One hole's toolpath results while the statuses are evaluated.
#[derive(Default)]
struct HoleSides {
    machined: bool,
    double_sided: bool,
    sides: BTreeMap<i32, HoleMachiningStatus>,
    setups: BTreeSet<i32>,
}

/// The holes the toolpaths machine and the user approvals of a document.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HoleMachiningActionMapping {
    /// `HoleMachiningEntries`, in order.
    pub entries: Vec<HoleMachiningEntry>,
    /// `UserApprovedHoles`: approved holes by id.
    pub approvals: BTreeMap<u32, UserApproval>,
    /// `ToolpathsInvalidated`: the toolpaths invalidated since they were generated.
    pub invalidated: BTreeSet<i32>,
    /// `DuplicatedToolpaths`: per original toolpath, its copies.
    pub duplicates: BTreeMap<i32, BTreeSet<i32>>,
    /// Toolpath copies made under a copied hole-machining operation before the operation's
    /// own copy was reported, by (original toolpath, new operation). Not persisted.
    pub pending_copies: BTreeMap<(i32, i32), i32>,
}

/// What a copy reported to [`HoleMachiningActionMapping::object_created`] is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CreatedObject {
    /// A toolpath operation, with the hole-machining operation it sits under (the nearest
    /// ancestor of that kind), if any.
    Toolpath {
        /// The hole-machining operation.
        machine_holes: Option<i32>,
    },
    /// A hole-machining operation.
    MachineHoles,
    /// Anything else.
    Other,
}

impl HoleMachiningActionMapping {
    /// `addHoleMachiningAction`.
    pub fn add_hole_machining_action(
        &mut self,
        signature: &HoleSignature,
        side: i32,
        holes: &[u32],
        machining_id: i32,
        toolpaths: &[i32],
        double_sided: bool,
    ) {
        self.entries.push(HoleMachiningEntry {
            signature: Some(signature.clone()),
            side,
            double_sided,
            holes: holes.to_vec(),
            machining_id,
            toolpaths: toolpaths.to_vec(),
        });
    }

    /// `userApproveHole`.
    pub fn user_approve_hole(&mut self, hole: u32, approval: UserApproval) {
        self.approvals.insert(hole, approval);
    }

    /// `removeUserApproval`.
    pub fn remove_user_approval(&mut self, hole: u32) {
        self.approvals.remove(&hole);
    }

    /// `getUserApproval`.
    #[must_use]
    pub fn user_approval(&self, hole: u32) -> Option<&UserApproval> {
        self.approvals.get(&hole)
    }

    /// The original of a copied toolpath, or the toolpath itself.
    fn original_of(&self, toolpath: i32) -> i32 {
        self.duplicates
            .iter()
            .find(|(_, copies)| copies.contains(&toolpath))
            .map_or(toolpath, |(&original, _)| original)
    }

    /// Whether an object exists and is a toolpath operation.
    fn exists(tree: &dyn MachiningTree, id: i32) -> bool {
        tree.object(id).is_some_and(|o| o.is_toolpath)
    }

    /// `getAllHolesMachined`: the holes of every entry with at least one existing toolpath.
    #[must_use]
    pub fn all_holes_machined(&self, tree: &dyn MachiningTree) -> BTreeSet<u32> {
        let mut out = BTreeSet::new();
        for e in &self.entries {
            if e.toolpaths.iter().any(|&t| Self::exists(tree, t)) {
                out.extend(e.holes.iter().copied());
            }
        }
        out
    }

    /// `getHolesForToolpath`: the holes the entries of a hole-machining operation machine with
    /// a toolpath (a copied toolpath counts as its original).
    #[must_use]
    pub fn holes_for_toolpath(&self, machining_id: i32, toolpath: i32) -> BTreeSet<u32> {
        let tp = self.original_of(toolpath);
        let mut out = BTreeSet::new();
        for e in &self.entries {
            if e.machining_id == machining_id && e.toolpaths.contains(&tp) {
                out.extend(e.holes.iter().copied());
            }
        }
        out
    }

    /// `getHolesMachinedByMachineHolesObject`: the holes of the entries of a hole-machining
    /// operation with at least one existing toolpath.
    #[must_use]
    pub fn holes_machined_by_machining(
        &self,
        machining_id: i32,
        tree: &dyn MachiningTree,
    ) -> BTreeSet<u32> {
        let mut out = BTreeSet::new();
        for e in &self.entries {
            if e.machining_id == machining_id && e.toolpaths.iter().any(|&t| Self::exists(tree, t))
            {
                out.extend(e.holes.iter().copied());
            }
        }
        out
    }

    /// `getHolesMachinedByToolpath`: the holes of every entry with the toolpath (a copied
    /// toolpath counts as its original).
    #[must_use]
    pub fn holes_machined_by_toolpath(&self, toolpath: i32) -> BTreeSet<u32> {
        let tp = self.original_of(toolpath);
        let mut out = BTreeSet::new();
        for e in &self.entries {
            if e.toolpaths.contains(&tp) {
                out.extend(e.holes.iter().copied());
            }
        }
        out
    }

    /// `getSidesMachinedForHoleImpl`: the sides of the entries (of one hole-machining
    /// operation, when given) with the hole and at least one existing toolpath.
    #[must_use]
    pub fn sides_machined_for_hole(
        &self,
        hole: u32,
        machining_id: Option<i32>,
        tree: &dyn MachiningTree,
    ) -> BTreeSet<i32> {
        let mut out = BTreeSet::new();
        for e in &self.entries {
            if machining_id.is_some_and(|m| m != e.machining_id) || !e.holes.contains(&hole) {
                continue;
            }
            if e.toolpaths.iter().any(|&t| Self::exists(tree, t)) {
                out.insert(e.side);
            }
        }
        out
    }

    /// `getToolpathsForHole`: the toolpaths of a hole-machining operation's entries with the
    /// hole, in entry order.
    #[must_use]
    pub fn toolpaths_for_hole(&self, hole: u32, machining_id: i32) -> Vec<i32> {
        let mut out = Vec::new();
        for e in &self.entries {
            if e.machining_id == machining_id && e.holes.contains(&hole) {
                out.extend(e.toolpaths.iter().copied());
            }
        }
        out
    }

    /// `holeHasGeneratingToolpaths`: a toolpath of an entry with the hole, or one of its
    /// copies, is generating.
    #[must_use]
    pub fn hole_has_generating_toolpaths(&self, hole: u32, tree: &dyn MachiningTree) -> bool {
        for e in self.entries.iter().filter(|e| e.holes.contains(&hole)) {
            for &tp in &e.toolpaths {
                let mut ids = self.duplicates.get(&tp).cloned().unwrap_or_default();
                ids.insert(tp);
                if ids
                    .iter()
                    .any(|&id| tree.object(id).is_some_and(|o| o.is_generating))
                {
                    return true;
                }
            }
        }
        false
    }

    /// `removeMachiningEntryForHole`: the hole leaves the entries of a hole-machining operation
    /// that hold it, entries left without holes are removed, and the toolpaths of the entries
    /// it left are returned (in entry order).
    pub fn remove_machining_entry_for_hole(&mut self, hole: u32, machining_id: i32) -> Vec<i32> {
        let mut out = Vec::new();
        for e in &mut self.entries {
            if e.machining_id == machining_id && e.holes.contains(&hole) {
                out.extend(e.toolpaths.iter().copied());
                e.holes.retain(|&h| h != hole);
            }
        }
        self.entries
            .retain(|e| !(e.machining_id == machining_id && e.holes.is_empty()));
        out
    }

    /// `toolpathInvalidated`: a toolpath that is not a drilling strategy was invalidated; it is
    /// recorded and the approvals of the holes of every entry with it (or with an original it
    /// copies) are removed.
    pub fn toolpath_invalidated(&mut self, id: i32, object: &MachiningObject) {
        if !object.is_toolpath || object.is_drilling_strategy {
            return;
        }
        self.invalidated.insert(id);
        let mut holes = Vec::new();
        for e in &self.entries {
            let hit = e
                .toolpaths
                .iter()
                .any(|&tp| tp == id || self.duplicates.get(&tp).is_some_and(|c| c.contains(&id)));
            if hit {
                holes.extend(e.holes.iter().copied());
            }
        }
        for h in holes {
            self.approvals.remove(&h);
        }
    }

    /// `objectCreated`: an object `id` was made as a copy of `original` in this document.
    ///
    /// A copied toolpath (its original taken back to the first original when the original is
    /// itself a copy) under a hole-machining operation: when an entry of that operation has
    /// the original, the copy is recorded among the original's copies; otherwise, when the
    /// operation's id is not negative and no entry belongs to it yet, the copy is held until
    /// the operation's own copy is reported. A copied hole-machining operation: every entry of
    /// the original operation is repeated for the copy, each toolpath replaced by the held copy
    /// made under the new operation (or -1 when there is none), and the held copies are
    /// dropped.
    pub fn object_created(&mut self, id: i32, original: i32, kind: CreatedObject) {
        match kind {
            CreatedObject::Toolpath { machine_holes } => {
                let original = self.original_of(original);
                let Some(mh) = machine_holes else { return };
                let known = self
                    .entries
                    .iter()
                    .any(|e| e.machining_id == mh && e.toolpaths.contains(&original));
                if known {
                    self.duplicates.entry(original).or_default().insert(id);
                } else if mh >= 0 && !self.entries.iter().any(|e| e.machining_id == mh) {
                    self.pending_copies.insert((original, mh), id);
                }
            }
            CreatedObject::MachineHoles => {
                let count = self.entries.len();
                for i in 0..count {
                    if self.entries[i].machining_id != original {
                        continue;
                    }
                    let mut copy = self.entries[i].clone();
                    copy.toolpaths = copy
                        .toolpaths
                        .iter()
                        .map(|&tp| self.pending_copies.get(&(tp, id)).copied().unwrap_or(-1))
                        .collect();
                    copy.machining_id = id;
                    self.entries.push(copy);
                }
                self.pending_copies.clear();
            }
            CreatedObject::Other => {}
        }
    }

    /// `filterOutFallbackParentOperations`: the operations a drilling operation of the list
    /// references are taken out of the list (the first occurrence of each).
    fn filter_out_fallback_parent_operations(toolpaths: &mut Vec<i32>, tree: &dyn MachiningTree) {
        let original = toolpaths.clone();
        for id in original {
            let Some(obj) = tree.object(id) else { continue };
            if obj.drilling.is_none() {
                continue;
            }
            for r in obj.referenced_operations {
                if let Some(p) = toolpaths.iter().position(|&t| t == r) {
                    toolpaths.remove(p);
                }
            }
        }
    }

    /// `evaluateMachiningStatusForToolpath`: the best status over the toolpath and its copies
    /// (copies of copies included), and the setups they belong to. Per toolpath: deleted when
    /// it is missing or no toolpath, else error when it has errors, else out of date when it is
    /// not valid, else unmachined or partially machined when its drilling result says so for
    /// the hole, else empty when it is no drilling strategy and has no movement, else
    /// invalidated when recorded so, else machined.
    #[must_use]
    pub fn evaluate_status_for_toolpath(
        &self,
        hole: u32,
        toolpath: i32,
        tree: &dyn MachiningTree,
    ) -> (HoleMachiningStatus, BTreeSet<i32>) {
        let mut ids = vec![toolpath];
        let mut i = 0;
        while i < ids.len() {
            if let Some(copies) = self.duplicates.get(&ids[i]) {
                for &c in copies {
                    if !ids.contains(&c) {
                        ids.push(c);
                    }
                }
            }
            i += 1;
        }
        let mut best = HoleMachiningStatus::Unmachined;
        let mut setups = BTreeSet::new();
        for &id in &ids {
            let status = match tree.object(id).filter(|o| o.is_toolpath) {
                None => HoleMachiningStatus::IssuesToolpathDeleted,
                Some(o) => {
                    let drilling = o.drilling.clone().unwrap_or_default();
                    if o.errors > 0 {
                        HoleMachiningStatus::IssuesToolpathError
                    } else if !o.is_valid {
                        HoleMachiningStatus::IssuesToolpathOutOfDate
                    } else if drilling.unmachined.contains(&hole) {
                        HoleMachiningStatus::IssuesHoleUnmachined
                    } else if drilling.partially_machined.contains(&hole) {
                        HoleMachiningStatus::IssuesHolePartiallyMachined
                    } else if !o.is_drilling_strategy && !o.has_movement {
                        HoleMachiningStatus::IssuesToolpathEmpty
                    } else if self.invalidated.contains(&id) {
                        HoleMachiningStatus::IssuesToolpathInvalidated
                    } else {
                        HoleMachiningStatus::Machined
                    }
                }
            };
            best = best.min(status);
            if let Some(s) = tree.setup_of(id) {
                setups.insert(s);
            }
        }
        (best, setups)
    }

    /// `evaluateMachiningStatus`: the status of each hole. Every entry with the hole gives a
    /// status for its side: the worst of its toolpaths' (after drilling operations' fallback
    /// parents are taken out), or unmachined when it has none or every one is deleted; a side
    /// keeps its best status. A hole no entry machines is unmachined. A hole of a double-sided
    /// entry takes the worse of its two sides when both have a status other than unmachined,
    /// else the one side's, raised to one side machined when that is machined or approved;
    /// with neither side, unmachined. Any other hole takes its best side. A status worse than
    /// approved becomes approved when the user approved the hole.
    #[must_use]
    pub fn evaluate_machining_status(
        &self,
        holes: &[u32],
        tree: &dyn MachiningTree,
    ) -> BTreeMap<u32, HoleStatusEntry> {
        let mut work: BTreeMap<u32, HoleSides> =
            holes.iter().map(|&h| (h, HoleSides::default())).collect();
        for e in &self.entries {
            let mut toolpaths = e.toolpaths.clone();
            Self::filter_out_fallback_parent_operations(&mut toolpaths, tree);
            for hole in &e.holes {
                let Some(w) = work.get_mut(hole) else {
                    continue;
                };
                let mut statuses = Vec::new();
                let mut setups = BTreeSet::new();
                for &tp in &toolpaths {
                    let (s, set) = self.evaluate_status_for_toolpath(*hole, tp, tree);
                    statuses.push(s);
                    setups.extend(set);
                }
                let status = if statuses
                    .iter()
                    .all(|&s| s == HoleMachiningStatus::IssuesToolpathDeleted)
                {
                    HoleMachiningStatus::Unmachined
                } else {
                    statuses
                        .iter()
                        .copied()
                        .max()
                        .unwrap_or(HoleMachiningStatus::Unmachined)
                };
                w.machined = true;
                if e.double_sided {
                    w.double_sided = true;
                }
                let side = w.sides.entry(e.side).or_insert(status);
                if status < *side {
                    *side = status;
                }
                w.setups.extend(setups);
            }
        }
        let mut out = BTreeMap::new();
        for (hole, w) in work {
            let mut status = HoleMachiningStatus::Unmachined;
            if w.machined {
                if w.double_sided {
                    let side = |s: i32| {
                        w.sides
                            .get(&s)
                            .copied()
                            .filter(|&v| v != HoleMachiningStatus::Unmachined)
                    };
                    status = match (side(0), side(1)) {
                        (Some(a), Some(b)) => a.max(b),
                        (Some(v), None) | (None, Some(v)) => {
                            if v < HoleMachiningStatus::Issues {
                                HoleMachiningStatus::IssuesHoleOneSideMachined
                            } else {
                                v
                            }
                        }
                        (None, None) => HoleMachiningStatus::Unmachined,
                    };
                } else if let Some(&best) = w.sides.values().min() {
                    status = best;
                }
            }
            if status > HoleMachiningStatus::UserApproved && self.approvals.contains_key(&hole) {
                status = HoleMachiningStatus::UserApproved;
            }
            out.insert(
                hole,
                HoleStatusEntry {
                    status,
                    setups: w.setups,
                },
            );
        }
        out
    }

    /// `getAsXmlFragment`: a `HoleMachiningData` element with the entries, the approvals, the
    /// invalidated toolpaths and the copies, each only when there are any.
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut root = Element::new("HoleMachiningData");
        if !self.entries.is_empty() {
            let mut entries = Element::new("HoleMachiningEntries");
            for e in &self.entries {
                let mut a = Element::new("HoleMachiningAction");
                if let Some(s) = &e.signature {
                    a = a.child(s.to_xml()?);
                }
                a = a
                    .attr("Side", e.side.to_string())
                    .attr("IsDoubleSided", if e.double_sided { "1" } else { "0" });
                let mut machined = Element::new("HolesMachined");
                for h in &e.holes {
                    machined = machined.child(Element::new("HoleId").attr("value", h.to_string()));
                }
                a = a
                    .child(machined)
                    .attr("HoleMachiningId", e.machining_id.to_string());
                let mut ids = Element::new("ToolpathIds");
                for t in &e.toolpaths {
                    ids = ids.child(Element::new("ToolpathId").attr("value", t.to_string()));
                }
                entries = entries.child(a.child(ids));
            }
            root = root.child(entries);
        }
        if !self.approvals.is_empty() {
            let mut approved = Element::new("UserApprovedHoles");
            for (h, a) in &self.approvals {
                approved = approved.child(
                    Element::new("HoleId")
                        .attr("value", h.to_string())
                        .attr("UserName", a.user_name.clone())
                        .attr("ApprovalTime", a.approval_time.to_string()),
                );
            }
            root = root.child(approved);
        }
        if !self.invalidated.is_empty() {
            let mut inv = Element::new("ToolpathsInvalidated");
            for t in &self.invalidated {
                inv = inv.child(Element::new("ToolpathId").attr("value", t.to_string()));
            }
            root = root.child(inv);
        }
        if !self.duplicates.is_empty() {
            let mut dup = Element::new("DuplicatedToolpaths");
            for (original, copies) in &self.duplicates {
                let mut d =
                    Element::new("DuplicateEntry").attr("OriginalToolpathId", original.to_string());
                for c in copies {
                    d = d.child(Element::new("DuplicateToolpathId").attr("value", c.to_string()));
                }
                dup = dup.child(d);
            }
            root = root.child(dup);
        }
        Ok(root)
    }

    /// `HoleMachiningActionMapping(const DOM::Element&)`: the mapping read from its element.
    /// Missing attributes keep their defaults; numbers go through the standard conversions.
    pub fn from_xml(e: &Element) -> Result<Self, TemplateError> {
        let mut m = HoleMachiningActionMapping::default();
        for c in &e.children {
            match c.name.as_str() {
                "HoleMachiningEntries" => {
                    for a in c.find_all("HoleMachiningAction") {
                        m.entries.push(Self::entry_from_xml(a)?);
                    }
                }
                "UserApprovedHoles" => {
                    for h in c.find_all("HoleId") {
                        let id = stoul(h.get("value").unwrap_or_default())?;
                        let approval = m.approvals.entry(id).or_default();
                        if let Some(u) = h.get("UserName") {
                            approval.user_name = u.to_string();
                        }
                        if let Some(t) = h.get("ApprovalTime") {
                            approval.approval_time = stoll(t)?;
                        }
                    }
                }
                "ToolpathsInvalidated" => {
                    for t in c.find_all("ToolpathId") {
                        m.invalidated
                            .insert(stoi(t.get("value").unwrap_or_default())?);
                    }
                }
                "DuplicatedToolpaths" => {
                    for d in c.find_all("DuplicateEntry") {
                        let original = stoi(d.get("OriginalToolpathId").unwrap_or_default())?;
                        let copies = m.duplicates.entry(original).or_default();
                        for t in d.find_all("DuplicateToolpathId") {
                            copies.insert(stoi(t.get("value").unwrap_or_default())?);
                        }
                    }
                }
                _ => {}
            }
        }
        Ok(m)
    }

    fn entry_from_xml(a: &Element) -> Result<HoleMachiningEntry, TemplateError> {
        let mut e = HoleMachiningEntry::default();
        if let Some(s) = a.find("holeSignature") {
            e.signature = Some(HoleSignature::from_xml(s)?);
        }
        if let Some(s) = a.get("Side") {
            e.side = stoi(s)?;
        }
        if let Some(s) = a.get("IsDoubleSided") {
            e.double_sided = s == "1";
        }
        if let Some(hm) = a.find("HolesMachined") {
            for h in hm.find_all("HoleId") {
                e.holes.push(stoul(h.get("value").unwrap_or_default())?);
            }
        }
        if let Some(ids) = a.find("ToolpathIds") {
            for t in ids.find_all("ToolpathId") {
                e.toolpaths.push(stoi(t.get("value").unwrap_or_default())?);
            }
        }
        if let Some(s) = a.get("HoleMachiningId") {
            e.machining_id = stoi(s)?;
        }
        Ok(e)
    }
}

/// `std::stoll`.
fn stoll(text: &str) -> Result<i64, TemplateError> {
    let t = text.trim_start();
    let end = t
        .char_indices()
        .take_while(|&(i, c)| c.is_ascii_digit() || (i == 0 && (c == '-' || c == '+')))
        .map(|(i, c)| i + c.len_utf8())
        .last()
        .unwrap_or(0);
    let digits = &t[..end];
    if !digits.bytes().any(|b| b.is_ascii_digit()) {
        return Err(TemplateError::Number("invalid stoll argument".into()));
    }
    digits
        .parse::<i64>()
        .map_err(|_| TemplateError::Number("stoll argument out of range".into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Tree {
        objects: BTreeMap<i32, MachiningObject>,
        setups: BTreeMap<i32, i32>,
    }

    impl MachiningTree for Tree {
        fn object(&self, id: i32) -> Option<MachiningObject> {
            self.objects.get(&id).cloned()
        }
        fn setup_of(&self, id: i32) -> Option<i32> {
            self.setups.get(&id).copied()
        }
    }

    fn good() -> MachiningObject {
        MachiningObject {
            is_toolpath: true,
            is_valid: true,
            has_movement: true,
            ..MachiningObject::default()
        }
    }

    fn entry(side: i32, double: bool, holes: &[u32], tps: &[i32]) -> HoleMachiningEntry {
        HoleMachiningEntry {
            signature: None,
            side,
            double_sided: double,
            holes: holes.to_vec(),
            machining_id: 7,
            toolpaths: tps.to_vec(),
        }
    }

    use HoleMachiningStatus as S;

    #[test]
    fn toolpath_status_order() {
        let mut t = Tree::default();
        let m = HoleMachiningActionMapping {
            invalidated: [6].into(),
            ..Default::default()
        };
        t.objects.insert(
            1,
            MachiningObject {
                errors: 1,
                is_valid: false,
                ..good()
            },
        );
        t.objects.insert(
            2,
            MachiningObject {
                is_valid: false,
                ..good()
            },
        );
        t.objects.insert(
            3,
            MachiningObject {
                drilling: Some(DrillingResult {
                    unmachined: vec![5],
                    partially_machined: vec![5],
                }),
                ..good()
            },
        );
        t.objects.insert(
            4,
            MachiningObject {
                drilling: Some(DrillingResult {
                    unmachined: vec![],
                    partially_machined: vec![5],
                }),
                ..good()
            },
        );
        t.objects.insert(
            5,
            MachiningObject {
                has_movement: false,
                ..good()
            },
        );
        t.objects.insert(6, good());
        t.objects.insert(
            7,
            MachiningObject {
                is_toolpath: false,
                ..good()
            },
        );
        t.objects.insert(
            8,
            MachiningObject {
                has_movement: false,
                is_drilling_strategy: true,
                ..good()
            },
        );
        let s = |tp| m.evaluate_status_for_toolpath(5, tp, &t).0;
        assert_eq!(s(1), S::IssuesToolpathError);
        assert_eq!(s(2), S::IssuesToolpathOutOfDate);
        assert_eq!(s(3), S::IssuesHoleUnmachined);
        assert_eq!(s(4), S::IssuesHolePartiallyMachined);
        assert_eq!(s(5), S::IssuesToolpathEmpty);
        assert_eq!(s(6), S::IssuesToolpathInvalidated);
        assert_eq!(s(7), S::IssuesToolpathDeleted);
        assert_eq!(s(99), S::IssuesToolpathDeleted);
        assert_eq!(s(8), S::Machined);
    }

    #[test]
    fn copies_take_the_best_status_and_setups_collect() {
        let mut t = Tree::default();
        t.objects.insert(
            1,
            MachiningObject {
                is_valid: false,
                ..good()
            },
        );
        t.objects.insert(2, good());
        t.setups.insert(1, 100);
        t.setups.insert(2, 200);
        let m = HoleMachiningActionMapping {
            duplicates: [(1, [2].into())].into(),
            ..Default::default()
        };
        let (s, setups) = m.evaluate_status_for_toolpath(5, 1, &t);
        assert_eq!(s, S::Machined);
        assert_eq!(setups, [100, 200].into());
    }

    #[test]
    fn hole_status_combines_toolpaths_sides_and_approval() {
        let mut t = Tree::default();
        t.objects.insert(1, good());
        t.objects.insert(
            2,
            MachiningObject {
                is_valid: false,
                ..good()
            },
        );
        let mut m = HoleMachiningActionMapping::default();
        // Worst toolpath of an entry.
        m.entries.push(entry(0, false, &[10], &[1, 2]));
        // Every toolpath deleted: unmachined.
        m.entries.push(entry(0, false, &[11], &[50, 51]));
        // Best side wins for a single-sided hole.
        m.entries.push(entry(0, false, &[12], &[2]));
        m.entries.push(entry(1, false, &[12], &[1]));
        // Double-sided with one side only: one side machined.
        m.entries.push(entry(0, true, &[13], &[1]));
        // Double-sided, both sides: the worse.
        m.entries.push(entry(0, true, &[14], &[1]));
        m.entries.push(entry(1, true, &[14], &[2]));
        // Approved issue.
        m.entries.push(entry(0, false, &[15], &[2]));
        m.approvals.insert(15, UserApproval::default());
        // Approved hole no entry machines.
        m.approvals.insert(16, UserApproval::default());
        let r = m.evaluate_machining_status(&[10, 11, 12, 13, 14, 15, 16, 17], &t);
        let st = |h| r[&h].status;
        assert_eq!(st(10), S::IssuesToolpathOutOfDate);
        assert_eq!(st(11), S::Unmachined);
        assert_eq!(st(12), S::Machined);
        assert_eq!(st(13), S::IssuesHoleOneSideMachined);
        assert_eq!(st(14), S::IssuesToolpathOutOfDate);
        assert_eq!(st(15), S::UserApproved);
        assert_eq!(st(16), S::UserApproved);
        assert_eq!(st(17), S::Unmachined);
    }

    #[test]
    fn drilling_fallback_parents_are_left_out() {
        let mut t = Tree::default();
        t.objects.insert(
            1,
            MachiningObject {
                is_valid: false,
                ..good()
            },
        );
        t.objects.insert(
            2,
            MachiningObject {
                drilling: Some(DrillingResult::default()),
                referenced_operations: vec![1],
                ..good()
            },
        );
        let mut m = HoleMachiningActionMapping::default();
        m.entries.push(entry(0, false, &[10], &[1, 2]));
        assert_eq!(
            m.evaluate_machining_status(&[10], &t)[&10].status,
            S::Machined
        );
    }

    #[test]
    fn invalidation_removes_approvals() {
        let mut m = HoleMachiningActionMapping::default();
        m.entries.push(entry(0, false, &[10, 11], &[3]));
        m.entries.push(entry(0, false, &[12], &[4]));
        m.duplicates.insert(4, [9].into());
        for h in [10, 11, 12, 13] {
            m.approvals.insert(h, UserApproval::default());
        }
        m.toolpath_invalidated(3, &good());
        assert_eq!(
            m.approvals.keys().copied().collect::<Vec<_>>(),
            vec![12, 13]
        );
        m.toolpath_invalidated(9, &good());
        assert_eq!(m.approvals.keys().copied().collect::<Vec<_>>(), vec![13]);
        assert_eq!(m.invalidated, [3, 9].into());
        m.toolpath_invalidated(
            20,
            &MachiningObject {
                is_drilling_strategy: true,
                ..good()
            },
        );
        assert!(!m.invalidated.contains(&20));
    }

    #[test]
    fn queries_and_removal() {
        let mut t = Tree::default();
        t.objects.insert(3, good());
        let mut m = HoleMachiningActionMapping::default();
        m.entries.push(entry(0, false, &[10, 11], &[3]));
        m.entries.push(entry(1, false, &[10], &[4]));
        m.duplicates.insert(3, [30].into());
        assert_eq!(m.holes_for_toolpath(7, 30), [10, 11].into());
        assert_eq!(m.holes_machined_by_toolpath(4), [10].into());
        assert_eq!(m.all_holes_machined(&t), [10, 11].into());
        assert_eq!(m.sides_machined_for_hole(10, None, &t), [0].into());
        assert_eq!(m.toolpaths_for_hole(10, 7), vec![3, 4]);
        assert_eq!(m.remove_machining_entry_for_hole(10, 7), vec![3, 4]);
        assert_eq!(m.entries.len(), 1);
        assert_eq!(m.entries[0].holes, vec![11]);
    }

    #[test]
    fn copies_are_tracked_and_copied_operations_repeat_entries() {
        let mut m = HoleMachiningActionMapping::default();
        m.entries.push(entry(0, false, &[10], &[3, 4]));
        // A toolpath copied inside the same operation becomes a copy of its original.
        m.object_created(
            30,
            3,
            CreatedObject::Toolpath {
                machine_holes: Some(7),
            },
        );
        assert_eq!(m.duplicates[&3], [30].into());
        // A copy of a copy is recorded against the first original.
        m.object_created(
            31,
            30,
            CreatedObject::Toolpath {
                machine_holes: Some(7),
            },
        );
        assert_eq!(m.duplicates[&3], [30, 31].into());
        // Copying the operation: its toolpath copies arrive first and are held.
        m.object_created(
            40,
            3,
            CreatedObject::Toolpath {
                machine_holes: Some(8),
            },
        );
        assert_eq!(m.pending_copies.get(&(3, 8)), Some(&40));
        m.object_created(8, 7, CreatedObject::MachineHoles);
        assert!(m.pending_copies.is_empty());
        assert_eq!(m.entries[1].machining_id, 8);
        assert_eq!(m.entries[1].toolpaths, vec![40, -1]);
        // Without an operation nothing happens.
        m.object_created(
            50,
            4,
            CreatedObject::Toolpath {
                machine_holes: None,
            },
        );
        assert!(!m.duplicates.contains_key(&4));
    }

    #[test]
    fn xml_round_trip() {
        let mut m = HoleMachiningActionMapping::default();
        m.entries.push(entry(1, true, &[10, 11], &[3, -4]));
        m.approvals.insert(
            10,
            UserApproval {
                user_name: "u".into(),
                approval_time: 1_700_000_000,
            },
        );
        m.invalidated.insert(3);
        m.duplicates.insert(3, [30, 31].into());
        let x = m.to_xml().unwrap();
        let doc = x.to_document();
        assert!(doc.contains(
            "<HoleMachiningAction Side=\"1\" IsDoubleSided=\"1\" HoleMachiningId=\"7\">"
        ));
        let back = HoleMachiningActionMapping::from_xml(&crate::xml::parse(&doc).unwrap()).unwrap();
        assert_eq!(back, m);
        assert!(stoll("x").is_err());
    }
}

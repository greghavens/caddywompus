//! Automated CAM machining plans (`MachiningPlanInputs`, `MachiningPlan` and its features,
//! process steps and planned toolpaths).
//!
//! This module holds the hole-group exclusion state of a plan. A hole-plan entry has a group
//! "excluded" flag; its hole group keeps a "holes to machine" index set in which empty means
//! every hole. Excluding the whole group and including it again machines all holes (earlier
//! per-hole choices are lost); excluding the last included hole excludes the group; including
//! one hole of an excluded group re-includes the group with only that hole.

use crate::error::{CamError, CamResult};

/// The action code an excluded hole group carries.
pub const EXCLUDED_ACTION: i32 = 5;

/// The hole group of a hole-plan entry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlanHoleGroup {
    /// Number of holes.
    pub hole_count: usize,
    /// Indices of the holes to machine, ascending; empty means all.
    pub holes_to_machine: Vec<usize>,
    /// Current action code.
    pub action: i32,
    /// The action to restore when the group is included again.
    included_action: i32,
}

impl PlanHoleGroup {
    /// A group of `hole_count` holes, all to be machined, with the given action.
    #[must_use]
    pub fn new(hole_count: usize, action: i32) -> Self {
        PlanHoleGroup {
            hole_count,
            holes_to_machine: Vec::new(),
            action,
            included_action: action,
        }
    }
}

/// A hole-plan entry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HolePlanEntry {
    /// The group-level excluded flag.
    pub excluded: bool,
    /// The hole group, when the entry has one.
    pub group: Option<PlanHoleGroup>,
}

impl HolePlanEntry {
    /// The included hole indices, ascending: none when excluded, all when the "holes to
    /// machine" set is empty, otherwise that set. An entry without a group has none.
    #[must_use]
    pub fn included_holes(&self) -> Vec<usize> {
        match &self.group {
            None => Vec::new(),
            Some(_) if self.excluded => Vec::new(),
            Some(g) if g.holes_to_machine.is_empty() => (0..g.hole_count).collect(),
            Some(g) => g.holes_to_machine.clone(),
        }
    }

    /// Holes still included (`machinedHoleCount`).
    #[must_use]
    pub fn machined_hole_count(&self) -> usize {
        self.included_holes().len()
    }

    /// Some but not all holes are excluded while the group itself is included
    /// (`isPartiallyExcluded`).
    #[must_use]
    pub fn is_partially_excluded(&self) -> bool {
        match &self.group {
            Some(g) => {
                !self.excluded
                    && !g.holes_to_machine.is_empty()
                    && g.holes_to_machine.len() < g.hole_count
            }
            None => false,
        }
    }

    /// Whether one hole is excluded (`MachiningPlanHole.isExcluded`).
    #[must_use]
    pub fn is_hole_excluded(&self, hole: usize) -> bool {
        !self.included_holes().contains(&hole)
    }

    /// Excludes or includes the whole group (`hole == None`) or one hole, and reports
    /// whether anything changed.
    pub fn apply_exclusion(&mut self, hole: Option<usize>, excluded: bool) -> bool {
        let Some(n) = self.group.as_ref().map(|g| g.hole_count) else {
            if hole.is_some() || self.excluded == excluded {
                return false;
            }
            self.excluded = excluded;
            return true;
        };
        let mut included = self.included_holes();
        match hole {
            None if excluded => included.clear(),
            None => included = (0..n).collect(),
            Some(i) if i >= n => return false,
            Some(i) if excluded => included.retain(|&h| h != i),
            Some(i) => {
                if let Err(at) = included.binary_search(&i) {
                    included.insert(at, i);
                }
            }
        }
        let was_excluded = self.excluded;
        let g = self.group.as_mut().expect("checked above");
        if included.is_empty() {
            if was_excluded {
                return false;
            }
            self.excluded = true;
            g.included_action = g.action;
            g.action = EXCLUDED_ACTION;
            return true;
        }
        let subset = if included.len() == n {
            Vec::new()
        } else {
            included
        };
        if !was_excluded && g.holes_to_machine == subset {
            return false;
        }
        if was_excluded {
            g.action = g.included_action;
        }
        self.excluded = false;
        g.holes_to_machine = subset;
        true
    }

    /// The API form of [`HolePlanEntry::apply_exclusion`] for a hole group
    /// (`MachiningPlanHoleGroupFeature.isExcluded` and `MachiningPlanHole.isExcluded`): true
    /// when the state changed or already matched the request.
    ///
    /// # Errors
    /// Code 3 for a hole index outside the group.
    pub fn set_excluded(&mut self, hole: Option<usize>, excluded: bool) -> CamResult<bool> {
        if let (Some(i), Some(g)) = (hole, &self.group)
            && i >= g.hole_count
        {
            return Err(CamError::bad_call(format!(
                "hole {i} is not in a group of {} holes",
                g.hole_count
            )));
        }
        if self.apply_exclusion(hole, excluded) {
            return Ok(true);
        }
        let matches = match hole {
            None => self.excluded == excluded,
            Some(i) => self.is_hole_excluded(i) == excluded,
        };
        Ok(matches)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;

    fn entry(n: usize) -> HolePlanEntry {
        HolePlanEntry {
            excluded: false,
            group: Some(PlanHoleGroup::new(n, 2)),
        }
    }

    #[test]
    fn entry_without_group_only_takes_group_level_calls() {
        let mut e = HolePlanEntry {
            excluded: false,
            group: None,
        };
        assert!(!e.apply_exclusion(Some(0), true));
        assert!(e.apply_exclusion(None, true));
        assert!(e.excluded);
        assert!(!e.apply_exclusion(None, true));
        assert!(e.apply_exclusion(None, false));
    }

    #[test]
    fn excluding_holes_one_by_one_excludes_the_group() {
        let mut e = entry(3);
        assert!(!e.apply_exclusion(Some(3), true));
        assert!(e.apply_exclusion(Some(1), true));
        assert_eq!(e.group.as_ref().unwrap().holes_to_machine, vec![0, 2]);
        assert!(e.is_partially_excluded());
        assert!(!e.excluded);
        assert_eq!(e.machined_hole_count(), 2);
        assert!(!e.apply_exclusion(Some(1), true));
        assert!(e.apply_exclusion(Some(0), true));
        assert!(e.apply_exclusion(Some(2), true));
        assert!(e.excluded);
        assert_eq!(e.group.as_ref().unwrap().action, EXCLUDED_ACTION);
        // "Holes to machine" is left as it was.
        assert_eq!(e.group.as_ref().unwrap().holes_to_machine, vec![2]);
        assert_eq!(e.machined_hole_count(), 0);
        assert!(!e.is_partially_excluded());
        // Already excluded: nothing changes.
        assert!(!e.apply_exclusion(None, true));
    }

    #[test]
    fn including_one_hole_of_an_excluded_group_includes_only_it() {
        let mut e = entry(4);
        assert!(e.apply_exclusion(None, true));
        assert_eq!(e.group.as_ref().unwrap().action, EXCLUDED_ACTION);
        assert!(e.apply_exclusion(Some(2), false));
        assert!(!e.excluded);
        assert_eq!(e.group.as_ref().unwrap().action, 2);
        assert_eq!(e.included_holes(), vec![2]);
        assert!(e.apply_exclusion(Some(0), false));
        assert_eq!(e.included_holes(), vec![0, 2]);
    }

    #[test]
    fn group_level_include_machines_every_hole_again() {
        let mut e = entry(3);
        assert!(e.apply_exclusion(Some(0), true));
        assert!(e.apply_exclusion(None, true));
        assert!(e.apply_exclusion(None, false));
        assert!(e.group.as_ref().unwrap().holes_to_machine.is_empty());
        assert_eq!(e.included_holes(), vec![0, 1, 2]);
        // Included with all holes already: nothing changes.
        assert!(!e.apply_exclusion(None, false));
        assert!(!e.apply_exclusion(Some(1), false));
        // Including the last missing hole collapses the set to "all".
        assert!(e.apply_exclusion(Some(1), true));
        assert!(e.apply_exclusion(Some(1), false));
        assert!(e.group.as_ref().unwrap().holes_to_machine.is_empty());
    }

    #[test]
    fn api_setter_reports_matching_state_as_success() {
        let mut e = entry(2);
        assert!(e.set_excluded(None, false).unwrap());
        assert!(e.set_excluded(Some(1), false).unwrap());
        assert!(e.set_excluded(Some(1), true).unwrap());
        assert!(e.is_hole_excluded(1));
        assert!(e.set_excluded(Some(1), true).unwrap());
        assert_eq!(
            e.set_excluded(Some(2), true).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(e.set_excluded(None, true).unwrap());
        assert!(e.set_excluded(None, true).unwrap());
    }
}

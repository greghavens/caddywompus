//! Hole filters (`HoleManagerFilters`, `HoleMachiningFilters` and their sub-filters).
//!
//! Semantics:
//! - the filter groups combine with AND; inside a flag group the flags combine with OR, and a
//!   group whose flags are all false does not filter;
//! - a missing sub-filter does not filter;
//! - results keep the order of the source collection;
//! - for groups, the matching-status test is made on the group, and a group is then kept when
//!   at least one of its holes passes the hole-level tests (a kept group still lists all its
//!   holes);
//! - orientation: the tilt range is `[min, max]` when `min < max`, otherwise `[0°, 180°]`;
//!   the turn range is `[min, max]` when `min < max`, otherwise `[−180°, 180°]`; when both
//!   ranges are degenerate the range test is skipped. Turn angles wrap (−180° reference). A
//!   non-empty token list additionally requires the hole orientation to equal one token;
//! - setups: an empty setup list together with `areHolesWithNoSetupsIncluded == false` passes
//!   everything; a hole that no setup machines passes exactly when
//!   `areHolesWithNoSetupsIncluded` is true; any other hole passes when one of its setups is
//!   in the list;
//! - a hole with several matching templates counts as matched and as having multiple
//!   matches.

use cw_math::Vector3;

use crate::document::ObjectId;
use crate::extended_enums::HoleMachiningStatuses;

/// Angular tolerance (degrees) of orientation comparisons.
pub const ORIENTATION_TOLERANCE_DEG: f64 = 1e-6;

/// What a filter needs to know about a hole.
pub trait FilterableHole {
    /// Machining status.
    fn machining_status(&self) -> HoleMachiningStatuses;
    /// Number of matching templates.
    fn matching_template_count(&self) -> usize;
    /// Machinable under the current axis options.
    fn is_machinable(&self) -> bool;
    /// Orientation (tilt, turn) in degrees.
    fn orientation(&self) -> (f64, f64);
    /// Ids of the setups whose operations machine the hole.
    fn setup_ids(&self) -> Vec<ObjectId>;
}

/// An available hole orientation (`OrientationFilterToken`), in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientationFilterToken {
    /// Tilt from the setup Z axis.
    pub tilt: f64,
    /// Turn about the setup Z axis.
    pub turn: f64,
    /// Unit direction of the orientation.
    pub orientation_vector: Vector3,
}

/// The machining-status flags (`MachiningStatusFilters`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MachiningStatusFilters {
    /// Machined holes.
    pub are_machined_holes_included: bool,
    /// Unmachined holes.
    pub are_unmachined_holes_included: bool,
    /// Holes with issues.
    pub are_holes_with_issues_included: bool,
    /// User-approved holes.
    pub are_user_approved_holes_included: bool,
}

impl MachiningStatusFilters {
    fn passes(&self, s: HoleMachiningStatuses) -> bool {
        let any = self.are_machined_holes_included
            || self.are_unmachined_holes_included
            || self.are_holes_with_issues_included
            || self.are_user_approved_holes_included;
        if !any {
            return true;
        }
        match s {
            HoleMachiningStatuses::HoleMachiningStatusMachined => self.are_machined_holes_included,
            HoleMachiningStatuses::HoleMachiningStatusUnmachined => {
                self.are_unmachined_holes_included
            }
            HoleMachiningStatuses::HoleMachiningStatusIssues => self.are_holes_with_issues_included,
            HoleMachiningStatuses::HoleMachiningStatusUserApproved => {
                self.are_user_approved_holes_included
            }
        }
    }
}

/// The template-matching flags (`MatchingStatusFilters`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MatchingStatusFilters {
    /// At least one matching template.
    pub are_matched_holes_included: bool,
    /// More than one matching template.
    pub are_holes_with_multiple_matches_included: bool,
    /// No matching template.
    pub are_unmatched_holes_included: bool,
}

impl MatchingStatusFilters {
    fn passes(&self, matches: usize) -> bool {
        let any = self.are_matched_holes_included
            || self.are_holes_with_multiple_matches_included
            || self.are_unmatched_holes_included;
        !any || (self.are_matched_holes_included && matches >= 1)
            || (self.are_holes_with_multiple_matches_included && matches > 1)
            || (self.are_unmatched_holes_included && matches == 0)
    }
}

/// The machinability flags (`MachinabilityFilters`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MachinabilityFilters {
    /// Machinable holes.
    pub are_machinable_holes_included: bool,
    /// Unmachinable holes.
    pub are_unmachinable_holes_included: bool,
}

impl MachinabilityFilters {
    fn passes(&self, machinable: bool) -> bool {
        let any = self.are_machinable_holes_included || self.are_unmachinable_holes_included;
        !any || (machinable && self.are_machinable_holes_included)
            || (!machinable && self.are_unmachinable_holes_included)
    }
}

/// The orientation filter (`OrientationFilters`), in degrees.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OrientationFilters {
    /// Lowest tilt.
    pub min_tilt_angle_degrees: f64,
    /// Highest tilt.
    pub max_tilt_angle_degrees: f64,
    /// Lowest turn.
    pub min_turn_angle_degrees: f64,
    /// Highest turn.
    pub max_turn_angle_degrees: f64,
    /// Orientations a hole must equal one of (empty: no restriction).
    pub included_orientations: Vec<OrientationFilterToken>,
}

/// True when `value` lies in `[lo, hi]` after wrapping it into `[lo, lo + 360)`.
#[must_use]
pub fn turn_in_range(value: f64, lo: f64, hi: f64) -> bool {
    let wrapped = lo + (value - lo).rem_euclid(360.0);
    wrapped <= hi + ORIENTATION_TOLERANCE_DEG
        || (value - lo).rem_euclid(360.0) >= 360.0 - ORIENTATION_TOLERANCE_DEG
}

/// True when two turn angles name the same direction (wrapping at 360°).
#[must_use]
pub fn same_turn(a: f64, b: f64) -> bool {
    let d = (a - b).rem_euclid(360.0);
    d <= ORIENTATION_TOLERANCE_DEG || d >= 360.0 - ORIENTATION_TOLERANCE_DEG
}

impl OrientationFilters {
    fn passes(&self, (tilt, turn): (f64, f64)) -> bool {
        let tilt_set = self.min_tilt_angle_degrees < self.max_tilt_angle_degrees;
        let turn_set = self.min_turn_angle_degrees < self.max_turn_angle_degrees;
        if tilt_set || turn_set {
            let (tlo, thi) = if tilt_set {
                (self.min_tilt_angle_degrees, self.max_tilt_angle_degrees)
            } else {
                (0.0, 180.0)
            };
            let (ulo, uhi) = if turn_set {
                (self.min_turn_angle_degrees, self.max_turn_angle_degrees)
            } else {
                (-180.0, 180.0)
            };
            let tilt_ok =
                tilt >= tlo - ORIENTATION_TOLERANCE_DEG && tilt <= thi + ORIENTATION_TOLERANCE_DEG;
            let turn_ok = turn_in_range(turn, ulo, uhi);
            if !(tilt_ok && turn_ok) {
                return false;
            }
        }
        self.included_orientations.is_empty()
            || self.included_orientations.iter().any(|t| {
                (t.tilt - tilt).abs() <= ORIENTATION_TOLERANCE_DEG && same_turn(t.turn, turn)
            })
    }
}

/// The setup filter (`SetupFilters`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SetupFilters {
    /// Setups whose holes pass.
    pub included_setups: Vec<ObjectId>,
    /// Holes that no setup machines also pass.
    pub are_holes_with_no_setups_included: bool,
}

impl SetupFilters {
    fn passes(&self, setups: &[ObjectId]) -> bool {
        if self.included_setups.is_empty() && !self.are_holes_with_no_setups_included {
            return true;
        }
        if setups.is_empty() {
            return self.are_holes_with_no_setups_included;
        }
        setups.iter().any(|s| self.included_setups.contains(s))
    }
}

/// Filters of the Hole Manager (`HoleManagerFilters`): all sub-filters start blank.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleManagerFilters {
    /// Machining status (`None` does not filter).
    pub machining_status: Option<MachiningStatusFilters>,
    /// Matching status (`None` does not filter).
    pub matching_status: Option<MatchingStatusFilters>,
    /// Orientation (`None` does not filter).
    pub orientation: Option<OrientationFilters>,
    /// Setups (`None` does not filter).
    pub setups: Option<SetupFilters>,
}

impl HoleManagerFilters {
    /// Blank filters (`create`).
    #[must_use]
    pub fn create() -> Self {
        HoleManagerFilters {
            machining_status: Some(MachiningStatusFilters::default()),
            matching_status: Some(MatchingStatusFilters::default()),
            orientation: Some(OrientationFilters::default()),
            setups: Some(SetupFilters::default()),
        }
    }

    /// The group-level test (matching status).
    #[must_use]
    pub fn group_passes(&self, matching_templates: usize) -> bool {
        self.matching_status
            .as_ref()
            .is_none_or(|m| m.passes(matching_templates))
    }

    /// The hole-level tests (machining status, orientation, setups).
    pub fn hole_passes(&self, h: &dyn FilterableHole) -> bool {
        self.machining_status
            .as_ref()
            .is_none_or(|m| m.passes(h.machining_status()))
            && self
                .orientation
                .as_ref()
                .is_none_or(|o| o.passes(h.orientation()))
            && self
                .setups
                .as_ref()
                .is_none_or(|s| s.passes(&h.setup_ids()))
    }
}

/// Filters of hole machining (`HoleMachiningFilters`): all sub-filters start blank.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleMachiningFilters {
    /// Machining status (`None` does not filter).
    pub machining_status: Option<MachiningStatusFilters>,
    /// Machinability (`None` does not filter).
    pub machinability: Option<MachinabilityFilters>,
    /// Orientation (`None` does not filter).
    pub orientation: Option<OrientationFilters>,
}

impl HoleMachiningFilters {
    /// Blank filters (`create`).
    #[must_use]
    pub fn create() -> Self {
        HoleMachiningFilters {
            machining_status: Some(MachiningStatusFilters::default()),
            machinability: Some(MachinabilityFilters::default()),
            orientation: Some(OrientationFilters::default()),
        }
    }

    /// The hole-level tests (machining status, machinability, orientation).
    pub fn hole_passes(&self, h: &dyn FilterableHole) -> bool {
        self.machining_status
            .as_ref()
            .is_none_or(|m| m.passes(h.machining_status()))
            && self
                .machinability
                .as_ref()
                .is_none_or(|m| m.passes(h.is_machinable()))
            && self
                .orientation
                .as_ref()
                .is_none_or(|o| o.passes(h.orientation()))
    }
}

/// Keeps, in source order, the groups that pass the group test and have at least one hole
/// that passes the hole test.
pub fn filter_groups<'a, G, H: FilterableHole + 'a>(
    groups: &'a [G],
    holes_of: impl Fn(&'a G) -> &'a [H],
    group_test: impl Fn(&'a G) -> bool,
    hole_test: impl Fn(&dyn FilterableHole) -> bool,
) -> Vec<&'a G> {
    groups
        .iter()
        .filter(|g| group_test(g) && holes_of(g).iter().any(|h| hole_test(h)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extended_enums::HoleMachiningStatuses as S;

    struct H {
        status: S,
        matches: usize,
        machinable: bool,
        orient: (f64, f64),
        setups: Vec<ObjectId>,
    }

    impl FilterableHole for H {
        fn machining_status(&self) -> S {
            self.status
        }
        fn matching_template_count(&self) -> usize {
            self.matches
        }
        fn is_machinable(&self) -> bool {
            self.machinable
        }
        fn orientation(&self) -> (f64, f64) {
            self.orient
        }
        fn setup_ids(&self) -> Vec<ObjectId> {
            self.setups.clone()
        }
    }

    fn hole(status: S, orient: (f64, f64), setups: Vec<ObjectId>) -> H {
        H {
            status,
            matches: 1,
            machinable: true,
            orient,
            setups,
        }
    }

    #[test]
    fn blank_filters_pass_everything() {
        let f = HoleManagerFilters::create();
        let h = hole(S::HoleMachiningStatusIssues, (37.0, -12.0), vec![]);
        assert!(f.hole_passes(&h));
        assert!(f.group_passes(0));
        let m = HoleMachiningFilters::create();
        assert!(m.hole_passes(&h));
        let none = HoleManagerFilters {
            machining_status: None,
            matching_status: None,
            orientation: None,
            setups: None,
        };
        assert!(none.hole_passes(&h));
    }

    #[test]
    fn flags_or_inside_and_across_groups() {
        let mut f = HoleManagerFilters::create();
        f.machining_status = Some(MachiningStatusFilters {
            are_machined_holes_included: true,
            are_user_approved_holes_included: true,
            ..Default::default()
        });
        assert!(f.hole_passes(&hole(S::HoleMachiningStatusMachined, (0.0, 0.0), vec![])));
        assert!(f.hole_passes(&hole(
            S::HoleMachiningStatusUserApproved,
            (0.0, 0.0),
            vec![]
        )));
        assert!(!f.hole_passes(&hole(S::HoleMachiningStatusUnmachined, (0.0, 0.0), vec![])));
        f.setups = Some(SetupFilters {
            included_setups: vec![4],
            are_holes_with_no_setups_included: false,
        });
        assert!(!f.hole_passes(&hole(S::HoleMachiningStatusMachined, (0.0, 0.0), vec![5])));
        assert!(f.hole_passes(&hole(
            S::HoleMachiningStatusMachined,
            (0.0, 0.0),
            vec![5, 4]
        )));
        assert!(!f.hole_passes(&hole(S::HoleMachiningStatusMachined, (0.0, 0.0), vec![])));
    }

    #[test]
    fn matching_status_overlaps() {
        let m = MatchingStatusFilters {
            are_holes_with_multiple_matches_included: true,
            ..Default::default()
        };
        assert!(!m.passes(1));
        assert!(m.passes(2));
        let m = MatchingStatusFilters {
            are_matched_holes_included: true,
            ..Default::default()
        };
        assert!(m.passes(1) && m.passes(3) && !m.passes(0));
        let m = MatchingStatusFilters {
            are_unmatched_holes_included: true,
            ..Default::default()
        };
        assert!(m.passes(0) && !m.passes(1));
    }

    #[test]
    fn machinability_flags() {
        let m = MachinabilityFilters {
            are_unmachinable_holes_included: true,
            ..Default::default()
        };
        assert!(m.passes(false) && !m.passes(true));
        assert!(MachinabilityFilters::default().passes(false));
    }

    #[test]
    fn setups_with_no_setup_flag() {
        let s = SetupFilters {
            included_setups: vec![],
            are_holes_with_no_setups_included: true,
        };
        assert!(s.passes(&[]));
        assert!(!s.passes(&[3]));
    }

    #[test]
    fn orientation_ranges_and_tokens() {
        let mut o = OrientationFilters {
            min_tilt_angle_degrees: 80.0,
            max_tilt_angle_degrees: 100.0,
            ..Default::default()
        };
        // Degenerate turn range becomes −180..180.
        assert!(o.passes((90.0, 179.0)));
        assert!(!o.passes((0.0, 0.0)));
        o.min_turn_angle_degrees = 170.0;
        o.max_turn_angle_degrees = 190.0;
        // −175° wraps to 185°.
        assert!(o.passes((90.0, -175.0)));
        assert!(!o.passes((90.0, 160.0)));
        // Degenerate tilt becomes 0..180.
        let o = OrientationFilters {
            min_tilt_angle_degrees: 10.0,
            max_tilt_angle_degrees: 10.0,
            min_turn_angle_degrees: 0.0,
            max_turn_angle_degrees: 45.0,
            ..Default::default()
        };
        assert!(o.passes((120.0, 30.0)));
        assert!(!o.passes((120.0, 90.0)));
        let tok = OrientationFilterToken {
            tilt: 90.0,
            turn: 180.0,
            orientation_vector: Vector3::new(-1.0, 0.0, 0.0),
        };
        let o = OrientationFilters {
            included_orientations: vec![tok],
            ..Default::default()
        };
        assert!(o.passes((90.0, -180.0)));
        assert!(!o.passes((90.0, 0.0)));
    }

    #[test]
    fn groups_keep_source_order_and_need_one_passing_hole() {
        let groups = vec![
            (
                0usize,
                vec![hole(S::HoleMachiningStatusMachined, (0.0, 0.0), vec![])],
            ),
            (
                2,
                vec![
                    hole(S::HoleMachiningStatusUnmachined, (0.0, 0.0), vec![]),
                    hole(S::HoleMachiningStatusMachined, (0.0, 0.0), vec![]),
                ],
            ),
            (
                1,
                vec![hole(S::HoleMachiningStatusUnmachined, (0.0, 0.0), vec![])],
            ),
        ];
        let mut f = HoleManagerFilters::create();
        f.machining_status = Some(MachiningStatusFilters {
            are_machined_holes_included: true,
            ..Default::default()
        });
        f.matching_status = Some(MatchingStatusFilters {
            are_matched_holes_included: true,
            ..Default::default()
        });
        let kept = filter_groups(
            &groups,
            |g| g.1.as_slice(),
            |g| f.group_passes(g.0),
            |h| f.hole_passes(h),
        );
        assert_eq!(kept.len(), 1);
        assert_eq!(kept[0].0, 2);
        assert_eq!(kept[0].1.len(), 2);
    }
}

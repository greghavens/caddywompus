//! §10 Automated Modeling persistence.
//!
//! What stays local (§10.1): the automated modeling timeline feature, its
//! persistence including migration from older streams, its recompute rule and its
//! group, plus the command ids the timeline context menu refers to. The generation
//! job, setup dialog, editing UI and session cache are cloud (§10.1) and the
//! command is offered as absent; opening, recomputing and deleting an existing
//! feature are local.

/// The command id (toolbar: Solid > Create and the Automate panel).
pub const COMMAND_ID: &str = "AutomatedModelingCommand";
/// The edit command id (timeline context menu).
pub const EDIT_COMMAND_ID: &str = "FusionAutomatedModelingEditCommand";
/// The transaction command key the recompute rule recognises (§10.3): an exact,
/// case-sensitive match.
pub const COMPUTE_ALL_COMMAND_KEY: &str = "FusionComputeAllCommand";
/// The warning code added when the reference geometry changed (§10.3). The
/// feature does not fail; it warns that its inputs moved.
pub const GEOMETRY_CHANGED_WARNING: &str = "REFERENCE_GEOMETRY_CHANGED";
/// The notification key shown when the feature is deleted (§10.3).
pub const FEATURE_DELETED_KEY: &str = "AMFeatureDeleted";
/// The string key the organic body produced is named from (§10.3).
pub const ORGANIC_BODY_NAME_KEY: &str = "AutomatedModelingOrganicBodyName";
/// The current stream version of the stored feature (§10.3).
pub const META_VERSION: u32 = 11;
/// The lowest accepted version (§10.3): accept versions 0 through 11.
pub const MIN_ACCEPTED_VERSION: u32 = 0;
/// The feature state when the geometry is unchanged (§10.3 step 3).
pub const STATE_UNCHANGED: u32 = 0;
/// The feature state when the geometry changed (§10.3 step 4).
pub const STATE_CHANGED: u32 = 1;
/// The compute status for a warning (§10.3, `computeStatus`).
pub const COMPUTE_STATUS_WARNING: u32 = 2;
/// The tracking-cache type the second migration step migrates to (§10.3).
pub const TRACKING_CACHE_TYPE: u32 = 2;

/// Whether a stored version is accepted by the upgrade on open (§10.3): 0 through 11.
#[must_use]
pub fn is_version_accepted(version: u32) -> bool {
    (MIN_ACCEPTED_VERSION..=META_VERSION).contains(&version)
}

/// One queued migration step of the upgrade on open (§10.3). The queue names are the
/// migrator names; the first step builds centres of gravity, the second bounding
/// boxes and the last populates selections.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MigrationStep {
    /// The asset migrator: builds the centres of gravity.
    AssetMigrator,
    /// The bounding-box migrator: builds the bounding boxes and migrates the
    /// tracking caches to type 2 for both reference sets.
    BBoxes,
    /// The selection migrator: populates the selections.
    Selection,
}

/// The migration steps queued for a stored version (§10.3): 0 to 5 queue
/// the asset migrator, then BBoxes, then Selection; 6 queues BBoxes then
/// Selection; 7 to 9 queue Selection only; 10 and 11 need none. `None` for a
/// version that is not accepted.
#[must_use]
pub fn post_migrate_queue(version: u32) -> Option<Vec<MigrationStep>> {
    match version {
        0..=5 => Some(vec![
            MigrationStep::AssetMigrator,
            MigrationStep::BBoxes,
            MigrationStep::Selection,
        ]),
        6 => Some(vec![MigrationStep::BBoxes, MigrationStep::Selection]),
        7..=9 => Some(vec![MigrationStep::Selection]),
        10..=11 => Some(Vec::new()),
        _ => None,
    }
}

/// The migration status (§10.3): status 1 means no migration is needed, status 2
/// means migration is needed. Versions 10 and 11 need none; older versions need
/// migration until the queued steps run. `None` for a version that is not
/// accepted.
#[must_use]
pub fn migration_status(version: u32) -> Option<u32> {
    if !is_version_accepted(version) {
        return None;
    }
    Some(if version >= 10 { 1 } else { 2 })
}

/// A 3D point of the geometry snapshot (§10.3): the centre of gravity point and
/// bounding box of every face-to-connect and every body-to-avoid at creation
/// time. Stored and current points are compared component by component for exact
/// equality.
pub type Point3 = [f64; 3];

/// One bounding box of the snapshot: the min and max corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BBox {
    /// The min corner.
    pub min: Point3,
    /// The max corner.
    pub max: Point3,
}

/// The geometry lists a migration step fills (§10.3): the face and body
/// destinations of the centres of gravity, the bounding boxes and the selections.
/// Each list is tested independently; only empty lists are filled from the
/// corresponding references, preserving any populated list, even if incomplete.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StoredGeometry {
    /// The centres of gravity of the faces to connect.
    pub face_cogs: Vec<Point3>,
    /// The centres of gravity of the bodies to avoid.
    pub body_cogs: Vec<Point3>,
    /// The bounding boxes of the faces to connect.
    pub face_bboxes: Vec<BBox>,
    /// The bounding boxes of the bodies to avoid.
    pub body_bboxes: Vec<BBox>,
    /// The selections of the faces to connect.
    pub face_selections: Vec<u32>,
    /// The selections of the bodies to avoid.
    pub body_selections: Vec<u32>,
}

/// The references a migration step fills from (§10.3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MigrationRefs<'a> {
    /// The reference centres of gravity of the faces to connect.
    pub face_cogs: &'a [Point3],
    /// The reference centres of gravity of the bodies to avoid.
    pub body_cogs: &'a [Point3],
    /// The reference bounding boxes of the faces to connect.
    pub face_bboxes: &'a [BBox],
    /// The reference bounding boxes of the bodies to avoid.
    pub body_bboxes: &'a [BBox],
    /// The reference selections of the faces to connect.
    pub face_selections: &'a [u32],
    /// The reference selections of the bodies to avoid.
    pub body_selections: &'a [u32],
}

/// The side effects of the second migration step (§10.3): it migrates the
/// tracking caches to type 2 for both sets of references, even with populated boxes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MigrationSideEffects {
    /// The tracking-cache type after the second step ran (0 when it did not).
    pub tracking_cache_type: u32,
}

/// Runs the queued migration steps in order (§10.3), filling only the
/// empty destination lists. `None` for a version that is not accepted.
#[must_use]
pub fn run_post_migrate(
    version: u32,
    stored: &mut StoredGeometry,
    refs: &MigrationRefs<'_>,
) -> Option<MigrationSideEffects> {
    let queue = post_migrate_queue(version)?;
    let mut side_effects = MigrationSideEffects::default();
    for step in queue {
        match step {
            MigrationStep::AssetMigrator => {
                // The first step builds centres of gravity; each list is tested
                // independently and only an empty list is filled.
                if stored.face_cogs.is_empty() {
                    stored.face_cogs = refs.face_cogs.to_vec();
                }
                if stored.body_cogs.is_empty() {
                    stored.body_cogs = refs.body_cogs.to_vec();
                }
            }
            MigrationStep::BBoxes => {
                // The second step builds bounding boxes; the tracking-cache
                // migration runs even with populated boxes.
                if stored.face_bboxes.is_empty() {
                    stored.face_bboxes = refs.face_bboxes.to_vec();
                }
                if stored.body_bboxes.is_empty() {
                    stored.body_bboxes = refs.body_bboxes.to_vec();
                }
                side_effects.tracking_cache_type = TRACKING_CACHE_TYPE;
            }
            MigrationStep::Selection => {
                // The last step populates selections.
                if stored.face_selections.is_empty() {
                    stored.face_selections = refs.face_selections.to_vec();
                }
                if stored.body_selections.is_empty() {
                    stored.body_selections = refs.body_selections.to_vec();
                }
            }
        }
    }
    Some(side_effects)
}

/// The persistent data of the automated modeling feature (§10.3): the job
/// identification, the selected solver and outcome iteration, the owned group
/// feature, the member set and the geometry snapshot.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AutomatedModelingFeature {
    /// The job id.
    pub job_id: String,
    /// The job start timestamp.
    pub job_start_timestamp: i64,
    /// The selected solver id.
    pub selected_solver_id: String,
    /// The selected outcome iteration.
    pub selected_outcome_iteration: i64,
    /// The owned timeline group feature the inserted result is wrapped in
    /// (§10.2).
    pub group_feature_id: Option<u64>,
    /// The member set of the group.
    pub members: Vec<u64>,
    /// The recompute state (§10.3).
    pub state: u32,
    /// The geometry snapshot at creation time.
    pub snapshot: StoredGeometry,
}

/// Whether the transaction command key is exactly the Compute All key (§10.3
/// step 1).
#[must_use]
pub fn is_compute_all_key(key: &str) -> bool {
    key == COMPUTE_ALL_COMMAND_KEY
}

/// Whether the current geometry equals the stored snapshot (§10.3 step 2):
/// element-by-element exact comparison of the centres of
/// gravity and the bounding boxes; a different count is a change.
#[must_use]
pub fn geometry_unchanged(
    snapshot: &StoredGeometry,
    current_faces_cog: &[Point3],
    current_faces_bbox: &[BBox],
    current_bodies_cog: &[Point3],
    current_bodies_bbox: &[BBox],
) -> bool {
    snapshot.face_cogs.len() == current_faces_cog.len()
        && snapshot.face_bboxes.len() == current_faces_bbox.len()
        && snapshot.body_cogs.len() == current_bodies_cog.len()
        && snapshot.body_bboxes.len() == current_bodies_bbox.len()
        && snapshot
            .face_cogs
            .iter()
            .zip(current_faces_cog)
            .all(|(stored, current)| stored == current)
        && snapshot
            .body_cogs
            .iter()
            .zip(current_bodies_cog)
            .all(|(stored, current)| stored == current)
        && snapshot
            .face_bboxes
            .iter()
            .zip(current_faces_bbox)
            .all(|(stored, current)| stored == current)
        && snapshot
            .body_bboxes
            .iter()
            .zip(current_bodies_bbox)
            .all(|(stored, current)| stored == current)
}

/// The recompute outcome (§10.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecomputeOutcome {
    /// A Compute All transaction: return at once — no geometry comparison, the
    /// stored state is left as it was and no warning is added (§10.3 step 1).
    Skipped,
    /// The geometry is unchanged: the state is set to 0 and the generated
    /// geometry is not regenerated (§10.3 step 3).
    Unchanged,
    /// The geometry changed: the state is set to 1 and the warning
    /// `REFERENCE_GEOMETRY_CHANGED` is added; the feature does not fail (§10.3
    /// step 4).
    Changed,
}

/// The recompute rule (§10.3): the Compute All short-circuit first, then the
/// geometry comparison decides state 0 or state 1 plus the warning.
#[must_use]
pub fn recompute(
    transaction_command_key: Option<&str>,
    snapshot: &StoredGeometry,
    current_faces_cog: &[Point3],
    current_faces_bbox: &[BBox],
    current_bodies_cog: &[Point3],
    current_bodies_bbox: &[BBox],
) -> RecomputeOutcome {
    if transaction_command_key.is_some_and(is_compute_all_key) {
        return RecomputeOutcome::Skipped;
    }
    if geometry_unchanged(
        snapshot,
        current_faces_cog,
        current_faces_bbox,
        current_bodies_cog,
        current_bodies_bbox,
    ) {
        RecomputeOutcome::Unchanged
    } else {
        RecomputeOutcome::Changed
    }
}

/// The compute status of the feature (§10.3): state 1 maps to compute status 2
/// (warning); otherwise the first member feature whose status is 2 or 3 decides,
/// else the group node's status.
#[must_use]
pub fn compute_status(
    feature_state: u32,
    member_feature_statuses: &[u32],
    group_node_status: u32,
) -> u32 {
    if feature_state == STATE_CHANGED {
        return COMPUTE_STATUS_WARNING;
    }
    member_feature_statuses
        .iter()
        .find(|status| **status == 2 || **status == 3)
        .copied()
        .unwrap_or(group_node_status)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_ids_and_string_keys() {
        assert_eq!(COMMAND_ID, "AutomatedModelingCommand");
        assert_eq!(EDIT_COMMAND_ID, "FusionAutomatedModelingEditCommand");
        assert_eq!(FEATURE_DELETED_KEY, "AMFeatureDeleted");
        assert_eq!(ORGANIC_BODY_NAME_KEY, "AutomatedModelingOrganicBodyName");
        assert_eq!(GEOMETRY_CHANGED_WARNING, "REFERENCE_GEOMETRY_CHANGED");
        // The command key compares exactly.
        assert!(is_compute_all_key("FusionComputeAllCommand"));
        assert!(!is_compute_all_key("FusionComputeAll"));
        assert!(!is_compute_all_key("xFusionComputeAllCommand"));
        // A key differing only in case fails.
        assert!(!is_compute_all_key("FusionComputeAllCommanD"));
    }

    #[test]
    fn version_acceptance_and_queues() {
        // Accept versions 0 through 11 (§10.3).
        assert!(is_version_accepted(0));
        assert!(is_version_accepted(11));
        assert!(!is_version_accepted(12));
        // The queues (§10.3).
        assert_eq!(
            post_migrate_queue(0),
            Some(vec![
                MigrationStep::AssetMigrator,
                MigrationStep::BBoxes,
                MigrationStep::Selection
            ])
        );
        assert_eq!(
            post_migrate_queue(5),
            Some(vec![
                MigrationStep::AssetMigrator,
                MigrationStep::BBoxes,
                MigrationStep::Selection
            ])
        );
        assert_eq!(
            post_migrate_queue(6),
            Some(vec![MigrationStep::BBoxes, MigrationStep::Selection])
        );
        assert_eq!(post_migrate_queue(7), Some(vec![MigrationStep::Selection]));
        assert_eq!(post_migrate_queue(9), Some(vec![MigrationStep::Selection]));
        assert_eq!(post_migrate_queue(10), Some(Vec::new()));
        assert_eq!(post_migrate_queue(11), Some(Vec::new()));
        assert_eq!(post_migrate_queue(12), None);
        // Status 1 means no migration, status 2 means needed.
        assert_eq!(migration_status(11), Some(1));
        assert_eq!(migration_status(10), Some(1));
        assert_eq!(migration_status(0), Some(2));
        assert_eq!(migration_status(9), Some(2));
        assert_eq!(migration_status(12), None);
    }

    #[test]
    fn migration_fills_only_empty_lists() {
        let refs = MigrationRefs {
            face_cogs: &[[0.0, 0.0, 0.0]],
            body_cogs: &[[1.0, 1.0, 1.0]],
            face_bboxes: &[BBox {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
            }],
            body_bboxes: &[BBox {
                min: [2.0, 2.0, 2.0],
                max: [3.0, 3.0, 3.0],
            }],
            face_selections: &[7],
            body_selections: &[8],
        };
        // Version 0 runs all three steps.
        let mut stored = StoredGeometry::default();
        let effects = run_post_migrate(0, &mut stored, &refs).unwrap();
        assert_eq!(stored.face_cogs, vec![[0.0, 0.0, 0.0]]);
        assert_eq!(stored.body_cogs, vec![[1.0, 1.0, 1.0]]);
        assert_eq!(stored.face_bboxes.len(), 1);
        assert_eq!(stored.body_bboxes.len(), 1);
        assert_eq!(stored.face_selections, vec![7]);
        assert_eq!(stored.body_selections, vec![8]);
        // The second step's side effects run even with populated boxes.
        assert_eq!(effects.tracking_cache_type, TRACKING_CACHE_TYPE);
        // A populated list is preserved, even if incomplete (U-52): one stored
        // face COG survives while the empty body list is filled.
        let mut stored = StoredGeometry {
            face_cogs: vec![[9.0, 9.0, 9.0]],
            ..Default::default()
        };
        run_post_migrate(0, &mut stored, &refs).unwrap();
        assert_eq!(stored.face_cogs, vec![[9.0, 9.0, 9.0]]);
        assert_eq!(stored.body_cogs, vec![[1.0, 1.0, 1.0]]);
        // Version 6 skips the COG step; version 10 needs none.
        let mut stored = StoredGeometry::default();
        run_post_migrate(6, &mut stored, &refs).unwrap();
        assert!(stored.face_cogs.is_empty());
        assert_eq!(stored.face_bboxes.len(), 1);
        let mut stored = StoredGeometry::default();
        assert_eq!(
            run_post_migrate(11, &mut stored, &refs),
            Some(MigrationSideEffects::default())
        );
        assert!(stored.face_cogs.is_empty());
        // A version that is not accepted runs nothing.
        assert_eq!(run_post_migrate(12, &mut stored, &refs), None);
    }

    #[test]
    fn geometry_comparison_rules() {
        let snapshot = StoredGeometry {
            face_cogs: vec![[0.0, 0.0, 0.0]],
            body_cogs: vec![[1.0, 0.0, 0.0]],
            face_bboxes: vec![BBox {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
            }],
            body_bboxes: vec![BBox {
                min: [2.0, 0.0, 0.0],
                max: [3.0, 1.0, 1.0],
            }],
            face_selections: vec![],
            body_selections: vec![],
        };
        // Identical geometry: unchanged.
        assert!(geometry_unchanged(
            &snapshot,
            &snapshot.face_cogs,
            &snapshot.face_bboxes,
            &snapshot.body_cogs,
            &snapshot.body_bboxes
        ));
        // A different count is a change.
        assert!(!geometry_unchanged(
            &snapshot,
            &[],
            &snapshot.face_bboxes,
            &snapshot.body_cogs,
            &snapshot.body_bboxes
        ));
        // A moved centre of gravity is a change (exact comparison).
        assert!(!geometry_unchanged(
            &snapshot,
            &[[0.0, 0.0, 1e-12]],
            &snapshot.face_bboxes,
            &snapshot.body_cogs,
            &snapshot.body_bboxes
        ));
        // A changed bounding box is a change.
        let moved_bbox = [BBox {
            min: [0.5, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
        }];
        assert!(!geometry_unchanged(
            &snapshot,
            &snapshot.face_cogs,
            &moved_bbox,
            &snapshot.body_cogs,
            &snapshot.body_bboxes
        ));
    }

    #[test]
    fn recompute_rule() {
        let snapshot = StoredGeometry {
            face_cogs: vec![[0.0, 0.0, 0.0]],
            ..Default::default()
        };
        // Step 1: a Compute All transaction returns at once — the state is left
        // as it was and no warning is added.
        assert_eq!(
            recompute(
                Some("FusionComputeAllCommand"),
                &snapshot,
                &[[5.0, 5.0, 5.0]],
                &[],
                &[],
                &[]
            ),
            RecomputeOutcome::Skipped
        );
        // A different command key does not short-circuit.
        assert_eq!(
            recompute(
                Some("FusionSomeOtherCommand"),
                &snapshot,
                &[[5.0, 5.0, 5.0]],
                &[],
                &[],
                &[]
            ),
            RecomputeOutcome::Changed
        );
        // Unchanged geometry: state 0.
        assert_eq!(
            recompute(None, &snapshot, &snapshot.face_cogs, &[], &[], &[]),
            RecomputeOutcome::Unchanged
        );
        // Changed geometry: state 1 plus the warning (not a failure).
        assert_eq!(
            recompute(None, &snapshot, &[[1.0, 0.0, 0.0]], &[], &[], &[]),
            RecomputeOutcome::Changed
        );
    }

    #[test]
    fn compute_status_rules() {
        // State 1 maps to compute status 2 (warning).
        assert_eq!(
            compute_status(STATE_CHANGED, &[], 0),
            COMPUTE_STATUS_WARNING
        );
        assert_eq!(
            compute_status(STATE_CHANGED, &[3], 1),
            COMPUTE_STATUS_WARNING
        );
        // Otherwise the first member feature whose status is 2 or 3 decides.
        assert_eq!(compute_status(STATE_UNCHANGED, &[0, 2, 3], 1), 2);
        assert_eq!(compute_status(STATE_UNCHANGED, &[0, 3], 1), 3);
        // Else the group node decides.
        assert_eq!(compute_status(STATE_UNCHANGED, &[0, 1], 4), 4);
        assert_eq!(compute_status(STATE_UNCHANGED, &[], 5), 5);
    }
}

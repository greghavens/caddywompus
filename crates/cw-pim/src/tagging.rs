//! The feature tag managers: one per feature kind, each stamping the faces its feature
//! creates and answering which role a face plays.
//!
//! A manager is versioned independently of the record versions. A manager starts at
//! version 1; a newly created feature sets it to the latest version for its kind, while an
//! older feature keeps the version its creation stamp maps to. The face-role queries and the
//! drawing categories below are what drawings use to classify model faces.

use std::collections::HashMap;

use crate::enums::{FeatureFaceTagType, OperationType};

/// The feature kinds whose managers have their own query or versioning rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TagManagerKind {
    /// The generic manager every kind derives from.
    Base,
    /// Hole.
    Hole,
    /// Cosmetic thread.
    CosmeticThread,
    /// Extrude.
    Extrude,
    /// Sweep.
    Sweep,
    /// Split face.
    SplitFace,
    /// Draft.
    Draft,
    /// Revolve.
    Revolve,
    /// Surface stitch.
    SurfaceStitch,
    /// Shell.
    Shell,
    /// Loft.
    Loft,
}

impl TagManagerKind {
    /// The latest tagging version of the kind. Kinds without a version table of their own
    /// use the base manager's.
    pub fn latest_tagging_version(self) -> i32 {
        match self {
            Self::Base | Self::Shell | Self::Loft => 1,
            Self::Hole | Self::SurfaceStitch => 2,
            Self::CosmeticThread => 3,
            Self::Draft | Self::Revolve => 4,
            Self::Extrude => 5,
            Self::Sweep => 6,
            Self::SplitFace => 9,
        }
    }
}

/// The version every manager starts at.
pub const INITIAL_TAGGING_VERSION: i32 = 1;

/// One feature tag manager's state.
#[derive(Clone, Debug)]
pub struct TagManager {
    kind: TagManagerKind,
    version: i32,
    feature_id: i64,
    body_feature_ids: HashMap<u64, i64>,
}

impl TagManager {
    /// A manager at the initial version.
    pub fn new(kind: TagManagerKind) -> Self {
        Self {
            kind,
            version: INITIAL_TAGGING_VERSION,
            feature_id: 0,
            body_feature_ids: HashMap::new(),
        }
    }

    /// A manager for a newly created feature: at the latest version for its kind.
    pub fn for_new_feature(kind: TagManagerKind) -> Self {
        let mut manager = Self::new(kind);
        manager.version = kind.latest_tagging_version();
        manager
    }

    /// The kind.
    pub fn kind(&self) -> TagManagerKind {
        self.kind
    }

    /// The tagging version.
    pub fn tagging_version(&self) -> i32 {
        self.version
    }

    /// Sets the tagging version. A value above the latest version is stored as given (no
    /// clipping); the return value says whether it was above the latest, which the original
    /// reports as a diagnostic.
    pub fn set_tagging_version(&mut self, version: i32) -> bool {
        self.version = version;
        version > self.kind.latest_tagging_version()
    }

    /// The manager's own feature id.
    pub fn feature_id(&self) -> i64 {
        self.feature_id
    }

    /// Sets the manager's own feature id.
    pub fn set_feature_id(&mut self, id: i64) {
        self.feature_id = id;
    }

    /// Records the feature id used for one body.
    pub fn set_body_feature_id(&mut self, body: u64, id: i64) {
        self.body_feature_ids.insert(body, id);
    }

    /// The feature id used for one body; −1 for a body without one.
    pub fn body_feature_id(&self, body: u64) -> i64 {
        self.body_feature_ids.get(&body).copied().unwrap_or(-1)
    }
}

/// The ids stamped on a start or end cap face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapIds {
    /// The feature id.
    pub feature_id: i64,
    /// The cap number: 1 or 2.
    pub cap: i32,
    /// Whether the face belongs to the reversed part of a two-sided sweep.
    pub reversed_part: bool,
}

/// Sweep cap ids. `reversed_part` marks the part of a two-sided sweep that runs against the
/// path direction. Before version 3 the start cap is 1 and the end cap 2, and only the end
/// cap carries the reversed-part mark. From version 3 the reversed part swaps 1 and 2 and
/// neither cap carries the mark.
pub fn sweep_cap_ids(version: i32, feature_id: i64, reversed_part: bool, end: bool) -> CapIds {
    if version < 3 {
        CapIds {
            feature_id,
            cap: if end { 2 } else { 1 },
            reversed_part: end && reversed_part,
        }
    } else {
        CapIds {
            feature_id,
            cap: if end != reversed_part { 2 } else { 1 },
            reversed_part: false,
        }
    }
}

/// Extrude cap ids. At extrude version 1, or when the extrude has no feature id of its own,
/// the sweep rule applies. Otherwise the extrude's own id is used, caps 1 and 2 are swapped
/// when the extrude reverses its end face, and no reversed-part mark is set.
pub fn extrude_cap_ids(
    extrude: &TagManager,
    reverse_end_face: bool,
    sweep_version: i32,
    reversed_part: bool,
    end: bool,
) -> CapIds {
    if extrude.tagging_version() == 1 || extrude.feature_id() == 0 {
        return sweep_cap_ids(sweep_version, extrude.feature_id(), reversed_part, end);
    }
    CapIds {
        feature_id: extrude.feature_id(),
        cap: if end != reverse_end_face { 2 } else { 1 },
        reversed_part: false,
    }
}

/// The face role a manager reports for a face.
///
/// In a direct-modeling design (no timeline) every manager reads the role stored in the
/// face's feature-face tag (`stored_face_tag_type`). In a parametric design the role is
/// derived from the magnitude of the face's first naming-tag primary id (`primary_id`;
/// `None` when it cannot be read):
///
/// - base manager and kinds without their own rule: general (0);
/// - shell: shell inner face for every face;
/// - extrude: id 1 base face, id 2 cap face, others side face;
/// - hole: ids 3–12 map to the hole wall, flat bottom, angled bottom, counterbore wall,
///   counterbore floor, countersink cone and countersink flat; others general;
/// - revolve: ids other than 1 and 2 side face; for 1 and 2 the cap role needs the
///   revolve's operation (`revolve_operation`, `None` when unavailable): a cut gives the
///   cut cap, any other operation the join cap, and no operation gives general;
/// - sweep: ids 1 and 2 profile face, others side face.
///
/// A primary id that cannot be read gives general for every kind but shell.
pub fn query_face_tag_type(
    kind: TagManagerKind,
    direct_modeling: bool,
    stored_face_tag_type: i32,
    primary_id: Option<u64>,
    revolve_operation: Option<i32>,
) -> i32 {
    use FeatureFaceTagType as F;
    if direct_modeling {
        return stored_face_tag_type;
    }
    if kind == TagManagerKind::Shell {
        return F::ShellBase.code();
    }
    let Some(id) = primary_id else {
        return F::General.code();
    };
    let role = match kind {
        TagManagerKind::Extrude => match id {
            1 => F::ExtrudeBase,
            2 => F::ExtrudeCap,
            _ => F::ExtrudeSide,
        },
        TagManagerKind::Hole => match id {
            3 => F::HoleFace,
            4 | 5 => F::HoleBottomFlat,
            6 => F::HoleBottomAngle,
            7 => F::HoleCBore,
            8 | 9 => F::HoleCBoreFlat,
            10 => F::HoleCSink,
            11 | 12 => F::HoleCSinkFlat,
            _ => F::General,
        },
        TagManagerKind::Revolve => match (id, revolve_operation) {
            (1 | 2, None) => F::General,
            (1 | 2, Some(op)) if op == OperationType::Cut.code() => F::RevolveCut,
            (1 | 2, Some(_)) => F::RevolveJoin,
            _ => F::RevolveSide,
        },
        TagManagerKind::Sweep => match id {
            1 | 2 => F::SweepProfile,
            _ => F::SweepSide,
        },
        _ => F::General,
    };
    role.code()
}

/// Parses decimal text the way C `atoi` does: leading whitespace, an optional sign, then
/// digits up to the first non-digit; no digits give 0. Values beyond the 32-bit range
/// saturate.
pub fn c_atoi(text: &str) -> i32 {
    let trimmed = text.trim_start();
    let (negative, rest) = match trimmed.as_bytes().first() {
        Some(b'-') => (true, &trimmed[1..]),
        Some(b'+') => (false, &trimmed[1..]),
        _ => (false, trimmed),
    };
    let mut value: i64 = 0;
    for b in rest.bytes().take_while(u8::is_ascii_digit) {
        value = (value * 10 + i64::from(b - b'0')).min(i64::from(i32::MAX) + 1);
    }
    let signed = if negative { -value } else { value };
    signed.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

/// The drawing category of an extrude, loft or revolve face from its primary id text:
/// id 1 gives 1, id 2 gives 0, any other id 2.
pub fn extrude_loft_revolve_drawing_category(primary_id_text: &str) -> i32 {
    match c_atoi(primary_id_text) {
        1 => 1,
        2 => 0,
        _ => 2,
    }
}

/// The drawing category of a hole face from its primary id text: 3 → 3, 4 or 5 → 2,
/// 6 → 1, 7 → 4, 8 → 5, otherwise 0.
pub fn hole_drawing_category(primary_id_text: &str) -> i32 {
    match c_atoi(primary_id_text) {
        3 => 3,
        4 | 5 => 2,
        6 => 1,
        7 => 4,
        8 => 5,
        _ => 0,
    }
}

/// The drawing category of a sweep face from its signed primary id and operation ids.
/// Without a readable id (`None`) or with no operation ids the category is 3. Otherwise
/// id 1 gives 0; id 2 gives 1 when the first operation id is positive and 0 otherwise;
/// every other id (negative ones included) gives 2.
pub fn sweep_drawing_category(primary_id: Option<i64>, operation_ids: &[i32]) -> i32 {
    let (Some(id), Some(first_op)) = (primary_id, operation_ids.first()) else {
        return 3;
    };
    match id {
        1 => 0,
        2 => i32::from(*first_op > 0),
        _ => 2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn managers_start_at_1_and_new_features_use_the_latest() {
        let m = TagManager::new(TagManagerKind::Sweep);
        assert_eq!(m.tagging_version(), 1);
        for (kind, latest) in [
            (TagManagerKind::Base, 1),
            (TagManagerKind::Hole, 2),
            (TagManagerKind::CosmeticThread, 3),
            (TagManagerKind::Extrude, 5),
            (TagManagerKind::Sweep, 6),
            (TagManagerKind::SplitFace, 9),
            (TagManagerKind::Draft, 4),
            (TagManagerKind::Revolve, 4),
            (TagManagerKind::SurfaceStitch, 2),
        ] {
            assert_eq!(TagManager::for_new_feature(kind).tagging_version(), latest);
        }
    }

    #[test]
    fn version_above_latest_is_stored_unclipped_and_flagged() {
        let mut m = TagManager::new(TagManagerKind::Hole);
        assert!(!m.set_tagging_version(2));
        assert!(m.set_tagging_version(7));
        assert_eq!(m.tagging_version(), 7);
    }

    #[test]
    fn body_feature_ids_default_to_minus_one() {
        let mut m = TagManager::new(TagManagerKind::Base);
        m.set_body_feature_id(4, 99);
        assert_eq!(m.body_feature_id(4), 99);
        assert_eq!(m.body_feature_id(5), -1);
    }

    #[test]
    fn sweep_caps_before_and_from_version_3() {
        assert_eq!(sweep_cap_ids(2, 8, true, false).cap, 1);
        assert!(!sweep_cap_ids(2, 8, true, false).reversed_part);
        let end = sweep_cap_ids(2, 8, true, true);
        assert_eq!((end.cap, end.reversed_part), (2, true));
        assert!(!sweep_cap_ids(2, 8, false, true).reversed_part);
        assert_eq!(sweep_cap_ids(3, 8, true, false).cap, 2);
        assert_eq!(sweep_cap_ids(3, 8, true, true).cap, 1);
        assert_eq!(sweep_cap_ids(3, 8, false, true).cap, 2);
        assert!(!sweep_cap_ids(3, 8, true, true).reversed_part);
    }

    #[test]
    fn extrude_caps_delegate_at_version_1_or_without_an_id() {
        let mut m = TagManager::new(TagManagerKind::Extrude);
        m.set_feature_id(12);
        assert!(extrude_cap_ids(&m, true, 2, true, true).reversed_part);
        m.set_tagging_version(5);
        let end = extrude_cap_ids(&m, false, 2, true, true);
        assert_eq!((end.feature_id, end.cap, end.reversed_part), (12, 2, false));
        assert_eq!(extrude_cap_ids(&m, true, 2, false, true).cap, 1);
        assert_eq!(extrude_cap_ids(&m, true, 2, false, false).cap, 2);
        m.set_feature_id(0);
        assert_eq!(extrude_cap_ids(&m, true, 6, true, false).cap, 2);
    }

    #[test]
    fn direct_modeling_reads_the_stored_role() {
        for kind in [
            TagManagerKind::Shell,
            TagManagerKind::Extrude,
            TagManagerKind::Base,
        ] {
            assert_eq!(query_face_tag_type(kind, true, 0x321, Some(1), None), 0x321);
        }
    }

    #[test]
    fn parametric_roles_from_primary_ids() {
        use TagManagerKind as K;
        let q = |k, id| query_face_tag_type(k, false, 0, id, None);
        assert_eq!(q(K::Shell, None), 701);
        assert_eq!(q(K::Base, Some(1)), 0);
        assert_eq!(q(K::Draft, Some(1)), 0);
        assert_eq!([1, 2, 3].map(|i| q(K::Extrude, Some(i))), [3, 1, 4]);
        assert_eq!(q(K::Extrude, None), 0);
        assert_eq!(
            [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13].map(|i| q(K::Hole, Some(i))),
            [0, 101, 102, 102, 103, 104, 105, 105, 106, 107, 107, 0]
        );
        assert_eq!([1, 2, 3].map(|i| q(K::Sweep, Some(i))), [601, 601, 602]);
    }

    #[test]
    fn revolve_caps_depend_on_the_operation() {
        let q = |id, op| query_face_tag_type(TagManagerKind::Revolve, false, 0, Some(id), op);
        assert_eq!(q(5, None), 201);
        assert_eq!(q(1, None), 0);
        assert_eq!(q(2, Some(2)), 204);
        assert_eq!(q(1, Some(1)), 203);
        assert_eq!(q(1, Some(4)), 203);
    }

    #[test]
    fn atoi_rules() {
        assert_eq!(c_atoi("  -12abc"), -12);
        assert_eq!(c_atoi("+7"), 7);
        assert_eq!(c_atoi("x1"), 0);
        assert_eq!(c_atoi(""), 0);
        assert_eq!(c_atoi("99999999999"), i32::MAX);
        assert_eq!(c_atoi("-99999999999"), i32::MIN);
    }

    #[test]
    fn drawing_categories() {
        assert_eq!(
            ["1", "2", "3", "x"].map(extrude_loft_revolve_drawing_category),
            [1, 0, 2, 2]
        );
        assert_eq!(
            ["3", "4", "5", "6", "7", "8", "9"].map(hole_drawing_category),
            [3, 2, 2, 1, 4, 5, 0]
        );
        assert_eq!(sweep_drawing_category(None, &[1]), 3);
        assert_eq!(sweep_drawing_category(Some(1), &[]), 3);
        assert_eq!(sweep_drawing_category(Some(1), &[5]), 0);
        assert_eq!(sweep_drawing_category(Some(2), &[5, 1]), 1);
        assert_eq!(sweep_drawing_category(Some(2), &[0, 5]), 0);
        assert_eq!(sweep_drawing_category(Some(-1), &[5]), 2);
        assert_eq!(sweep_drawing_category(Some(-2), &[5]), 2);
    }
}

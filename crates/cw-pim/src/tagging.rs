//! The feature tag managers: one per feature kind, each stamping the faces its feature
//! creates and answering which role a face plays.
//!
//! A manager is versioned independently of the record versions. Each kind's manager starts
//! at its own version ([`TagManagerKind::starting_tagging_version`]); a feature then sets
//! the version its creation stamp maps to, the latest one for a new feature. The version is
//! held as an unsigned 32-bit value, so every ordering comparison on it is unsigned (a
//! negative version counts as above every limit). The face-role queries and the drawing
//! categories below are what drawings use to classify model faces.

use std::collections::HashMap;

use crate::enums::{FeatureFaceTagType, OperationType};

/// The feature kinds of the tag managers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TagManagerKind {
    /// The generic manager every kind derives from.
    Base,
    /// Hole.
    Hole,
    /// Cosmetic thread.
    CosmeticThread,
    /// Modeled (physical) thread.
    PhysicalThread,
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
    /// Rectangular, circular, mirror and path patterns.
    Pattern,
    /// Complex pattern.
    ComplexPattern,
    /// Rib.
    Rib,
    /// Thicken.
    Thicken,
    /// Surface trim.
    SurfaceTrim,
    /// Ruled surface (built on the extrude manager).
    SurfaceRuled,
    /// Surface extend.
    SurfaceExtend,
    /// Coil.
    Coil,
    /// Rip.
    Rip,
    /// Stock model.
    StockModel,
    /// Box primitive.
    Box,
    /// Cylinder primitive.
    Cylinder,
}

impl TagManagerKind {
    /// The latest tagging version of the kind.
    pub fn latest_tagging_version(self) -> i32 {
        match self {
            Self::Base | Self::Loft | Self::Rip | Self::StockModel | Self::Box | Self::Cylinder => {
                1
            }
            Self::Hole | Self::SurfaceStitch | Self::SurfaceExtend => 2,
            Self::CosmeticThread
            | Self::PhysicalThread
            | Self::Shell
            | Self::Pattern
            | Self::ComplexPattern
            | Self::Rib
            | Self::Thicken => 3,
            Self::Draft | Self::Revolve => 4,
            Self::Extrude | Self::SurfaceTrim | Self::SurfaceRuled => 5,
            Self::Sweep | Self::Coil => 6,
            Self::SplitFace => 9,
        }
    }

    /// The version a manager of the kind is built at. Revolve and coil start at 6, above
    /// the revolve's latest of 4, so a revolve manager that is never set again uses the
    /// version-3-and-later rules.
    pub fn starting_tagging_version(self) -> i32 {
        match self {
            Self::Extrude | Self::SurfaceTrim | Self::SurfaceRuled => 5,
            Self::Sweep | Self::Revolve | Self::Coil => 6,
            Self::Shell
            | Self::CosmeticThread
            | Self::PhysicalThread
            | Self::Rib
            | Self::Thicken => 3,
            Self::SplitFace => 9,
            _ => 1,
        }
    }
}

/// `a < b` on versions held as unsigned 32-bit values.
pub fn version_below(a: i32, b: i32) -> bool {
    (a as u32) < (b as u32)
}

/// One feature tag manager's state.
#[derive(Clone, Debug)]
pub struct TagManager {
    kind: TagManagerKind,
    version: i32,
    feature_id: i64,
    extrude_own_id: i64,
    operation: i32,
    body_feature_ids: HashMap<u64, i64>,
}

impl TagManager {
    /// A manager at its kind's starting version, operation code 1 (join).
    pub fn new(kind: TagManagerKind) -> Self {
        Self {
            kind,
            version: kind.starting_tagging_version(),
            feature_id: 0,
            extrude_own_id: 0,
            operation: OperationType::Join.code(),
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

    /// Sets the tagging version. A value above the latest version (compared unsigned) is
    /// stored as given; the return value says whether it was above, which the original
    /// reports as a diagnostic.
    pub fn set_tagging_version(&mut self, version: i32) -> bool {
        self.version = version;
        version_below(self.kind.latest_tagging_version(), version)
    }

    /// The manager's general feature id.
    pub fn feature_id(&self) -> i64 {
        self.feature_id
    }

    /// Sets the general feature id.
    pub fn set_feature_id(&mut self, id: i64) {
        self.feature_id = id;
    }

    /// The extrude's own id (0 by default; the extrude compute fills it with its first
    /// operation id).
    pub fn extrude_own_id(&self) -> i64 {
        self.extrude_own_id
    }

    /// Sets the extrude's own id.
    pub fn set_extrude_own_id(&mut self, id: i64) {
        self.extrude_own_id = id;
    }

    /// The stored operation code (1 until set).
    pub fn operation(&self) -> i32 {
        self.operation
    }

    /// Stores the feature's operation code.
    pub fn set_operation(&mut self, code: i32) {
        self.operation = code;
    }

    /// Records the feature id used for one body.
    pub fn set_body_feature_id(&mut self, body: u64, id: i64) {
        self.body_feature_ids.insert(body, id);
    }

    /// The feature id used for one body; −1 for a body without one.
    pub fn body_feature_id(&self, body: u64) -> i64 {
        self.body_feature_ids.get(&body).copied().unwrap_or(-1)
    }

    fn face_type(&self, start: i32, side: i32, end: i32, which: FacePlace) -> i32 {
        match which {
            FacePlace::Start => start,
            FacePlace::Side => side,
            FacePlace::End => end,
        }
    }

    /// The face role stamped on a start, side or end face. It depends only on the kind and
    /// the stored operation: revolve start and end are the cut cap (204) for operation 2
    /// and the join cap (203) otherwise, its side 201; sweep 603, 602 and 604; every other
    /// kind, coil included, 3, 4 and 1.
    pub fn placed_face_type(&self, which: FacePlace) -> i32 {
        use FeatureFaceTagType as F;
        match self.kind {
            TagManagerKind::Revolve => {
                let cap = if self.operation == OperationType::Cut.code() {
                    F::RevolveCut
                } else {
                    F::RevolveJoin
                };
                self.face_type(cap.code(), F::RevolveSide.code(), cap.code(), which)
            }
            TagManagerKind::Sweep => self.face_type(
                F::SweepStart.code(),
                F::SweepSide.code(),
                F::SweepEnd.code(),
                which,
            ),
            _ => self.face_type(
                F::ExtrudeBase.code(),
                F::ExtrudeSide.code(),
                F::ExtrudeCap.code(),
                which,
            ),
        }
    }
}

/// Where a face sits in its feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FacePlace {
    /// The start face.
    Start,
    /// A side face.
    Side,
    /// The end face.
    End,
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
/// path direction. Below version 3 (compared unsigned) the start cap is 1 and the end cap
/// 2, and only the end cap carries the reversed-part mark. From version 3 the reversed part
/// swaps 1 and 2 and neither cap carries the mark.
pub fn sweep_cap_ids(version: i32, feature_id: i64, reversed_part: bool, end: bool) -> CapIds {
    if version_below(version, 3) {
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

/// Extrude cap ids. When the extrude manager is at version 1 or its own id is 0, the sweep
/// rule runs with the general feature id and the extrude manager's own version. Otherwise
/// the extrude's own id is used, caps 1 and 2 are swapped when `revert` is set, and no
/// reversed-part mark is set.
pub fn extrude_cap_ids(
    extrude: &TagManager,
    revert: bool,
    reversed_part: bool,
    end: bool,
) -> CapIds {
    if extrude.tagging_version() == 1 || extrude.extrude_own_id() == 0 {
        return sweep_cap_ids(
            extrude.tagging_version(),
            extrude.feature_id(),
            reversed_part,
            end,
        );
    }
    CapIds {
        feature_id: extrude.extrude_own_id(),
        cap: if end != revert { 2 } else { 1 },
        reversed_part: false,
    }
}

/// Reads a naming-tag primary id as the face-role queries do: only the digits 0–9 are
/// accepted (any sign or other character, or 20 digits or more, makes it unreadable); an
/// empty id reads as 0; the value saturates at 2147483647.
pub fn read_primary_id(text: &str) -> Option<i32> {
    if text.len() >= 20 || !text.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let mut value: i64 = 0;
    for b in text.bytes() {
        value = (value * 10 + i64::from(b - b'0')).min(i64::from(i32::MAX));
    }
    Some(value as i32)
}

/// The face role a manager reports for a face.
///
/// In a direct-modeling design (no timeline) every manager reads the role stored in the
/// face's feature-face tag (`stored_face_tag_type`). In a parametric design the role is
/// derived from the face's first naming-tag primary id text, read by [`read_primary_id`]:
///
/// - shell: shell inner face for every face;
/// - extrude and ruled surface: id 1 base face, id 2 cap face, others side face;
/// - hole: ids 3–12 map to the hole wall, flat bottom, angled bottom, counterbore wall,
///   counterbore floor, countersink cone and countersink flat; others general;
/// - revolve: ids other than 1 and 2 side face; for 1 and 2 the cap role needs the
///   revolve's check data (`revolve_operation`, `None` when absent or of another kind): a
///   cut gives the cut cap, any other operation the join cap, and no data general;
/// - sweep and coil: ids 1 and 2 profile face, others side face;
/// - every other kind: general (0).
///
/// An id that cannot be read gives general for every kind but shell.
pub fn query_face_tag_type(
    kind: TagManagerKind,
    direct_modeling: bool,
    stored_face_tag_type: i32,
    primary_id_text: &str,
    revolve_operation: Option<i32>,
) -> i32 {
    use FeatureFaceTagType as F;
    use TagManagerKind as K;
    if direct_modeling {
        return stored_face_tag_type;
    }
    if kind == K::Shell {
        return F::ShellBase.code();
    }
    let Some(id) = read_primary_id(primary_id_text) else {
        return F::General.code();
    };
    let role = match kind {
        K::Extrude | K::SurfaceRuled => match id {
            1 => F::ExtrudeBase,
            2 => F::ExtrudeCap,
            _ => F::ExtrudeSide,
        },
        K::Hole => match id {
            3 => F::HoleFace,
            4 | 5 => F::HoleBottomFlat,
            6 => F::HoleBottomAngle,
            7 => F::HoleCBore,
            8 | 9 => F::HoleCBoreFlat,
            10 => F::HoleCSink,
            11 | 12 => F::HoleCSinkFlat,
            _ => F::General,
        },
        K::Revolve => match (id, revolve_operation) {
            (1 | 2, None) => F::General,
            (1 | 2, Some(op)) if op == OperationType::Cut.code() => F::RevolveCut,
            (1 | 2, Some(_)) => F::RevolveJoin,
            _ => F::RevolveSide,
        },
        K::Sweep | K::Coil => match id {
            1 | 2 => F::SweepProfile,
            _ => F::SweepSide,
        },
        _ => F::General,
    };
    role.code()
}

/// The faces a design-capture revolve tags when it becomes a timeline revolve feature.
/// This is the only place the revolve's check data is filled: with the revolve's boolean
/// operation. Each face (given by its first naming-tag primary id text) gets a plain
/// feature-face payload with the feature's id and type, the parametric revolve role and
/// operation type 6. No faces: no feature is made and nothing is tagged (`None`).
pub fn revolve_capture_face_tags(
    feature_id: i32,
    feature_type: i32,
    boolean_operation: i32,
    face_primary_ids: &[&str],
) -> Option<Vec<crate::tags::FeatureData>> {
    if face_primary_ids.is_empty() {
        return None;
    }
    Some(
        face_primary_ids
            .iter()
            .map(|id| {
                let role = query_face_tag_type(
                    TagManagerKind::Revolve,
                    false,
                    0,
                    id,
                    Some(boolean_operation),
                );
                crate::tags::FeatureData::new(
                    feature_id,
                    feature_type,
                    role,
                    OperationType::Unspecified.code(),
                )
            })
            .collect(),
    )
}

/// Parses decimal text the way C `atoi` does: leading ASCII whitespace (space, tab, line
/// feed, vertical tab, form feed, carriage return), an optional sign, then digits up to the
/// first non-digit; no digits give 0. Values beyond the 32-bit range saturate.
pub fn c_atoi(text: &str) -> i32 {
    let trimmed = text.trim_start_matches([' ', '\t', '\n', '\u{0B}', '\u{0C}', '\r']);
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

/// The drawing category of a box face from its primary id text (empty without a naming
/// tag): 2 → 0, 3 → 2, 4 → 3, 5 → 4, 6 → 5, anything else (1 and 0 included) → 1.
pub fn box_drawing_category(primary_id_text: &str) -> i32 {
    match c_atoi(primary_id_text) {
        2 => 0,
        3 => 2,
        4 => 3,
        5 => 4,
        6 => 5,
        _ => 1,
    }
}

/// The drawing category of a cylinder face from its primary id text (empty without a
/// naming tag): 1 → 1, 2 → 3, 3 → 2, anything else → 0.
pub fn cylinder_drawing_category(primary_id_text: &str) -> i32 {
    match c_atoi(primary_id_text) {
        1 => 1,
        2 => 3,
        3 => 2,
        _ => 0,
    }
}

/// The drawing category of a sweep face from its primary id text and operation ids.
/// Without a readable id ([`read_primary_id`]) or with no operation ids the category is 3.
/// Otherwise id 1 gives 0; id 2 gives 1 when the first operation id is positive and 0
/// otherwise; every other id gives 2.
pub fn sweep_drawing_category(primary_id_text: &str, operation_ids: &[i32]) -> i32 {
    let (Some(id), Some(first_op)) = (read_primary_id(primary_id_text), operation_ids.first())
    else {
        return 3;
    };
    match id {
        1 => 0,
        2 => i32::from(*first_op > 0),
        _ => 2,
    }
}

/// The internal thicken version for an owning feature's creation stamp: 1 below 64,
/// otherwise 2.
pub fn thicken_internal_version(creation_stamp: u64) -> i32 {
    if creation_stamp < 64 { 1 } else { 2 }
}

/// The three places another feature's compute runs an internal thicken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InternalThickenSite {
    /// Uses the helper only for stamps above 113.
    First,
    /// Uses 1 below stamp 114, otherwise the helper.
    Second,
    /// Always uses the helper.
    Third,
}

/// The tagging version of an internal thicken: the thicken's latest (3) without an owning
/// feature (`None`), otherwise as the site decides.
pub fn internal_thicken_version(site: InternalThickenSite, creation_stamp: Option<u64>) -> i32 {
    let latest = TagManagerKind::Thicken.latest_tagging_version();
    let Some(stamp) = creation_stamp else {
        return latest;
    };
    match site {
        InternalThickenSite::First if stamp > 113 => thicken_internal_version(stamp),
        InternalThickenSite::First => latest,
        InternalThickenSite::Second if stamp < 114 => 1,
        InternalThickenSite::Second | InternalThickenSite::Third => thicken_internal_version(stamp),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use TagManagerKind as K;

    #[test]
    fn managers_start_at_their_kind_version_and_new_features_use_the_latest() {
        for (kind, start, latest) in [
            (K::Base, 1, 1),
            (K::Hole, 1, 2),
            (K::CosmeticThread, 3, 3),
            (K::PhysicalThread, 3, 3),
            (K::Extrude, 5, 5),
            (K::Sweep, 6, 6),
            (K::SplitFace, 9, 9),
            (K::Draft, 1, 4),
            (K::Revolve, 6, 4),
            (K::SurfaceStitch, 1, 2),
            (K::Shell, 3, 3),
            (K::Loft, 1, 1),
            (K::Pattern, 1, 3),
            (K::ComplexPattern, 1, 3),
            (K::Rib, 3, 3),
            (K::Thicken, 3, 3),
            (K::SurfaceTrim, 5, 5),
            (K::SurfaceRuled, 5, 5),
            (K::SurfaceExtend, 1, 2),
            (K::Coil, 6, 6),
            (K::Rip, 1, 1),
            (K::StockModel, 1, 1),
        ] {
            assert_eq!(TagManager::new(kind).tagging_version(), start, "{kind:?}");
            assert_eq!(
                TagManager::for_new_feature(kind).tagging_version(),
                latest,
                "{kind:?}"
            );
        }
    }

    #[test]
    fn versions_compare_unsigned() {
        let mut m = TagManager::new(K::Hole);
        assert!(!m.set_tagging_version(2));
        assert!(m.set_tagging_version(7));
        assert_eq!(m.tagging_version(), 7);
        assert!(
            m.set_tagging_version(-1),
            "a negative version is above the latest"
        );
        let cap = sweep_cap_ids(-1, 8, true, true);
        assert_eq!((cap.cap, cap.reversed_part), (1, false));
    }

    #[test]
    fn body_feature_ids_default_to_minus_one() {
        let mut m = TagManager::new(K::Base);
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
    fn extrude_caps_use_their_own_id_or_delegate_with_the_general_id() {
        let mut m = TagManager::new(K::Extrude);
        m.set_feature_id(12);
        m.set_extrude_own_id(40);
        let end = extrude_cap_ids(&m, false, true, true);
        assert_eq!((end.feature_id, end.cap, end.reversed_part), (40, 2, false));
        assert_eq!(extrude_cap_ids(&m, true, false, true).cap, 1);
        assert_eq!(extrude_cap_ids(&m, true, false, false).cap, 2);
        m.set_tagging_version(1);
        let end = extrude_cap_ids(&m, true, true, true);
        assert_eq!((end.feature_id, end.cap, end.reversed_part), (12, 2, true));
        m.set_tagging_version(5);
        m.set_extrude_own_id(0);
        let start = extrude_cap_ids(&m, false, true, false);
        assert_eq!(
            (start.feature_id, start.cap, start.reversed_part),
            (12, 2, false)
        );
    }

    #[test]
    fn primary_ids_read_digits_only() {
        assert_eq!(read_primary_id(""), Some(0));
        assert_eq!(read_primary_id("12"), Some(12));
        assert_eq!(read_primary_id("-1"), None);
        assert_eq!(read_primary_id("+1"), None);
        assert_eq!(read_primary_id("1a"), None);
        assert_eq!(read_primary_id("9999999999"), Some(i32::MAX));
        assert_eq!(read_primary_id(&"1".repeat(19)), Some(i32::MAX));
        assert_eq!(read_primary_id(&"1".repeat(20)), None);
    }

    #[test]
    fn direct_modeling_reads_the_stored_role() {
        for kind in [K::Shell, K::Extrude, K::Base, K::Pattern] {
            assert_eq!(query_face_tag_type(kind, true, 0x321, "1", None), 0x321);
        }
    }

    #[test]
    fn parametric_roles_from_primary_ids() {
        let q = |k, id: &str| query_face_tag_type(k, false, 0, id, None);
        assert_eq!(q(K::Shell, "x"), 701);
        assert_eq!(q(K::Base, "1"), 0);
        assert_eq!(q(K::Draft, "1"), 0);
        assert_eq!(["1", "2", "3"].map(|i| q(K::Extrude, i)), [3, 1, 4]);
        assert_eq!(["1", "2", "3"].map(|i| q(K::SurfaceRuled, i)), [3, 1, 4]);
        assert_eq!(q(K::Extrude, "-1"), 0);
        assert_eq!(
            [
                "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13"
            ]
            .map(|i| q(K::Hole, i)),
            [0, 101, 102, 102, 103, 104, 105, 105, 106, 107, 107, 0]
        );
        assert_eq!(["1", "2", "3"].map(|i| q(K::Sweep, i)), [601, 601, 602]);
        assert_eq!(["1", "3"].map(|i| q(K::Coil, i)), [601, 602]);
        assert_eq!(
            [K::Extrude, K::Hole, K::Revolve, K::Sweep].map(|k| q(k, "")),
            [4, 0, 201, 602]
        );
        for k in [
            K::Pattern,
            K::Rib,
            K::Thicken,
            K::Box,
            K::Cylinder,
            K::StockModel,
        ] {
            assert_eq!(q(k, "1"), 0, "{k:?}");
        }
    }

    #[test]
    fn revolve_caps_depend_on_the_operation() {
        let q = |id, op| query_face_tag_type(K::Revolve, false, 0, id, op);
        assert_eq!(q("5", None), 201);
        assert_eq!(q("1", None), 0);
        assert_eq!(q("2", Some(2)), 204);
        assert_eq!(q("1", Some(1)), 203);
        assert_eq!(q("1", Some(4)), 203);
    }

    #[test]
    fn placed_face_types() {
        use FacePlace::*;
        let mut r = TagManager::new(K::Revolve);
        assert_eq!(
            [Start, Side, End].map(|p| r.placed_face_type(p)),
            [203, 201, 203]
        );
        r.set_operation(2);
        assert_eq!(
            [Start, Side, End].map(|p| r.placed_face_type(p)),
            [204, 201, 204]
        );
        let s = TagManager::new(K::Sweep);
        assert_eq!(
            [Start, Side, End].map(|p| s.placed_face_type(p)),
            [603, 602, 604]
        );
        for k in [K::Extrude, K::Coil, K::Base] {
            let m = TagManager::new(k);
            assert_eq!([Start, Side, End].map(|p| m.placed_face_type(p)), [3, 4, 1]);
        }
    }

    #[test]
    fn atoi_rules() {
        assert_eq!(c_atoi("  -12abc"), -12);
        assert_eq!(c_atoi("\u{0B}\u{0C}7"), 7);
        assert_eq!(c_atoi("\u{A0}7"), 0, "only ASCII whitespace is skipped");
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
        assert_eq!(
            ["", "1", "2", "3", "4", "5", "6", "7"].map(box_drawing_category),
            [1, 1, 0, 2, 3, 4, 5, 1]
        );
        assert_eq!(
            ["", "1", "2", "3", "4"].map(cylinder_drawing_category),
            [0, 1, 3, 2, 0]
        );
        assert_eq!(sweep_drawing_category("x", &[1]), 3);
        assert_eq!(sweep_drawing_category("1", &[]), 3);
        assert_eq!(sweep_drawing_category("1", &[5]), 0);
        assert_eq!(sweep_drawing_category("2", &[5, 1]), 1);
        assert_eq!(sweep_drawing_category("2", &[0, 5]), 0);
        assert_eq!(sweep_drawing_category("3", &[5]), 2);
        assert_eq!(sweep_drawing_category("-1", &[5]), 3);
        assert_eq!(sweep_drawing_category("-2", &[5]), 3);
    }

    #[test]
    fn internal_thicken_versions() {
        use InternalThickenSite::*;
        assert_eq!(thicken_internal_version(63), 1);
        assert_eq!(thicken_internal_version(64), 2);
        assert_eq!(internal_thicken_version(First, None), 3);
        assert_eq!(internal_thicken_version(First, Some(113)), 3);
        assert_eq!(internal_thicken_version(First, Some(114)), 2);
        assert_eq!(internal_thicken_version(Second, Some(113)), 1);
        assert_eq!(internal_thicken_version(Second, Some(114)), 2);
        assert_eq!(internal_thicken_version(Third, Some(10)), 1);
        assert_eq!(internal_thicken_version(Third, Some(100)), 2);
    }

    #[test]
    fn revolve_capture_fills_the_check_data_from_the_boolean_operation() {
        assert_eq!(revolve_capture_face_tags(9, 3, 2, &[]), None);
        let tags = revolve_capture_face_tags(9, 3, 2, &["1", "2", "3", "x"]).unwrap();
        let roles: Vec<i32> = tags.iter().map(|t| t.face_tag_type).collect();
        assert_eq!(roles, vec![204, 204, 201, 0]);
        assert!(
            tags.iter()
                .all(|t| t.feature_id == 9 && t.feature_type == 3)
        );
        assert!(tags.iter().all(|t| t.operation_type == 6));
        let join = revolve_capture_face_tags(9, 3, 1, &["2"]).unwrap();
        assert_eq!(join[0].face_tag_type, 203);
        // Every other query passes no check data: cap faces are general.
        assert_eq!(query_face_tag_type(K::Revolve, false, 0, "1", None), 0);
    }
}

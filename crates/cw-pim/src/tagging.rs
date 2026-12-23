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
use std::collections::hash_map::Entry;

use crate::enums::{FeatureFaceTagType, OperationType};

/// The feature-type codes the managers are built with.
pub mod feature_type {
    /// The type a generic, boolean or T-spline conversion manager is built with.
    pub const NONE: i32 = 0;
    /// Extrude.
    pub const EXTRUDE: i32 = 1;
    /// Revolve.
    pub const REVOLVE: i32 = 2;
    /// Hole, and the connector obstacle built on it.
    pub const HOLE: i32 = 4;
    /// Draft.
    pub const DRAFT: i32 = 0x40;
    /// Rib.
    pub const RIB: i32 = 0x80;
    /// Shell.
    pub const SHELL: i32 = 0x100;
    /// Sweep, and the printed-circuit feature.
    pub const SWEEP: i32 = 0x200;
    /// Rectangular pattern.
    pub const RECTANGULAR_PATTERN: i32 = 0x400;
    /// Circular pattern.
    pub const CIRCULAR_PATTERN: i32 = 0x800;
    /// Complex pattern.
    pub const COMPLEX_PATTERN: i32 = 0x801;
    /// Mirror.
    pub const MIRROR: i32 = 0x1000;
    /// Loft.
    pub const LOFT: i32 = 0x2000;
    /// Pattern along a path.
    pub const PATH_PATTERN: i32 = 0x4000;
    /// Surface (patch).
    pub const SURFACE: i32 = 0x8000;
    /// Thicken.
    pub const THICKEN: i32 = 0x10000;
    /// Offset faces.
    pub const OFFSET_FACES: i32 = 0x20000;
    /// Sculpt.
    pub const SCULPT: i32 = 0x40000;
    /// Surface extend.
    pub const SURFACE_EXTEND: i32 = 0x80000;
    /// Surface stitch.
    pub const SURFACE_STITCH: i32 = 0x100000;
    /// Thread, cosmetic or modeled.
    pub const THREAD: i32 = 0x200000;
    /// Coil.
    pub const COIL: i32 = 0x400000;
    /// Offset surface.
    pub const SURFACE_OFFSET: i32 = 0x2711;
    /// Box primitive.
    pub const BOX: i32 = 0x2712;
    /// Sphere and torus primitives.
    pub const SPHERE: i32 = 0x2713;
    /// Cylinder primitive.
    pub const CYLINDER: i32 = 0x2714;
    /// Split face, and the parting-line split.
    pub const SPLIT_FACE: i32 = 0x2717;
    /// Delete face.
    pub const SURFACE_DELETE_FACE: i32 = 0x271b;
    /// Scale.
    pub const SCALE: i32 = 0x271d;
    /// Surface trim.
    pub const SURFACE_TRIM: i32 = 0x271e;
    /// Mid-surface.
    pub const MID_SURFACE: i32 = 0x2724;
    /// Surface shell.
    pub const SURFACE_SHELL: i32 = 0x2725;
    /// Enclosure.
    pub const ENCLOSURE: i32 = 0x2729;
    /// Emboss.
    pub const EMBOSS: i32 = 0x272a;
    /// Rip.
    pub const RIP: i32 = 0x2737;
    /// Lofted flange.
    pub const LOFTED_FLANGE: i32 = 0x273d;
    /// Snap fit.
    pub const SNAP_FIT: i32 = 0x2776;
    /// Stock model.
    pub const STOCK_MODEL: i32 = 0x2779;
}

/// The state every feature tag manager holds.
///
/// The tagging version is an unsigned 32-bit value: every ordering comparison on it is
/// unsigned. A manager is built at version 1; some classes then set their own starting
/// version.
#[derive(Clone, Debug)]
pub struct FeatureTagManager {
    feature_type: i32,
    direct_modeling: bool,
    solid_operation: bool,
    feature_id: u64,
    appended_ids: Vec<u64>,
    tagging_version: u32,
    body_feat_ids: HashMap<u64, i32>,
}

impl FeatureTagManager {
    /// A manager of a feature type; `direct_modeling` marks a design without a timeline.
    pub fn new(feature_type: i32, direct_modeling: bool) -> Self {
        Self {
            feature_type,
            direct_modeling,
            solid_operation: false,
            feature_id: 0,
            appended_ids: Vec::new(),
            tagging_version: 1,
            body_feat_ids: HashMap::new(),
        }
    }

    /// The feature type the manager was built with.
    pub fn feature_type(&self) -> i32 {
        self.feature_type
    }

    /// Whether the design has no timeline.
    pub fn is_direct_modeling(&self) -> bool {
        self.direct_modeling
    }

    /// Whether the operation is a solid operation.
    pub fn is_solid_operation(&self) -> bool {
        self.solid_operation
    }

    /// Marks the operation as a solid operation or not.
    pub fn set_is_solid_operation(&mut self, solid: bool) {
        self.solid_operation = solid;
    }

    /// The general feature id.
    pub fn feature_id(&self) -> u64 {
        self.feature_id
    }

    /// Sets the general feature id.
    pub fn set_feature_id(&mut self, id: u64) {
        self.feature_id = id;
    }

    /// The ids appended to every operation-id list the manager writes.
    pub fn appended_ids(&self) -> &[u64] {
        &self.appended_ids
    }

    /// Replaces the appended ids.
    pub fn set_appended_ids(&mut self, ids: &[u64]) {
        self.appended_ids = ids.to_vec();
    }

    /// The tagging version.
    pub fn tagging_version(&self) -> u32 {
        self.tagging_version
    }

    /// Records the feature id of one body. A body that already has one keeps it.
    pub fn set_body_feat_id(&mut self, body: u64, id: i32) {
        if let Entry::Vacant(slot) = self.body_feat_ids.entry(body) {
            slot.insert(id);
        }
    }

    /// The feature id of one body; −1 for a body without one.
    pub fn get_feature_id(&self, body: u64) -> i32 {
        self.body_feat_ids.get(&body).copied().unwrap_or(-1)
    }
}

/// What a face-role query reads from the face.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaceTagQuery<'a> {
    /// The role stored in the face's feature-face tag (read in direct modeling).
    pub stored_face_tag_type: i32,
    /// The face's first naming-tag primary id text.
    pub primary_id_text: &'a str,
    /// The revolve check data: the revolve's operation code; `None` when absent or of
    /// another kind.
    pub revolve_operation: Option<i32>,
}

/// The behaviour every manager class shares, with each class's own overrides.
pub trait TagManager {
    /// The base state.
    fn base(&self) -> &FeatureTagManager;
    /// The base state, mutable.
    fn base_mut(&mut self) -> &mut FeatureTagManager;

    /// The latest tagging version of the class.
    fn latest_tagging_version(&self) -> u32 {
        1
    }

    /// The tagging version.
    fn tagging_version(&self) -> u32 {
        self.base().tagging_version
    }

    /// Sets the tagging version. A value above the latest version is stored all the same;
    /// the return value says whether it was above, which the original reports as an
    /// internal alert.
    fn set_tagging_version(&mut self, version: u32) -> bool {
        let above = self.latest_tagging_version() < version;
        self.base_mut().tagging_version = version;
        above
    }

    /// The role of a face. In direct modeling it is the stored role; otherwise the base
    /// class reports general (0).
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        if self.base().direct_modeling {
            face.stored_face_tag_type
        } else {
            FeatureFaceTagType::General.code()
        }
    }
}

/// Implements [`TagManager`] for a class whose base state is reached through `$path`.
macro_rules! tag_manager_base {
    ($ty:ty, $($path:ident).+) => {
        impl TagManager for $ty {
            fn base(&self) -> &FeatureTagManager {
                &self.$($path).+
            }
            fn base_mut(&mut self) -> &mut FeatureTagManager {
                &mut self.$($path).+
            }
        }
    };
}

/// Declares a class built directly on [`FeatureTagManager`] with a fixed feature type,
/// built from the direct-modeling flag (its default constructor passes `true`).
macro_rules! simple_manager {
    ($(#[$doc:meta])* $name:ident, $ft:expr $(, version $v:expr, latest $l:expr)?) => {
        $(#[$doc])*
        #[derive(Clone, Debug)]
        pub struct $name {
            base: FeatureTagManager,
        }

        impl $name {
            /// A manager for a design with or without a timeline.
            pub fn new(direct_modeling: bool) -> Self {
                #[allow(unused_mut)]
                let mut base = FeatureTagManager::new($ft, direct_modeling);
                $(base.tagging_version = $v;)?
                Self { base }
            }
        }

        impl Default for $name {
            fn default() -> Self {
                Self::new(true)
            }
        }

        impl TagManager for $name {
            fn base(&self) -> &FeatureTagManager {
                &self.base
            }
            fn base_mut(&mut self) -> &mut FeatureTagManager {
                &mut self.base
            }
            $(fn latest_tagging_version(&self) -> u32 {
                $l
            })?
        }
    };
}

simple_manager!(
    /// Box primitive faces.
    BoxPrimitiveTagManager,
    feature_type::BOX
);
simple_manager!(
    /// Connector obstacle faces.
    ConnectorObstacleTagManager,
    feature_type::HOLE
);
simple_manager!(
    /// Cosmetic thread faces.
    CosmeticThreadTagManager, feature_type::THREAD, version 3, latest 3
);
simple_manager!(
    /// Cylinder primitive faces.
    CylinderPrimitiveTagManager,
    feature_type::CYLINDER
);
simple_manager!(
    /// Draft faces.
    DraftFeatureTagManager, feature_type::DRAFT, version 1, latest 4
);
simple_manager!(
    /// Emboss faces.
    EmbossFeatureTagManager,
    feature_type::EMBOSS
);
simple_manager!(
    /// Enclosure faces.
    EnclosureTagManager,
    feature_type::ENCLOSURE
);
simple_manager!(
    /// Loft faces.
    LoftFeatureTagManager,
    feature_type::LOFT
);
simple_manager!(
    /// Mid-surface faces.
    MidSurfaceTagManager,
    feature_type::MID_SURFACE
);
simple_manager!(
    /// Offset-face faces.
    OffsetFacesTagManager,
    feature_type::OFFSET_FACES
);
simple_manager!(
    /// Parting-line split faces.
    PartingLineSplitFeatureTagManager,
    feature_type::SPLIT_FACE
);
simple_manager!(
    /// Modeled thread faces.
    PhysicalThreadTagManager, feature_type::THREAD, version 3, latest 3
);
simple_manager!(
    /// Rib faces.
    RibFeatureTagManager, feature_type::RIB, version 3, latest 3
);
simple_manager!(
    /// Scale faces.
    ScaleFeatureTagManager,
    feature_type::SCALE
);
simple_manager!(
    /// Sculpt faces.
    SculptFeatureTagManager,
    feature_type::SCULPT
);
simple_manager!(
    /// Snap-fit faces.
    SnapFitTagManager,
    feature_type::SNAP_FIT
);
simple_manager!(
    /// Sphere primitive faces.
    SpherePrimitiveTagManager,
    feature_type::SPHERE
);
simple_manager!(
    /// Split-face faces.
    SplitFaceFeatureTagManager, feature_type::SPLIT_FACE, version 9, latest 9
);
simple_manager!(
    /// Stock model faces.
    StockModelFeatureTagManager,
    feature_type::STOCK_MODEL
);
simple_manager!(
    /// Delete-face results.
    SurfaceDeleteFaceTagManager,
    feature_type::SURFACE_DELETE_FACE
);
simple_manager!(
    /// Surface extend faces.
    SurfaceExtendTagManager, feature_type::SURFACE_EXTEND, version 1, latest 2
);
simple_manager!(
    /// Offset surface faces.
    SurfaceOffsetTagManager,
    feature_type::SURFACE_OFFSET
);
simple_manager!(
    /// Surface shell faces.
    SurfaceShellTagManager,
    feature_type::SURFACE_SHELL
);
simple_manager!(
    /// Surface stitch faces.
    SurfaceStitchTagManager, feature_type::SURFACE_STITCH, version 1, latest 2
);
simple_manager!(
    /// Surface trim faces.
    SurfaceTrimTagManager, feature_type::SURFACE_TRIM, version 5, latest 5
);
simple_manager!(
    /// Torus primitive faces.
    TorusPrimitiveTagManager,
    feature_type::SPHERE
);
simple_manager!(
    /// Faces of a T-spline body converted to a B-Rep body.
    TSpline2BrepTagManager,
    feature_type::NONE
);

/// Hole faces.
#[derive(Clone, Debug)]
pub struct HoleFeatureTagManager {
    base: FeatureTagManager,
}

impl HoleFeatureTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::HOLE, direct_modeling),
        }
    }

    /// The drawing category of a hole face from its primary id text: 3 → 3, 4 or 5 → 2,
    /// 6 → 1, 7 → 4, 8 → 5, otherwise 0.
    pub fn get_hole_face_category(primary_id_text: &str) -> i32 {
        match c_atoi(primary_id_text) {
            3 => 3,
            4 | 5 => 2,
            6 => 1,
            7 => 4,
            8 => 5,
            _ => 0,
        }
    }
}

impl Default for HoleFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for HoleFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.base
    }
    fn latest_tagging_version(&self) -> u32 {
        2
    }
    /// Parametric: ids 3–12 map to the hole wall, flat bottom, angled bottom, counterbore
    /// wall, counterbore floor, countersink cone and countersink flat; others general.
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        use FeatureFaceTagType as F;
        if self.base.direct_modeling {
            return face.stored_face_tag_type;
        }
        let role = match read_primary_id(face.primary_id_text) {
            Some(3) => F::HoleFace,
            Some(4 | 5) => F::HoleBottomFlat,
            Some(6) => F::HoleBottomAngle,
            Some(7) => F::HoleCBore,
            Some(8 | 9) => F::HoleCBoreFlat,
            Some(10) => F::HoleCSink,
            Some(11 | 12) => F::HoleCSinkFlat,
            _ => F::General,
        };
        role.code()
    }
}

/// Shell faces.
#[derive(Clone, Debug)]
pub struct ShellFeatureTagManager {
    base: FeatureTagManager,
}

impl ShellFeatureTagManager {
    /// A manager for a design with or without a timeline, at version 3.
    pub fn new(direct_modeling: bool) -> Self {
        let mut base = FeatureTagManager::new(feature_type::SHELL, direct_modeling);
        base.tagging_version = 3;
        Self { base }
    }
}

impl Default for ShellFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for ShellFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.base
    }
    fn latest_tagging_version(&self) -> u32 {
        3
    }
    /// Parametric: the shell inner face for every face.
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        if self.base.direct_modeling {
            face.stored_face_tag_type
        } else {
            FeatureFaceTagType::ShellBase.code()
        }
    }
}

/// Thickened faces.
#[derive(Clone, Debug)]
pub struct ThickenFeatureTagManager {
    base: FeatureTagManager,
}

impl ThickenFeatureTagManager {
    /// A manager for a design with or without a timeline, at version 3.
    pub fn new(direct_modeling: bool) -> Self {
        let mut base = FeatureTagManager::new(feature_type::THICKEN, direct_modeling);
        base.tagging_version = 3;
        Self { base }
    }

    /// The internal thicken version for an owning feature's creation stamp: 1 below 64,
    /// otherwise 2.
    pub fn internal_version(creation_stamp: u64) -> u32 {
        if creation_stamp < 64 { 1 } else { 2 }
    }
}

impl Default for ThickenFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for ThickenFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.base
    }
    fn latest_tagging_version(&self) -> u32 {
        3
    }
}

/// Rip faces. A rip is always built for a parametric design.
#[derive(Clone, Debug)]
pub struct RipFeatureTagManager {
    base: FeatureTagManager,
}

impl RipFeatureTagManager {
    /// A rip manager.
    pub fn new() -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::RIP, false),
        }
    }
}

impl Default for RipFeatureTagManager {
    fn default() -> Self {
        Self::new()
    }
}

tag_manager_base!(RipFeatureTagManager, base);

/// Printed-circuit feature faces; always parametric.
#[derive(Clone, Debug)]
pub struct PCBFeatureTagManager {
    base: FeatureTagManager,
}

impl PCBFeatureTagManager {
    /// A printed-circuit manager.
    pub fn new() -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::SWEEP, false),
        }
    }
}

impl Default for PCBFeatureTagManager {
    fn default() -> Self {
        Self::new()
    }
}

tag_manager_base!(PCBFeatureTagManager, base);

/// Solid boolean results; always parametric, feature type 0.
#[derive(Clone, Debug)]
pub struct SolidBooleanTagManager {
    base: FeatureTagManager,
}

impl SolidBooleanTagManager {
    /// A solid boolean manager.
    pub fn new() -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::NONE, false),
        }
    }
}

impl Default for SolidBooleanTagManager {
    fn default() -> Self {
        Self::new()
    }
}

tag_manager_base!(SolidBooleanTagManager, base);

/// Surface boolean results, for the feature type the caller gives.
#[derive(Clone, Debug)]
pub struct SurfaceBooleanTagManager {
    base: FeatureTagManager,
}

impl SurfaceBooleanTagManager {
    /// A surface boolean manager.
    pub fn new(feature_type: i32, direct_modeling: bool) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type, direct_modeling),
        }
    }
}

tag_manager_base!(SurfaceBooleanTagManager, base);

/// Fillet and chamfer faces, for the feature type the caller gives.
#[derive(Clone, Debug)]
pub struct BlendFeatureTagManager {
    base: FeatureTagManager,
    blend_kind: i32,
}

impl BlendFeatureTagManager {
    /// A blend manager; `blend_kind` is the blend's own kind code.
    pub fn new(feature_type: i32, direct_modeling: bool, blend_kind: i32) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type, direct_modeling),
            blend_kind,
        }
    }

    /// The blend's own kind code.
    pub fn blend_kind(&self) -> i32 {
        self.blend_kind
    }
}

tag_manager_base!(BlendFeatureTagManager, base);

/// Lofted flange faces.
#[derive(Clone, Debug)]
pub struct LoftedFlangeTagManager {
    base: FeatureTagManager,
    flange_kind: i32,
}

impl LoftedFlangeTagManager {
    /// A lofted flange manager; `flange_kind` is the flange's own kind code.
    pub fn new(flange_kind: i32, direct_modeling: bool) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::LOFTED_FLANGE, direct_modeling),
            flange_kind,
        }
    }

    /// The flange's own kind code.
    pub fn flange_kind(&self) -> i32 {
        self.flange_kind
    }
}

tag_manager_base!(LoftedFlangeTagManager, base);

/// Patch surface faces, and the base of the patch and fill-hole managers.
#[derive(Clone, Debug)]
pub struct SurfaceFeatureTagManager {
    base: FeatureTagManager,
}

impl SurfaceFeatureTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type::SURFACE, direct_modeling),
        }
    }
}

impl Default for SurfaceFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

tag_manager_base!(SurfaceFeatureTagManager, base);

/// Patch faces.
#[derive(Clone, Debug)]
pub struct SurfacePatchTagManager {
    surface: SurfaceFeatureTagManager,
    flag: bool,
}

impl SurfacePatchTagManager {
    /// A patch manager; `flag` is the patch's second constructor flag.
    pub fn new(direct_modeling: bool, flag: bool) -> Self {
        Self {
            surface: SurfaceFeatureTagManager::new(direct_modeling),
            flag,
        }
    }

    /// The patch's second constructor flag.
    pub fn flag(&self) -> bool {
        self.flag
    }
}

tag_manager_base!(SurfacePatchTagManager, surface.base);

/// Fill-hole patch faces.
#[derive(Clone, Debug)]
pub struct SurfacePatchHoleTagManager {
    surface: SurfaceFeatureTagManager,
}

impl SurfacePatchHoleTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        Self {
            surface: SurfaceFeatureTagManager::new(direct_modeling),
        }
    }
}

tag_manager_base!(SurfacePatchHoleTagManager, surface.base);

/// The sweep-family manager: sweeps, and the base of extrude, revolve and coil.
#[derive(Clone, Debug)]
pub struct SweepFeatureTagManager {
    base: FeatureTagManager,
    operation: i32,
}

impl SweepFeatureTagManager {
    /// A sweep-family manager for a feature type, at version 6, operation code 1 (join).
    pub fn new(feature_type: i32, direct_modeling: bool) -> Self {
        let mut base = FeatureTagManager::new(feature_type, direct_modeling);
        base.tagging_version = 6;
        Self {
            base,
            operation: OperationType::Join.code(),
        }
    }

    /// The stored operation code (1 until set).
    pub fn operation(&self) -> i32 {
        self.operation
    }

    /// Stores the feature's operation code.
    pub fn set_operation(&mut self, code: i32) {
        self.operation = code;
    }

    fn revolve_cap(&self) -> i32 {
        if self.operation == OperationType::Cut.code() {
            FeatureFaceTagType::RevolveCut.code()
        } else {
            FeatureFaceTagType::RevolveJoin.code()
        }
    }

    /// The role stamped on a start face: for a revolve the cut cap (204) under operation 2
    /// and the join cap (203) otherwise; for a sweep 603; for every other type 3.
    pub fn start_face_type(&self) -> i32 {
        match self.base.feature_type {
            feature_type::REVOLVE => self.revolve_cap(),
            feature_type::SWEEP => FeatureFaceTagType::SweepStart.code(),
            _ => FeatureFaceTagType::ExtrudeBase.code(),
        }
    }

    /// The role stamped on a side face: revolve 201, sweep 602, every other type 4.
    pub fn lateral_face_type(&self) -> i32 {
        match self.base.feature_type {
            feature_type::REVOLVE => FeatureFaceTagType::RevolveSide.code(),
            feature_type::SWEEP => FeatureFaceTagType::SweepSide.code(),
            _ => FeatureFaceTagType::ExtrudeSide.code(),
        }
    }

    /// The role stamped on an end face: as the start face for a revolve, sweep 604, every
    /// other type 1.
    pub fn end_face_type(&self) -> i32 {
        match self.base.feature_type {
            feature_type::REVOLVE => self.revolve_cap(),
            feature_type::SWEEP => FeatureFaceTagType::SweepEnd.code(),
            _ => FeatureFaceTagType::ExtrudeCap.code(),
        }
    }

    /// The drawing category of a sweep face from its primary id text and operation ids.
    /// Without a readable id ([`read_primary_id`]) or with no operation ids the category
    /// is 3. Otherwise id 1 gives 0; id 2 gives 1 when the first operation id is positive
    /// and 0 otherwise; every other id gives 2.
    pub fn get_sweep_face_category(primary_id_text: &str, operation_ids: &[i32]) -> i32 {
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
}

fn sweep_query(direct_modeling: bool, face: &FaceTagQuery<'_>) -> i32 {
    use FeatureFaceTagType as F;
    if direct_modeling {
        return face.stored_face_tag_type;
    }
    match read_primary_id(face.primary_id_text) {
        None => F::General,
        Some(1 | 2) => F::SweepProfile,
        Some(_) => F::SweepSide,
    }
    .code()
}

impl TagManager for SweepFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.base
    }
    fn latest_tagging_version(&self) -> u32 {
        6
    }
    /// Parametric: ids 1 and 2 the profile face, others the side face.
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        sweep_query(self.base.direct_modeling, face)
    }
}

/// Coil faces: a sweep-family manager of the coil type.
#[derive(Clone, Debug)]
pub struct CoilFeatureTagManager {
    sweep: SweepFeatureTagManager,
}

impl CoilFeatureTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        Self {
            sweep: SweepFeatureTagManager::new(feature_type::COIL, direct_modeling),
        }
    }

    /// The sweep-family part.
    pub fn sweep(&self) -> &SweepFeatureTagManager {
        &self.sweep
    }

    /// The sweep-family part, mutable.
    pub fn sweep_mut(&mut self) -> &mut SweepFeatureTagManager {
        &mut self.sweep
    }
}

impl Default for CoilFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for CoilFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.sweep.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.sweep.base
    }
    fn latest_tagging_version(&self) -> u32 {
        6
    }
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        sweep_query(self.sweep.base.direct_modeling, face)
    }
}

/// Revolve faces: a sweep-family manager of the revolve type. It starts at version 6,
/// above its latest of 4, so a revolve manager that is never set again uses the
/// version-3-and-later rules.
#[derive(Clone, Debug)]
pub struct RevolveFeatureTagManager {
    sweep: SweepFeatureTagManager,
}

impl RevolveFeatureTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        Self {
            sweep: SweepFeatureTagManager::new(feature_type::REVOLVE, direct_modeling),
        }
    }

    /// The sweep-family part.
    pub fn sweep(&self) -> &SweepFeatureTagManager {
        &self.sweep
    }

    /// The sweep-family part, mutable.
    pub fn sweep_mut(&mut self) -> &mut SweepFeatureTagManager {
        &mut self.sweep
    }
}

impl Default for RevolveFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for RevolveFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.sweep.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.sweep.base
    }
    fn latest_tagging_version(&self) -> u32 {
        4
    }
    /// Parametric: ids other than 1 and 2 the side face. For 1 and 2 the cap role needs
    /// the revolve check data: a cut gives the cut cap, any other operation the join cap,
    /// no data general. An unreadable id is general.
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        use FeatureFaceTagType as F;
        if self.sweep.base.direct_modeling {
            return face.stored_face_tag_type;
        }
        match (
            read_primary_id(face.primary_id_text),
            face.revolve_operation,
        ) {
            (None, _) | (Some(1 | 2), None) => F::General,
            (Some(1 | 2), Some(op)) if op == OperationType::Cut.code() => F::RevolveCut,
            (Some(1 | 2), Some(_)) => F::RevolveJoin,
            (Some(_), _) => F::RevolveSide,
        }
        .code()
    }
}

/// Extrude faces: a sweep-family manager of the extrude type, at version 5, with the
/// extrude's own id kept apart from the general feature id.
#[derive(Clone, Debug)]
pub struct ExtrudeFeatureTagManager {
    sweep: SweepFeatureTagManager,
    extrude_id: u64,
}

fn extrude_query(direct_modeling: bool, face: &FaceTagQuery<'_>) -> i32 {
    use FeatureFaceTagType as F;
    if direct_modeling {
        return face.stored_face_tag_type;
    }
    match read_primary_id(face.primary_id_text) {
        None => F::General,
        Some(1) => F::ExtrudeBase,
        Some(2) => F::ExtrudeCap,
        Some(_) => F::ExtrudeSide,
    }
    .code()
}

impl ExtrudeFeatureTagManager {
    /// A manager for a design with or without a timeline.
    pub fn new(direct_modeling: bool) -> Self {
        let mut sweep = SweepFeatureTagManager::new(feature_type::EXTRUDE, direct_modeling);
        sweep.base.tagging_version = 5;
        Self {
            sweep,
            extrude_id: 0,
        }
    }

    /// The sweep-family part.
    pub fn sweep(&self) -> &SweepFeatureTagManager {
        &self.sweep
    }

    /// The sweep-family part, mutable.
    pub fn sweep_mut(&mut self) -> &mut SweepFeatureTagManager {
        &mut self.sweep
    }

    /// The extrude's own id (0 by default; the extrude compute fills it with its first
    /// operation id).
    pub fn extrude_id(&self) -> u64 {
        self.extrude_id
    }

    /// Sets the extrude's own id.
    pub fn set_extrude_id(&mut self, id: u64) {
        self.extrude_id = id;
    }

    /// The cap ids. At version 1 or with an own id of 0 the sweep rule runs with the
    /// general feature id and this manager's version. Otherwise the own id is used, caps
    /// 1 and 2 swap when `revert` is set, and no reversed-part mark is set.
    pub fn cap_ids(&self, revert: bool, reversed_part: bool, end: bool) -> CapIds {
        let version = self.sweep.base.tagging_version;
        if version == 1 || self.extrude_id == 0 {
            return sweep_cap_ids(version, self.sweep.base.feature_id, reversed_part, end);
        }
        CapIds {
            feature_id: self.extrude_id,
            cap: if end != revert { 2 } else { 1 },
            reversed_part: false,
        }
    }

    /// The drawing category of an extrude, loft or revolve face from its primary id text:
    /// id 1 gives 1, id 2 gives 0, any other id 2.
    pub fn get_extrude_face_category(primary_id_text: &str) -> i32 {
        match c_atoi(primary_id_text) {
            1 => 1,
            2 => 0,
            _ => 2,
        }
    }
}

impl Default for ExtrudeFeatureTagManager {
    fn default() -> Self {
        Self::new(true)
    }
}

impl TagManager for ExtrudeFeatureTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.sweep.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.sweep.base
    }
    fn latest_tagging_version(&self) -> u32 {
        5
    }
    /// Parametric: id 1 the base face, id 2 the cap face, others the side face.
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        extrude_query(self.sweep.base.direct_modeling, face)
    }
}

/// Ruled surface faces, built on the extrude manager.
#[derive(Clone, Debug)]
pub struct SurfaceRuledTagManager {
    extrude: ExtrudeFeatureTagManager,
    flag: bool,
}

impl SurfaceRuledTagManager {
    /// A ruled-surface manager; `flag` is its second constructor flag.
    pub fn new(direct_modeling: bool, flag: bool) -> Self {
        Self {
            extrude: ExtrudeFeatureTagManager::new(direct_modeling),
            flag,
        }
    }

    /// The extrude part.
    pub fn extrude(&self) -> &ExtrudeFeatureTagManager {
        &self.extrude
    }

    /// The second constructor flag.
    pub fn flag(&self) -> bool {
        self.flag
    }
}

impl TagManager for SurfaceRuledTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.extrude.sweep.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.extrude.sweep.base
    }
    fn latest_tagging_version(&self) -> u32 {
        5
    }
    fn query_feature_face_tag_type(&self, face: &FaceTagQuery<'_>) -> i32 {
        extrude_query(self.extrude.sweep.base.direct_modeling, face)
    }
}

/// How a pattern manager converts occurrence indices, with its construction arguments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OccIdConvertor {
    /// The general convertor: a flag and a count.
    Pattern {
        /// The flag argument.
        flag: bool,
        /// The count argument.
        count: i32,
    },
    /// The rectangular convertor: two counts and two flags.
    RectPattern {
        /// The first count.
        count1: i32,
        /// The second count.
        count2: i32,
        /// The first flag.
        flag1: bool,
        /// The second flag.
        flag2: bool,
    },
}

/// The pattern manager every pattern kind is built on.
#[derive(Clone, Debug)]
pub struct PatternTagManager {
    base: FeatureTagManager,
    pattern_id: i32,
    enable_tagging: bool,
    convertor: Option<OccIdConvertor>,
}

impl PatternTagManager {
    /// A pattern manager of a feature type with a pattern id, tagging enabled.
    pub fn new(feature_type: i32, pattern_id: i32, direct_modeling: bool) -> Self {
        Self {
            base: FeatureTagManager::new(feature_type, direct_modeling),
            pattern_id,
            enable_tagging: true,
            convertor: None,
        }
    }

    /// The pattern id written into the pattern tags.
    pub fn pattern_id(&self) -> i32 {
        self.pattern_id
    }

    /// Sets the pattern id.
    pub fn set_pattern_id(&mut self, id: i32) {
        self.pattern_id = id;
    }

    /// Whether tagging is enabled.
    pub fn enable_tagging(&self) -> bool {
        self.enable_tagging
    }

    /// Enables or disables tagging.
    pub fn set_enable_tagging(&mut self, enable: bool) {
        self.enable_tagging = enable;
    }

    /// The occurrence-index convertor a pattern kind installs.
    pub fn convertor(&self) -> Option<OccIdConvertor> {
        self.convertor
    }
}

impl TagManager for PatternTagManager {
    fn base(&self) -> &FeatureTagManager {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FeatureTagManager {
        &mut self.base
    }
    fn latest_tagging_version(&self) -> u32 {
        3
    }
}

/// Declares a pattern kind built on [`PatternTagManager`].
macro_rules! pattern_manager {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Clone, Debug)]
        pub struct $name {
            pattern: PatternTagManager,
        }

        impl $name {
            /// The pattern part.
            pub fn pattern(&self) -> &PatternTagManager {
                &self.pattern
            }

            /// The pattern part, mutable.
            pub fn pattern_mut(&mut self) -> &mut PatternTagManager {
                &mut self.pattern
            }
        }

        impl TagManager for $name {
            fn base(&self) -> &FeatureTagManager {
                &self.pattern.base
            }
            fn base_mut(&mut self) -> &mut FeatureTagManager {
                &mut self.pattern.base
            }
            fn latest_tagging_version(&self) -> u32 {
                3
            }
        }
    };
}

fn pattern_with(
    feature_type: i32,
    pattern_id: i32,
    direct_modeling: bool,
    convertor: OccIdConvertor,
) -> PatternTagManager {
    let mut pattern = PatternTagManager::new(feature_type, pattern_id, direct_modeling);
    pattern.convertor = Some(convertor);
    pattern
}

pattern_manager!(
    /// Rectangular pattern faces.
    RectangularPatternTagManager
);
pattern_manager!(
    /// Circular pattern faces.
    CircularPatternTagManager
);
pattern_manager!(
    /// Path pattern faces.
    PathPatternTagManager
);
pattern_manager!(
    /// Mirror faces.
    MirrorPatternTagManager
);
pattern_manager!(
    /// Complex pattern faces.
    ComplexPatternTagManager
);

impl RectangularPatternTagManager {
    /// A rectangular pattern manager: the convertor gets both counts and both flags.
    pub fn new(
        pattern_id: i32,
        count1: i32,
        count2: i32,
        flag1: bool,
        flag2: bool,
        direct_modeling: bool,
    ) -> Self {
        Self {
            pattern: pattern_with(
                feature_type::RECTANGULAR_PATTERN,
                pattern_id,
                direct_modeling,
                OccIdConvertor::RectPattern {
                    count1,
                    count2,
                    flag1,
                    flag2,
                },
            ),
        }
    }
}

impl CircularPatternTagManager {
    /// A circular pattern manager: the convertor gets the flag and the count.
    pub fn new(pattern_id: i32, count: i32, flag: bool, direct_modeling: bool) -> Self {
        Self {
            pattern: pattern_with(
                feature_type::CIRCULAR_PATTERN,
                pattern_id,
                direct_modeling,
                OccIdConvertor::Pattern { flag, count },
            ),
        }
    }
}

impl PathPatternTagManager {
    /// A path pattern manager: the convertor gets the flag and the count.
    pub fn new(pattern_id: i32, count: i32, flag: bool, direct_modeling: bool) -> Self {
        Self {
            pattern: pattern_with(
                feature_type::PATH_PATTERN,
                pattern_id,
                direct_modeling,
                OccIdConvertor::Pattern { flag, count },
            ),
        }
    }
}

impl MirrorPatternTagManager {
    /// A mirror manager: the convertor is built clear with a count of 2.
    pub fn new(pattern_id: i32, direct_modeling: bool) -> Self {
        Self {
            pattern: pattern_with(
                feature_type::MIRROR,
                pattern_id,
                direct_modeling,
                OccIdConvertor::Pattern {
                    flag: false,
                    count: 2,
                },
            ),
        }
    }
}

impl ComplexPatternTagManager {
    /// A complex pattern manager: the convertor is built clear with the count.
    pub fn new(pattern_id: i32, count: i32, direct_modeling: bool) -> Self {
        Self {
            pattern: pattern_with(
                feature_type::COMPLEX_PATTERN,
                pattern_id,
                direct_modeling,
                OccIdConvertor::Pattern { flag: false, count },
            ),
        }
    }
}

impl BoxPrimitiveTagManager {
    /// The drawing category of a box face from its primary id text (empty without a
    /// naming tag): 2 → 0, 3 → 2, 4 → 3, 5 → 4, 6 → 5, anything else (1 and 0 included)
    /// → 1.
    pub fn get_box_face_category(primary_id_text: &str) -> i32 {
        match c_atoi(primary_id_text) {
            2 => 0,
            3 => 2,
            4 => 3,
            5 => 4,
            6 => 5,
            _ => 1,
        }
    }
}

impl CylinderPrimitiveTagManager {
    /// The drawing category of a cylinder face from its primary id text (empty without a
    /// naming tag): 1 → 1, 2 → 3, 3 → 2, anything else → 0.
    pub fn get_cylinder_face_category(primary_id_text: &str) -> i32 {
        match c_atoi(primary_id_text) {
            1 => 1,
            2 => 3,
            3 => 2,
            _ => 0,
        }
    }
}

/// The ids stamped on a start or end cap face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapIds {
    /// The feature id.
    pub feature_id: u64,
    /// The cap number: 1 or 2.
    pub cap: i32,
    /// Whether the face belongs to the reversed part of a two-sided sweep.
    pub reversed_part: bool,
}

/// Sweep cap ids. `reversed_part` marks the part of a two-sided sweep that runs against the
/// path direction. Below version 3 (compared unsigned) the start cap is 1 and the end cap
/// 2, and only the end cap carries the reversed-part mark. From version 3 the reversed part
/// swaps 1 and 2 and neither cap carries the mark.
pub fn sweep_cap_ids(version: u32, feature_id: u64, reversed_part: bool, end: bool) -> CapIds {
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
    let revolve = RevolveFeatureTagManager::new(false);
    Some(
        face_primary_ids
            .iter()
            .map(|id| {
                let role = revolve.query_feature_face_tag_type(&FaceTagQuery {
                    stored_face_tag_type: 0,
                    primary_id_text: id,
                    revolve_operation: Some(boolean_operation),
                });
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

impl ThickenFeatureTagManager {
    /// The tagging version of an internal thicken: the thicken's latest (3) without an
    /// owning feature (`None`), otherwise as the site decides.
    pub fn internal_thicken_version(site: InternalThickenSite, creation_stamp: Option<u64>) -> u32 {
        let latest = Self::new(false).latest_tagging_version();
        let Some(stamp) = creation_stamp else {
            return latest;
        };
        match site {
            InternalThickenSite::First if stamp > 113 => Self::internal_version(stamp),
            InternalThickenSite::First => latest,
            InternalThickenSite::Second if stamp < 114 => 1,
            InternalThickenSite::Second | InternalThickenSite::Third => {
                Self::internal_version(stamp)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use feature_type as ft;

    fn q(id: &str) -> FaceTagQuery<'_> {
        FaceTagQuery {
            stored_face_tag_type: 0,
            primary_id_text: id,
            revolve_operation: None,
        }
    }

    #[test]
    fn classes_carry_their_feature_type_and_versions() {
        let cases: Vec<(Box<dyn TagManager>, i32, u32, u32)> = vec![
            (Box::new(BoxPrimitiveTagManager::new(true)), ft::BOX, 1, 1),
            (
                Box::new(ConnectorObstacleTagManager::new(true)),
                ft::HOLE,
                1,
                1,
            ),
            (
                Box::new(CosmeticThreadTagManager::new(true)),
                ft::THREAD,
                3,
                3,
            ),
            (
                Box::new(PhysicalThreadTagManager::new(true)),
                ft::THREAD,
                3,
                3,
            ),
            (
                Box::new(CylinderPrimitiveTagManager::new(true)),
                ft::CYLINDER,
                1,
                1,
            ),
            (Box::new(DraftFeatureTagManager::new(true)), ft::DRAFT, 1, 4),
            (Box::new(HoleFeatureTagManager::new(true)), ft::HOLE, 1, 2),
            (Box::new(LoftFeatureTagManager::new(true)), ft::LOFT, 1, 1),
            (Box::new(RibFeatureTagManager::new(true)), ft::RIB, 3, 3),
            (Box::new(ShellFeatureTagManager::new(true)), ft::SHELL, 3, 3),
            (
                Box::new(ThickenFeatureTagManager::new(true)),
                ft::THICKEN,
                3,
                3,
            ),
            (
                Box::new(SplitFaceFeatureTagManager::new(true)),
                ft::SPLIT_FACE,
                9,
                9,
            ),
            (
                Box::new(PartingLineSplitFeatureTagManager::new(true)),
                ft::SPLIT_FACE,
                1,
                1,
            ),
            (
                Box::new(SurfaceTrimTagManager::new(true)),
                ft::SURFACE_TRIM,
                5,
                5,
            ),
            (
                Box::new(SurfaceExtendTagManager::new(true)),
                ft::SURFACE_EXTEND,
                1,
                2,
            ),
            (
                Box::new(SurfaceStitchTagManager::new(true)),
                ft::SURFACE_STITCH,
                1,
                2,
            ),
            (
                Box::new(TorusPrimitiveTagManager::new(true)),
                ft::SPHERE,
                1,
                1,
            ),
            (
                Box::new(SpherePrimitiveTagManager::new(true)),
                ft::SPHERE,
                1,
                1,
            ),
            (
                Box::new(StockModelFeatureTagManager::new(true)),
                ft::STOCK_MODEL,
                1,
                1,
            ),
            (Box::new(RipFeatureTagManager::new()), ft::RIP, 1, 1),
            (Box::new(PCBFeatureTagManager::new()), ft::SWEEP, 1, 1),
            (Box::new(SolidBooleanTagManager::new()), ft::NONE, 1, 1),
            (Box::new(TSpline2BrepTagManager::new(true)), ft::NONE, 1, 1),
            (
                Box::new(SurfacePatchTagManager::new(true, false)),
                ft::SURFACE,
                1,
                1,
            ),
            (
                Box::new(SweepFeatureTagManager::new(ft::SWEEP, true)),
                ft::SWEEP,
                6,
                6,
            ),
            (
                Box::new(ExtrudeFeatureTagManager::new(true)),
                ft::EXTRUDE,
                5,
                5,
            ),
            (
                Box::new(SurfaceRuledTagManager::new(true, false)),
                ft::EXTRUDE,
                5,
                5,
            ),
            (
                Box::new(RevolveFeatureTagManager::new(true)),
                ft::REVOLVE,
                6,
                4,
            ),
            (Box::new(CoilFeatureTagManager::new(true)), ft::COIL, 6, 6),
            (
                Box::new(MirrorPatternTagManager::new(3, true)),
                ft::MIRROR,
                1,
                3,
            ),
            (
                Box::new(ComplexPatternTagManager::new(3, 4, true)),
                ft::COMPLEX_PATTERN,
                1,
                3,
            ),
        ];
        for (i, (m, feature, start, latest)) in cases.iter().enumerate() {
            assert_eq!(m.base().feature_type(), *feature, "case {i}");
            assert_eq!(m.tagging_version(), *start, "case {i}");
            assert_eq!(m.latest_tagging_version(), *latest, "case {i}");
        }
    }

    #[test]
    fn constructors_without_a_flag_are_parametric_and_defaults_are_direct() {
        assert!(!RipFeatureTagManager::new().base().is_direct_modeling());
        assert!(!SolidBooleanTagManager::new().base().is_direct_modeling());
        assert!(!PCBFeatureTagManager::new().base().is_direct_modeling());
        assert!(HoleFeatureTagManager::default().base().is_direct_modeling());
        assert!(
            ExtrudeFeatureTagManager::default()
                .base()
                .is_direct_modeling()
        );
    }

    #[test]
    fn versions_are_unsigned_and_stored_even_above_the_latest() {
        let mut m = HoleFeatureTagManager::new(false);
        assert!(!m.set_tagging_version(2));
        assert!(m.set_tagging_version(7));
        assert_eq!(m.tagging_version(), 7);
        assert!(m.set_tagging_version(u32::MAX));
        let cap = sweep_cap_ids(u32::MAX, 8, true, true);
        assert_eq!((cap.cap, cap.reversed_part), (1, false));
    }

    #[test]
    fn a_body_keeps_its_first_feature_id() {
        let mut m = FeatureTagManager::new(ft::NONE, false);
        m.set_body_feat_id(4, 99);
        m.set_body_feat_id(4, 7);
        assert_eq!(m.get_feature_id(4), 99);
        assert_eq!(m.get_feature_id(5), -1);
        m.set_appended_ids(&[3, 4]);
        assert_eq!(m.appended_ids(), &[3, 4]);
    }

    #[test]
    fn pattern_kinds_install_their_convertors() {
        let r = RectangularPatternTagManager::new(1, 3, 4, true, false, true);
        assert_eq!(
            r.pattern().convertor(),
            Some(OccIdConvertor::RectPattern {
                count1: 3,
                count2: 4,
                flag1: true,
                flag2: false
            })
        );
        assert_eq!(r.pattern().pattern_id(), 1);
        assert!(r.pattern().enable_tagging());
        assert_eq!(r.base().feature_type(), ft::RECTANGULAR_PATTERN);
        let c = CircularPatternTagManager::new(2, 6, true, false);
        assert_eq!(
            c.pattern().convertor(),
            Some(OccIdConvertor::Pattern {
                flag: true,
                count: 6
            })
        );
        assert_eq!(c.base().feature_type(), ft::CIRCULAR_PATTERN);
        let p = PathPatternTagManager::new(2, 5, false, false);
        assert_eq!(
            p.pattern().convertor(),
            Some(OccIdConvertor::Pattern {
                flag: false,
                count: 5
            })
        );
        assert_eq!(p.base().feature_type(), ft::PATH_PATTERN);
        assert_eq!(
            MirrorPatternTagManager::new(1, false).pattern().convertor(),
            Some(OccIdConvertor::Pattern {
                flag: false,
                count: 2
            })
        );
        assert_eq!(
            ComplexPatternTagManager::new(1, 9, false)
                .pattern()
                .convertor(),
            Some(OccIdConvertor::Pattern {
                flag: false,
                count: 9
            })
        );
        let mut plain = PatternTagManager::new(ft::MIRROR, 5, false);
        assert_eq!(plain.convertor(), None);
        plain.set_enable_tagging(false);
        assert!(!plain.enable_tagging());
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
        let mut m = ExtrudeFeatureTagManager::new(false);
        m.base_mut().set_feature_id(12);
        m.set_extrude_id(40);
        let end = m.cap_ids(false, true, true);
        assert_eq!((end.feature_id, end.cap, end.reversed_part), (40, 2, false));
        assert_eq!(m.cap_ids(true, false, true).cap, 1);
        assert_eq!(m.cap_ids(true, false, false).cap, 2);
        m.set_tagging_version(1);
        let end = m.cap_ids(true, true, true);
        assert_eq!((end.feature_id, end.cap, end.reversed_part), (12, 2, true));
        m.set_tagging_version(5);
        m.set_extrude_id(0);
        let start = m.cap_ids(false, true, false);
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
        let face = FaceTagQuery {
            stored_face_tag_type: 0x321,
            primary_id_text: "1",
            revolve_operation: None,
        };
        let managers: Vec<Box<dyn TagManager>> = vec![
            Box::new(ShellFeatureTagManager::new(true)),
            Box::new(ExtrudeFeatureTagManager::new(true)),
            Box::new(BoxPrimitiveTagManager::new(true)),
            Box::new(MirrorPatternTagManager::new(1, true)),
        ];
        for m in managers {
            assert_eq!(m.query_feature_face_tag_type(&face), 0x321);
        }
    }

    #[test]
    fn parametric_roles_from_primary_ids() {
        let shell = ShellFeatureTagManager::new(false);
        assert_eq!(shell.query_feature_face_tag_type(&q("x")), 701);
        assert_eq!(
            DraftFeatureTagManager::new(false).query_feature_face_tag_type(&q("1")),
            0
        );
        let ex = ExtrudeFeatureTagManager::new(false);
        assert_eq!(
            ["1", "2", "3", "-1", ""].map(|i| ex.query_feature_face_tag_type(&q(i))),
            [3, 1, 4, 0, 4]
        );
        let ruled = SurfaceRuledTagManager::new(false, false);
        assert_eq!(
            ["1", "2", "3"].map(|i| ruled.query_feature_face_tag_type(&q(i))),
            [3, 1, 4]
        );
        let hole = HoleFeatureTagManager::new(false);
        assert_eq!(
            [
                "", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13"
            ]
            .map(|i| hole.query_feature_face_tag_type(&q(i))),
            [0, 0, 101, 102, 102, 103, 104, 105, 105, 106, 107, 107, 0]
        );
        let sweep = SweepFeatureTagManager::new(ft::SWEEP, false);
        assert_eq!(
            ["1", "2", "3", ""].map(|i| sweep.query_feature_face_tag_type(&q(i))),
            [601, 601, 602, 602]
        );
        let coil = CoilFeatureTagManager::new(false);
        assert_eq!(
            ["1", "3"].map(|i| coil.query_feature_face_tag_type(&q(i))),
            [601, 602]
        );
        let base_rule: Vec<Box<dyn TagManager>> = vec![
            Box::new(MirrorPatternTagManager::new(1, false)),
            Box::new(RibFeatureTagManager::new(false)),
            Box::new(ThickenFeatureTagManager::new(false)),
            Box::new(BoxPrimitiveTagManager::new(false)),
            Box::new(CylinderPrimitiveTagManager::new(false)),
            Box::new(StockModelFeatureTagManager::new(false)),
        ];
        for m in base_rule {
            assert_eq!(m.query_feature_face_tag_type(&q("1")), 0);
        }
    }

    #[test]
    fn revolve_caps_depend_on_the_check_data() {
        let r = RevolveFeatureTagManager::new(false);
        let qr = |id, op| {
            r.query_feature_face_tag_type(&FaceTagQuery {
                stored_face_tag_type: 0,
                primary_id_text: id,
                revolve_operation: op,
            })
        };
        assert_eq!(qr("5", None), 201);
        assert_eq!(qr("", None), 201);
        assert_eq!(qr("1", None), 0);
        assert_eq!(qr("2", Some(2)), 204);
        assert_eq!(qr("1", Some(1)), 203);
        assert_eq!(qr("1", Some(4)), 203);
    }

    #[test]
    fn start_side_and_end_face_types_follow_the_sweep_family_type() {
        let mut r = RevolveFeatureTagManager::new(false);
        let faces = |s: &SweepFeatureTagManager| {
            [
                s.start_face_type(),
                s.lateral_face_type(),
                s.end_face_type(),
            ]
        };
        assert_eq!(faces(r.sweep()), [203, 201, 203]);
        r.sweep_mut().set_operation(2);
        assert_eq!(faces(r.sweep()), [204, 201, 204]);
        assert_eq!(
            faces(&SweepFeatureTagManager::new(ft::SWEEP, false)),
            [603, 602, 604]
        );
        assert_eq!(
            faces(ExtrudeFeatureTagManager::new(false).sweep()),
            [3, 4, 1]
        );
        assert_eq!(faces(CoilFeatureTagManager::new(false).sweep()), [3, 4, 1]);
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
            ["1", "2", "3", "x"].map(ExtrudeFeatureTagManager::get_extrude_face_category),
            [1, 0, 2, 2]
        );
        assert_eq!(
            ["3", "4", "5", "6", "7", "8", "9"].map(HoleFeatureTagManager::get_hole_face_category),
            [3, 2, 2, 1, 4, 5, 0]
        );
        assert_eq!(
            ["", "1", "2", "3", "4", "5", "6", "7"]
                .map(BoxPrimitiveTagManager::get_box_face_category),
            [1, 1, 0, 2, 3, 4, 5, 1]
        );
        assert_eq!(
            ["", "1", "2", "3", "4"].map(CylinderPrimitiveTagManager::get_cylinder_face_category),
            [0, 1, 3, 2, 0]
        );
        let sw = SweepFeatureTagManager::get_sweep_face_category;
        assert_eq!(sw("x", &[1]), 3);
        assert_eq!(sw("1", &[]), 3);
        assert_eq!(sw("1", &[5]), 0);
        assert_eq!(sw("2", &[5, 1]), 1);
        assert_eq!(sw("2", &[0, 5]), 0);
        assert_eq!(sw("3", &[5]), 2);
        assert_eq!(sw("-1", &[5]), 3);
        assert_eq!(sw("-2", &[5]), 3);
    }

    #[test]
    fn internal_thicken_versions() {
        use InternalThickenSite::*;
        let v = ThickenFeatureTagManager::internal_thicken_version;
        assert_eq!(ThickenFeatureTagManager::internal_version(63), 1);
        assert_eq!(ThickenFeatureTagManager::internal_version(64), 2);
        assert_eq!(v(First, None), 3);
        assert_eq!(v(First, Some(113)), 3);
        assert_eq!(v(First, Some(114)), 2);
        assert_eq!(v(Second, Some(113)), 1);
        assert_eq!(v(Second, Some(114)), 2);
        assert_eq!(v(Third, Some(10)), 1);
        assert_eq!(v(Third, Some(100)), 2);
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
        let r = RevolveFeatureTagManager::new(false);
        assert_eq!(r.query_feature_face_tag_type(&q("1")), 0);
    }
}

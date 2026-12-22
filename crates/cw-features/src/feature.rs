//! The feature base model (§3.1), the `FeatureList` (§3.2), the `classType` strings
//! (§1.10, settled U-GEN6), the default-name table (§23.3) and the timeline-marker model
//! for `add` (features created at the timeline marker; enumeration is in **creation** order,
//! settled U-GEN1).
//!
//! A [`Feature`] here is the base-class data shared by every feature class: the concrete
//! classes (ExtrudeFeature, HoleFeature, ...) add their own members in later dispatches;
//! the base members modelled here are the ones §3.1 settles.

use std::fmt;

use crate::component::ComponentId;
use crate::extent::ExtentId;
use crate::parameter::ParamId;

/// A feature, addressed by this id. Ids are allocated in creation order and carry the
/// id of the component that allocated them (finding 2: handles are owner-qualified, so
/// another component's accessors reject them instead of resolving them against their
/// own arena). The allocation index is wide (u64) and checked on allocation (finding
/// 14): a length cast to the index cannot truncate and reissue an existing id.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FeatureId(pub(crate) ComponentId, pub(crate) u64);

impl FeatureId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

/// Every feature class the foundation models (§3, §23.3, m-z §8/§13/§15). `class_type` is
/// the settled `adsk::fusion::<Class>` string (§1.10, U-GEN6 resolved: always exactly this,
/// no exceptions or aliases).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum FeatureClass {
    Extrude,
    Hole,
    Fillet,
    Chamfer,
    CircularPattern,
    Combine,
    Draft,
    Emboss,
    Extend,
    Loft,
    BoundaryFill,
    BaseFeature,
    Form,
    CopyPasteBodies,
    CutPasteBodies,
    DeleteFace,
    Box,
    Cylinder,
    Coil,
    Thread,
    Revolve,
    Custom,
    Derive,
    Sweep,
    Pipe,
    SplitBody,
    SplitFace,
    Mirror,
    PathPattern,
    RectangularPattern,
    Move,
    Offset,
    Patch,
    Stitch,
    SurfaceDeleteFace,
    Thicken,
    Trim,
    Unstitch,
    Untrim,
    Web,
    VolumetricModel,
    VolumetricCustom,
    VolumetricModelToMesh,
    OffsetFaces,
    ReplaceFace,
    ReverseNormal,
    Remove,
    // M-Z §18: the two primitives the API cannot create (the UI produces them);
    // they declare no class-specific members (M-Z §1.3) and their collections
    // are read-only.
    Sphere,
    Torus,
    // M-Z §9: the sketch-driven families beyond Revolve (§9.2 Rib, §9.3 Scale,
    // §9.4 Shell, §9.5 RuledSurface).
    RuledSurface,
    Scale,
    Rib,
    Shell,
}

impl FeatureClass {
    /// A dense index for per-class counters (the component keeps one running-number
    /// counter per class for the default names).
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::Extrude => 0,
            Self::Hole => 1,
            Self::Fillet => 2,
            Self::Chamfer => 3,
            Self::CircularPattern => 4,
            Self::Combine => 5,
            Self::Draft => 6,
            Self::Emboss => 7,
            Self::Extend => 8,
            Self::Loft => 9,
            Self::BoundaryFill => 10,
            Self::BaseFeature => 11,
            Self::Form => 12,
            Self::CopyPasteBodies => 13,
            Self::CutPasteBodies => 14,
            Self::DeleteFace => 15,
            Self::Box => 16,
            Self::Cylinder => 17,
            Self::Coil => 18,
            Self::Thread => 19,
            Self::Revolve => 20,
            Self::Custom => 21,
            Self::Derive => 22,
            Self::Sweep => 23,
            Self::Pipe => 24,
            Self::SplitBody => 25,
            Self::SplitFace => 26,
            Self::Mirror => 27,
            Self::PathPattern => 28,
            Self::RectangularPattern => 29,
            Self::Move => 30,
            Self::Offset => 31,
            Self::Patch => 32,
            Self::Stitch => 33,
            // SurfaceDeleteFace takes 34, the slot the Thicken arm skips
            // over (the per-class counter array is contiguous again).
            Self::SurfaceDeleteFace => 34,
            Self::Thicken => 35,
            Self::Trim => 36,
            Self::Unstitch => 37,
            Self::Untrim => 38,
            Self::Web => 39,
            Self::VolumetricModel => 40,
            Self::VolumetricCustom => 41,
            Self::VolumetricModelToMesh => 42,
            Self::OffsetFaces => 43,
            Self::ReplaceFace => 44,
            Self::ReverseNormal => 45,
            Self::Remove => 46,
            Self::Sphere => 47,
            Self::Torus => 48,
            Self::RuledSurface => 49,
            Self::Scale => 50,
            Self::Rib => 51,
            Self::Shell => 52,
        }
    }

    /// The number of classes (the size of the per-class counter array).
    pub const COUNT: usize = 53;

    /// The `classType()` string: exactly `adsk::fusion::` followed by the class name
    /// (§1.10, U-GEN6 resolved).
    #[must_use]
    pub const fn class_type(self) -> &'static str {
        match self {
            Self::Extrude => "adsk::fusion::ExtrudeFeature",
            Self::Hole => "adsk::fusion::HoleFeature",
            Self::Fillet => "adsk::fusion::FilletFeature",
            Self::Chamfer => "adsk::fusion::ChamferFeature",
            Self::CircularPattern => "adsk::fusion::CircularPatternFeature",
            Self::Combine => "adsk::fusion::CombineFeature",
            Self::Draft => "adsk::fusion::DraftFeature",
            Self::Emboss => "adsk::fusion::EmbossFeature",
            Self::Extend => "adsk::fusion::ExtendFeature",
            Self::Loft => "adsk::fusion::LoftFeature",
            Self::BoundaryFill => "adsk::fusion::BoundaryFillFeature",
            Self::BaseFeature => "adsk::fusion::BaseFeature",
            Self::Form => "adsk::fusion::FormFeature",
            Self::CopyPasteBodies => "adsk::fusion::CopyPasteBody",
            Self::CutPasteBodies => "adsk::fusion::CutPasteBody",
            Self::DeleteFace => "adsk::fusion::DeleteFaceFeature",
            Self::Box => "adsk::fusion::BoxFeature",
            Self::Cylinder => "adsk::fusion::CylinderFeature",
            Self::Coil => "adsk::fusion::CoilFeature",
            Self::Thread => "adsk::fusion::ThreadFeature",
            Self::Revolve => "adsk::fusion::RevolveFeature",
            Self::Custom => "adsk::fusion::CustomFeature",
            Self::Derive => "adsk::fusion::DeriveFeature",
            Self::Sweep => "adsk::fusion::SweepFeature",
            Self::Pipe => "adsk::fusion::PipeFeature",
            Self::SplitBody => "adsk::fusion::SplitBodyFeature",
            Self::SplitFace => "adsk::fusion::SplitFaceFeature",
            Self::Mirror => "adsk::fusion::MirrorFeature",
            Self::PathPattern => "adsk::fusion::PathPatternFeature",
            Self::RectangularPattern => "adsk::fusion::RectangularPatternFeature",
            Self::Move => "adsk::fusion::MoveFeature",
            Self::Offset => "adsk::fusion::OffsetFeature",
            Self::Patch => "adsk::fusion::PatchFeature",
            Self::Stitch => "adsk::fusion::StitchFeature",
            Self::SurfaceDeleteFace => "adsk::fusion::SurfaceDeleteFaceFeature",
            Self::Thicken => "adsk::fusion::ThickenFeature",
            Self::Trim => "adsk::fusion::TrimFeature",
            Self::Unstitch => "adsk::fusion::UnstitchFeature",
            Self::Untrim => "adsk::fusion::UntrimFeature",
            Self::Web => "adsk::fusion::WebFeature",
            Self::VolumetricModel => "adsk::fusion::VolumetricModelFeature",
            Self::VolumetricCustom => "adsk::fusion::VolumetricCustomFeature",
            Self::VolumetricModelToMesh => "adsk::fusion::VolumetricModelToMeshFeature",
            Self::OffsetFaces => "adsk::fusion::OffsetFacesFeature",
            Self::ReplaceFace => "adsk::fusion::ReplaceFaceFeature",
            Self::ReverseNormal => "adsk::fusion::ReverseNormalFeature",
            Self::Remove => "adsk::fusion::RemoveFeature",
            Self::Sphere => "adsk::fusion::SphereFeature",
            Self::Torus => "adsk::fusion::TorusFeature",
            Self::RuledSurface => "adsk::fusion::RuledSurfaceFeature",
            Self::Scale => "adsk::fusion::ScaleFeature",
            Self::Rib => "adsk::fusion::RibFeature",
            Self::Shell => "adsk::fusion::ShellFeature",
        }
    }

    /// Whether the class has `nativeObject` and `createForAssemblyContext` (A–L §1.3 and
    /// M–Z §1.3). Box, Cylinder, Coil, CopyPasteBody, CutPasteBody and FormFeature have
    /// no such members; SphereFeature and TorusFeature have none either (M–Z §1.3: they
    /// declare no class-specific members at all — they inherit only what `Feature`
    /// declares); every other modelled class carries them — including the M–Z classes
    /// Thread and Revolve. RuleFilletFeature is the remaining M–Z exception and is not
    /// modelled here.
    #[must_use]
    pub const fn is_proxyable(self) -> bool {
        !matches!(
            self,
            Self::Box
                | Self::Cylinder
                | Self::Coil
                | Self::CopyPasteBodies
                | Self::CutPasteBodies
                | Self::Form
                | Self::Sphere
                | Self::Torus
        )
    }

    /// The resource key §23.3 says the `make` routine of this class reads for the default
    /// timeline name (U-NM1 resolved: the `FeatureXxx`-style key, not `XxxFeatureName`,
    /// except boundary fill which reads `SculptFeatureName`).
    #[must_use]
    pub const fn default_name_key(self) -> &'static str {
        match self {
            Self::Extrude => "FeatureExtrude",
            Self::Hole => "FeatureHole",
            Self::Fillet => "FeatureFillet",
            Self::Chamfer => "FeatureChamfer",
            Self::CircularPattern => "FeatureCircularPattern",
            Self::Combine => "FeatureCombine",
            Self::Draft => "FeatureDraft",
            Self::Emboss => "FeatureModEmboss",
            Self::Extend => "FeatureSurfaceExtend",
            Self::Loft => "FeatureLoft",
            Self::BoundaryFill => "SculptFeatureName",
            Self::BaseFeature => "BaseFeature",
            Self::Form => "FeatureForm",
            Self::CopyPasteBodies => "FeatureCopyPasteBodies",
            Self::CutPasteBodies => "FeatureCutPasteBodies",
            Self::DeleteFace => "FeatureDeleteFace",
            Self::Box => "FeatureBoxPrimitive",
            Self::Cylinder => "FeatureCylinderPrimitive",
            Self::Coil => "FeatureCoilPrimitive",
            Self::Thread => "FeatureThread",
            // The remaining classes take their name from the add-in or the source design:
            Self::Custom => "CustomFeatureDefinition.defaultName",
            Self::Derive => "ExternalDeriveFeatureName_Short",
            // Revolve's key is not in the §23.3 table (capture item, `UNCERTAIN.md`).
            Self::Revolve => "FeatureRevolve",
            // Sweep's and Pipe's keys are not in the §23.3 table either; the keys
            // below follow the Revolve precedent (provisional, `UNCERTAIN.md`).
            Self::Sweep => "FeatureSweep",
            Self::Pipe => "FeaturePipe",
            // SplitBody's and SplitFace's keys are not in the §23.3 table either;
            // the keys below follow the Revolve precedent (provisional,
            // `UNCERTAIN.md`).
            Self::SplitBody => "FeatureSplitBody",
            Self::SplitFace => "FeatureSplitFace",
            // Mirror's key is not in the §23.3 table (capture item, `UNCERTAIN.md`);
            // the key below follows the Revolve precedent (provisional).
            Self::Mirror => "FeatureMirror",
            // PathPattern's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::PathPattern => "FeaturePathPattern",
            // RectangularPattern's key is not in the §23.3 table either (capture
            // item, `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::RectangularPattern => "FeatureRectangularPattern",
            // Move's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Move => "FeatureMove",
            // Offset's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Offset => "FeatureOffset",
            // Patch's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Patch => "FeaturePatch",
            // Stitch's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Stitch => "FeatureStitch",
            // SurfaceDeleteFace's key is not in the §23.3 table either (capture
            // item, `UNCERTAIN.md`); the key below follows the Revolve
            // precedent (provisional).
            Self::SurfaceDeleteFace => "FeatureSurfaceDeleteFace",
            // Thicken's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Thicken => "FeatureThicken",
            // Trim's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Trim => "FeatureTrim",
            // Unstitch's and Untrim's keys are not in the §23.3 table either
            // (capture item, `UNCERTAIN.md`); the keys below follow the Revolve
            // precedent (provisional).
            Self::Unstitch => "FeatureUnstitch",
            Self::Untrim => "FeatureUntrim",
            // Web's key is not in the §23.3 table either (capture item,
            // `UNCERTAIN.md`); the key below follows the Revolve precedent
            // (provisional).
            Self::Web => "FeatureWeb",
            // The three volumetric keys are not in the §23.3 table either
            // (capture item, `UNCERTAIN.md`); the keys below follow the
            // Revolve precedent (provisional).
            Self::VolumetricModel => "FeatureVolumetricModel",
            Self::VolumetricCustom => "FeatureVolumetricCustom",
            Self::VolumetricModelToMesh => "FeatureVolumetricModelToMesh",
            // The four direct-edit keys are not in the §23.3 table either
            // (capture item, `UNCERTAIN.md`); the keys below follow the
            // Revolve precedent (provisional).
            Self::OffsetFaces => "FeatureOffsetFaces",
            Self::ReplaceFace => "FeatureReplaceFace",
            Self::ReverseNormal => "FeatureReverseNormal",
            Self::Remove => "FeatureRemove",
            // Sphere's and Torus's keys are not in the §23.3 table (capture item,
            // `UNCERTAIN.md`): the API cannot create these primitives, and the keys
            // below follow the Revolve precedent (provisional).
            Self::Sphere => "FeatureSphere",
            Self::Torus => "FeatureTorus",
            // The four sketch-driven keys: the ruled surface's base name is
            // "SurfaceRuled" (so the first one reads `SurfaceRuled1`); the other
            // three are named after their class.
            Self::RuledSurface => "FeatureSurfaceRuled",
            Self::Scale => "FeatureScale",
            Self::Rib => "FeatureRib",
            Self::Shell => "FeatureShell",
        }
    }

    /// The display base name of this class. The timeline name appends a running number
    /// directly, counted separately per base name (`Extrude1`, `Extrude2`, `Hole1`).
    #[must_use]
    pub const fn default_name(self) -> &'static str {
        match self {
            Self::Extrude => "Extrude",
            Self::Hole => "Hole",
            Self::Fillet => "Fillet",
            Self::Chamfer => "Chamfer",
            Self::CircularPattern => "C-Pattern",
            Self::Combine => "Combine",
            Self::Draft => "Draft",
            Self::Emboss => "Emboss",
            Self::Extend => "SurfaceExtend",
            Self::Loft => "Loft",
            Self::BoundaryFill => "BoundaryFill",
            Self::BaseFeature => "Base Feature",
            Self::Form => "Form",
            Self::CopyPasteBodies => "CopyPasteBodies",
            Self::CutPasteBodies => "CutPasteBodies",
            Self::DeleteFace => "DeleteFace",
            Self::Box => "BoxPrimitive",
            Self::Cylinder => "CylinderPrimitive",
            Self::Coil => "CoilPrimitive",
            Self::Thread => "Thread",
            Self::Revolve => "Revolve",
            Self::Custom => "Custom Feature",
            Self::Derive => "Derive",
            Self::Sweep => "Sweep",
            Self::Pipe => "Pipe",
            // Provisional display strings for the Split classes (same reason as the
            // keys above; `UNCERTAIN.md`).
            Self::SplitBody => "Split Body",
            Self::SplitFace => "SplitFace",
            // Provisional display string for Mirror (same reason as the key above;
            // `UNCERTAIN.md`).
            Self::Mirror => "Mirror",
            // Provisional display string for PathPattern (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::PathPattern => "PathPattern",
            // Provisional display string for RectangularPattern (same reason as
            // the key above; `UNCERTAIN.md`).
            Self::RectangularPattern => "R-Pattern",
            // Provisional display string for Move (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Move => "Move",
            // Provisional display string for Offset (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Offset => "Offset",
            // Provisional display string for Patch (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Patch => "Patch",
            // Provisional display string for Stitch (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Stitch => "Stitch",
            // Provisional display string for SurfaceDeleteFace (same reason as
            // the key above; `UNCERTAIN.md`).
            Self::SurfaceDeleteFace => "SurfaceDeleteFace",
            // Provisional display string for Thicken (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Thicken => "Thicken",
            // Provisional display string for Trim (same reason as the key
            // above; `UNCERTAIN.md`).
            Self::Trim => "Trim",
            // Provisional display strings for Unstitch and Untrim (same reason
            // as the keys above; `UNCERTAIN.md`).
            Self::Unstitch => "Unstitch",
            Self::Untrim => "Untrim",
            // Provisional display string for Web (same reason as the key above;
            // `UNCERTAIN.md`).
            Self::Web => "Web",
            // Provisional display strings for the three volumetric classes
            // (same reason as the keys above; `UNCERTAIN.md`).
            Self::VolumetricModel => "Volumetric Model",
            Self::VolumetricCustom => "Volumetric Custom",
            Self::VolumetricModelToMesh => "Volumetric Model To Mesh",
            // Provisional display strings for the four direct-edit classes
            // (same reason as the keys above; `UNCERTAIN.md`).
            Self::OffsetFaces => "OffsetFaces",
            Self::ReplaceFace => "ReplaceFace",
            Self::ReverseNormal => "Reverse Normal",
            Self::Remove => "Remove",
            // Provisional display strings for Sphere and Torus (same reason as the
            // keys above; `UNCERTAIN.md`).
            Self::Sphere => "Sphere",
            Self::Torus => "Torus",
            // The four sketch-driven display strings (the first features read
            // `SurfaceRuled1`, `Scale1`, `Rib1`, `Shell1`).
            Self::RuledSurface => "SurfaceRuled",
            Self::Scale => "Scale",
            Self::Rib => "Rib",
            Self::Shell => "Shell",
        }
    }

    /// The parameter roles this class creates at `add`, in the fixed source order the
    /// modeling classes use (§24.6) — the order `d1`, `d2`, ... are allocated in.
    /// Which roles exist depends on the feature's options; the base (non-variant) lists
    /// are the ones the settled fixtures confirm. Conditional roles (thin-wall thicknesses,
    /// counterbore/countersink/plane-and-offsets hole parameters) are allocated on demand
    /// through the parameter registry.
    #[must_use]
    pub const fn initial_parameter_roles(self) -> &'static [&'static str] {
        match self {
            // U-GEN4 box fixture: d1 AlongDistance, d2 TaperAngle (U-EX2 confirms).
            Self::Extrude => &["AlongDistance", "TaperAngle"],
            // U-GEN4: HoleDepth, HoleDiameter, TipAngle.
            Self::Hole => &["HoleDepth", "HoleDiameter", "TipAngle"],
            // §21.1 box primitive roles: DistanceX, DistanceY, DistanceZ, OffsetDistanceX,
            // OffsetDistanceY in that order.
            Self::Box => &[
                "DistanceX",
                "DistanceY",
                "DistanceZ",
                "OffsetDistanceX",
                "OffsetDistanceY",
            ],
            // §21.1 cylinder primitive roles: Height, Diameter.
            Self::Cylinder => &["Height", "Diameter"],
            // U-HO9 (the tapped hole's hidden thread): roles ThreadOffset then
            // ThreadDepth; §14.3: the partial-thread parameters always exist.
            Self::Thread => &["ThreadOffset", "ThreadDepth"],
            _ => &[],
        }
    }
}

impl fmt::Display for FeatureClass {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.class_type())
    }
}

/// `Feature.healthState` (§2 FeatureHealthStates).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FeatureHealthState {
    HealthyFeatureHealthState = 0,
    WarningFeatureHealthState = 1,
    ErrorFeatureHealthState = 2,
    SuppressedFeatureHealthState = 3,
    RolledBackFeatureHealthState = 4,
    UnknownFeatureHealthState = 5,
}

impl FeatureHealthState {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Whether this health state carries a message: `errorOrWarningMessage` returns the
    /// message text only for Warning and Error (§3.1).
    #[must_use]
    pub const fn carries_message(self) -> bool {
        matches!(
            self,
            Self::WarningFeatureHealthState | Self::ErrorFeatureHealthState
        )
    }
}

/// The role of an extent bound to a feature (§5.2): the start extent and the two sides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtentRole {
    /// The start extent (`setFromEntityStart`, the offset-start and profile-plane
    /// starts, §4.5/§8).
    Start,
    /// Side one's extent (`extentOne` / `setOneSideExtent`, §5.2).
    SideOne,
    /// Side two's extent (`extentTwo` / `setTwoSidesExtent`, §5.2).
    SideTwo,
}

/// The extent bindings of a feature (§4.1/§5.2): the start extent and the two side
/// extents are stored explicitly — one `Option<ExtentId>` cannot retain a start extent
/// and two independent end extents (finding 4). The bindings name the extents by role;
/// the owning component's extent arena holds the definitions.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExtentBindings {
    /// The start extent (`setFromEntityStart`, the offset-start and profile-plane starts,
    /// §4.5/§8); `None` when the feature has none.
    pub start: Option<ExtentId>,
    /// Side one's extent (`extentOne` / `setOneSideExtent`, §5.2).
    pub side_one: Option<ExtentId>,
    /// Side two's extent (`extentTwo` / `setTwoSidesExtent`, §5.2); `None` for a
    /// one-sided feature.
    pub side_two: Option<ExtentId>,
}

/// The base of every feature class (§3.1). Concrete classes add their own members; the
/// members here are the settled base ones.
/// A feature record. Deliberately **not** `Clone` (finding 13): a clone of `A` assigned
/// through `feature_mut(B)` would give `B` the arena slot with `A`'s id, name, timeline
/// slot and parameter list — deleting `B` would then remove `A`'s parameters. Whole-record
/// replacement stays internal to validated operations (`feature_mut` is crate-internal);
/// the public API edits fields through the validated members.
#[derive(Debug)]
pub struct Feature {
    pub(crate) id: FeatureId,
    pub(crate) class: FeatureClass,
    pub(crate) name: String,
    /// Creation sequence number: collections enumerate in creation order even after a
    /// timeline reorder (U-GEN1 resolved).
    pub(crate) creation_seq: u64,
    /// Position in the component's timeline node list; `None` for a direct-design feature
    /// (no timeline object).
    pub(crate) timeline_slot: Option<usize>,
    pub(crate) visible: bool,
    pub(crate) suppressed: bool,
    /// The compute health (finding 6): what the compute layer reports — Healthy, Warning
    /// or Error. Suppression and rollback never overwrite it; the effective health state
    /// ([`Feature::health_state`]) derives from it plus the suppression and rollback
    /// flags, so a transition can never leave health stuck.
    pub(crate) compute_health: FeatureHealthState,
    /// Set by the owning component when the timeline marker hides this feature: the
    /// marker sits at or before this feature's timeline node (§1.6). Maintained by
    /// every transition that moves the marker or the timeline positions (finding 6).
    pub(crate) rolled_back: bool,
    pub(crate) error_or_warning_message: String,
    pub(crate) entity_token: String,
    /// The feature's extent bindings: the start extent and the two side extents, stored
    /// explicitly by role (finding 4).
    pub(crate) extent_bindings: ExtentBindings,
    /// Parameters this feature owns, in allocation order.
    pub(crate) param_ids: Vec<ParamId>,
    /// On a link group's representative: the features created with it by one operation
    /// (possibly in several components). Empty on every other feature.
    pub(crate) linked: Vec<FeatureId>,
    /// The representative of the link group this feature belongs to, when it is a member
    /// of another feature's group. `None` means the feature is its own representative.
    pub(crate) link_representative: Option<FeatureId>,
    pub(crate) base_feature: Option<FeatureId>,
    /// The proxy's occurrence (`assemblyContext`), `None` for a native object.
    pub(crate) occurrence: Option<crate::assembly::OccurrenceId>,
    /// Whether this object is native (a proxy created by `createForAssemblyContext` is not).
    pub(crate) native: bool,
    /// The extrude's stored flip flag the attached `ThroughAllExtentDefinition` getters
    /// invert (m-z §15); extrude state, kept here so the extent member can be modelled.
    pub(crate) extrude_flip: bool,
    /// Set when an attached extent definition is modified: the owning feature recomputes
    /// (§4.1 "Modifying a definition that is attached to a feature recomputes that
    /// feature"). The compute layer clears it.
    pub(crate) recompute_pending: bool,
}

impl Feature {
    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The feature's extent bindings: the start extent and the two side extents, stored
    /// explicitly by role (finding 4).
    #[must_use]
    pub const fn extent_bindings(&self) -> &ExtentBindings {
        &self.extent_bindings
    }

    /// The feature class; `class_type` gives the settled `adsk::fusion::<Class>` string.
    #[must_use]
    pub const fn class(&self) -> FeatureClass {
        self.class
    }

    /// The `classType()` string of this feature's class.
    #[must_use]
    pub fn class_type(&self) -> &'static str {
        self.class.class_type()
    }

    /// The browser name (direct) or timeline name (parametric) (§3.1).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether the feature lives in a timeline (`isParametric`, §3.1).
    #[must_use]
    pub const fn is_parametric(&self) -> bool {
        self.timeline_slot.is_some()
    }

    /// The suppression state (`isSuppressed`, valid for parametric features only).
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// The effective health state (finding 6): derived from the suppression and rollback
    /// state plus the compute health. A suppressed feature reports
    /// [`FeatureHealthState::SuppressedFeatureHealthState`]; a feature the timeline
    /// marker hides reports [`FeatureHealthState::RolledBackFeatureHealthState`];
    /// otherwise the compute layer's health. Suppressing and unsuppressing, and moving
    /// and clearing the marker, all derive back — health never sticks.
    #[must_use]
    pub const fn health_state(&self) -> FeatureHealthState {
        if self.suppressed {
            FeatureHealthState::SuppressedFeatureHealthState
        } else if self.rolled_back {
            FeatureHealthState::RolledBackFeatureHealthState
        } else {
            self.compute_health
        }
    }

    /// The message text when health is Warning or Error; otherwise the empty string.
    /// The derived effective health decides (finding 6): a suppressed or rolled-back
    /// feature carries no message even when its compute health was Warning or Error.
    #[must_use]
    pub fn error_or_warning_message(&self) -> &str {
        if self.health_state().carries_message() {
            &self.error_or_warning_message
        } else {
            ""
        }
    }

    /// A token for `Design.findEntityByToken`. The token string for one entity can change
    /// over time: never compare tokens; resolve both and compare the entities (§3.1).
    #[must_use]
    pub fn entity_token(&self) -> &str {
        &self.entity_token
    }

    /// The owning base feature, or `None`.
    #[must_use]
    pub const fn base_feature(&self) -> Option<FeatureId> {
        self.base_feature
    }

    /// The features recorded as created with this one by one operation, when this feature
    /// represents its link group (empty otherwise). `linkedFeatures` is computed from the
    /// group by [`crate::Component::linked_features`].
    #[must_use]
    pub fn link_group_members(&self) -> &[FeatureId] {
        &self.linked
    }

    /// The representative of the link group this feature belongs to (`None` when the
    /// feature is its own representative).
    #[must_use]
    pub const fn link_representative(&self) -> Option<FeatureId> {
        self.link_representative
    }

    /// The proxy's occurrence (`assemblyContext`): `None` for a native object.
    #[must_use]
    pub const fn assembly_context(&self) -> Option<crate::assembly::OccurrenceId> {
        self.occurrence
    }

    /// Whether this object is native (a proxy is not).
    #[must_use]
    pub const fn is_native(&self) -> bool {
        self.native
    }

    /// The visibility state.
    #[must_use]
    pub const fn visible(&self) -> bool {
        self.visible
    }

    /// The creation sequence number (collections enumerate in creation order, U-GEN1).
    #[must_use]
    pub const fn creation_seq(&self) -> u64 {
        self.creation_seq
    }

    /// The extrude flip flag (the Extrude family reads and writes it; the attached
    /// ThroughAll/ToEntity extent members read it through the owner).
    #[must_use]
    pub const fn extrude_flip(&self) -> bool {
        self.extrude_flip
    }

    /// Sets the extrude flip flag.
    pub const fn set_extrude_flip(&mut self, flip: bool) {
        self.extrude_flip = flip;
    }

    /// The parameters this feature owns, in allocation order.
    #[must_use]
    pub fn parameters(&self) -> &[ParamId] {
        &self.param_ids
    }

    /// Whether a modification of an attached extent definition is pending recompute.
    #[must_use]
    pub const fn recompute_pending(&self) -> bool {
        self.recompute_pending
    }
}

impl fmt::Display for Feature {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.name, self.class)
    }
}

/// `FeatureList` (§3.2): a read-only list with `item(index) -> Feature` (null when out of
/// range), `count`, and iteration. It is the type of `Feature.linkedFeatures` — the
/// features created in several components by one UI operation (for example, one extrude
/// cutting through occurrences of different components). Its `item` doc comment names the
/// wrong element type (a folder), which is a copy-paste slip.
#[derive(Debug, Clone)]
pub struct FeatureList<'a> {
    ids: &'a [FeatureId],
}

impl<'a> FeatureList<'a> {
    /// A read-only list over `ids`.
    #[must_use]
    pub const fn new(ids: &'a [FeatureId]) -> Self {
        Self { ids }
    }

    /// `item(index)`: the feature at this index, or `None` (null) when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<FeatureId> {
        self.ids.get(index).copied()
    }

    /// `count`.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.ids.len()
    }

    /// Iteration over the listed features, in list order.
    pub fn iter(&self) -> std::slice::Iter<'a, FeatureId> {
        self.ids.iter()
    }
}

impl Feature {
    /// `timelineObject` (§3.1): the feature's timeline node, used for `rollTo`. `None`
    /// for a direct-design feature (G returned null for the direct box extrusion and
    /// `isParametric` was false). The settled model addresses the node by its timeline
    /// slot.
    #[must_use]
    pub const fn timeline_object(&self) -> Option<usize> {
        self.timeline_slot
    }
}

/// The unique-name helper the rename path reaches (§3.1): a free name is returned
/// unchanged; otherwise the name followed by a space and a parenthesised counter, for
/// counters 1 to 8,192, and the first free one wins (the first duplicate gets ` (1)`).
/// When every counter is taken, or a candidate would not fit the 1,023-unit name buffer,
/// the name is followed by a space and a parenthesised random version-4 UUID (36
/// lowercase hex characters, hyphenated 8-4-4-4-12).
#[must_use]
pub fn unique_name(base: &str, taken: &std::collections::HashSet<String>) -> String {
    if !taken.contains(base) {
        return base.to_owned();
    }
    for counter in 1..=8_192u32 {
        let candidate = format!("{base} ({counter})");
        if candidate.encode_utf16().count() > NAME_BUFFER_UNITS {
            break;
        }
        if !taken.contains(&candidate) {
            return candidate;
        }
    }
    // A fresh UUID collides with a taken name only by chance; drawing again keeps the
    // result free.
    loop {
        let candidate = format!("{base} ({})", random_uuid_v4());
        if !taken.contains(&candidate) {
            return candidate;
        }
    }
}

/// The name buffer size the counter candidates must fit, in UTF-16 units.
const NAME_BUFFER_UNITS: usize = 1_023;

/// A random version-4 UUID in its lowercase hyphenated text form.
fn random_uuid_v4() -> String {
    use std::hash::{BuildHasher, Hasher};
    // Each `RandomState` is seeded from the system's random source; two draws give the
    // 128 bits.
    let draw = || {
        let mut hasher = std::collections::hash_map::RandomState::new().build_hasher();
        hasher.write_u128(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos()),
        );
        hasher.finish()
    };
    let mut bytes = [0u8; 16];
    bytes[..8].copy_from_slice(&draw().to_le_bytes());
    bytes[8..].copy_from_slice(&draw().to_le_bytes());
    bytes[6] = (bytes[6] & 0x0f) | 0x40; // version 4
    bytes[8] = (bytes[8] & 0x3f) | 0x80; // RFC 4122 variant
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    format!(
        "{}-{}-{}-{}-{}",
        &hex[0..8],
        &hex[8..12],
        &hex[12..16],
        &hex[16..20],
        &hex[20..32]
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn class_type_strings_are_always_adsk_fusion_class() {
        assert_eq!(
            FeatureClass::Extrude.class_type(),
            "adsk::fusion::ExtrudeFeature"
        );
        assert_eq!(FeatureClass::Hole.class_type(), "adsk::fusion::HoleFeature");
        assert_eq!(FeatureClass::Box.class_type(), "adsk::fusion::BoxFeature");
        assert_eq!(
            FeatureClass::CopyPasteBodies.class_type(),
            "adsk::fusion::CopyPasteBody"
        );
        assert_eq!(
            FeatureClass::BaseFeature.class_type(),
            "adsk::fusion::BaseFeature"
        );
        assert_eq!(
            FeatureClass::RuledSurface.class_type(),
            "adsk::fusion::RuledSurfaceFeature"
        );
        assert_eq!(
            FeatureClass::Scale.class_type(),
            "adsk::fusion::ScaleFeature"
        );
        assert_eq!(FeatureClass::Rib.class_type(), "adsk::fusion::RibFeature");
        assert_eq!(
            FeatureClass::Shell.class_type(),
            "adsk::fusion::ShellFeature"
        );
    }

    #[test]
    fn proxyable_classes_are_exactly_the_stated_list() {
        // §1.3: the classes with nativeObject/createForAssemblyContext.
        for class in [
            FeatureClass::BaseFeature,
            FeatureClass::BoundaryFill,
            FeatureClass::Chamfer,
            FeatureClass::CircularPattern,
            FeatureClass::Combine,
            FeatureClass::Custom,
            FeatureClass::DeleteFace,
            FeatureClass::Derive,
            FeatureClass::Draft,
            FeatureClass::Emboss,
            FeatureClass::Extend,
            FeatureClass::Extrude,
            FeatureClass::Fillet,
            FeatureClass::Hole,
            FeatureClass::Loft,
        ] {
            assert!(class.is_proxyable(), "{} should be proxyable", class);
        }
        // Not proxyable: no such members (A–L §1.3 exceptions, plus the M–Z
        // §1.3 exceptions SphereFeature and TorusFeature).
        for class in [
            FeatureClass::Box,
            FeatureClass::Cylinder,
            FeatureClass::Coil,
            FeatureClass::CopyPasteBodies,
            FeatureClass::CutPasteBodies,
            FeatureClass::Form,
            FeatureClass::Sphere,
            FeatureClass::Torus,
        ] {
            assert!(!class.is_proxyable(), "{} should not be proxyable", class);
        }
        // The modelled M–Z classes carry the members too (M–Z §1.3: every M–Z
        // class except SphereFeature, TorusFeature and RuleFilletFeature; the
        // first two are modelled above as non-proxyable, RuleFilletFeature is
        // not modelled here).
        assert!(FeatureClass::Thread.is_proxyable());
        assert!(FeatureClass::Revolve.is_proxyable());
        assert!(FeatureClass::Sweep.is_proxyable());
        assert!(FeatureClass::Pipe.is_proxyable());
        // The four sketch-driven classes declare nativeObject and
        // createForAssemblyContext (M-Z §9.2-§9.5 feature tables).
        assert!(FeatureClass::RuledSurface.is_proxyable());
        assert!(FeatureClass::Scale.is_proxyable());
        assert!(FeatureClass::Rib.is_proxyable());
        assert!(FeatureClass::Shell.is_proxyable());
        // The table covers every modelled class: the eight exceptions are the
        // only non-proxyable classes among the 53 modelled variants (dense
        // indices 0..=52).
        assert_eq!(FeatureClass::Derive.index(), 22);
        assert_eq!(FeatureClass::Sweep.index(), 23);
        assert_eq!(FeatureClass::Pipe.index(), 24);
        assert_eq!(FeatureClass::SplitBody.index(), 25);
        assert_eq!(FeatureClass::SplitFace.index(), 26);
        assert_eq!(FeatureClass::RuledSurface.index(), 49);
        assert_eq!(FeatureClass::Shell.index(), 52);
        assert_eq!(FeatureClass::COUNT, 53);
    }

    #[test]
    fn default_name_keys_follow_u_nm1() {
        assert_eq!(FeatureClass::Extrude.default_name_key(), "FeatureExtrude");
        assert_eq!(FeatureClass::Hole.default_name_key(), "FeatureHole");
        assert_eq!(FeatureClass::Fillet.default_name_key(), "FeatureFillet");
        assert_eq!(FeatureClass::Emboss.default_name_key(), "FeatureModEmboss");
        assert_eq!(
            FeatureClass::Extend.default_name_key(),
            "FeatureSurfaceExtend"
        );
        assert_eq!(
            FeatureClass::DeleteFace.default_name_key(),
            "FeatureDeleteFace"
        );
        assert_eq!(
            FeatureClass::Coil.default_name_key(),
            "FeatureCoilPrimitive"
        );
        assert_eq!(FeatureClass::BaseFeature.default_name_key(), "BaseFeature");
        assert_eq!(
            FeatureClass::CircularPattern.default_name_key(),
            "FeatureCircularPattern"
        );
        assert_eq!(
            FeatureClass::CopyPasteBodies.default_name_key(),
            "FeatureCopyPasteBodies"
        );
        // Boundary fill is the only XxxFeatureName key used this way.
        assert_eq!(
            FeatureClass::BoundaryFill.default_name_key(),
            "SculptFeatureName"
        );
        // The sketch-driven families: the ruled surface's base name is
        // "SurfaceRuled", the others are named after their class.
        assert_eq!(
            FeatureClass::RuledSurface.default_name_key(),
            "FeatureSurfaceRuled"
        );
        assert_eq!(FeatureClass::RuledSurface.default_name(), "SurfaceRuled");
        assert_eq!(FeatureClass::Scale.default_name(), "Scale");
        assert_eq!(FeatureClass::Rib.default_name(), "Rib");
        assert_eq!(FeatureClass::Shell.default_name(), "Shell");
        assert_eq!(FeatureClass::Revolve.default_name(), "Revolve");
    }

    #[test]
    fn unique_name_suffixes_from_one() {
        let mut taken = HashSet::new();
        assert_eq!(unique_name("Extrude1", &taken), "Extrude1");
        taken.insert("Extrude1".to_owned());
        // The first duplicate gets the suffix " (1)" (U-NM2 wine fixture).
        assert_eq!(unique_name("Extrude1", &taken), "Extrude1 (1)");
        taken.insert("Extrude1 (1)".to_owned());
        assert_eq!(unique_name("Extrude1", &taken), "Extrude1 (2)");
    }

    #[test]
    fn the_exhausted_name_fallback_is_a_fresh_uuid() {
        let mut taken = HashSet::new();
        taken.insert("Extrude1".to_owned());
        for i in 1..=8_192u32 {
            taken.insert(format!("Extrude1 ({i})"));
        }
        let name = unique_name("Extrude1", &taken);
        assert!(!taken.contains(&name));
        assert!(name.starts_with("Extrude1 (") && name.ends_with(')'));
        // A counter candidate that would overflow the name buffer falls back too.
        let long = "x".repeat(1_020);
        let mut long_taken = HashSet::new();
        long_taken.insert(long.clone());
        let fallback = unique_name(&long, &long_taken);
        assert_eq!(fallback.len(), long.len() + 39);
    }

    #[test]
    fn error_message_only_for_warning_and_error_health() {
        assert!(FeatureHealthState::WarningFeatureHealthState.carries_message());
        assert!(FeatureHealthState::ErrorFeatureHealthState.carries_message());
        assert!(!FeatureHealthState::HealthyFeatureHealthState.carries_message());
        assert!(!FeatureHealthState::SuppressedFeatureHealthState.carries_message());
        assert!(!FeatureHealthState::RolledBackFeatureHealthState.carries_message());
        assert!(!FeatureHealthState::UnknownFeatureHealthState.carries_message());
    }

    #[test]
    fn extent_bindings_hold_start_and_two_sides_independently() {
        // Finding 4: the start extent and the two side extents are stored explicitly —
        // one `Option<ExtentId>` cannot retain all three.
        let bindings = ExtentBindings {
            start: Some(ExtentId(ComponentId::NULL, 0)),
            side_one: Some(ExtentId(ComponentId::NULL, 1)),
            side_two: Some(ExtentId(ComponentId::NULL, 2)),
        };
        assert_eq!(bindings.start, Some(ExtentId(ComponentId::NULL, 0)));
        assert_eq!(bindings.side_one, Some(ExtentId(ComponentId::NULL, 1)));
        assert_eq!(bindings.side_two, Some(ExtentId(ComponentId::NULL, 2)));
        // A one-sided feature: start and side one, no side two.
        let one_sided = ExtentBindings {
            side_one: Some(ExtentId(ComponentId::NULL, 3)),
            ..ExtentBindings::default()
        };
        assert_eq!(one_sided.start, None);
        assert_eq!(one_sided.side_two, None);
        assert_eq!(ExtentBindings::default(), ExtentBindings::default());
    }

    /// Compile-time probe (finding 13): `Feature` must stay **not** `Clone` — a clone of
    /// `A` assigned through `feature_mut(B)` is the whole-record replacement that lets a
    /// caller give `B` the arena slot with `A`'s id, name, timeline slot and parameter
    /// list. The trait has a blanket impl over `()` and a `Clone`-bounded one over a
    /// token, so the `_` below resolves only while `Feature: !Clone`; re-adding `Clone`
    /// makes it ambiguous and fails the build.
    #[allow(dead_code)]
    const FEATURE_IS_NOT_CLONE: fn() = || {
        trait AmbiguousIfClone<A> {
            fn probe() {}
        }
        impl<T: ?Sized> AmbiguousIfClone<()> for T {}
        #[allow(dead_code)]
        struct CloneToken;
        impl<T: Clone> AmbiguousIfClone<CloneToken> for T {}
        let _ = <Feature as AmbiguousIfClone<_>>::probe;
    };
}

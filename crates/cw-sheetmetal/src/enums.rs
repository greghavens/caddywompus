//! The §3 enum reference: API numeric values, and the internal (NaFusion10) numbering
//! that persisted values use where the two differ.
//!
//! Values count up from 0 unless shown otherwise. The internal orders are the ones
//! NaFusion10 stores (`SheetMetalRule::getCornerReliefPlacementType` and friends, §3 notes,
//! §20 persistence); the API layer translates between the two.

/// Base/contour/edge flange operation (FeatureOperations, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FeatureOperations {
    /// JoinFeatureOperation = 0.
    Join = 0,
    /// CutFeatureOperation = 1.
    Cut = 1,
    /// IntersectFeatureOperation = 2.
    Intersect = 2,
    /// NewBodyFeatureOperation = 3.
    NewBody = 3,
    /// NewComponentFeatureOperation = 4.
    NewComponent = 4,
}

/// Flange orientation relative to the profile plane (FlangeOrientations, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeOrientations {
    /// SideOneFlangeOrientation = 0: thickness on the + side of the profile-plane normal.
    SideOne = 0,
    /// SideTwoFlangeOrientation = 1: on the − side.
    SideTwo = 1,
    /// CenteredFlangeOrientation = 2: split evenly about the plane.
    Centered = 2,
}

/// Contour flange extrusion direction (FlangeDirections, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeDirections {
    /// OneSideFlangeDirection = 0.
    OneSide = 0,
    /// TwoSidesFlangeDirection = 1: two independent distances.
    TwoSides = 1,
    /// SymmetricFlangeDirection = 2: one distance, applied to both sides.
    Symmetric = 2,
}

/// Flange extent type (FlangeExtentTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeExtentTypes {
    /// DistanceFlangeExtentType = 0.
    Distance = 0,
    /// ToObjectFlangeExtentType = 1.
    ToObject = 1,
}

/// Flange height datum (FlangeHeightDatumTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeHeightDatumTypes {
    /// InnerFacesFlangeHeightDatumType = 0: measured from the inner virtual sharp.
    InnerFaces = 0,
    /// OuterFacesFlangeHeightDatumType = 1: from the outer virtual sharp.
    OuterFaces = 1,
    /// TangentToBendFlangeHeightDatumType = 2: from the tangent to the bend.
    TangentToBend = 2,
}

/// Edge flange bend position (BendPositionTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum BendPositionTypes {
    /// LegacyBendPositionType = 0: old placement, not used for new features; its material
    /// side can flip.
    Legacy = 0,
    /// OutsideBendPositionType = 1: datum plane passes through the chosen edge, sheet lies
    /// outside it.
    Outside = 1,
    /// InsideBendPositionType = 2: datum plane passes through the other edge, sheet lies
    /// inside it.
    Inside = 2,
    /// StartEdgeBendPositionType = 3: datum is the side face, and the bend begins exactly
    /// at the chosen edge.
    StartEdge = 3,
    /// TangentToSideBendPositionType = 4: datum is the side face, and for angles of 90° or
    /// more the bend is tangent to that face.
    TangentToSide = 4,
}

/// Flange width definition (FlangeWidthTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeWidthTypes {
    /// FullEdgeWidthFlangeWidthType = 0.
    FullEdge = 0,
    /// SymmetricFlangeWidthType = 1.
    Symmetric = 1,
    /// TwoSidedFlangeWidthType = 2.
    TwoSided = 2,
    /// TwoOffsetsFlangeWidthType = 3. A two-offsets width made in the UI with reference
    /// objects is reported as this type, but only through the base class and read-only.
    TwoOffsets = 3,
}

/// Flange feature definition kind (FlangeFeatureDefinitionTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FlangeFeatureDefinitionTypes {
    /// UndefinedFlangeFeatureDefinitionType = 0.
    Undefined = 0,
    /// EdgeFlangeFeatureDefinitionType = 1.
    Edge = 1,
    /// BaseFlangeFeatureDefinitionType = 2.
    Base = 2,
    /// ContourFlangeFeatureDefinitionType = 3.
    Contour = 3,
}

/// Hem kind (HemFeatureDefinitionTypes, §3). The internal (toolkit) numbering differs;
/// see [`hem_api_to_internal`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum HemFeatureDefinitionTypes {
    /// UndefinedHemFeatureDefinitionType = 0.
    Undefined = 0,
    /// FlatHemFeatureDefinitionType = 1.
    Flat = 1,
    /// OpenHemFeatureDefinitionType = 2.
    Open = 2,
    /// RolledHemFeatureDefinitionType = 3.
    Rolled = 3,
    /// TeardropHemFeatureDefinitionType = 4.
    Teardrop = 4,
    /// RopeHemFeatureDefinitionType = 5.
    Rope = 5,
    /// DoubleHemFeatureDefinitionType = 6.
    Double = 6,
}

/// Rip kind (RipFeatureDefinitionTypes, §3). Internal numbering is the same (§3 notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum RipFeatureDefinitionTypes {
    /// UndefinedRipFeatureDefinitionType = 0.
    Undefined = 0,
    /// FaceRipFeatureDefinitionType = 1.
    Face = 1,
    /// AlongEdgeRipFeatureDefinitionType = 2.
    AlongEdge = 2,
    /// BetweenPointsRipFeatureDefinitionType = 3.
    BetweenPoints = 3,
}

/// Corner closure alignment (CornerClosureAlignmentTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CornerClosureAlignmentTypes {
    /// SymmetricGapCornerClosureAlignmentType = 0.
    SymmetricGap = 0,
    /// OverlapCornerClosureAlignmentType = 1.
    Overlap = 1,
}

/// Corner closure type (CornerClosureTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CornerClosureTypes {
    /// UndefinedCornerClosureType = 0: the edges do not form a corner.
    Undefined = 0,
    /// TwoBendCornerClosureType = 1.
    TwoBend = 1,
    /// ThreeBendCornerClosureType = 2.
    ThreeBend = 2,
}

/// Corner bend transition (BendTransitionTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum BendTransitionTypes {
    /// SmoothCornerBendTransitionType = 0.
    Smooth = 0,
    /// StraightLineCornerBendTransitionType = 1.
    StraightLine = 1,
    /// TrimToBendCornerBendTransitionType = 2.
    TrimToBend = 2,
}

/// Cosmetic bend type (CosmeticBendTypes, §3). Explicit values; there is no 0. Internal
/// numbering is the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CosmeticBendTypes {
    /// PressBrakeCosmeticBendType = 1.
    PressBrake = 1,
    /// CreaseCosmeticBendType = 2.
    Crease = 2,
}

/// Fold bend-line position (FoldBendLinePositionTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FoldBendLinePositionTypes {
    /// StartFoldBendLinePositionType = 0.
    Start = 0,
    /// CenterFoldBendLinePositionType = 1.
    Center = 1,
    /// EndFoldBendLinePositionType = 2.
    End = 2,
}

/// Lofted flange forming method (LoftedFlangeFormingTypes, §3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum LoftedFlangeFormingTypes {
    /// BrakeFormLoftedFlangeFormingType = 0: made of straight press-brake bends.
    BrakeForm = 0,
    /// DieFormLoftedFlangeFormingType = 1: smooth die-formed surface.
    DieForm = 1,
}

/// Lofted flange facet control (LoftedFlangeFacetControlTypes, §3). The internal
/// (NaFusion10) order is the **reverse** of this API order; see
/// [`lofted_facet_control_to_internal`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum LoftedFlangeFacetControlTypes {
    /// ChordToleranceLoftedFlangeFacetControlType = 0.
    ChordTolerance = 0,
    /// FacetAngleLoftedFlangeFacetControlType = 1.
    FacetAngle = 1,
    /// FacetDistanceLoftedFlangeFacetControlType = 2.
    FacetDistance = 2,
    /// FacetNumberLoftedFlangeFacetControlType = 3.
    FacetNumber = 3,
}

/// Bend relief shape (BendReliefShapes, §3). Internal numbering is the same (§3 notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum BendReliefShapes {
    /// StraightBendReliefShape = 0.
    Straight = 0,
    /// TearBendReliefShape = 1.
    Tear = 1,
    /// RoundBendReliefShape = 2.
    Round = 2,
}

/// Two-bend corner relief shape (TwoBendReliefShapes, §3). Internal numbering is the same
/// order (`getCornerReliefShapeType`, §3 notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TwoBendReliefShapes {
    /// RoundTwoBendReliefShape = 0.
    Round = 0,
    /// SquareTwoBendReliefShape = 1.
    Square = 1,
    /// TearTwoBendReliefShape = 2.
    Tear = 2,
    /// TrimToBendTwoBendReliefShape = 3.
    TrimToBend = 3,
    /// LinearWeldTwoBendReliefShape = 4.
    LinearWeld = 4,
    /// ArcWeldTwoBendReliefShape = 5.
    ArcWeld = 5,
    /// LaserWeldTwoBendReliefShape = 6.
    LaserWeld = 6,
}

/// Two-bend relief placement as stored on a **rule** (TwoBendReliefPlacements, §3). The
/// override enum ([`TwoBendCornerOverridePlacements`]) has a different order; do not mix
/// them up. The internal (persisted) numbering has no `No` value: Intersection=0,
/// Tangent=1, Vertex=2 (`getCornerReliefPlacementType`, §3 notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TwoBendReliefPlacements {
    /// NoTwoBendReliefPlacement = 0: read back for every shape other than Round and Square.
    No = 0,
    /// IntersectionTwoBendReliefPlacement = 1.
    Intersection = 1,
    /// TangentTwoBendReliefPlacement = 2.
    Tangent = 2,
    /// VertexTwoBendReliefPlacement = 3.
    Vertex = 3,
}

/// Two-bend relief placement as stored on an **override**
/// (TwoBendCornerOverridePlacements, §3). Tangent is 0 here; the rule enum above has
/// `No` at 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TwoBendCornerOverridePlacements {
    /// TangentTwoBendCornerOverridePlacement = 0.
    Tangent = 0,
    /// IntersectionTwoBendCornerOverridePlacement = 1.
    Intersection = 1,
    /// VertexTwoBendCornerOverridePlacement = 2.
    Vertex = 2,
}

/// Three-bend corner relief shape (ThreeBendReliefShapes, §3). Internal numbering is the
/// same order (`get3BendCornerReliefType`, §3 notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ThreeBendReliefShapes {
    /// NoReplacementThreeBendReliefShape = 0.
    NoReplacement = 0,
    /// IntersectionThreeBendReliefShape = 1.
    Intersection = 1,
    /// FullRoundThreeBendReliefShape = 2.
    FullRound = 2,
    /// RoundWithRadiusThreeBendReliefShape = 3.
    RoundWithRadius = 3,
}

impl BendReliefShapes {
    /// The API value as an integer.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        self as i32
    }

    /// From the API integer value; `None` for an out-of-range value (the API layer throws
    /// code 3 for those, §1.10).
    #[must_use]
    pub const fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Straight),
            1 => Some(Self::Tear),
            2 => Some(Self::Round),
            _ => None,
        }
    }
}

impl TwoBendReliefShapes {
    /// The API value as an integer.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        self as i32
    }

    /// From the API integer value; `None` for an out-of-range value.
    #[must_use]
    pub const fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Round),
            1 => Some(Self::Square),
            2 => Some(Self::Tear),
            3 => Some(Self::TrimToBend),
            4 => Some(Self::LinearWeld),
            5 => Some(Self::ArcWeld),
            6 => Some(Self::LaserWeld),
            _ => None,
        }
    }
}

impl TwoBendReliefPlacements {
    /// The API value as an integer.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        self as i32
    }

    /// From the API integer value; `None` for an out-of-range value.
    #[must_use]
    pub const fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::No),
            1 => Some(Self::Intersection),
            2 => Some(Self::Tangent),
            3 => Some(Self::Vertex),
            _ => None,
        }
    }
}

impl TwoBendCornerOverridePlacements {
    /// The API value as an integer.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        self as i32
    }

    /// From the API integer value; `None` for an out-of-range value.
    #[must_use]
    pub const fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Tangent),
            1 => Some(Self::Intersection),
            2 => Some(Self::Vertex),
            _ => None,
        }
    }
}

impl ThreeBendReliefShapes {
    /// The API value as an integer.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        self as i32
    }

    /// From the API integer value; `None` for an out-of-range value.
    #[must_use]
    pub const fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NoReplacement),
            1 => Some(Self::Intersection),
            2 => Some(Self::FullRound),
            3 => Some(Self::RoundWithRadius),
            _ => None,
        }
    }
}

/// The internal (persisted) numbering of a two-bend relief placement:
/// Intersection=0, Tangent=1, Vertex=2, with **no** `No` value
/// (`SheetMetalRule::getCornerReliefPlacementType`, §3 notes). `No` maps to the internal
/// Intersection (a rule read from a file with an unrecognised placement string becomes
/// Intersection, §4.2).
#[must_use]
pub const fn two_bend_placement_to_internal(placement: TwoBendReliefPlacements) -> u8 {
    match placement {
        TwoBendReliefPlacements::No | TwoBendReliefPlacements::Intersection => 0,
        TwoBendReliefPlacements::Tangent => 1,
        TwoBendReliefPlacements::Vertex => 2,
    }
}

/// The inverse of [`two_bend_placement_to_internal`]: stored 0, 1, 2 map back to
/// Intersection, Tangent, Vertex (the rule getter).
#[must_use]
pub const fn two_bend_placement_from_internal(value: u8) -> TwoBendReliefPlacements {
    match value {
        0 => TwoBendReliefPlacements::Intersection,
        1 => TwoBendReliefPlacements::Tangent,
        _ => TwoBendReliefPlacements::Vertex,
    }
}

/// The internal (persisted) numbering of a lofted flange facet control: FacetNumber=0,
/// FacetDistance=1, FacetAngle=2, ChordTolerance=3 — the **reverse** of the API order
/// (`Na::LoftedFlangeFacetControl::addToDevLoft`, §3 notes).
#[must_use]
pub const fn lofted_facet_control_to_internal(control: LoftedFlangeFacetControlTypes) -> u8 {
    match control {
        LoftedFlangeFacetControlTypes::FacetNumber => 0,
        LoftedFlangeFacetControlTypes::FacetDistance => 1,
        LoftedFlangeFacetControlTypes::FacetAngle => 2,
        LoftedFlangeFacetControlTypes::ChordTolerance => 3,
    }
}

/// The inverse of [`lofted_facet_control_to_internal`].
#[must_use]
pub const fn lofted_facet_control_from_internal(value: u8) -> LoftedFlangeFacetControlTypes {
    match value {
        0 => LoftedFlangeFacetControlTypes::FacetNumber,
        1 => LoftedFlangeFacetControlTypes::FacetDistance,
        2 => LoftedFlangeFacetControlTypes::FacetAngle,
        _ => LoftedFlangeFacetControlTypes::ChordTolerance,
    }
}

/// The internal hem kind of an API hem definition type (§8 internal mapping):
/// Flat 1↔6, Open 2↔1, Rolled 3↔2, Teardrop 4↔4, Rope 5↔5, Double 6↔3.
#[must_use]
pub const fn hem_api_to_internal(hem: HemFeatureDefinitionTypes) -> u8 {
    match hem {
        HemFeatureDefinitionTypes::Flat => 6,
        HemFeatureDefinitionTypes::Open => 1,
        HemFeatureDefinitionTypes::Rolled => 2,
        HemFeatureDefinitionTypes::Teardrop => 4,
        HemFeatureDefinitionTypes::Rope => 5,
        HemFeatureDefinitionTypes::Double => 3,
        // Undefined has no internal counterpart; it maps to the Open slot as a placeholder.
        HemFeatureDefinitionTypes::Undefined => 1,
    }
}

/// The inverse of [`hem_api_to_internal`].
#[must_use]
pub const fn hem_internal_to_api(value: u8) -> HemFeatureDefinitionTypes {
    match value {
        1 => HemFeatureDefinitionTypes::Open,
        2 => HemFeatureDefinitionTypes::Rolled,
        3 => HemFeatureDefinitionTypes::Double,
        4 => HemFeatureDefinitionTypes::Teardrop,
        5 => HemFeatureDefinitionTypes::Rope,
        6 => HemFeatureDefinitionTypes::Flat,
        _ => HemFeatureDefinitionTypes::Undefined,
    }
}

//! The mesh enumerations of §3.2 (`adsk::fusion` enums used by meshes) plus
//! [`MeshUnits`], with the exact ordinals that cross the API boundary.
//!
//! Ordinals are implicit C++ values that start at 0 unless a value is stated
//! (§3 preamble); [`TriangleMeshQualityOptions`] is the exception — its values are
//! explicit because the value *is* the LOD exponent (§3.2).
//!
//! The input/feature enum setters check the ordinal range as an **unsigned
//! comparison**, so negative values are refused too (§8.1 item 9). The accepted
//! count per enum is stated on each variant set; [`valid_raw`] applies it.

/// The unit a mesh file's unitless coordinates are in (§7.1 `MeshBodies.add`).
///
/// The native layer turns the ordinal into a millimetres-per-file-unit factor
/// (Conventions): Centimeter 10, Millimeter 1, Meter 1000, Inch 25.4, Foot 304.8.
/// **Any other integer is treated as millimetres (factor 1), not rejected** (§7.1
/// step 3) — see [`MeshUnits::millimetres_per_unit_from_raw`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshUnits {
    /// CentimeterMeshUnit = 0.
    Centimeter = 0,
    /// MillimeterMeshUnit = 1.
    Millimeter = 1,
    /// MeterMeshUnit = 2.
    Meter = 2,
    /// InchMeshUnit = 3.
    Inch = 3,
    /// FootMeshUnit = 4.
    Foot = 4,
}

impl MeshUnits {
    /// The raw ordinal.
    #[must_use]
    pub const fn to_raw(self) -> i32 {
        self as i32
    }

    /// The enum for a raw ordinal, or `None` when it is outside 0..=4. The native
    /// import path does not reject other integers (it treats them as millimetres);
    /// see [`MeshUnits::millimetres_per_unit_from_raw`].
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Centimeter),
            1 => Some(Self::Millimeter),
            2 => Some(Self::Meter),
            3 => Some(Self::Inch),
            4 => Some(Self::Foot),
            _ => None,
        }
    }

    /// The millimetres-per-file-unit factor of each declared unit (§7.1 step 3).
    #[must_use]
    pub const fn millimetres_per_unit(self) -> f64 {
        match self {
            Self::Centimeter => 10.0,
            Self::Millimeter => 1.0,
            Self::Meter => 1000.0,
            Self::Inch => 25.4,
            Self::Foot => 304.8,
        }
    }

    /// The factor the native import request receives for any raw integer (§7.1
    /// step 3): the declared factor for 0..=4 and **millimetres (1) for any other
    /// integer**, which is not rejected.
    #[must_use]
    pub fn millimetres_per_unit_from_raw(value: i32) -> f64 {
        Self::from_raw(value).map_or(1.0, Self::millimetres_per_unit)
    }

    /// The document distance unit this mesh unit corresponds to (interop with
    /// [`cw_units::DistanceUnits`]; the two enums have independent ordinals —
    /// the mesh-file ordinals above are the settled §7.1 step 3 table, the
    /// document ones are `cw-units`' own).
    #[must_use]
    pub const fn to_distance_units(self) -> cw_units::DistanceUnits {
        match self {
            Self::Centimeter => cw_units::DistanceUnits::Centimeter,
            Self::Millimeter => cw_units::DistanceUnits::Millimeter,
            Self::Meter => cw_units::DistanceUnits::Meter,
            Self::Inch => cw_units::DistanceUnits::Inch,
            Self::Foot => cw_units::DistanceUnits::Foot,
        }
    }
}

/// `MeshCombineOperationTypes` (§3.2). Setter range: 4 values (0..=3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshCombineOperationTypes {
    /// JoinMeshCombineType = 0 (volume union).
    #[default]
    Join = 0,
    /// CutMeshCombineType = 1.
    Cut = 1,
    /// IntersectMeshCombineType = 2.
    Intersect = 2,
    /// MergeMeshCombineType = 3 (concatenate faces without boolean).
    Merge = 3,
}

/// `MeshCombineAlgorithmTypes` (§3.2). Setter range: 2 values (0..=1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshCombineAlgorithmTypes {
    /// LegacyMeshCombineAlgorithmType = 0.
    #[default]
    Legacy = 0,
    /// EnhancedMeshCombineAlgorithmType = 1 (multithreaded, fewer triangles).
    Enhanced = 1,
}

/// `MeshConvertMethodTypes` (§3.2). Setter range: 3 values (0..=2). Organic needs
/// the Product Design Extension (§8.4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshConvertMethodTypes {
    /// FacetedMeshConvertMethodType = 0 (one B-Rep face per facet).
    #[default]
    Faceted = 0,
    /// PrismaticMeshConvertMethodType = 1 (merge face groups into analytic faces).
    Prismatic = 1,
    /// OrganicMeshConvertMethodType = 2 (freeform; needs Product Design Extension).
    Organic = 2,
}

/// `MeshConvertResolutionTypes` (§3.2). Setter range: 2 values (0..=1). Organic
/// only (§8.4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshConvertResolutionTypes {
    /// ByAccuracyMeshConvertResolutionType = 0.
    #[default]
    ByAccuracy = 0,
    /// ByFacetNumberMeshConvertResolutionType = 1.
    ByFacetNumber = 1,
}

/// `MeshConvertAccuracyTypes` (§3.2). Setter range: 4 values (0..=3). Organic +
/// ByAccuracy only (§8.4). The input default is Medium (§8.1 item 9).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshConvertAccuracyTypes {
    /// LowMeshConvertAccuracyType = 0.
    Low = 0,
    /// MediumMeshConvertAccuracyType = 1.
    #[default]
    Medium = 1,
    /// HighMeshConvertAccuracyType = 2.
    High = 2,
    /// PreciseMeshConvertAccuracyType = 3.
    Precise = 3,
}

/// `MeshConvertOperationTypes` (§3.2). Setter range: 2 values (0..=1). Input only
/// (§8.4): with `BaseFeature...` the result goes in a base feature instead of a
/// parametric convert feature.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshConvertOperationTypes {
    /// ParametricFeatureMeshConvertOperationType = 0.
    #[default]
    ParametricFeature = 0,
    /// BaseFeatureMeshConvertOperationType = 1.
    BaseFeature = 1,
}

/// `MeshGenerateFaceGroupsMethodTypes` (§3.2). Setter range: 2 values (0..=1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshGenerateFaceGroupsMethodTypes {
    /// FastGenerateFaceGroupsType = 0 (angle threshold).
    #[default]
    Fast = 0,
    /// AccurateGenerateFaceGroupsType = 1 (primitive fitting).
    Accurate = 1,
}

/// `MeshPlaneCutTypes` (§3.2). Setter range: 3 values (0..=2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshPlaneCutTypes {
    /// TrimMeshPlaneCutType = 0 (discards one side).
    #[default]
    Trim = 0,
    /// SplitBodyMeshPlaneCutType = 1 (produces two bodies).
    SplitBody = 1,
    /// SplitFacesMeshPlaneCutType = 2 (one body with its faces split along the plane).
    SplitFaces = 2,
}

/// `MeshPlaneCutFillTypes` (§3.2). Setter range: 3 values (0..=2). Not used for
/// SplitFaces (§8.6).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshPlaneCutFillTypes {
    /// NoFillMeshPlaneCutFillType = 0.
    #[default]
    NoFill = 0,
    /// MinimalMeshPlaneCutFillType = 1.
    Minimal = 1,
    /// UniformMeshPlaneCutFillType = 2.
    Uniform = 2,
}

/// `MeshReduceMethodTypes` (§3.2). Setter range: 2 values (0..=1). Forced to
/// adaptive when the target is MaximumDeviation (§8.7).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshReduceMethodTypes {
    /// AdaptiveReduceType = 0.
    #[default]
    Adaptive = 0,
    /// UniformReduceType = 1.
    Uniform = 1,
}

/// `MeshReduceTargetTypes` (§3.2). Setter range: 3 values (0..=2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshReduceTargetTypes {
    /// MaximumDeviationMeshReduceTargetType = 0 (forces adaptive method).
    #[default]
    MaximumDeviation = 0,
    /// ProportionMeshReduceTargetType = 1.
    Proportion = 1,
    /// FaceCountMeshReduceTargetType = 2.
    FaceCount = 2,
}

/// `MeshRemeshMethodTypes` (§3.2). Setter range: 2 values (0..=1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshRemeshMethodTypes {
    /// AdaptiveRemeshType = 0.
    #[default]
    Adaptive = 0,
    /// UniformRemeshType = 1.
    Uniform = 1,
}

/// `MeshRemeshTargetTypes` (§3.2). Setter range: 2 values (0..=1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshRemeshTargetTypes {
    /// DensityRemeshTargetType = 0.
    #[default]
    Density = 0,
    /// EdgeLengthRemeshTargetType = 1.
    EdgeLength = 1,
}

/// `MeshRepairTypes` (§3.2). Setter range: 5 values (0..=4). The input default is
/// StitchAndRemove (§8.1 item 9). The levels build on each other (§3.2 summary).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshRepairTypes {
    /// CloseHolesMeshRepairType = 0: fills open boundaries and corrects disagreeing
    /// triangle orientation.
    CloseHoles = 0,
    /// StitchAndRemoveMeshRepairType = 1: adds merging of coincident boundary edges
    /// and deletion of repeated triangles, zero-area triangles and very small
    /// disconnected pieces.
    #[default]
    StitchAndRemove = 1,
    /// WrapMeshRepairType = 2: shrink-wrap reconstruction; slow, loses enclosed
    /// inner geometry.
    Wrap = 2,
    /// RebuildMeshRepairType = 3: regenerates the whole mesh in the style chosen by
    /// `MeshRepairRebuildTypes`; also loses enclosed inner geometry.
    Rebuild = 3,
    /// OneTouchFixMeshRepairType = 4: a preset mix of the above.
    OneTouchFix = 4,
}

/// `MeshRepairRebuildTypes` (§3.2). Setter range: 6 values (0..=5) — the
/// declaration is authoritative even though the Rebuild comment mentions four
/// styles (§3.2; UNCERTAIN-03). Rebuild only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshRepairRebuildTypes {
    /// FastMeshRepairRebuildType = 0.
    #[default]
    Fast = 0,
    /// PreserveSharpEdgesMeshRepairRebuildType = 1.
    PreserveSharpEdges = 1,
    /// AccurateMeshRepairRebuildType = 2.
    Accurate = 2,
    /// BlockyMeshRepairRebuildType = 3.
    Blocky = 3,
    /// AdaptiveMeshRepairRebuildType = 4.
    Adaptive = 4,
    /// AdaptivePreserveSharpEdgesMeshRepairRebuildType = 5.
    AdaptivePreserveSharpEdges = 5,
}

/// `MeshSeparateTypes` (§3.2). Setter range: 2 values (0..=1). Applies only when
/// the input is a body (§8.12).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshSeparateTypes {
    /// ShellMeshSeparateType = 0.
    #[default]
    Shell = 0,
    /// FaceGroupMeshSeparateType = 1.
    FaceGroup = 1,
}

/// `TessellateRefinementTypes` (§3.2). Setter range: 4 values (0..=3). The input
/// default is Medium (§8.1 item 9; constructor 0x1806_43ae0).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TessellateRefinementTypes {
    /// HighTessellateRefinementType = 0.
    High = 0,
    /// MediumTessellateRefinementType = 1.
    #[default]
    Medium = 1,
    /// LowTessellateRefinementType = 2.
    Low = 2,
    /// CustomTessellateRefinementType = 3.
    Custom = 3,
}

/// `TriangleMeshQualityOptions` (§3.2): explicit values — the value *is* the LOD
/// exponent. `TriangleMeshCalculator.setQuality` accepts any integer from 8 to 15
/// inclusive (§9.2), so 9, 10, 12 and 14 work although they are not members.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TriangleMeshQualityOptions {
    /// LowQualityTriangleMesh = 8.
    LowQuality = 8,
    /// NormalQualityTriangleMesh = 11.
    NormalQuality = 11,
    /// HighQualityTriangleMesh = 13.
    HighQuality = 13,
    /// VeryHighQualityTriangleMesh = 15.
    VeryHighQuality = 15,
}

/// The unsigned-comparison ordinal check the enum setters apply (§8.1 item 9):
/// `Some(())` when `value` lies in `0..=max`, `None` (code 3) otherwise. Negative
/// values fail because the comparison is unsigned.
#[must_use]
pub fn valid_raw(value: i32, max: i32) -> Option<()> {
    (value >= 0 && value <= max).then_some(())
}

// ---------------------------------------------------------------------------
// Raw-ordinal boundaries of the §8 feature setters: `from_raw` applies the
// settled unsigned comparison (§8.1 item 9) — negative values fail because the
// comparison is unsigned. Ranges equal the declared values for every enum, so
// a accepted raw always maps to a declared variant.
// ---------------------------------------------------------------------------

impl MeshCombineOperationTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=3.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Join),
            1 => Some(Self::Cut),
            2 => Some(Self::Intersect),
            3 => Some(Self::Merge),
            _ => None,
        }
    }
}

impl MeshCombineAlgorithmTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Legacy),
            1 => Some(Self::Enhanced),
            _ => None,
        }
    }
}

impl MeshConvertMethodTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=2.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Faceted),
            1 => Some(Self::Prismatic),
            2 => Some(Self::Organic),
            _ => None,
        }
    }
}

impl MeshConvertResolutionTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ByAccuracy),
            1 => Some(Self::ByFacetNumber),
            _ => None,
        }
    }
}

impl MeshConvertAccuracyTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=3.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Low),
            1 => Some(Self::Medium),
            2 => Some(Self::High),
            3 => Some(Self::Precise),
            _ => None,
        }
    }
}

impl MeshConvertOperationTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ParametricFeature),
            1 => Some(Self::BaseFeature),
            _ => None,
        }
    }
}

impl MeshGenerateFaceGroupsMethodTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Fast),
            1 => Some(Self::Accurate),
            _ => None,
        }
    }
}

impl MeshPlaneCutTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=2.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Trim),
            1 => Some(Self::SplitBody),
            2 => Some(Self::SplitFaces),
            _ => None,
        }
    }
}

impl MeshPlaneCutFillTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=2.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NoFill),
            1 => Some(Self::Minimal),
            2 => Some(Self::Uniform),
            _ => None,
        }
    }
}

impl MeshReduceMethodTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Adaptive),
            1 => Some(Self::Uniform),
            _ => None,
        }
    }
}

impl MeshReduceTargetTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=2.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::MaximumDeviation),
            1 => Some(Self::Proportion),
            2 => Some(Self::FaceCount),
            _ => None,
        }
    }
}

impl MeshRemeshMethodTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Adaptive),
            1 => Some(Self::Uniform),
            _ => None,
        }
    }
}

impl MeshRemeshTargetTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Density),
            1 => Some(Self::EdgeLength),
            _ => None,
        }
    }
}

impl MeshRepairTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=4.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CloseHoles),
            1 => Some(Self::StitchAndRemove),
            2 => Some(Self::Wrap),
            3 => Some(Self::Rebuild),
            4 => Some(Self::OneTouchFix),
            _ => None,
        }
    }
}

impl MeshRepairRebuildTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=5 — the validator
    /// (0x1806_109d0) accepts all six declared values (§8.1 item 9;
    /// UNCERTAIN-03).
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Fast),
            1 => Some(Self::PreserveSharpEdges),
            2 => Some(Self::Accurate),
            3 => Some(Self::Blocky),
            4 => Some(Self::Adaptive),
            5 => Some(Self::AdaptivePreserveSharpEdges),
            _ => None,
        }
    }
}

impl MeshSeparateTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=1.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Shell),
            1 => Some(Self::FaceGroup),
            _ => None,
        }
    }
}

impl TessellateRefinementTypes {
    /// The enum for a raw ordinal, or `None` outside 0..=3.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::High),
            1 => Some(Self::Medium),
            2 => Some(Self::Low),
            3 => Some(Self::Custom),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// §3.2: the ordinals cross the API boundary and must match exactly.
    #[test]
    fn mesh_units_ordinals() {
        assert_eq!(MeshUnits::Centimeter.to_raw(), 0);
        assert_eq!(MeshUnits::Millimeter.to_raw(), 1);
        assert_eq!(MeshUnits::Meter.to_raw(), 2);
        assert_eq!(MeshUnits::Inch.to_raw(), 3);
        assert_eq!(MeshUnits::Foot.to_raw(), 4);
        assert_eq!(MeshUnits::from_raw(0), Some(MeshUnits::Centimeter));
        assert_eq!(MeshUnits::from_raw(4), Some(MeshUnits::Foot));
        assert_eq!(MeshUnits::from_raw(5), None);
        assert_eq!(MeshUnits::from_raw(-1), None);
    }

    /// §7.1 step 3: centimetre 10, millimetre 1, metre 1000, inch 25.4, foot
    /// 304.8 millimetres per file unit.
    #[test]
    fn mesh_units_factors() {
        assert_eq!(MeshUnits::Centimeter.millimetres_per_unit(), 10.0);
        assert_eq!(MeshUnits::Millimeter.millimetres_per_unit(), 1.0);
        assert_eq!(MeshUnits::Meter.millimetres_per_unit(), 1000.0);
        assert_eq!(MeshUnits::Inch.millimetres_per_unit(), 25.4);
        assert_eq!(MeshUnits::Foot.millimetres_per_unit(), 304.8);
    }

    /// §7.1 step 3: any other integer is treated as millimetres (factor 1), not
    /// rejected.
    #[test]
    fn mesh_units_other_integers_are_millimetres() {
        assert_eq!(MeshUnits::millimetres_per_unit_from_raw(7), 1.0);
        assert_eq!(MeshUnits::millimetres_per_unit_from_raw(-3), 1.0);
        assert_eq!(MeshUnits::millimetres_per_unit_from_raw(99), 1.0);
        assert_eq!(MeshUnits::millimetres_per_unit_from_raw(3), 25.4);
    }

    /// §8.1 item 9: the setter range per enum (unsigned comparison).
    #[test]
    fn setter_ranges() {
        assert!(valid_raw(3, 3).is_some());
        assert!(valid_raw(4, 3).is_none());
        assert!(valid_raw(-1, 3).is_none());
        // Repair rebuild type: all six declared values accepted (0x1806_109d0).
        assert!(valid_raw(5, 5).is_some());
        assert!(valid_raw(6, 5).is_none());
    }

    /// §3.2: the quality options carry explicit values (the LOD exponent).
    #[test]
    fn quality_option_values() {
        assert_eq!(TriangleMeshQualityOptions::LowQuality as i32, 8);
        assert_eq!(TriangleMeshQualityOptions::NormalQuality as i32, 11);
        assert_eq!(TriangleMeshQualityOptions::HighQuality as i32, 13);
        assert_eq!(TriangleMeshQualityOptions::VeryHighQuality as i32, 15);
    }

    /// §8.1 item 9: enum and bool defaults are all zero/false except Convert
    /// accuracy = 1 (Medium), Repair type = 1 (StitchAndRemove) and Tessellate
    /// refinement = 1 (Medium).
    #[test]
    fn input_defaults() {
        assert_eq!(MeshCombineOperationTypes::default() as i32, 0);
        assert_eq!(MeshConvertMethodTypes::default() as i32, 0);
        assert_eq!(MeshConvertResolutionTypes::default() as i32, 0);
        assert_eq!(MeshConvertAccuracyTypes::default() as i32, 1);
        assert_eq!(MeshConvertOperationTypes::default() as i32, 0);
        assert_eq!(MeshGenerateFaceGroupsMethodTypes::default() as i32, 0);
        assert_eq!(MeshPlaneCutTypes::default() as i32, 0);
        assert_eq!(MeshPlaneCutFillTypes::default() as i32, 0);
        assert_eq!(MeshReduceMethodTypes::default() as i32, 0);
        assert_eq!(MeshReduceTargetTypes::default() as i32, 0);
        assert_eq!(MeshRemeshMethodTypes::default() as i32, 0);
        assert_eq!(MeshRemeshTargetTypes::default() as i32, 0);
        assert_eq!(MeshRepairTypes::default() as i32, 1);
        assert_eq!(MeshRepairRebuildTypes::default() as i32, 0);
        assert_eq!(MeshSeparateTypes::default() as i32, 0);
        assert_eq!(TessellateRefinementTypes::default() as i32, 1);
    }
}

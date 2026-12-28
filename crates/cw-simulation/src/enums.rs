//! The 35 enumerations of the simulation API (§20).
//!
//! None of the enums assigns an explicit value, so the ordinals are
//! sequential from 0 in declaration order; those ordinals are the integer values the
//! bindings expose, and [`from_api`](enums-from-api) recovers them.
//!
//! Notes carried over from the reference:
//!
//! * `ForceUnits` starts with `DefaultForceUnit` = 0, a read-only alias for the
//!   document's active force unit; `UnknownForceUnit` is 1.
//! * `PrecheckMessageSeverities`, `SafetyFactorTypes`, `SimulationUnitSystems`,
//!   `SolveDetailsMessageSeverities`, `DisplacementLimitTypes` and `ManufacturingMethods`
//!   have **no Unknown member**, so 0 is a real value.
//! * `StudyTypes` lists only the eight types the API can create or report; studies of
//!   other types (nonlinear static stress, dynamic event) report `UnknownStudyType`.
//! * `LoadTypes` also contains `FlowRateLoadType` (6) and `FlowVelocityLoadType` (7),
//!   which have no API class; no load reports them.
//! * `HealthStatuses` is defined in the simulation API itself, not in the core API.
//! * `CuttingAxes`, `DisplacementAxes`, `DisplacementLimitTypes`,
//!   `GenerativeObjectiveTypes`, `ManufacturingMethods`, `MillingAxes` and
//!   `MillingAxisTypes` are used only by the generative API (excluded) and are kept here
//!   for reference; `StudyTypes::GenerativeStudyType` stays defined because the
//!   in-scope `Studies.add` refuses it on a simulation model.

/// Generates one API enumeration with its declared ordinals and the three conversion
/// members every enum carries (`from_api`, `api_value`, `ALL`).
macro_rules! sim_enum {
    (
        $(
            $(#[$meta:meta])*
            $name:ident {
                $($variant:ident = $value:literal),* $(,)?
            }
        )*
    ) => {
        $(
            $(#[$meta])*
            #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
            #[repr(i32)]
            pub enum $name {
                $($variant = $value,)*
            }
            impl $name {
                /// The value for an API integer; `None` outside the declared ordinals.
                #[must_use]
                pub const fn from_api(v: i32) -> Option<Self> {
                    Some(match v {
                        $($value => Self::$variant,)*
                        _ => return None,
                    })
                }
                /// The numeric value the bindings expose.
                #[must_use]
                pub const fn api_value(self) -> i32 {
                    self as i32
                }
                /// Script identifiers and ordinals from this enumeration.
                pub const BINDINGS:&[(&str,i32)]=&[$((stringify!($variant),$value),)*];
                /// All declared values, in ordinal order.
                pub const ALL: &[$name] = &[$(Self::$variant,)*];
            }
        )*
    };
}

sim_enum! {
    /// Direction modes of an angular global load (§8.2/§8.4).
    AngularGlobalDirectionModes {
        UnknownAngularGlobalDirectionMode = 0,
        NormalAngularGlobalDirectionMode = 1,
        AxisAngularGlobalDirectionMode = 2,
        VectorAngularGlobalDirectionMode = 3,
    }
    /// Result types a baseline-accuracy comparison can use (§6.4).
    BaselineAccuracyResultTypes {
        UnknownBaselineAccuracyResultType = 0,
        VonMisesStressBaselineAccuracyResultType = 1,
        FirstPrincipalStressBaselineAccuracyResultType = 2,
        ThirdPrincipalStressBaselineAccuracyResultType = 3,
        DisplacementBaselineAccuracyResultType = 4,
        TemperatureBaselineAccuracyResultType = 5,
        HeatFluxBaselineAccuracyResultType = 6,
    }
    /// Sub-types of a bolt connector (§10.4).
    BoltConnectorSubTypes {
        UnknownBoltConnectorSubType = 0,
        BoltWithNutSubType = 1,
        ThreadedHoleSubType = 2,
    }
    /// Preload types of a bolt connector (§10.5).
    BoltPreloadTypes {
        UnknownBoltPreloadType = 0,
        AxialBoltPreloadType = 1,
        TorqueBoltPreloadType = 2,
    }
    /// Connector kinds (§10).
    ConnectorTypes {
        UnknownConnectorType = 0,
        RigidBodyConnectorType = 1,
        BoltConnectorType = 2,
    }
    /// Constraint kinds (§7).
    ConstraintTypes {
        UnknownConstraintType = 0,
        FixedConstraintType = 1,
        PrescribedDisplacementConstraintType = 2,
        FrictionlessConstraintType = 3,
        PinConstraintType = 4,
        RemoteConstraintType = 5,
    }
    /// Contact kinds (§9). There is no factory for `FreeContactType`; it is reported
    /// only, e.g. from an auto-generated pair the general settings make free.
    ContactTypes {
        UnknownContactType = 0,
        BondedContactType = 1,
        OffsetBondedContactType = 2,
        SeparationContactType = 3,
        SlidingContactType = 4,
        RoughContactType = 5,
        FreeContactType = 6,
    }
    /// Cutting axes (generative reference only).
    CuttingAxes {
        UnknownCuttingAxis = 0,
        XCuttingAxis = 1,
        YCuttingAxis = 2,
        ZCuttingAxis = 3,
    }
    /// Displacement axes (generative reference only).
    DisplacementAxes {
        UnknownDisplacementAxis = 0,
        XDisplacementAxis = 1,
        YDisplacementAxis = 2,
        ZDisplacementAxis = 3,
    }
    /// Displacement-limit kinds; no Unknown member, 0 is a real value.
    DisplacementLimitTypes {
        NoDisplacementLimitType = 0,
        GlobalDisplacementLimitType = 1,
        LocalDisplacementLimitType = 2,
    }
    /// Element order of the mesh (§6.3).
    ElementOrderTypes {
        UnknownElementOrderType = 0,
        LinearElementOrderType = 1,
        ParabolicElementOrderType = 2,
    }
    /// How the element size is determined (§6.3).
    ElementSizeDeterminationTypes {
        UnknownElementSizeDeterminationType = 0,
        SizeByModelElementSizeDeterminationType = 1,
        AbsoluteElementSizeDeterminationType = 2,
    }
    /// Force units; `DefaultForceUnit` is the read-only alias of the document's active
    /// force unit, `UnknownForceUnit` maps to no unit.
    ForceUnits {
        DefaultForceUnit = 0,
        UnknownForceUnit = 1,
        NewtonForceUnit = 2,
        DyneForceUnit = 3,
        PoundForceUnit = 4,
        OunceForceUnit = 5,
        TonForceUnit = 6,
    }
    /// Generative objective types (generative reference only).
    GenerativeObjectiveTypes {
        UnknownGenerativeObjectiveType = 0,
        MinimizeMassGenerativeObjectiveType = 1,
        MaximizeStiffnessGenerativeObjectiveType = 2,
    }
    /// Health of a feature object (§1.2, §24); defined in the simulation API itself.
    HealthStatuses {
        UnknownHealthStatus = 0,
        UpToDateHealthStatus = 1,
        ExcludedHealthStatus = 2,
        LostReferenceHealthStatus = 3,
        InvalidHealthStatus = 4,
        UnsupportedGeometryHealthStatus = 5,
    }
    /// Load kinds (§8). `FlowRateLoadType` and `FlowVelocityLoadType` have no API class
    /// and no load ever reports them.
    LoadTypes {
        UnknownLoadType = 0,
        PressureLoadType = 1,
        HydrostaticPressureLoadType = 2,
        ForceLoadType = 3,
        MomentLoadType = 4,
        BearingLoadType = 5,
        FlowRateLoadType = 6,
        FlowVelocityLoadType = 7,
        FanAttributeLoadType = 8,
        HeatSinkLoadType = 9,
        GravityLoadType = 10,
        LinearGlobalLoadType = 11,
        AngularGlobalLoadType = 12,
        AppliedTemperatureLoadType = 13,
        ThermalConvectionLoadType = 14,
        RadiationLoadType = 15,
        ThermalInternalHeatLoadType = 16,
        ThermalSurfaceHeatLoadType = 17,
    }
    /// Local mesh control kinds (§12).
    LocalMeshControlTypes {
        UnknownLocalMeshControlType = 0,
        ByEntitiesLocalMeshControlType = 1,
    }
    /// Local mesh size kinds (§12). `MultiplierSizeType` is unsupported by the current
    /// API but legacy documents must round-trip it.
    LocalMeshSizeTypes {
        UnknownLocalMeshSizeType = 0,
        AbsoluteSizeType = 1,
        MultiplierSizeType = 2,
    }
    /// Manufacturing methods; no Unknown member, 0 is a real value.
    ManufacturingMethods {
        UnrestrictedManufacturingMethod = 0,
        AdditiveManufacturingMethod = 1,
        MillingManufacturingMethod = 2,
        CuttingManufacturingMethod = 3,
        DieCastingManufacturingMethod = 4,
    }
    /// Milling axes (generative reference only).
    MillingAxes {
        UnknownMillingAxis = 0,
        XMillingAxis = 1,
        YMillingAxis = 2,
        ZMillingAxis = 3,
    }
    /// Milling axis types (generative reference only).
    MillingAxisTypes {
        UnknownMillingAxisType = 0,
        ThreeAxisMillingType = 1,
        FiveAxisMillingType = 2,
        TwoPointFiveAxisMillingType = 3,
    }
    /// Point-mass position kinds (§11).
    PointMassPositionTypes {
        UnknownPointMassPositionType = 0,
        ReferencePointMassPositionType = 1,
        AbsolutePointMassPositionType = 2,
    }
    /// Point-mass kinds (§11).
    PointMassTypes {
        UnknownPointMassType = 0,
        AutomaticPointMassType = 1,
        ManualPointMassType = 2,
    }
    /// Precheck message severities; no Unknown member, 0 is a real value (§5.5).
    PrecheckMessageSeverities {
        InformationPrecheckMessageSeverity = 0,
        WarningPrecheckMessageSeverity = 1,
        ErrorPrecheckMessageSeverity = 2,
    }
    /// Precheck states (§5.5).
    PrecheckStates {
        UnknownPrecheckState = 0,
        ReadyToSolvePrecheckState = 1,
        ReadyToSolveWithWarningsPrecheckState = 2,
        NotReadyToSolvePrecheckState = 3,
    }
    /// Adaptive-refinement control kinds (§6.4).
    RefinementControlTypes {
        UnknownRefinementControlType = 0,
        NoneRefinementControlType = 1,
        LowRefinementControlType = 2,
        MediumRefinementControlType = 3,
        HighRefinementControlType = 4,
        CustomRefinementControlType = 5,
    }
    /// Rigid-connector kinds (§10.2).
    RigidConnectorTypes {
        UnknownRigidConnectorType = 0,
        RigidRigidConnectorType = 1,
        InterpolationRigidConnectorType = 2,
    }
    /// Safety-factor kinds; no Unknown member, 0 is a real value (§13.2, §5.6).
    SafetyFactorTypes {
        YieldStrengthSafetyFactorType = 0,
        UltimateTensileStrengthSafetyFactorType = 1,
    }
    /// Simulation unit systems; no Unknown member, 0 is a real value (§14.1).
    SimulationUnitSystems {
        MetricSIUnitSystem = 0,
        ImperialUnitSystem = 1,
        CustomUnitSystem = 2,
    }
    /// Solve-details message severities; no Unknown member, 0 is a real value (§5.7).
    SolveDetailsMessageSeverities {
        ErrorSolveDetailsMessageSeverity = 0,
        WarningSolveDetailsMessageSeverity = 1,
        LogSolveDetailsMessageSeverity = 2,
    }
    /// Study display modes.
    StudyDisplayModes {
        UnknownDisplayMode = 0,
        SetupDisplayMode = 1,
        MeshDisplayMode = 2,
        DOFDisplayMode = 3,
        GroupsDisplayMode = 4,
    }
    /// Study mesh states (§5.2).
    StudyMeshStates {
        UnknownMeshState = 0,
        NoMeshState = 1,
        UpToDateMeshState = 2,
        OutOfDateMeshState = 3,
        FailedMeshState = 4,
        MeshingMeshState = 5,
    }
    /// Study result states (§5.2); solving from `UnknownResultState` is rejected.
    StudyResultStates {
        UnknownResultState = 0,
        NoResultState = 1,
        UpToDateResultState = 2,
        OutOfDateResultState = 3,
        FailedResultState = 4,
        SolvingResultState = 5,
        LoadingResultState = 6,
    }
    /// Study types (§4.4). Value 8 stays defined because `Studies.add` refuses it on a
    /// simulation model; UI-only study types report `UnknownStudyType`.
    StudyTypes {
        UnknownStudyType = 0,
        LinearStaticStressStudyType = 1,
        ModalFrequenciesStudyType = 2,
        ElectronicsCoolingStudyType = 3,
        ThermalStudyType = 4,
        ThermalStressStudyType = 5,
        StructuralBucklingStudyType = 6,
        InjectionMoldingStudyType = 7,
        GenerativeStudyType = 8,
    }
    /// Vector-definition kinds (§8.1).
    VectorDefinitionTypes {
        UnknownVectorDefinitionType = 0,
        NormalVectorDefinitionType = 1,
        VectorVectorDefinitionType = 2,
        AnglesVectorDefinitionType = 3,
        ReferenceVectorDefinitionType = 4,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every enum has sequential ordinals from 0 in declaration order (no explicit
    /// values in the header), so `ALL` is in ordinal order and `api_value` round-trips.
    #[test]
    fn ordinals_are_sequential_from_zero() {
        assert_eq!(StudyTypes::ALL.len(), 9);
        for (i, v) in StudyTypes::ALL.iter().enumerate() {
            assert_eq!(
                v.api_value(),
                i as i32,
                "{} ordinal",
                StudyTypes::ALL[i].api_value()
            );
        }
        assert_eq!(LoadTypes::ALL.len(), 18);
        assert_eq!(LoadTypes::ALL[17].api_value(), 17);
        assert_eq!(ContactTypes::ALL.len(), 7);
        assert_eq!(ForceUnits::ALL.len(), 7);
        assert_eq!(HealthStatuses::ALL.len(), 6);
        // 35 enums are declared; count the declared values of a few more.
        assert_eq!(ConstraintTypes::ALL.len(), 6);
        assert_eq!(RefinementControlTypes::ALL.len(), 6);
        assert_eq!(BaselineAccuracyResultTypes::ALL.len(), 7);
        assert_eq!(VectorDefinitionTypes::ALL.len(), 5);
    }

    /// `from_api` recovers the settled integer values and rejects anything else.
    #[test]
    fn from_api_round_trip_and_bounds() {
        assert_eq!(
            StudyTypes::from_api(1),
            Some(StudyTypes::LinearStaticStressStudyType)
        );
        assert_eq!(
            StudyTypes::from_api(8),
            Some(StudyTypes::GenerativeStudyType)
        );
        assert_eq!(StudyTypes::from_api(9), None);
        assert_eq!(StudyTypes::from_api(-1), None);
        assert_eq!(ForceUnits::from_api(0), Some(ForceUnits::DefaultForceUnit));
        assert_eq!(ForceUnits::from_api(6), Some(ForceUnits::TonForceUnit));
        assert_eq!(ForceUnits::from_api(7), None);
        assert_eq!(
            HealthStatuses::from_api(5),
            Some(HealthStatuses::UnsupportedGeometryHealthStatus)
        );
        assert_eq!(HealthStatuses::from_api(6), None);
        assert_eq!(
            LoadTypes::from_api(17),
            Some(LoadTypes::ThermalSurfaceHeatLoadType)
        );
        assert_eq!(LoadTypes::from_api(18), None);
    }

    /// The six enums without an Unknown member start at a real value 0.
    #[test]
    fn enums_without_unknown_start_at_real_zero() {
        assert_eq!(
            DisplacementLimitTypes::NoDisplacementLimitType.api_value(),
            0
        );
        assert_eq!(
            SafetyFactorTypes::YieldStrengthSafetyFactorType.api_value(),
            0
        );
        assert_eq!(SimulationUnitSystems::MetricSIUnitSystem.api_value(), 0);
        assert_eq!(
            SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity.api_value(),
            0
        );
        assert_eq!(
            PrecheckMessageSeverities::InformationPrecheckMessageSeverity.api_value(),
            0
        );
        assert_eq!(
            ManufacturingMethods::UnrestrictedManufacturingMethod.api_value(),
            0
        );
        // And they declare exactly the settled member sets (no Unknown placeholder).
        assert_eq!(DisplacementLimitTypes::ALL.len(), 3);
        assert_eq!(SafetyFactorTypes::ALL.len(), 2);
        assert_eq!(SimulationUnitSystems::ALL.len(), 3);
        assert_eq!(SolveDetailsMessageSeverities::ALL.len(), 3);
        assert_eq!(PrecheckMessageSeverities::ALL.len(), 3);
        assert_eq!(ManufacturingMethods::ALL.len(), 5);
    }

    /// The settled study-type ordinals the rest of the crate keys on.
    #[test]
    fn study_type_ordinals() {
        assert_eq!(StudyTypes::UnknownStudyType.api_value(), 0);
        assert_eq!(StudyTypes::LinearStaticStressStudyType.api_value(), 1);
        assert_eq!(StudyTypes::ModalFrequenciesStudyType.api_value(), 2);
        assert_eq!(StudyTypes::ElectronicsCoolingStudyType.api_value(), 3);
        assert_eq!(StudyTypes::ThermalStudyType.api_value(), 4);
        assert_eq!(StudyTypes::ThermalStressStudyType.api_value(), 5);
        assert_eq!(StudyTypes::StructuralBucklingStudyType.api_value(), 6);
        assert_eq!(StudyTypes::InjectionMoldingStudyType.api_value(), 7);
        assert_eq!(StudyTypes::GenerativeStudyType.api_value(), 8);
    }

    /// Force-unit ordinals, including the Default alias and the Unknown member.
    #[test]
    fn force_unit_ordinals() {
        assert_eq!(ForceUnits::DefaultForceUnit.api_value(), 0);
        assert_eq!(ForceUnits::UnknownForceUnit.api_value(), 1);
        assert_eq!(ForceUnits::NewtonForceUnit.api_value(), 2);
        assert_eq!(ForceUnits::DyneForceUnit.api_value(), 3);
        assert_eq!(ForceUnits::PoundForceUnit.api_value(), 4);
        assert_eq!(ForceUnits::OunceForceUnit.api_value(), 5);
        assert_eq!(ForceUnits::TonForceUnit.api_value(), 6);
    }

    /// Contact ordinals; `FreeContactType` has no factory but is a declared value.
    #[test]
    fn contact_ordinals() {
        assert_eq!(ContactTypes::BondedContactType.api_value(), 1);
        assert_eq!(ContactTypes::OffsetBondedContactType.api_value(), 2);
        assert_eq!(ContactTypes::SeparationContactType.api_value(), 3);
        assert_eq!(ContactTypes::SlidingContactType.api_value(), 4);
        assert_eq!(ContactTypes::RoughContactType.api_value(), 5);
        assert_eq!(ContactTypes::FreeContactType.api_value(), 6);
    }

    /// Health ordinals used by the persistence re-resolution.
    #[test]
    fn health_ordinals() {
        assert_eq!(HealthStatuses::UnknownHealthStatus.api_value(), 0);
        assert_eq!(HealthStatuses::UpToDateHealthStatus.api_value(), 1);
        assert_eq!(HealthStatuses::ExcludedHealthStatus.api_value(), 2);
        assert_eq!(HealthStatuses::LostReferenceHealthStatus.api_value(), 3);
        assert_eq!(HealthStatuses::InvalidHealthStatus.api_value(), 4);
        assert_eq!(
            HealthStatuses::UnsupportedGeometryHealthStatus.api_value(),
            5
        );
    }
}

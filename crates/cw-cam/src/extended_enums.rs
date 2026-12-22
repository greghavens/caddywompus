//! The enumerations of the extended CAM areas (Additive FEA decks, Automated CAM, the Hole
//! Manager and hole machining, hole and pocket recognition, nesting, nest DXF export and print
//! settings), with the API member names and integer values.
//!
//! Values are what a script passes or reads back as integers. Several API members are typed
//! with one of these enums but accept and store any integer (for example
//! [`NestDxfResultLayers`] ids and the bit-flag sets); those members take an `i32` and these
//! enums only name the known values.

use crate::enums::cam_enum;

cam_enum! {
    /// Card type of an Additive FEA deck (`AdditiveFEACard`).
    AdditiveFEACard {
        /// Run title (`*TITL`).
        TitleCard = 0,
        /// STL gap tolerance (`*STOL`).
        STLToleranceCard = 1,
        /// Layers per mesh element (`*PBPA`).
        LayersPerElementCard = 2,
        /// Ambient temperature (`*AMBI`).
        AmbientTemperatureCard = 3,
        /// Final temperature (`*FINT`).
        FinalTemperatureCard = 4,
        /// Build plate z top and bottom (`*DDM!`).
        BuildPlateZBoundsCard = 5,
        /// STL map (`*STLM`).
        STLMapCard = 6,
        /// Convection table (`*CONV`).
        ConvectionCard = 7,
        /// PRM file names (`*PBPF`).
        PRMsCard = 8,
        /// STL file names (`*STLF`).
        STLsCard = 9,
        /// Build plate extension (`*SBXY`).
        BuildPlateXYExtensionCard = 10,
        /// Adaptive mesh levels (`*ADAP`).
        AdaptivityCard = 11,
        /// Analysis type (`*ANTP`).
        AnalysisTypeCard = 12,
        /// Binary thermal output (`*BINA`).
        BinaryOutputCard = 13,
        /// EnSight Gold output (`*ENSI`).
        EnsightOutputCard = 14,
        /// Off-core memory management off (`*NOFC`).
        NoOffCoreCard = 15,
        /// Level-1 on-core memory management (`*OFC1`).
        OnCore1Card = 16,
        /// Coarsening generations (`*PBLR`).
        CoarseningGenerationsCard = 17,
        /// End of deck (`*END`).
        EndCard = 18,
        /// Material properties (`*MATE`).
        MaterialCard = 19,
        /// Laser path for PRM generation (`*LSRP`).
        LaserPathGenerationCard = 20,
        /// Transient time-step control (`*TRAN`).
        TransientCard = 21,
        /// Property scaling of quiet and powder elements (`*DDM1`).
        PropertyScalingCard = 22,
        /// Powder type (`*PTYP`).
        PowderTypeCard = 23,
        /// Fine layers kept below the deposit (`*ADP1`).
        FineLayerCountCard = 24,
        /// Automatic time stepping (`*TAUT`).
        AutomaticTimingCard = 25,
        /// Disk check (`*IOBN`).
        DiskCheckCard = 26,
        /// Goldak heat source (`*GOLD`).
        GoldakCard = 27,
        /// Powder modelling (`*DDMP`).
        PowderCard = 28,
        /// Automatic meshing (`*AUTM`).
        AutomaticMeshingCard = 29,
        /// Substrate y-side symmetry (`*PBSY`).
        PowderBedYSymmetryCard = 30,
        /// Newer PRM generation method (`*NAPL`).
        NewPRMGenerationMethodCard = 31,
        /// Initial temperature (`*INIT`).
        InitialTemperatureCard = 32,
        /// Evaporation temperature (`*EVAP`).
        EvaporationTemperatureCard = 33,
        /// Newton-Raphson relaxation (`*RELA`).
        RelaxationCard = 34,
        /// Output write frequency (`*OWFC`).
        OutputFileFrequencyCard = 35,
        /// Newton-Raphson convergence (`*SOLU`).
        SolutionParametersCard = 36,
        /// Mechanical relaxation (`*RELM`).
        MechanicalRelaxationCard = 37,
        /// Warp magnification (`*WARP`).
        WarpCard = 38,
        /// Maximum triangle refinement levels (`*MAXR`).
        MaxRefinementLevelCard = 39,
        /// Index into the STLs card (`*ISTL`).
        STLIndexCard = 40,
        /// Time-increment offset (`*IOFF`).
        IncrementOffsetCard = 41,
        /// Warp input (`*INPU`).
        WarpInputCard = 42,
        /// Result compression (`*PZPD`).
        PanzipCard = 43,
        /// Include a file (`*INCL`).
        IncludeCard = 44,
    }
}

cam_enum! {
    /// Built-in material preset of a material card (`AdditiveFEAMaterial`).
    AdditiveFEAMaterial {
        /// AISI 4340 alloy steel.
        AISI4340AlloySteel = 0,
        /// AlSi10Mg.
        AlSi10Mg = 1,
        /// Cobalt chrome.
        CobaltChrome = 2,
        /// Inconel 625.
        Inconel625 = 3,
        /// Inconel 718.
        Inconel718 = 4,
        /// Inconel 718 Plus.
        Inconel718Plus = 5,
        /// SAE 304.
        SAE304 = 6,
        /// Stainless steel 17-4 PH.
        StainlessSteel174PH = 7,
        /// Stainless steel 316.
        StainlessSteel316 = 8,
        /// Ti-6Al-4V.
        Ti6Al4V = 9,
    }
}

cam_enum! {
    /// Analysis type carried by an `*ANTP` card (`AdditiveFEAAnalysisType`).
    AdditiveFEAAnalysisType {
        /// Transient conduction.
        Thermal = 2,
        /// Quasi-static mechanical.
        Mechanical = 4,
        /// Both in one operation.
        ThermoMechanical = 24,
    }
}

cam_enum! {
    /// What generating an Additive FEA operation produces (`AdditiveFEAGenerationType`).
    AdditiveFEAGenerationType {
        /// Mesh preview only.
        MeshPreCheck = 0,
        /// A process parameter (PRM) file.
        PRM = 1,
        /// The full simulation.
        Result = 2,
    }
}

cam_enum! {
    /// Role of an STL in an `*STLM` row (`AdditiveFEASTLConfiguration`).
    AdditiveFEASTLConfiguration {
        /// A part.
        Part = 1,
        /// A custom build plate.
        BuildPlate = 2,
        /// A support.
        Support = 3,
        /// A ghost body.
        Ghost = 4,
    }
}

cam_enum! {
    /// Powder modelling of a `*PTYP` card (`AdditiveFEAPowderType`).
    AdditiveFEAPowderType {
        /// Default scaling factors.
        Automatic = 0,
        /// Custom scaling factors.
        Scaled = 1,
        /// Fully custom properties.
        Custom = 2,
    }
}

cam_enum! {
    /// Kind of a machining-plan feature (`MachiningPlanFeatureTypes`).
    MachiningPlanFeatureTypes {
        /// A pocket.
        PocketMachiningPlanFeatureType = 0,
        /// A hole group.
        HoleGroupMachiningPlanFeatureType = 1,
    }
}

cam_enum! {
    /// How pockets are planned (`MachiningPlanGenerationMethod`).
    MachiningPlanGenerationMethod {
        /// Rule based.
        HeuristicMachiningPlanGenerationMethod = 0,
        /// Learned operation selection.
        MachineLearningMachiningPlanGenerationMethod = 1,
        /// Feature templates.
        TemplatesMachiningPlanGenerationMethod = 2,
    }
}

cam_enum! {
    /// Kind of a planned operation (`PlannedOperationTypes`).
    PlannedOperationTypes {
        /// Facing.
        FacePlannedOperationType = 0,
        /// Roughing.
        RoughPlannedOperationType = 1,
        /// Rest roughing.
        RestRoughPlannedOperationType = 2,
        /// Semi-finishing.
        SemiFinishPlannedOperationType = 3,
        /// Taper roughing.
        TaperRoughPlannedOperationType = 4,
        /// Wall finishing.
        FinishWallsPlannedOperationType = 5,
        /// Floor finishing.
        FinishFloorPlannedOperationType = 6,
        /// Fillet finishing.
        FinishFilletPlannedOperationType = 7,
        /// Chamfering.
        ChamferPlannedOperationType = 8,
        /// Hole-group machining.
        HoleGroupPlannedOperationType = 9,
    }
}

cam_enum! {
    /// Kind of a process step (`ProcessPlanStepTypes`).
    ProcessPlanStepTypes {
        /// Milling.
        MillingAutomatedCAMProcessStep = 0,
        /// Hole-group machining.
        HoleGroupAutomatedCAMProcessStep = 1,
    }
}

cam_enum! {
    /// Which bodies the Hole Manager recognises in (`HoleManagerModelSelections`).
    HoleManagerModelSelections {
        /// The models of every setup.
        HoleManagerModelSelectionSetupModels = 0,
        /// An explicit body list (empty means no bodies).
        HoleManagerModelSelectionSelectedModels = 1,
        /// Every body of the manufacturing model.
        HoleManagerModelSelectionAllModels = 2,
    }
}

cam_enum! {
    /// Machining action of a Hole Manager group (`HoleManagerGroupActions`).
    HoleManagerGroupActions {
        /// A hole template is assigned.
        HoleManagerGroupActionHoleTemplate = 0,
        /// The automatic simple-drill workflow.
        HoleManagerGroupActionSimpleDrill = 1,
        /// Machined manually by the user.
        HoleManagerGroupActionManual = 2,
    }
}

cam_enum! {
    /// Machining status of a hole or group (`HoleMachiningStatuses`).
    HoleMachiningStatuses {
        /// Machined.
        HoleMachiningStatusMachined = 0,
        /// Approved by the user.
        HoleMachiningStatusUserApproved = 1,
        /// Has machining issues.
        HoleMachiningStatusIssues = 2,
        /// Not machined.
        HoleMachiningStatusUnmachined = 3,
    }
}

cam_enum! {
    /// The issue behind an Issues status (`MachiningStatusIssues`).
    MachiningStatusIssues {
        /// No issue.
        MachiningStatusIssueNone = 0,
        /// A targeting toolpath was deleted.
        MachiningStatusIssueDeletedToolpath = 1,
        /// A targeting toolpath has a generation error.
        MachiningStatusIssueHasError = 2,
        /// A targeting toolpath is out of date.
        MachiningStatusIssueOutOfDate = 3,
        /// A targeting toolpath was edited after it was assigned.
        MachiningStatusIssueInvalidated = 4,
        /// A drilling toolpath targets the hole but does not cut it.
        MachiningStatusIssueHoleUnmachined = 5,
        /// A drilling toolpath cuts the hole only partly.
        MachiningStatusIssuePartiallyMachined = 6,
        /// A targeting toolpath is empty.
        MachiningStatusIssueToolpathEmpty = 7,
        /// Double-sided template with only one side machined.
        MachiningStatusIssueMachinedOneSideOnly = 8,
    }
}

cam_enum! {
    /// Order of the operations hole machining creates (`HoleMachiningOrganizeOperations`).
    HoleMachiningOrganizeOperations {
        /// Fewest tool changes.
        HoleMachiningOrganizeOperationsMinimizeToolChanges = 0,
        /// Group by group.
        HoleMachiningOrganizeOperationsGroupBySize = 1,
    }
}

cam_enum! {
    /// What hole machining does with a hole (`HoleMachiningUserActions`).
    HoleMachiningUserActions {
        /// Take no action.
        HoleMachiningUserActionIgnore = 0,
        /// Machine it.
        HoleMachiningUserActionMachine = 1,
        /// Remove its toolpaths and re-apply the template.
        HoleMachiningUserActionReapply = 2,
        /// Remove the toolpaths that machine it.
        HoleMachiningUserActionRemove = 3,
        /// Group level only: the holes have different actions.
        HoleMachiningUserActionMixed = 4,
        /// Machine side 1 of a double-sided template.
        HoleMachiningUserActionMachineSide1 = 5,
        /// Machine side 2 of a double-sided template.
        HoleMachiningUserActionMachineSide2 = 6,
        /// Machine both sides of a double-sided template.
        HoleMachiningUserActionMachineBoth = 7,
    }
}

cam_enum! {
    /// Primary machining mode of hole machining (`HoleMachiningTypes`).
    HoleMachiningTypes {
        /// Three-axis.
        HoleMachiningTypeThreeAxis = 0,
        /// Four-axis.
        HoleMachiningTypeFourAxis = 1,
        /// Five-axis.
        HoleMachiningTypeFiveAxis = 2,
    }
}

cam_enum! {
    /// Rotary axis direction of four-axis hole machining (`RotaryAxisOrientationModes`).
    RotaryAxisOrientationModes {
        /// The model orientation.
        RotaryAxisOrientationModeModelOrientation = 0,
        /// The setup X axis.
        RotaryAxisOrientationModeSetupXAxis = 1,
        /// The setup Y axis.
        RotaryAxisOrientationModeSetupYAxis = 2,
        /// The setup Z axis.
        RotaryAxisOrientationModeSetupZAxis = 3,
        /// A user-selected axis.
        RotaryAxisOrientationModeRotaryAxis = 4,
    }
}

cam_enum! {
    /// Rotary axis origin of four-axis hole machining (`RotaryAxisOriginModes`).
    RotaryAxisOriginModes {
        /// The setup WCS.
        RotaryAxisOriginModeSetupWcs = 0,
        /// The model origin.
        RotaryAxisOriginModeModelOrigin = 1,
        /// A selected point.
        RotaryAxisOriginModeSelectedPoint = 2,
    }
}

cam_enum! {
    /// Geometry of a hole segment (`HoleSegmentType`).
    HoleSegmentType {
        /// Cylinder.
        HoleSegmentTypeCylinder = 0,
        /// Cone.
        HoleSegmentTypeCone = 1,
        /// Flat, perpendicular to the axis.
        HoleSegmentTypeFlat = 2,
        /// Torus.
        HoleSegmentTypeTorus = 3,
    }
}

cam_enum! {
    /// Bottom of a recognised pocket (`RecognizedPocketBottomType`).
    RecognizedPocketBottomType {
        /// Flat floor.
        RecognizedPocketBottomTypeFlat = 0,
        /// Open bottom.
        RecognizedPocketBottomTypeThrough = 1,
        /// Chamfered floor.
        RecognizedPocketBottomTypeChamfer = 2,
        /// Filleted floor.
        RecognizedPocketBottomTypeFillet = 3,
        /// Anything else.
        RecognizedPocketBottomTypeOther = 4,
    }
}

cam_enum! {
    /// Nesting algorithm (`NestAlgorithms`).
    NestAlgorithms {
        /// True shape.
        DefaultNestAlgorithm = 0,
        /// Bounding box.
        RectangularNestAlgorithm = 1,
    }
}

cam_enum! {
    /// How packagings are used (`NestPackagingUsageRules`).
    NestPackagingUsageRules {
        /// In list order.
        AsListedNestPackagingUsageRule = 0,
        /// Best mix.
        BestMixNestPackagingUsageRule = 1,
        /// Best size.
        BestSizeNestPackagingUsageRule = 2,
    }
}

cam_enum! {
    /// Sheet corner nesting starts from (`NestCornerPositions`).
    NestCornerPositions {
        /// Lower left.
        LowerLeftNestCornerPosition = 0,
        /// Lower right.
        LowerRightNestCornerPosition = 1,
        /// Upper left.
        UpperLeftNestCornerPosition = 2,
        /// Upper right.
        UpperRightNestCornerPosition = 3,
    }
}

cam_enum! {
    /// What nesting minimises (`NestRequestedMinimizations`).
    NestRequestedMinimizations {
        /// Used length.
        MinimizeLengthNestRequestedMinimization = 0,
        /// Used width.
        MinimizeWidthNestRequestedMinimization = 1,
        /// Used area.
        MinimizeLengthAndWidthNestRequestedMinimization = 2,
    }
}

cam_enum! {
    /// Geometry-check bit flags of the nest DXF translation (`NestDxfGeometryCheckFeatures`).
    NestDxfGeometryCheckFeatures {
        /// No extra checks.
        NoGeometryCheckingNestDxfGeometryCheckFeature = 0,
        /// Drop point entities.
        IgnorePointsNestDxfGeometryCheckFeature = 1,
        /// Remove existing lead-in lines.
        StripLeadInNestDxfGeometryCheckFeature = 2,
        /// Layers are line styles.
        LayerToLineStyleNestDxfGeometryCheckFeature = 4,
        /// Everything except text on layer 0.
        FlattenNonTextLayersNestDxfGeometryCheckFeature = 8,
        /// Drop text.
        NoTextNestDxfGeometryCheckFeature = 16,
        /// Drop small shapes.
        SmallShapeRemovalNestDxfGeometryCheckFeature = 32,
        /// No connectivity pass.
        DisableConnectivityNestDxfGeometryCheckFeature = 64,
        /// No depth pass.
        DisableDepthNestDxfGeometryCheckFeature = 128,
        /// No form feature in APT source.
        DisableFormFeatureNestDxfGeometryCheckFeature = 256,
        /// Sewing-machine format.
        SewingMachineNestDxfGeometryCheckFeature = 512,
        /// Suppress warnings.
        DisableWarningsNestDxfGeometryCheckFeature = 1024,
        /// Accept Pro/E-style IGES flat patterns.
        ProEIgesSupportNestDxfGeometryCheckFeature = 2048,
        /// No connection across layers.
        StrictConnectivityNestDxfGeometryCheckFeature = 4096,
        /// Swap pen colours and layers.
        LayerToPenNestDxfGeometryCheckFeature = 8192,
        /// Pro/E bend lines.
        ProEBendLinesNestDxfGeometryCheckFeature = 16384,
        /// Strict depth.
        StrictDepthNestDxfGeometryCheckFeature = 32768,
        /// No offsets in back plots.
        DisableBackplotOffsetNestDxfGeometryCheckFeature = 65536,
        /// Keep splinear values.
        SplinearRetentionNestDxfGeometryCheckFeature = 131072,
        /// IGES layers.
        EnableIgesLayersNestDxfGeometryCheckFeature = 262144,
        /// Keep points outside the shape.
        KeepExternalPointsNestDxfGeometryCheckFeature = 524288,
        /// Connectivity only in lead-in areas.
        LeadInConnectivityOnlyNestDxfGeometryCheckFeature = 1048576,
        /// Upper-case all text.
        ForceUpperCaseNestDxfGeometryCheckFeature = 2097152,
        /// Use attributes.
        UseAttributesNestDxfGeometryCheckFeature = 4194304,
        /// Stop when a contour closes.
        StopOnClosureNestDxfGeometryCheckFeature = 8388608,
        /// Input holds several shapes.
        ExpectMultiplePartsNestDxfGeometryCheckFeature = 16777216,
        /// Connectivity per shape group.
        GroupConnectivityNestDxfGeometryCheckFeature = 33554432,
        /// Depth per shape group.
        GroupDepthNestDxfGeometryCheckFeature = 67108864,
        /// Force output onto the nesting layer.
        ForceNestingNestDxfGeometryCheckFeature = 134217728,
        /// Force all colours to black.
        ForceBlackNestDxfGeometryCheckFeature = 268435456,
    }
}

cam_enum! {
    /// Translation bit flags of the nest DXF export (`NestDxfTranslationFlags`).
    NestDxfTranslationFlags {
        /// Defaults.
        DefaultNestDxfTranslationFlag = 0,
        /// No spline compression.
        DisableSplineCompressionNestDxfTranslationFlag = 1,
        /// Automatic tooling.
        AutomaticToolingNestDxfTranslationFlag = 2,
        /// Mirror.
        MirrorNestDxfTranslationFlag = 4,
        /// Compression.
        CompressionNestDxfTranslationFlag = 8,
    }
}

cam_enum! {
    /// Smoothing of the nest DXF export (`NestDxfGeometrySmoothingFeatures`).
    NestDxfGeometrySmoothingFeatures {
        /// No smoothing.
        NoSmoothingNestDxfGeometrySmoothingFeature = 0,
    }
}

cam_enum! {
    /// Result layer of a nest DXF (`NestDxfResultLayers`); any other integer is a custom id.
    NestDxfResultLayers {
        /// Automatic.
        AutomaticNestDxfResultLayer = 0,
        /// Nest outlines.
        NestNestDxfResultLayer = 1,
        /// Tabs.
        TabsNestDxfResultLayer = 2,
        /// Etch box.
        EtchBoxNestDxfResultLayer = 3,
        /// Etching data.
        EtchingDataNestDxfResultLayer = 4,
        /// Non-nestable geometry.
        NonNestableNestDxfResultLayer = 5,
        /// Extra geometry.
        ExtraNestDxfResultLayer = 6,
        /// Lead-outs.
        LeadOutNestDxfResultLayer = 7,
        /// Lead-ins.
        LeadInNestDxfResultLayer = 8,
        /// Line strings.
        LineStringNestDxfResultLayer = 9,
        /// Grid strings.
        GridStringNestDxfResultLayer = 10,
        /// Auto-nibble.
        AutoNibbleNestDxfResultLayer = 11,
        /// Auto-bridge.
        AutoBridgeNestDxfResultLayer = 12,
        /// Grain direction.
        GrainNestDxfResultLayer = 14,
        /// Junk, removed during processing.
        JunkNestDxfResultLayer = 15,
        /// Ignored.
        IgnoreNestDxfResultLayer = 251,
    }
}

cam_enum! {
    /// Table kind of a print setting (`PrintSettingItemTypes`).
    PrintSettingItemTypes {
        /// General parameters.
        GENERAL = 0,
        /// Exporter parameters.
        EXPORTER = 1,
    }
}

cam_enum! {
    /// Where a CAM library lives (`LibraryLocations`).
    LibraryLocations {
        /// The local library.
        LocalLibraryLocation = 0,
        /// The cloud library (nothing local resolves here).
        CloudLibraryLocation = 1,
        /// A network library.
        NetworkLibraryLocation = 2,
        /// The online samples.
        OnlineSamplesLibraryLocation = 3,
        /// Outside the library.
        ExternalLibraryLocation = 4,
        /// The installed system library.
        Fusion360LibraryLocation = 5,
        /// A hub library (nothing local resolves here).
        HubLibraryLocation = 6,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_and_values_match_the_api() {
        assert_eq!(AdditiveFEACard::ALL.len(), 45);
        assert_eq!(AdditiveFEACard::IncludeCard.value(), 44);
        assert_eq!(AdditiveFEAAnalysisType::ThermoMechanical.value(), 24);
        assert_eq!(AdditiveFEAAnalysisType::from_value(3), None);
        assert_eq!(AdditiveFEASTLConfiguration::from_value(0), None);
        assert_eq!(PlannedOperationTypes::ALL.len(), 10);
        assert_eq!(MachiningStatusIssues::ALL.len(), 9);
        assert_eq!(HoleMachiningUserActions::ALL.len(), 8);
        assert_eq!(NestDxfGeometryCheckFeatures::ALL.len(), 30);
        assert_eq!(
            NestDxfGeometryCheckFeatures::ForceBlackNestDxfGeometryCheckFeature.value(),
            1 << 28
        );
        assert_eq!(NestDxfResultLayers::from_value(13), None);
        assert_eq!(
            NestDxfResultLayers::from_value(251),
            Some(NestDxfResultLayers::IgnoreNestDxfResultLayer)
        );
        assert_eq!(LibraryLocations::HubLibraryLocation.value(), 6);
        assert_eq!(PrintSettingItemTypes::EXPORTER.name(), "EXPORTER");
    }

    #[test]
    fn every_enum_round_trips() {
        macro_rules! rt {
            ($($e:ident),+) => {$(
                for v in $e::ALL {
                    assert_eq!($e::from_value(v.value()), Some(*v));
                }
            )+};
        }
        rt!(
            AdditiveFEACard,
            AdditiveFEAMaterial,
            AdditiveFEAAnalysisType,
            AdditiveFEAGenerationType,
            AdditiveFEASTLConfiguration,
            AdditiveFEAPowderType,
            MachiningPlanFeatureTypes,
            MachiningPlanGenerationMethod,
            PlannedOperationTypes,
            ProcessPlanStepTypes,
            HoleManagerModelSelections,
            HoleManagerGroupActions,
            HoleMachiningStatuses,
            MachiningStatusIssues,
            HoleMachiningOrganizeOperations,
            HoleMachiningUserActions,
            HoleMachiningTypes,
            RotaryAxisOrientationModes,
            RotaryAxisOriginModes,
            HoleSegmentType,
            RecognizedPocketBottomType,
            NestAlgorithms,
            NestPackagingUsageRules,
            NestCornerPositions,
            NestRequestedMinimizations,
            NestDxfGeometryCheckFeatures,
            NestDxfTranslationFlags,
            NestDxfGeometrySmoothingFeatures,
            NestDxfResultLayers,
            PrintSettingItemTypes,
            LibraryLocations
        );
    }
}

//! The enumerations of this area with their API ordinals and API spellings.
//!
//! Every enumeration converts to and from its integer value (`value` / `from_value`) and
//! reports the API spelling of each value (`api_name`), so bindings and the differential
//! harness can round-trip them. Enumerations without explicit initializers count from 0;
//! `CustomGraphicsBillBoardStyles` starts at 1. The feature health enumeration is shared with
//! the feature layer (`cw_features::FeatureHealthState`).

pub use cw_features::FeatureHealthState;

macro_rules! api_enum {
    (
        $(#[$meta:meta])*
        $name:ident, $api:literal {
            $($(#[$vmeta:meta])* $variant:ident = $value:literal => $vapi:literal,)+
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        #[repr(i32)]
        pub enum $name {
            $($(#[$vmeta])* #[doc = concat!("`", $vapi, "` (", stringify!($value), ").")] $variant = $value,)+
        }

        impl $name {
            /// Every value in ordinal order.
            pub const ALL: &'static [$name] = &[$($name::$variant,)+];

            /// The API name of the enumeration type.
            pub const API_TYPE_NAME: &'static str = $api;

            /// The integer value.
            #[must_use]
            pub const fn value(self) -> i32 {
                self as i32
            }

            /// The value with this integer, if any.
            #[must_use]
            pub const fn from_value(value: i32) -> Option<Self> {
                match value {
                    $($value => Some($name::$variant),)+
                    _ => None,
                }
            }

            /// The API spelling of this value.
            #[must_use]
            pub const fn api_name(self) -> &'static str {
                match self {
                    $($name::$variant => $vapi,)+
                }
            }
        }
    };
}

api_enum! {
    /// Kind of an animation action (`AnimationActionTypes`); `None` means "all kinds" in
    /// filters.
    AnimationActionType, "AnimationActionTypes" {
        None = 0 => "NoneAnimationActionType",
        View = 1 => "ViewAnimationActionType",
        Visibility = 2 => "VisibilityAnimationActionType",
        Move = 3 => "MoveAnimationActionType",
        Rotation = 4 => "RotationAnimationActionType",
    }
}

api_enum! {
    /// Placement priority of an arranged component.
    ArrangePriority, "ArrangePriorities" {
        VeryLow = 0 => "VeryLowArrangePriority",
        Low = 1 => "LowArrangePriority",
        Medium = 2 => "MediumArrangePriority",
        High = 3 => "HighArrangePriority",
        VeryHigh = 4 => "VeryHighArrangePriority",
    }
}

api_enum! {
    /// Rotations the 2D arrange solvers may apply to a component.
    ArrangeRotationType, "ArrangeRotationTypes" {
        Global = 0 => "GlobalArrangeRotationType",
        AllRotations = 1 => "AllRotationsArrangeRotationType",
        NoRotation = 2 => "NoneArrangeRotationType",
        Only180 = 3 => "Only180ArrangeRotationType",
        Only90And270 = 4 => "Only90And270ArrangeRotationType",
    }
}

api_enum! {
    /// The arrange solver.
    ArrangeSolverType, "ArrangeSolverTypes" {
        TrueShape2D = 0 => "Arrange2DTrueShapeSolverType",
        Rectangular2D = 1 => "Arrange2DRectangularSolverType",
        Box3D = 2 => "Arrange3DSolverType",
    }
}

api_enum! {
    /// Camera projection (`core::CameraTypes`).
    CameraType, "CameraTypes" {
        Orthographic = 0 => "OrthographicCameraType",
        Perspective = 1 => "PerspectiveCameraType",
        PerspectiveWithOrthoFaces = 2 => "PerspectiveWithOrthoFacesCameraType",
    }
}

api_enum! {
    /// How billboarded custom graphics face the viewer.
    BillBoardStyle, "CustomGraphicsBillBoardStyles" {
        Screen = 1 => "ScreenBillBoardStyle",
        Axial = 2 => "AxialBillBoardStyle",
        RightReading = 3 => "RightReadingBillBoardStyle",
    }
}

api_enum! {
    /// Face culling of custom graphics.
    CullMode, "CustomGraphicsCullModes" {
        Front = 0 => "CustomGraphicsCullFront",
        Back = 1 => "CustomGraphicsCullBack",
        NoCulling = 2 => "CustomGraphicsCullNone",
    }
}

api_enum! {
    /// How a custom-graphics point set draws its points.
    PointType, "CustomGraphicsPointTypes" {
        UserDefined = 0 => "UserDefinedCustomGraphicsPointType",
        PointCloud = 1 => "PointCloudCustomGraphicsPointType",
    }
}

api_enum! {
    /// Timing of a manual explode.
    ExplosionType, "ExplosionTypes" {
        OneStep = 0 => "OneStepExplosionType",
        Sequential = 1 => "SequentialExplosionType",
    }
}

api_enum! {
    /// Hole kind of a hole note or imported hole dimension.
    HoleType, "HoleTypes" {
        Simple = 0 => "SimpleHoleType",
        Counterbore = 1 => "CounterboreHoleType",
        Countersink = 2 => "CountersinkHoleType",
    }
}

api_enum! {
    /// Horizontal text alignment (`core::HorizontalAlignments`).
    HorizontalAlignment, "HorizontalAlignments" {
        Left = 0 => "LeftHorizontalAlignment",
        Center = 1 => "CenterHorizontalAlignment",
        Right = 2 => "RightHorizontalAlignment",
    }
}

api_enum! {
    /// Plane on which a leader-line note is laid out.
    LeaderLineNotePlaneType, "LeaderLineNotePlaneTypes" {
        Unknown = 0 => "UnknownLeaderLineNotePlaneType",
        NormalToFace = 1 => "NormalToFaceLeaderLineNotePlaneType",
        NormalToCustomFace = 2 => "NormalToCustomFaceLeaderLineNotePlaneType",
        NormalToCircularEdge = 3 => "NormalToCircularEdgeLeaderLineNotePlaneType",
        AxisCylinderAndCone = 4 => "AxisCylinderAndConeLeaderLineNotePlaneType",
        PrincipalXY = 5 => "PrincipalXYLeaderLineNotePlaneType",
        PrincipalYZ = 6 => "PrincipalYZLeaderLineNotePlaneType",
        PrincipalZX = 7 => "PrincipalZXLeaderLineNotePlaneType",
    }
}

api_enum! {
    /// Emission distribution of a photometric light.
    LightDistributionType, "LightDistributionTypes" {
        Uniform = 0 => "UniformLightDistributionType",
        Diffuse = 1 => "DiffuseLightDistributionType",
        Spot = 2 => "SpotLightDistributionType",
        Web = 3 => "WebLightDistributionType",
    }
}

api_enum! {
    /// Emitter shape of a photometric light.
    LightShapeType, "LightShapeTypes" {
        Point = 0 => "PointLightShapeType",
        Line = 1 => "LineLightShapeType",
        Disc = 2 => "DiscLightShapeType",
        Rectangle = 3 => "RectangleLightShapeType",
        Sphere = 4 => "SphereLightShapeType",
        Cylinder = 5 => "CylinderLightShapeType",
    }
}

api_enum! {
    /// Kind of a scene light as the API reports it.
    LightType, "LightTypes" {
        Point = 0 => "PointLightType",
        Directional = 1 => "DirectionalLightType",
        Spot = 2 => "SpotLightType",
        Photometric = 3 => "PhotometricLightType",
    }
}

api_enum! {
    /// Dash pattern of custom-graphics lines and curves.
    LineStylePattern, "LineStylePatterns" {
        Continuous = 0 => "continuousLineStylePattern",
        Center = 1 => "centerLineStylePattern",
        Dashed = 2 => "dashedLineStylePattern",
        Dot = 3 => "dotLineStylePattern",
        Hidden = 4 => "hiddenLineStylePattern",
        Phantom = 5 => "phantomLineStylePattern",
        Tracks = 6 => "tracksLineStylePattern",
        Zigzag = 7 => "zigzagLineStylePattern",
    }
}

api_enum! {
    /// State of a queued local render.
    LocalRenderState, "LocalRenderStates" {
        Queued = 0 => "QueuedLocalRenderState",
        Processing = 1 => "ProcessingLocalRenderState",
        Finished = 2 => "FinishedLocalRenderState",
        Failed = 3 => "FailedLocalRenderState",
    }
}

api_enum! {
    /// Whether a photometric light's colour comes from a temperature or an RGB value.
    PhotometricColorMode, "PhotometricColorModes" {
        Kelvin = 0 => "KelvinPhotometricColorMode",
        Rgb = 1 => "RGBPhotometricColorMode",
    }
}

api_enum! {
    /// Lamp colour presets of a photometric light.
    PhotometricColorPreset, "PhotometricColorPresets" {
        Custom = 0 => "CustomPhotometricColorPreset",
        HalogenWarm = 1 => "HalogenWarmPhotometricColorPreset",
        Halogen = 2 => "HalogenPhotometricColorPreset",
        HalogenCool = 3 => "HalogenCoolPhotometricColorPreset",
        Incandescent = 4 => "IncandescentPhotometricColorPreset",
        FluorescentWarmWhite = 5 => "FluorescentWarmWhitePhotometricColorPreset",
        FluorescentCoolWhite = 6 => "FluorescentCoolWhitePhotometricColorPreset",
        FluorescentWhite = 7 => "FluorescentWhitePhotometricColorPreset",
        FluorescentDaylight = 8 => "FluorescentDaylightPhotometricColorPreset",
        FluorescentLightWhite = 9 => "FluorescentLightWhitePhotometricColorPreset",
        CeramicWarm = 10 => "CeramicWarmPhotometricColorPreset",
        CeramicCool = 11 => "CeramicCoolPhotometricColorPreset",
        QuartzWarm = 12 => "QuartzWarmPhotometricColorPreset",
        Quartz = 13 => "QuartzPhotometricColorPreset",
        QuartzCool = 14 => "QuartzCoolPhotometricColorPreset",
        Mercury = 15 => "MercuryPhotometricColorPreset",
        Xenon = 16 => "XenonPhotometricColorPreset",
        HighPressureSodium = 17 => "HighPressureSodiumPhotometricColorPreset",
        LowPressureSodium = 18 => "LowPressureSodiumPhotometricColorPreset",
        D65 = 19 => "D65PhotometricColorPreset",
        D50 = 20 => "D50PhotometricColorPreset",
    }
}

api_enum! {
    /// Dimming colour shift of a photometric light.
    PhotometricColorShift, "PhotometricColorShifts" {
        NoShift = 0 => "NonePhotometricColorShift",
        Incandescent = 1 => "IncandescentPhotometricColorShift",
    }
}

api_enum! {
    /// Unit of a photometric light's intensity number.
    PhotometricIntensityUnit, "PhotometricIntensityUnits" {
        Candela = 0 => "CandelaPhotometricIntensityUnit",
        Lumen = 1 => "LumenPhotometricIntensityUnit",
        Lux = 2 => "LuxPhotometricIntensityUnit",
        Watt = 3 => "WattPhotometricIntensityUnit",
    }
}

api_enum! {
    /// Angle relation of an imported angular dimension.
    PmiAngleRelatorType, "PMIAngleRelatorTypes" {
        Invalid = 0 => "InvalidPMIAngleRelatorType",
        Equal = 1 => "EqualPMIAngleRelatorType",
        Large = 2 => "LargePMIAngleRelatorType",
        Small = 3 => "SmallPMIAngleRelatorType",
    }
}

api_enum! {
    /// Modifier of a datum reference.
    PmiDatumModifierType, "PMIDatumModifierTypes" {
        FreeState = 0 => "FreeStatePMIDatumModifierType",
        Basic = 1 => "BasicPMIDatumModifierType",
        Translation = 2 => "TranslationPMIDatumModifierType",
        LeastMaterialRequirement = 3 => "LeastMaterialRequirementPMIDatumModifierType",
        MaximumMaterialRequirement = 4 => "MaximumMaterialRequirementPMIDatumModifierType",
        Point = 5 => "PointPMIDatumModifierType",
        Line = 6 => "LinePMIDatumModifierType",
        Plane = 7 => "PlanePMIDatumModifierType",
        Orientation = 8 => "OrientationPMIDatumModifierType",
        AnyCrossSection = 9 => "AnyCrossSectionPMIDatumModifierType",
        AnyLongitudinalSection = 10 => "AnyLongitudinalSectionPMIDatumModifierType",
        ContactingFeature = 11 => "ContactingFeaturePMIDatumModifierType",
        DistancingVariable = 12 => "DistancingVariablePMIDatumModifierType",
        DegreeOfFreedomConstraintX = 13 => "DegreeOfFreedomConstraintXPMIDatumModifierType",
        DegreeOfFreedomConstraintY = 14 => "DegreeOfFreedomConstraintYPMIDatumModifierType",
        DegreeOfFreedomConstraintZ = 15 => "DegreeOfFreedomConstraintZPMIDatumModifierType",
        DegreeOfFreedomConstraintU = 16 => "DegreeOfFreedomConstraintUPMIDatumModifierType",
        DegreeOfFreedomConstraintV = 17 => "DegreeOfFreedomConstraintVPMIDatumModifierType",
        DegreeOfFreedomConstraintW = 18 => "DegreeOfFreedomConstraintWPMIDatumModifierType",
        MinorDiameter = 19 => "MinorDiameterPMIDatumModifierType",
        MajorDiameter = 20 => "MajorDiameterPMIDatumModifierType",
        PitchDiameter = 21 => "PitchDiameterPMIDatumModifierType",
        CircularOrCylindrical = 22 => "CircularOrCylindricalPMIDatumModifierType",
        Distance = 23 => "DistancePMIDatumModifierType",
        Projected = 24 => "ProjectedPMIDatumModifierType",
        Spherical = 25 => "SphericalPMIDatumModifierType",
        TangentPlane = 26 => "TangentPlanePMIDatumModifierType",
        SeparateZones = 27 => "SeparateZonesPMIDatumModifierType",
        CommonZone = 28 => "CommonZonePMIDatumModifierType",
        CommonZoneRotation = 29 => "CommonZoneRotationPMIDatumModifierType",
        UnequallyDisposed = 30 => "UnequallyDisposedPMIDatumModifierType",
    }
}

api_enum! {
    /// Shape of a datum target.
    PmiDatumTargetType, "PMIDatumTargetTypes" {
        Point = 0 => "PointPMIDatumTargetType",
        Line = 1 => "LinePMIDatumTargetType",
        Area = 2 => "AreaPMIDatumTargetType",
        Circle = 3 => "CirclePMIDatumTargetType",
        Rectangle = 4 => "RectanglePMIDatumTargetType",
    }
}

api_enum! {
    /// Lay direction symbol of a surface texture.
    PmiLaySymbolType, "PMILaySymbolTypes" {
        NoLay = 0 => "NonePMILaySymbolType",
        Parallel = 1 => "ParallelPMILaySymbolType",
        Perpendicular = 2 => "PerpendicularPMILaySymbolType",
        Crosshatch = 3 => "CrosshatchPMILaySymbolType",
        Multidirectional = 4 => "MultidirectionalPMILaySymbolType",
        Circular = 5 => "CircularPMILaySymbolType",
        Radial = 6 => "RadialPMILaySymbolType",
        Particulate = 7 => "ParticulatePMILaySymbolType",
    }
}

api_enum! {
    /// Kind of a PMI text segment.
    PmiSegmentType, "PMISegmentTypes" {
        Text = 0 => "TextPMISegmentType",
        Symbol = 1 => "SymbolPMISegmentType",
        LineBreak = 2 => "LineBreakPMISegmentType",
    }
}

api_enum! {
    /// Drafting standard of the design's PMI.
    PmiStandardType, "PMIStandardTypes" {
        Asme = 0 => "ASMEPMIStandardType",
        Iso = 1 => "ISOPMIStandardType",
    }
}

api_enum! {
    /// Parameter a roughness value describes.
    PmiSurfaceTextureParameterType, "PMISurfaceTextureParameterTypes" {
        MeanRoughness = 0 => "MeanRoughnessPMISurfaceTextureParameterType",
        MaximumRoughnessDepth = 1 => "MaximumRoughnessDepthPMISurfaceTextureParameterType",
        MeanRoughnessDepth = 2 => "MeanRoughnessDepthPMISurfaceTextureParameterType",
        Waviness = 3 => "WavinessPMISurfaceTextureParameterType",
    }
}

api_enum! {
    /// Standard a surface texture symbol follows.
    PmiSurfaceTextureStandardType, "PMISurfaceTextureStandardTypes" {
        Unknown = 0 => "UnknownPMISurfaceTextureStandardType",
        Jis = 1 => "JISPMISurfaceTextureStandardType",
        Iso = 2 => "ISOPMISurfaceTextureStandardType",
        Din = 3 => "DINPMISurfaceTextureStandardType",
        Gb = 4 => "GBPMISurfaceTextureStandardType",
        Eskd = 5 => "ESKDPMISurfaceTextureStandardType",
        AnsiY1436_1993 = 6 => "ANSI_Y1436_1993PMISurfaceTextureStandardType",
        AsmeY1436m1996 = 7 => "ASME_Y1436M_1996PMISurfaceTextureStandardType",
        Iso1302_1992 = 8 => "ISO_1302_1992PMISurfaceTextureStandardType",
        DinEnIso1302_1992 = 9 => "DIN_EN_ISO_1302_1992PMISurfaceTextureStandardType",
        Iso1302_2002 = 10 => "ISO_1302_2002PMISurfaceTextureStandardType",
        DinEnIso1302_2002 = 11 => "DIN_EN_ISO_1302_2002PMISurfaceTextureStandardType",
    }
}

api_enum! {
    /// Material-removal requirement of a surface texture.
    PmiSurfaceTextureType, "PMISurfaceTextureTypes" {
        Open = 0 => "OpenPMISurfaceTextureType",
        RemovalRequired = 1 => "RemovalRequiredPMISurfaceTextureType",
        RemovalProhibited = 2 => "RemovalProhibitedPMISurfaceTextureType",
    }
}

api_enum! {
    /// Drafting symbol of a PMI symbol segment.
    PmiSymbolType, "PMISymbolTypes" {
        Diameter = 0 => "DiameterPMISymbolType",
        Tolerance = 1 => "TolerancePMISymbolType",
        Degrees = 2 => "DegreesPMISymbolType",
        Squareness = 3 => "SquarenessPMISymbolType",
        CenterLine = 4 => "CenterLinePMISymbolType",
        Position = 5 => "PositionPMISymbolType",
        Counterbore = 6 => "CounterborePMISymbolType",
        Countersink = 7 => "CountersinkPMISymbolType",
        Depth = 8 => "DepthPMISymbolType",
        ConicalTaper = 9 => "ConicalTaperPMISymbolType",
        Slope = 10 => "SlopePMISymbolType",
        NotEqual = 11 => "NotEqualPMISymbolType",
        Envelope = 12 => "EnvelopePMISymbolType",
        FreeState = 13 => "FreeStatePMISymbolType",
        LeastMaterialCondition = 14 => "LeastMaterialConditionPMISymbolType",
        MaximumMaterialCondition = 15 => "MaximumMaterialConditionPMISymbolType",
        ProjectedTolerance = 16 => "ProjectedTolerancePMISymbolType",
        Straightness = 17 => "StraightnessPMISymbolType",
        Cylindricity = 18 => "CylindricityPMISymbolType",
        Angularity = 19 => "AngularityPMISymbolType",
        Symmetry = 20 => "SymmetryPMISymbolType",
        Flatness = 21 => "FlatnessPMISymbolType",
        LineProfile = 22 => "LineProfilePMISymbolType",
        Perpendicularity = 23 => "PerpendicularityPMISymbolType",
        Concentricity = 24 => "ConcentricityPMISymbolType",
        TotalRunout = 25 => "TotalRunoutPMISymbolType",
        Circularity = 26 => "CircularityPMISymbolType",
        SurfaceProfile = 27 => "SurfaceProfilePMISymbolType",
        Parallelism = 28 => "ParallelismPMISymbolType",
        CircularRunout = 29 => "CircularRunoutPMISymbolType",
    }
}

api_enum! {
    /// How a tolerance is expressed.
    PmiToleranceType, "PMIToleranceTypes" {
        Symmetric = 0 => "SymmetricPMIToleranceType",
        Deviation = 1 => "DeviationPMIToleranceType",
        LimitsStacked = 2 => "LimitsStackedPMIToleranceType",
        LimitsLinear = 3 => "LimitsLinearPMIToleranceType",
        Max = 4 => "MAXPMIToleranceType",
        Min = 5 => "MINPMIToleranceType",
        LimitsFitsStacked = 6 => "LimitsFitsStackedPMIToleranceType",
        LimitsFitsLinear = 7 => "LimitsFitsLinearPMIToleranceType",
        LimitsFitsSizeLimits = 8 => "LimitsFitsSizeLimitsPMIToleranceType",
        LimitsFitsTolerance = 9 => "LimitsFitsTolerancePMIToleranceType",
        Basic = 10 => "BasicPMIToleranceType",
    }
}

api_enum! {
    /// Semantic type of a PMI annotation.
    PmiType, "PMITypes" {
        Unknown = 0 => "UnknownPMIType",
        Folder = 1 => "FolderPMIType",
        Graphical = 2 => "GraphicalPMIType",
        DiameterDimension = 3 => "DiameterDimensionPMIType",
        RadiusDimension = 4 => "RadiusDimensionPMIType",
        MinorDiameterDimension = 5 => "MinorDiameterDimensionPMIType",
        MajorDiameterDimension = 6 => "MajorDiameterDimensionPMIType",
        MinorRadiusDimension = 7 => "MinorRadiusDimensionPMIType",
        MajorRadiusDimension = 8 => "MajorRadiusDimensionPMIType",
        CurveLengthDimension = 9 => "CurveLengthDimensionPMIType",
        ThicknessDimension = 10 => "ThicknessDimensionPMIType",
        AngularSizeDimension = 11 => "AngularSizeDimensionPMIType",
        LinearDimension = 12 => "LinearDimensionPMIType",
        CenterOuterDimension = 13 => "CenterOuterDimensionPMIType",
        CenterInnerDimension = 14 => "CenterInnerDimensionPMIType",
        OuterOuterDimension = 15 => "OuterOuterDimensionPMIType",
        OuterInnerDimension = 16 => "OuterInnerDimensionPMIType",
        InnerInnerDimension = 17 => "InnerInnerDimensionPMIType",
        CurvedDimension = 18 => "CurvedDimensionPMIType",
        AngularLocationDimension = 19 => "AngularLocationDimensionPMIType",
        GdtDatum = 20 => "GDTDatumPMIType",
        Flatness = 21 => "FlatnessPMIType",
        Roundness = 22 => "RoundnessPMIType",
        Straightness = 23 => "StraightnessPMIType",
        Angularity = 24 => "AngularityPMIType",
        Cylindricity = 25 => "CylindricityPMIType",
        Coaxiality = 26 => "CoaxialityPMIType",
        Parallelism = 27 => "ParallelismPMIType",
        Perpendicularity = 28 => "PerpendicularityPMIType",
        Position = 29 => "PositionPMIType",
        SurfaceProfile = 30 => "SurfaceProfilePMIType",
        LineProfile = 31 => "LineProfilePMIType",
        Concentricity = 32 => "ConcentricityPMIType",
        Symmetry = 33 => "SymmetryPMIType",
        CircularRunout = 34 => "CircularRunoutPMIType",
        TotalRunout = 35 => "TotalRunoutPMIType",
        Note = 36 => "NotePMIType",
        SurfaceTexture = 37 => "SurfaceTexturePMIType",
        HoleNote = 38 => "HoleNotePMIType",
    }
}

api_enum! {
    /// Display unit of PMI values.
    PmiUnitType, "PMIUnitTypes" {
        UseDocumentUnit = 0 => "UseDocumentUnitPMIUnitType",
        Millimeters = 1 => "MillimetersPMIUnitType",
        Centimeters = 2 => "CentimetersPMIUnitType",
        Meters = 3 => "MetersPMIUnitType",
        Inches = 4 => "InchesPMIUnitType",
        Feet = 5 => "FeetPMIUnitType",
    }
}

api_enum! {
    /// Where newly recorded animation actions start.
    RecordingMode, "RecordingModeTypes" {
        StartFromTime0 = 0 => "RecordingModeStartFromTime0",
        OverlappedByHalfSeconds = 1 => "RecordingModeOverlappedByHalfSeconds",
        Sequential = 2 => "RecordingModeSequential",
    }
}

api_enum! {
    /// Aspect ratio of a render.
    RenderAspectRatio, "RenderAspectRatios" {
        CurrentViewport = 0 => "CurrentViewportRenderAspectRatio",
        Square1to1 = 1 => "Square1to1RenderAspectRatio",
        Presentation4to3 = 2 => "Presentation4to3RenderAspectRatio",
        Widescreen16to9 = 3 => "Widescreen16to9RenderAspectRatio",
        Landscape5to4 = 4 => "Landscape5to4RenderAspectRatio",
        Portrait4to5 = 5 => "Portrait4to5RenderAspectRatio",
        Custom = 6 => "CustomRenderAspectRatio",
    }
}

api_enum! {
    /// Preset pixel size of a local render; the size is part of the name.
    RenderResolution, "RenderResolutions" {
        Web800x600 = 0 => "Web800x600RenderResolution",
        Web1024x768 = 1 => "Web1024x768RenderResolution",
        Web1152x864 = 2 => "Web1152x864RenderResolution",
        Web1280x1024 = 3 => "Web1280x1024RenderResolution",
        Web1600x1200 = 4 => "Web1600x1200RenderResolution",
        Mobile960x640 = 5 => "Mobile960x640RenderResolution",
        Mobile1136x640 = 6 => "Mobile1136x640RenderResolution",
        Mobile1334x750 = 7 => "Mobile1334x750RenderResolution",
        Mobile1920x1080 = 8 => "Mobile1920x1080RenderResolution",
        Mobile2048x1536 = 9 => "Mobile2048x1536RenderResolution",
        Print1800x1200 = 10 => "Print1800x1200RenderResolution",
        Print2100x1500 = 11 => "Print2100x1500RenderResolution",
        Print3000x2400 = 12 => "Print3000x2400RenderResolution",
        Print3300x2550 = 13 => "Print3300x2550RenderResolution",
        Video854x480 = 14 => "Video854x480RenderResolution",
        Video1280x720 = 15 => "Video1280x720RenderResolution",
        Video1920x1080 = 16 => "Video1920x1080RenderResolution",
        Custom = 17 => "CustomRenderResolution",
    }
}

api_enum! {
    /// Background of the render scene.
    RenderSceneBackgroundType, "RenderSceneBackgroundTypes" {
        Environment = 0 => "EnvironmentRenderSceneBackgroundType",
        SolidColor = 1 => "SolidColorRenderSceneBackgroundType",
    }
}

api_enum! {
    /// Vertical text alignment (`core::VerticalAlignments`).
    VerticalAlignment, "VerticalAlignments" {
        Top = 0 => "TopVerticalAlignment",
        Middle = 1 => "MiddleVerticalAlignment",
        Bottom = 2 => "BottomVerticalAlignment",
    }
}

api_enum! {
    /// Frame size of a published animation video.
    VideoSizeType, "VideoSizeTypes" {
        CurrentWindow = 0 => "CurrentWindowVideoSizeType",
        Custom = 1 => "CustomVideoSizeType",
        Size256x256 = 2 => "Size256x256VideoSizeType",
        Size512x512 = 3 => "Size512x512VideoSizeType",
        Size1024x1024 = 4 => "Size1024x1024VideoSizeType",
        Size640x480 = 5 => "Size640x480VideoSizeType",
        Size800x600 = 6 => "Size800x600VideoSizeType",
        Size1024x768 = 7 => "Size1024x768VideoSizeType",
        Size1280x1024 = 8 => "Size1280x1024VideoSizeType",
        Size1280x720 = 9 => "Size1280x720VideoSizeType",
        Size1920x1080 = 10 => "Size1920x1080VideoSizeType",
    }
}

api_enum! {
    /// Viewport corner a view-placed custom graphic is positioned from.
    ViewCorner, "ViewCorners" {
        UpperLeft = 0 => "upperLeftViewCorner",
        UpperRight = 1 => "upperRightViewCorner",
        LowerLeft = 2 => "lowerLeftViewCorner",
        LowerRight = 3 => "lowerRightViewCorner",
    }
}

impl RenderResolution {
    /// The pixel size (width, height) a preset stores, read from its name; `None` for
    /// `CustomRenderResolution`, which keeps the current size.
    #[must_use]
    pub const fn preset_size(self) -> Option<(i32, i32)> {
        Some(match self {
            Self::Web800x600 => (800, 600),
            Self::Web1024x768 => (1024, 768),
            Self::Web1152x864 => (1152, 864),
            Self::Web1280x1024 => (1280, 1024),
            Self::Web1600x1200 => (1600, 1200),
            Self::Mobile960x640 => (960, 640),
            Self::Mobile1136x640 => (1136, 640),
            Self::Mobile1334x750 => (1334, 750),
            Self::Mobile1920x1080 => (1920, 1080),
            Self::Mobile2048x1536 => (2048, 1536),
            Self::Print1800x1200 => (1800, 1200),
            Self::Print2100x1500 => (2100, 1500),
            Self::Print3000x2400 => (3000, 2400),
            Self::Print3300x2550 => (3300, 2550),
            Self::Video854x480 => (854, 480),
            Self::Video1280x720 => (1280, 720),
            Self::Video1920x1080 => (1920, 1080),
            Self::Custom => return None,
        })
    }

    /// The aspect ratio a preset forces when it is assigned to a local render: the four
    /// presets whose size is not one of the named ratios force `CustomRenderAspectRatio`.
    #[must_use]
    pub const fn forced_aspect_ratio(self) -> Option<RenderAspectRatio> {
        Some(match self {
            Self::Web800x600
            | Self::Web1024x768
            | Self::Web1152x864
            | Self::Web1600x1200
            | Self::Mobile2048x1536 => RenderAspectRatio::Presentation4to3,
            Self::Web1280x1024 | Self::Print3000x2400 => RenderAspectRatio::Landscape5to4,
            Self::Mobile1136x640
            | Self::Mobile1334x750
            | Self::Mobile1920x1080
            | Self::Video854x480
            | Self::Video1280x720
            | Self::Video1920x1080 => RenderAspectRatio::Widescreen16to9,
            Self::Mobile960x640
            | Self::Print1800x1200
            | Self::Print2100x1500
            | Self::Print3300x2550 => RenderAspectRatio::Custom,
            Self::Custom => return None,
        })
    }
}

impl VideoSizeType {
    /// The frame size of a preset; `None` for the current-window and custom sizes.
    #[must_use]
    pub const fn preset_size(self) -> Option<(usize, usize)> {
        Some(match self {
            Self::Size256x256 => (256, 256),
            Self::Size512x512 => (512, 512),
            Self::Size1024x1024 => (1024, 1024),
            Self::Size640x480 => (640, 480),
            Self::Size800x600 => (800, 600),
            Self::Size1024x768 => (1024, 768),
            Self::Size1280x1024 => (1280, 1024),
            Self::Size1280x720 => (1280, 720),
            Self::Size1920x1080 => (1920, 1080),
            Self::CurrentWindow | Self::Custom => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_round_trip_and_are_contiguous() {
        for v in PmiType::ALL {
            assert_eq!(PmiType::from_value(v.value()), Some(*v));
        }
        assert_eq!(PmiType::ALL.len(), 39);
        assert_eq!(PmiSymbolType::ALL.len(), 30);
        assert_eq!(PmiDatumModifierType::ALL.len(), 31);
        assert_eq!(PhotometricColorPreset::ALL.len(), 21);
        assert_eq!(RenderResolution::ALL.len(), 18);
        assert_eq!(PmiType::from_value(39), None);
        assert_eq!(PmiType::from_value(-1), None);
    }

    #[test]
    fn billboard_styles_start_at_one() {
        assert_eq!(BillBoardStyle::from_value(0), None);
        assert_eq!(BillBoardStyle::Screen.value(), 1);
        assert_eq!(BillBoardStyle::RightReading.value(), 3);
    }

    #[test]
    fn api_spellings_are_kept() {
        assert_eq!(
            RecordingMode::OverlappedByHalfSeconds.api_name(),
            "RecordingModeOverlappedByHalfSeconds"
        );
        assert_eq!(
            LineStylePattern::Zigzag.api_name(),
            "zigzagLineStylePattern"
        );
        assert_eq!(ViewCorner::LowerRight.api_name(), "lowerRightViewCorner");
        assert_eq!(
            PmiSurfaceTextureStandardType::AsmeY1436m1996.api_name(),
            "ASME_Y1436M_1996PMISurfaceTextureStandardType"
        );
        assert_eq!(RenderAspectRatio::API_TYPE_NAME, "RenderAspectRatios");
    }

    #[test]
    fn resolution_presets_match_their_names() {
        for r in RenderResolution::ALL {
            let name = r.api_name();
            match r.preset_size() {
                Some((w, h)) => assert!(name.contains(&format!("{w}x{h}")), "{name}"),
                None => assert_eq!(*r, RenderResolution::Custom),
            }
        }
        assert_eq!(
            RenderResolution::Mobile2048x1536.forced_aspect_ratio(),
            Some(RenderAspectRatio::Presentation4to3)
        );
        assert_eq!(
            RenderResolution::Print3300x2550.forced_aspect_ratio(),
            Some(RenderAspectRatio::Custom)
        );
        assert_eq!(RenderResolution::Custom.forced_aspect_ratio(), None);
    }

    #[test]
    fn video_presets_match_their_names() {
        for v in VideoSizeType::ALL {
            if let Some((w, h)) = v.preset_size() {
                assert!(v.api_name().contains(&format!("{w}x{h}")));
            }
        }
        assert_eq!(VideoSizeType::Size800x600.preset_size(), Some((800, 600)));
    }
}

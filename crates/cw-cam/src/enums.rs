//! The public CAM enumerations with their numeric values.
//!
//! Every enum keeps the member names and integer values of the CAM API, so a script that
//! passes or compares raw integers sees the same numbers. `value()` gives the integer,
//! `from_value()` maps an integer back (or `None` for a value outside the enum), and `name()`
//! gives the API member name.

/// Declares a CAM enum with explicit integer values, the API name of each member and the
/// value/name conversions.
macro_rules! cam_enum {
    (
        $(#[$meta:meta])*
        $name:ident { $( $(#[$vmeta:meta])* $variant:ident = $value:expr ),+ $(,)? }
    ) => {
        $(#[$meta])*
        #[allow(non_camel_case_types)]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        #[derive(serde::Serialize, serde::Deserialize)]
        pub enum $name {
            $( $(#[$vmeta])* $variant ),+
        }

        impl $name {
            /// Every member in declaration order.
            pub const ALL: &'static [$name] = &[$($name::$variant),+];

            /// The API integer value.
            #[must_use]
            pub const fn value(self) -> i32 {
                match self {
                    $($name::$variant => $value),+
                }
            }

            /// The member with that integer value, if any.
            #[must_use]
            pub fn from_value(value: i32) -> Option<Self> {
                match value {
                    $(v if v == $value => Some($name::$variant),)+
                    _ => None,
                }
            }

            /// The API member name.
            #[must_use]
            pub const fn name(self) -> &'static str {
                match self {
                    $($name::$variant => stringify!($variant)),+
                }
            }
        }
    };
}

pub(crate) use cam_enum;

cam_enum! {
    /// Kind of a setup (`OperationTypes`).
    OperationTypes {
        /// Milling setup.
        MillingOperation = 0,
        /// Turning setup.
        TurningOperation = 1,
        /// Jet (waterjet, laser, plasma) cutting setup.
        JetOperation = 2,
        /// Additive setup.
        AdditiveOperation = 3,
    }
}

cam_enum! {
    /// Toolpath state of an operation (`OperationStates`).
    OperationStates {
        /// Valid and up to date (toolpath present where applicable).
        IsValidOperationState = 0,
        /// Invalidated by a model or parameter change.
        IsInvalidOperationState = 1,
        /// Suppressed: never has a toolpath.
        SuppressedOperationState = 2,
        /// No toolpath yet (toolpath-producing strategies only).
        NoToolpathOperationState = 3,
    }
}

cam_enum! {
    /// Whether creating an object also generates its toolpath (`AutomaticGenerationModes`).
    AutomaticGenerationModes {
        /// Generate right after creation.
        ForceGeneration = 0,
        /// Do not generate (the input default).
        SkipGeneration = 1,
        /// Follow the user's automatic-generation option.
        UserPreference = 2,
    }
}

cam_enum! {
    /// How a setup defines its stock (`SetupStockModes`).
    SetupStockModes {
        /// Box of fixed size.
        FixedBoxStock = 0,
        /// Box from the model bounding box plus offsets.
        RelativeBoxStock = 1,
        /// Cylinder of fixed size.
        FixedCylinderStock = 2,
        /// Cylinder around the model plus offsets.
        RelativeCylinderStock = 3,
        /// Tube of fixed size.
        FixedTubeStock = 4,
        /// Tube around the model plus offsets.
        RelativeTubeStock = 5,
        /// Stock given by solids.
        SolidStock = 6,
        /// Stock left by the preceding setup.
        PreviousSetupStock = 7,
    }
}

cam_enum! {
    /// Kind of a setup change notification (`SetupChangeEventType`).
    SetupChangeEventType {
        /// Any change.
        Arbitrary = 0,
        /// The print setting selection changed.
        PrintSettingSelection = 1,
    }
}

cam_enum! {
    /// Setup sheet output format (`SetupSheetFormats`).
    SetupSheetFormats {
        /// HTML sheet.
        HTMLFormat = 0,
        /// Excel workbook (written on Windows only).
        ExcelFormat = 1,
    }
}

cam_enum! {
    /// Colour of the note icon (`NoteIconColors`).
    NoteIconColors {
        /// Gray.
        Gray = 0,
        /// Red.
        Red = 1,
        /// Blue.
        Blue = 2,
        /// Green.
        Green = 3,
        /// Yellow.
        Yellow = 4,
    }
}

cam_enum! {
    /// Retired strategy enumeration (`OperationStrategyTypes`); use strategy names instead.
    OperationStrategyTypes {
        /// `adaptive2d`.
        AdaptiveClearing2D = 0,
        /// `pocket2d`.
        Pocket2D = 1,
        /// `face`.
        Face = 2,
        /// `contour2d`.
        Contour2D = 3,
        /// `slot`.
        Slot = 4,
        /// `trace`.
        Trace = 5,
        /// `thread`.
        Thread = 6,
        /// `bore`.
        Bore = 7,
        /// `circular`.
        Circular = 8,
        /// `engrave`.
        Engrave = 9,
        /// `adaptive`.
        AdaptiveClearing = 10,
        /// `pocket_new`.
        PocketClearing = 11,
        /// `parallel_new`.
        Parallel = 12,
        /// `contour_new`.
        Contour = 13,
        /// `ramp`.
        Ramp = 14,
        /// `horizontal_new`.
        Horizontal = 15,
        /// `pencil_new`.
        Pencil = 16,
        /// `scallop_new`.
        Scallop = 17,
        /// `spiral_new`.
        Spiral = 18,
        /// `radial_new`.
        Radial = 19,
        /// `morphed_spiral`.
        MorphedSpiral = 20,
        /// `project`.
        Projection = 21,
        /// `drill`.
        Drilling = 22,
        /// `jet2d`.
        Jet2D = 23,
        /// `turning_chamfer`.
        TurningChamfer = 24,
        /// `turning_face`.
        TurningFace = 25,
        /// `turning_single_groove`.
        TurningGroove = 26,
        /// `turning_part`.
        TurningPart = 27,
        /// `turning_profile` family.
        TurningProfile = 28,
        /// `turning_profile_groove` family.
        TurningProfileGroove = 29,
        /// `turning_stock_transfer`.
        TurningStockTransfer = 30,
        /// `turning_thread`.
        TurningThread = 31,
        /// `steep_and_shallow`.
        SteepAndShallow = 32,
        /// `flow`.
        Flow = 33,
        /// Second flow variant.
        Flow2 = 34,
        /// `rotary_finishing`.
        RotaryFinishing = 35,
        /// `chamfer2d`.
        Chamfer2D = 36,
        /// `morph`.
        Morph = 37,
        /// `multiAxisContour`.
        MultiAxisContour = 38,
        /// `multiAxisMorph`.
        MultiAxisMorph = 39,
        /// `rest_finishing`.
        RestFinishing = 40,
        /// `swarf5d`.
        Swarf = 41,
        /// Surface inspection.
        SurfaceInspection = 42,
        /// Manual inspection.
        ManualInspection = 43,
        /// `probe`.
        ProbeWCS = 44,
        /// `probe_geometry`.
        ProbeGeometry = 45,
        /// `part_alignment`.
        PartAlignment = 46,
        /// Path measure.
        PathMeasure = 47,
        /// Manual measure.
        ManualMeasure = 48,
    }
}

cam_enum! {
    /// Kind of generated data (`GeneratedDataType`).
    GeneratedDataType {
        /// Optimized orientation results.
        OptimizedOrientationGeneratedDataType = 0,
        /// Additive FEA results.
        AdditiveFEAGeneratedDataType = 1,
        /// Additive interference analysis results.
        AdditiveInterferenceAnalysisGeneratedDataType = 2,
    }
}

cam_enum! {
    /// Kind of modify utility (`ModifyUtilityTypes`).
    ModifyUtilityTypes {
        /// `AdditiveSetupUtility`.
        AdditiveSetupModifyUtility = 0,
        /// `AdditiveFEAUtility`.
        AdditiveFEAModifyUtility = 1,
    }
}

cam_enum! {
    /// Kind of additive container (`CAMAdditiveContainerTypes`).
    CAMAdditiveContainerTypes {
        /// Supports.
        SupportCAMAdditiveContainerType = 0,
        /// Optimized orientations.
        OptimizedOrientationCAMAdditiveContainerType = 1,
        /// Body presets (cannot be deleted).
        BodyPresetCAMAdditiveContainerType = 2,
        /// Process simulation (cannot be deleted).
        AdditiveProcessSimulationCAMAdditiveContainerType = 3,
    }
}

cam_enum! {
    /// Extension method of an open chain (`ExtensionMethods`).
    ExtensionMethods {
        /// Extend tangentially (default).
        TangentExtensionMethod = 0,
        /// Extend to the closest boundary.
        ClosestBoundaryExtensionMethod = 1,
        /// Extend parallel.
        ParallelExtensionMethod = 2,
    }
}

cam_enum! {
    /// Extension type of an open chain (`ExtensionTypes`).
    ExtensionTypes {
        /// Extend to the stock.
        BoundaryExtensionType = 0,
        /// Use the start/end extension lengths (default).
        DistanceExtensionType = 1,
    }
}

cam_enum! {
    /// Which loops a face/silhouette/sketch selection keeps (`LoopTypes`).
    LoopTypes {
        /// All loops (default).
        AllLoops = 0,
        /// Only outside loops (one per entity).
        OnlyOutsideLoops = 1,
        /// Only inside loops.
        OnlyInsideLoops = 2,
    }
}

cam_enum! {
    /// Which side of a loop the tool stays on (`SideTypes`).
    SideTypes {
        /// Always outside.
        AlwaysOutsideSideType = 0,
        /// Always inside.
        AlwaysInsideSideType = 1,
        /// Alternating, starting outside (default).
        StartOutsideSideType = 2,
        /// Alternating, starting inside.
        StartInsideSideType = 3,
    }
}

cam_enum! {
    /// Default machine/avoid group kind (`DefaultGroupType`).
    DefaultGroupType {
        /// Fixture group.
        Fixture_GroupType = 0,
        /// Model group.
        Model_GroupType = 1,
        /// Drive group.
        Drive_GroupType = 2,
        /// Floor group.
        Floor_GroupType = 3,
        /// Wall group.
        Wall_GroupType = 4,
        /// Adjacent group.
        Adjacent_GroupType = 5,
    }
}

cam_enum! {
    /// Machining role of a machine/avoid group (`MachiningMode`).
    MachiningMode {
        /// Keep clear by the clearances (default).
        Avoid_MachiningMode = 0,
        /// Machine, leaving stock.
        Machine_MachiningMode = 1,
        /// Neither avoided nor machined.
        Gouge_MachiningMode = 2,
        /// Avoid by the fixture clearance.
        Fixture_MachiningMode = 3,
        /// User-managed, no machining role.
        None_MachiningMode = 4,
    }
}

cam_enum! {
    /// Arrange priority of an additive element (`ArrangePriorityTypes`).
    ArrangePriorityTypes {
        /// Very high.
        VeryHighArrangePriorityType = 0,
        /// High.
        HighArrangePriorityType = 1,
        /// Medium (default).
        MediumArrangePriorityType = 2,
        /// Low.
        LowArrangePriorityType = 3,
        /// Very low.
        VeryLowArrangePriorityType = 4,
    }
}

cam_enum! {
    /// Multi-axis rotation used by arrange (`MultiAxisRotationTypes`).
    MultiAxisRotationTypes {
        /// One axis at a time (default).
        MultiAxisRotationType_SingleAxis = 0,
        /// All axes.
        MultiAxisRotationType_AllAxes = 1,
        /// X and Y.
        MultiAxisRotationType_XYAxes = 2,
        /// X and Z.
        MultiAxisRotationType_XZAxes = 3,
        /// Y and Z.
        MultiAxisRotationType_YZAxes = 4,
    }
}

cam_enum! {
    /// Output unit of the retired post input (`PostOutputUnitOptions`).
    PostOutputUnitOptions {
        /// Document units.
        DocumentUnitsOutput = 0,
        /// Inches.
        InchesOutput = 1,
        /// Millimetres.
        MillimetersOutput = 2,
    }
}

cam_enum! {
    /// How posting treats problem operations (`PostProcessExecutionBehaviors`).
    PostProcessExecutionBehaviors {
        /// Post only valid operations with toolpath data (default).
        PostProcessExecutionBehavior_OmitInvalidAndEmptyOperations = 0,
        /// Any problem makes posting fail.
        PostProcessExecutionBehavior_Fail = 1,
        /// Post everything regardless of state.
        PostProcessExecutionBehavior_PostAll = 2,
    }
}

cam_enum! {
    /// Where a library lives (`LibraryLocations`). Cloud-backed values (1, 3, 6) are kept for
    /// numbering only; remote access is outside caddywompus.
    LibraryLocations {
        /// Local library folder.
        LocalLibraryLocation = 0,
        /// Cloud library (not available locally).
        CloudLibraryLocation = 1,
        /// Network library (internal).
        NetworkLibraryLocation = 2,
        /// Online samples (internal, not available locally).
        OnlineSamplesLibraryLocation = 3,
        /// Absolute path outside the library.
        ExternalLibraryLocation = 4,
        /// Shipped (system) library.
        Fusion360LibraryLocation = 5,
        /// Hub library (not available locally).
        HubLibraryLocation = 6,
    }
}

cam_enum! {
    /// Built-in machine templates (`MachineTemplate`).
    MachineTemplate {
        /// Two-axis lathe.
        GenericLathe = 0,
        /// Three-axis mill.
        Generic3Axis = 1,
        /// Four-axis mill with a rotary A.
        Generic4Axis = 2,
        /// Five-axis head/head (A and C).
        Generic5AxisHeadHead = 3,
        /// Five-axis head/table (A and C).
        Generic5AxisHeadTable = 4,
        /// Five-axis table/table (A and C).
        Generic5AxisTableTable = 5,
        /// FFF printer, two extruders, 300 x 300 x 300 mm.
        GenericFFF = 6,
    }
}

cam_enum! {
    /// Kind of machine input (`MachineInputTypes`).
    MachineInputTypes {
        /// From a template.
        MachineInputFromTemplate = 0,
        /// From a file.
        MachineInputFromFile = 1,
        /// From a library URL.
        MachineInputFromLibrary = 2,
    }
}

cam_enum! {
    /// Kind of machine element input (`MachineElementInputType`).
    MachineElementInputType {
        /// Multi-axis element.
        MultiAxisElement = 0,
        /// Tooling capability element.
        ToolingCapabilityElement = 1,
        /// Extruder element.
        ExtruderElement = 2,
        /// Laser element.
        LaserElement = 3,
    }
}

cam_enum! {
    /// Kind of machine part (`MachinePartTypes`).
    MachinePartTypes {
        /// Static part (base, enclosure).
        BasicMachinePartType = 0,
        /// Axis part.
        AxisMachinePartType = 1,
        /// Tool attachment.
        ToolAttachmentMachinePartType = 2,
        /// Fixture attachment.
        FixtureAttachmentMachinePartType = 3,
    }
}

cam_enum! {
    /// Linear or rotary machine axis (`MachineAxisTypes`).
    MachineAxisTypes {
        /// Linear axis.
        LinearMachineAxisType = 0,
        /// Rotary axis.
        RotaryMachineAxisType = 1,
    }
}

cam_enum! {
    /// Output letter of a machine axis (`MachineAxisCoordinates`).
    MachineAxisCoordinates {
        /// Not bound.
        MachineCoordinate_None = 0,
        /// X (linear) or A (rotary).
        MachineCoordinate_X_A = 1,
        /// Y (linear) or B (rotary).
        MachineCoordinate_Y_B = 2,
        /// Z (linear) or C (rotary).
        MachineCoordinate_Z_C = 3,
    }
}

cam_enum! {
    /// Rotary angle preference (`MachineAnglePreferences`).
    MachineAnglePreferences {
        /// No preference.
        MachineAngleNoPreference = 0,
        /// Prefer negative angles.
        MachineAnglePreferNegative = 1,
        /// Prefer positive angles.
        MachineAnglePreferPositive = 2,
    }
}

cam_enum! {
    /// When a rotary axis resets (`MachineResetOptions`).
    MachineResetOptions {
        /// Never.
        MachineResetNever = 0,
        /// Before every operation.
        MachineResetBeforeEveryOperation = 1,
        /// On rewind.
        MachineResetOnRewind = 2,
        /// Before every operation and on rewind.
        MachineResetBeforeOpAndOnRewind = 3,
    }
}

cam_enum! {
    /// Non-TCP rapid interpolation (`MachineNonTCPInterpolationMode`). The public values are
    /// the reverse of the internal ones for 0 and 1 (see `to_internal`).
    MachineNonTCPInterpolationMode {
        /// Value 0.
        MachineNonTCPInterpolationMode_SynchronizedAxes = 0,
        /// Value 1.
        MachineNonTCPInterpolationMode_IndependentAxes = 1,
    }
}

cam_enum! {
    /// TCP rapid interpolation (`MachineTCPInterpolationMode`).
    MachineTCPInterpolationMode {
        /// Value 0.
        MachineTCPInterpolationMode_SynchronizedAxes = 0,
        /// Value 1.
        MachineTCPInterpolationMode_IndependentAxes = 1,
        /// Tool tip interpolation.
        MachineTCPInterpolationMode_ToolTip = 2,
    }
}

/// Internal interpolation mode values (the motion flag bits 28-29 and the controller fields).
pub mod interpolation {
    /// Axes move independently.
    pub const UNSYNCHRONIZED: u32 = 0;
    /// Axes move synchronized (the default when a machine leaves the field out).
    pub const SYNCHRONIZED: u32 = 1;
    /// Tool-tip interpolation; a motion carrying it takes the machine's own mode.
    pub const TOOL_TIP: u32 = 2;
    /// Machine mode when TCP and non-TCP rotary axes are mixed.
    pub const MIXED: u32 = 3;
}

impl MachineTCPInterpolationMode {
    /// The internal mode: synchronized axes 1, independent axes 0, tool tip 2.
    #[must_use]
    pub fn to_internal(self) -> u32 {
        match self {
            Self::MachineTCPInterpolationMode_SynchronizedAxes => interpolation::SYNCHRONIZED,
            Self::MachineTCPInterpolationMode_IndependentAxes => interpolation::UNSYNCHRONIZED,
            Self::MachineTCPInterpolationMode_ToolTip => interpolation::TOOL_TIP,
        }
    }

    /// The public value of an internal mode (`None` for the machine-only mixed mode).
    #[must_use]
    pub fn from_internal(m: u32) -> Option<Self> {
        match m {
            interpolation::SYNCHRONIZED => Some(Self::MachineTCPInterpolationMode_SynchronizedAxes),
            interpolation::UNSYNCHRONIZED => {
                Some(Self::MachineTCPInterpolationMode_IndependentAxes)
            }
            interpolation::TOOL_TIP => Some(Self::MachineTCPInterpolationMode_ToolTip),
            _ => None,
        }
    }
}

impl MachineNonTCPInterpolationMode {
    /// The internal mode: synchronized axes 1, independent axes 0.
    #[must_use]
    pub fn to_internal(self) -> u32 {
        match self {
            Self::MachineNonTCPInterpolationMode_SynchronizedAxes => interpolation::SYNCHRONIZED,
            Self::MachineNonTCPInterpolationMode_IndependentAxes => interpolation::UNSYNCHRONIZED,
        }
    }

    /// The public value of an internal mode.
    #[must_use]
    pub fn from_internal(m: u32) -> Option<Self> {
        match m {
            interpolation::SYNCHRONIZED => {
                Some(Self::MachineNonTCPInterpolationMode_SynchronizedAxes)
            }
            interpolation::UNSYNCHRONIZED => {
                Some(Self::MachineNonTCPInterpolationMode_IndependentAxes)
            }
            _ => None,
        }
    }
}

cam_enum! {
    /// Kind of item in a machine interaction pair (`MachineItemType`).
    MachineItemType {
        /// Tool.
        MachineItemType_TOOL = 0,
        /// Cutting part of the tool.
        MachineItemType_TOOL_CUTTER = 1,
        /// Non-cutting part of the tool.
        MachineItemType_TOOL_NONCUTTER = 2,
        /// Stock.
        MachineItemType_STOCK = 3,
        /// Fixture.
        MachineItemType_FIXTURE = 4,
        /// Model.
        MachineItemType_MODEL = 5,
        /// Machine part.
        MachineItemType_MACHINE_PART = 6,
        /// Active turret tool.
        MachineItemType_TURRET_ACTIVE_TOOL = 7,
        /// Inactive turret tool.
        MachineItemType_TURRET_INACTIVE_TOOL = 8,
        /// Invalid.
        MachineItemType_INVALID = 9,
    }
}

cam_enum! {
    /// Coolant kinds of a tool station (`MachineCoolant`); each is the post `COOLANT_*`
    /// value minus one.
    MachineCoolant {
        /// Flood.
        MachineCoolant_FLOOD = 0,
        /// Mist.
        MachineCoolant_MIST = 1,
        /// Through tool.
        MachineCoolant_THROUGH_TOOL = 2,
        /// Air.
        MachineCoolant_AIR = 3,
        /// Air through tool.
        MachineCoolant_AIR_THROUGH_TOOL = 4,
        /// Suction.
        MachineCoolant_SUCTION = 5,
        /// Flood and mist.
        MachineCoolant_FLOOD_MIST = 6,
        /// Flood through tool.
        MachineCoolant_FLOOD_THROUGH_TOOL = 7,
    }
}

impl MachineCoolant {
    /// The post-runtime `COOLANT_*` value (this value plus one).
    #[must_use]
    pub const fn post_value(self) -> i32 {
        self.value() + 1
    }
}

cam_enum! {
    /// Multi-axis feed mode (`MultiAxisFeedMode`; the misspelt member is the real name).
    MultiAxisFeedMode {
        /// Inverse time.
        MultiAxisFeedMode_InverseTime = 0,
        /// Degrees per minute.
        MultiAxisFeedMode_DegreesPerMinute = 1,
        /// Programmed feedrate.
        MultiAxisFeedMode_ProgrammerdFeedrate = 2,
    }
}

cam_enum! {
    /// DPM feed type (`MultiAxisDegreesPerMinuteType`).
    MultiAxisDegreesPerMinuteType {
        /// Standard.
        MultiAxisDegreesPerMinuteType_Standard = 0,
        /// Combination.
        MultiAxisDegreesPerMinuteType_Combination = 1,
    }
}

cam_enum! {
    /// Inverse-time unit (`MultiAxisInverseTimeUnit`).
    MultiAxisInverseTimeUnit {
        /// Seconds.
        MultiAxisInverseTimeUnit_Seconds = 0,
        /// Minutes.
        MultiAxisInverseTimeUnit_Minutes = 1,
    }
}

cam_enum! {
    /// Retract preference (`MultiAxisRetractPreference`).
    MultiAxisRetractPreference {
        /// Retract at the apex.
        MultiAxisRetractPreference_RetractAtApex = 0,
        /// Stay at the apex.
        MultiAxisRetractPreference_StayAtApex = 1,
    }
}

cam_enum! {
    /// Rewind preference (`MultiAxisRewindPreference`).
    MultiAxisRewindPreference {
        /// Rewind anywhere.
        MultiAxisRewindPreference_RewindAtLinear = 0,
        /// Prefer a rapid move.
        MultiAxisRewindPreference_RewindAtRapid = 1,
    }
}

cam_enum! {
    /// Singularity linearization method (`MultiAxisSingularityLinearizeMethod`).
    MultiAxisSingularityLinearizeMethod {
        /// Keep the tool end on a straight line.
        MultiAxisSingularityLinearize_Linear = 0,
        /// Optimize for revolved motion.
        MultiAxisSingularityLinearize_Rotary = 1,
    }
}

cam_enum! {
    /// Additive technology of a machine (`AdditiveTechnologies`).
    AdditiveTechnologies {
        /// Fused filament fabrication.
        FFFTechnology = 0,
        /// Directed energy deposition.
        DEDTechnology = 1,
        /// Metal powder bed fusion.
        MPBFTechnology = 2,
        /// Material jetting.
        MFJTechnology = 3,
        /// Binder jetting.
        BinderJettingTechnology = 4,
        /// Stereolithography.
        SLATechnology = 5,
        /// Selective laser sintering.
        SLSTechnology = 6,
        /// Not additive.
        NATechnology = 7,
        /// Other.
        OtherTechnology = 8,
        /// Electron beam.
        EbeamTechnology = 9,
    }
}

cam_enum! {
    /// Joint origin of an assembly tool geometry (`ToolJointType`).
    ToolJointType {
        /// Cutting side (CSW).
        CuttingSideJoint = 0,
        /// Machine side (MCS).
        MachineSideJoint = 1,
        /// Tool holder attachment.
        ToolHolderJoint = 2,
    }
}

cam_enum! {
    /// How 3MF export includes supports (`CAM3MFSupportInclusionType`).
    CAM3MFSupportInclusionType {
        /// Not included (default).
        NotIncluded = 0,
        /// As 3MF support objects.
        IncludeAsSupportType = 1,
        /// As 3MF model objects.
        IncludeAsModelType = 2,
    }
}

cam_enum! {
    /// How support bodies are split (`SplitSupportTypes`).
    SplitSupportTypes {
        /// Solid and open supports in one mesh body.
        SolidOpenMergedSplitSupportType = 0,
        /// Two mesh bodies.
        SolidOpenSeparateSplitSupportType = 1,
    }
}

cam_enum! {
    /// Outcome of a CAM event (`CAMEventState`).
    CAMEventState {
        /// Successful (default).
        CAMEventStateSuccessful = 0,
        /// Deferred.
        CAMEventStateDeferred = 1,
        /// The operation is missing.
        CAMEventStateErrorMissingOperation = 2,
        /// The document is missing.
        CAMEventStateErrorMissingDocument = 4,
        /// Other error.
        CAMEventStateErrorOther = 8,
    }
}

cam_enum! {
    /// Kind of operation event (`OperationBaseEventTypes`).
    OperationBaseEventTypes {
        /// Error.
        ErrorOperationBaseEventType = 0,
        /// Command started.
        CommandStartedOperationBaseEventType = 1,
        /// Generation started.
        GenerationStartedOperationBaseEventType = 2,
        /// Change.
        ChangeOperationBaseEventType = 3,
        /// Generation starting.
        GenerationStartingOperationBaseEventType = 4,
        /// Command button pressed.
        CommandButtonPressedOperationBaseEventType = 5,
    }
}

/// `PostCapabilities` bit flags of the API (not the post-runtime `CAPABILITY_*` values).
pub mod post_capabilities {
    /// No filter.
    pub const UNDEFINED: u32 = 0;
    /// Milling.
    pub const MILLING: u32 = 1;
    /// Turning.
    pub const TURNING: u32 = 2;
    /// Setup sheet.
    pub const SETUP_SHEET: u32 = 4;
    /// Intermediate output.
    pub const INTERMEDIATE: u32 = 8;
    /// Jet.
    pub const JET: u32 = 16;
    /// Cascading.
    pub const CASCADING: u32 = 32;
    /// Additive.
    pub const ADDITIVE: u32 = 64;
    /// Inspection.
    pub const INSPECTION: u32 = 128;
    /// Machine simulation.
    pub const MACHINE_SIMULATION: u32 = 256;

    /// Engine (`CAPABILITY_*`) bits, which insert `WIRE` = 4 so every bit from setup sheet
    /// upward is the API bit doubled.
    pub mod engine {
        /// `CAPABILITY_MILLING`.
        pub const MILLING: u32 = 1;
        /// `CAPABILITY_TURNING`.
        pub const TURNING: u32 = 2;
        /// `CAPABILITY_WIRE` (no API counterpart).
        pub const WIRE: u32 = 4;
        /// `CAPABILITY_SETUP_SHEET`.
        pub const SETUP_SHEET: u32 = 8;
        /// `CAPABILITY_INTERMEDIATE`.
        pub const INTERMEDIATE: u32 = 16;
        /// `CAPABILITY_JET`.
        pub const JET: u32 = 32;
        /// `CAPABILITY_CASCADING`.
        pub const CASCADING: u32 = 64;
        /// `CAPABILITY_ADDITIVE`.
        pub const ADDITIVE: u32 = 128;
        /// `CAPABILITY_INSPECTION`.
        pub const INSPECTION: u32 = 256;
        /// `CAPABILITY_MACHINE_SIMULATION`.
        pub const MACHINE_SIMULATION: u32 = 512;
    }

    const PAIRS: [(u32, u32); 9] = [
        (MILLING, engine::MILLING),
        (TURNING, engine::TURNING),
        (SETUP_SHEET, engine::SETUP_SHEET),
        (INTERMEDIATE, engine::INTERMEDIATE),
        (JET, engine::JET),
        (CASCADING, engine::CASCADING),
        (ADDITIVE, engine::ADDITIVE),
        (INSPECTION, engine::INSPECTION),
        (MACHINE_SIMULATION, engine::MACHINE_SIMULATION),
    ];

    /// Converts engine capability bits to API bits by name; `WIRE` has no API bit.
    #[must_use]
    pub fn from_engine(bits: u32) -> u32 {
        PAIRS
            .iter()
            .filter(|(_, e)| bits & e != 0)
            .fold(0, |acc, (api, _)| acc | api)
    }

    /// Converts API capability bits to engine bits by name.
    #[must_use]
    pub fn to_engine(bits: u32) -> u32 {
        PAIRS
            .iter()
            .filter(|(api, _)| bits & api != 0)
            .fold(0, |acc, (_, e)| acc | e)
    }
}

/// `CAMEventChangeType` bit flags.
pub mod cam_event_change {
    /// Error.
    pub const ERROR: u32 = 0;
    /// Tool changed.
    pub const TOOL: u32 = 1;
    /// Tool switched.
    pub const TOOL_SWITCH: u32 = 2;
    /// Name changed.
    pub const NAME: u32 = 4;
    /// Parameter changed.
    pub const PARAMETER: u32 = 8;
    /// Tool preset changed (always reported together with [`TOOL`]).
    pub const TOOL_PRESET_CHANGE: u32 = 16;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_round_trip_through_from_value() {
        for v in OperationStrategyTypes::ALL {
            assert_eq!(OperationStrategyTypes::from_value(v.value()), Some(*v));
        }
        assert_eq!(OperationStrategyTypes::ALL.len(), 49);
        assert_eq!(OperationStrategyTypes::ManualMeasure.value(), 48);
        assert_eq!(SetupStockModes::PreviousSetupStock.value(), 7);
        assert_eq!(CAMEventState::CAMEventStateErrorOther.value(), 8);
        assert_eq!(CAMEventState::from_value(3), None);
        assert_eq!(
            MachineCoolant::MachineCoolant_FLOOD_THROUGH_TOOL.post_value(),
            8
        );
        assert_eq!(
            MultiAxisFeedMode::MultiAxisFeedMode_ProgrammerdFeedrate.name(),
            "MultiAxisFeedMode_ProgrammerdFeedrate"
        );
    }

    #[test]
    fn capability_bits_convert_by_name() {
        use post_capabilities::*;
        assert_eq!(to_engine(SETUP_SHEET), engine::SETUP_SHEET);
        assert_eq!(to_engine(MACHINE_SIMULATION | MILLING), 512 | 1);
        assert_eq!(from_engine(engine::WIRE), 0);
        assert_eq!(
            from_engine(engine::ADDITIVE | engine::TURNING),
            ADDITIVE | TURNING
        );
        for bit in 0..9 {
            let api = 1u32 << bit;
            assert_eq!(from_engine(to_engine(api)), api);
        }
    }
}

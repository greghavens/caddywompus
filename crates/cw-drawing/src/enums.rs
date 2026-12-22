//! The 55 enumerations of the drawing API (drawing spec §4), with their numeric values, the
//! defaults of §4.1 and the numeric constants of §4.2.
//!
//! Values are the zero-based declaration order. Each enum has `ALL`, `from_raw` (an integer
//! outside the enumerators gives `None`; the setters that range-check turn that into the
//! rejected-value error) and `to_raw`. Variant names drop the type's suffix
//! (`ArrowheadTypes::ClosedFilled` is `ClosedFilledArrowheadType`).

macro_rules! api_enum {
    ($(#[$m:meta])* $name:ident default $def:ident { $($var:ident = $val:literal),+ $(,)? }) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
        #[repr(i32)]
        #[allow(missing_docs)]
        pub enum $name { $($var = $val),+ }

        impl $name {
            /// Every enumerator in value order.
            pub const ALL: &'static [$name] = &[$($name::$var),+];

            /// The enumerator for a raw value; `None` outside the enumerators.
            #[must_use]
            pub fn from_raw(value: i32) -> Option<Self> {
                match value {
                    $($val => Some($name::$var),)+
                    _ => None,
                }
            }

            /// The raw value.
            #[must_use]
            pub fn to_raw(self) -> i32 {
                self as i32
            }
        }

        impl Default for $name {
            fn default() -> Self {
                $name::$def
            }
        }
    };
}

api_enum!(
    /// Terminator shapes of dimension, leader, balloon and label lines.
    ArrowheadTypes default ClosedFilled {
        ClosedFilled = 0, ClosedBlank = 1, Closed = 2, Dot = 3, ArchitecturalTick = 4,
        Oblique = 5, Open = 6, OriginIndicator = 7, OriginIndicator2 = 8, RightAngle = 9,
        Open30 = 10, DotSmall = 11, DotBlank = 12, DotSmallBlank = 13, Box = 14,
        BoxFilled = 15, DatumTriangle = 16, DatumTriangleFilled = 17, Integral = 18, None = 19,
    }
);

api_enum!(
    /// Whether a new drawing starts empty or from a template.
    BaseDocumentTypes default FromScratch { FromScratch = 0, FromTemplate = 1 }
);

api_enum!(
    /// Outline style of a cropped view.
    CropViewOutlineTypes default Jagged { Jagged = 0, Straight = 1 }
);

api_enum!(
    /// The 24 selectable custom line widths; see [`CustomLineWidthMillimeterTypes::millimeters`].
    CustomLineWidthMillimeterTypes default W0_00 {
        W0_00 = 0, W0_05 = 1, W0_09 = 2, W0_13 = 3, W0_15 = 4, W0_18 = 5, W0_20 = 6,
        W0_25 = 7, W0_30 = 8, W0_35 = 9, W0_40 = 10, W0_50 = 11, W0_53 = 12, W0_60 = 13,
        W0_70 = 14, W0_80 = 15, W0_90 = 16, W1_00 = 17, W1_06 = 18, W1_20 = 19, W1_40 = 20,
        W1_58 = 21, W2_00 = 22, W2_11 = 23,
    }
);

impl CustomLineWidthMillimeterTypes {
    /// The width in millimetres (§4.2).
    #[must_use]
    pub fn millimeters(self) -> f64 {
        const MM: [f64; 24] = [
            0.00, 0.05, 0.09, 0.13, 0.15, 0.18, 0.20, 0.25, 0.30, 0.35, 0.40, 0.50, 0.53, 0.60,
            0.70, 0.80, 0.90, 1.00, 1.06, 1.20, 1.40, 1.58, 2.00, 2.11,
        ];
        MM[self as usize]
    }
}

api_enum!(
    /// Corner of the dimensioned extents used as the datum by baseline/ordinate strategies.
    DatumPositionsTypes default BottomLeft { BottomLeft = 0, BottomRight = 1, TopLeft = 2, TopRight = 3 }
);

api_enum!(
    /// Datum origin for automatic drawing creation.
    DefaultOriginTypes default ModelOrigin {
        ModelOrigin = 0, BottomLeft = 1, BottomRight = 2, TopLeft = 3, TopRight = 4,
    }
);

api_enum!(
    /// Decimal separator.
    DelimiterTypes default Decimal { Decimal = 0, Comma = 1 }
);

api_enum!(
    /// Layout recipe of automatic dimensioning.
    DimensionStrategyTypes default Overall {
        Overall = 0, Automatic = 1, Baseline = 2, Chain = 3, Ordinate = 4, Symmetric = 5,
        SymmetricWithBaseline = 6, SymmetricWithOrdinate = 7,
    }
);

api_enum!(
    /// Content of automatic creation.
    DrawingContentTypes default FullAssembly { FullAssembly = 0, VisibleOnly = 1 }
);

api_enum!(
    /// Automatic or manual drawing creation.
    DrawingCreationModes default Automatic { Automatic = 0, Manual = 1 }
);

api_enum!(
    /// Type tag of a dimension; values 1..9 map to the nine dimension kinds.
    DrawingDimensionTypes default Unknown {
        Unknown = 0, Linear = 1, Aligned = 2, Angular = 3, Radius = 4, Diameter = 5,
        JoggedRadius = 6, Ordinate = 7, ArcLength = 8, CurveMinMax = 9,
    }
);

api_enum!(
    /// The drawing standard, fixed at creation.
    DrawingStandardTypes default Iso { Iso = 0, Asme = 1 }
);

api_enum!(
    /// The drawing unit chosen at creation.
    DrawingUnitTypes default Millimeter { Inch = 0, Millimeter = 1 }
);

api_enum!(
    /// Display style of a view.
    DrawingViewStyleTypes default VisibleEdges {
        VisibleEdges = 0, VisibleAndHiddenEdges = 1, ShadedAndHiddenEdges = 2,
        ShadedVisibleEdges = 3, FromParent = 4, Unknown = 5,
    }
);

impl DrawingViewStyleTypes {
    /// True when the style draws hidden edges.
    #[must_use]
    pub fn shows_hidden(self) -> bool {
        matches!(
            self,
            DrawingViewStyleTypes::VisibleAndHiddenEdges
                | DrawingViewStyleTypes::ShadedAndHiddenEdges
        )
    }
}

api_enum!(
    /// DWG output flavour.
    DWGFormats default AutoCad { Simplified = 0, AutoCad = 1 }
);

api_enum!(
    /// How an ISO edge symbol's limits apply.
    EdgeSymbolDirectionTypes default NoDefined {
        Vertical = 0, Horizontal = 1, Undefined = 2, NoDefined = 3,
    }
);

api_enum!(
    /// GD&T characteristic of a feature-control-frame compartment.
    GeometricCharacteristicTypes default None {
        None = 0, Straightness = 1, Flatness = 2, Circularity = 3, Cylindricity = 4,
        ProfileOfLine = 5, ProfileOfSurface = 6, Angularity = 7, Perpendicularity = 8,
        Parallelism = 9, Position = 10, Concentricity = 11, Symmetry = 12, CircularRunout = 13,
        TotalRunout = 14, Coaxiality = 15,
    }
);

api_enum!(
    /// Hole/thread annotation policy for automatic creation.
    HolePreferencesTypes default HoleAndThreadNote {
        HoleAndThreadNote = 0, HoleNoteOnly = 1, ThreadNoteOnly = 2, NoHoleAnnotations = 3,
    }
);

api_enum!(
    /// Linear unit display format (inch/foot units only).
    LinearUnitFormatTypes default Decimal {
        Decimal = 0, Fractional = 1, Engineering = 2, Architectural = 3,
    }
);

api_enum!(
    /// The six exposed line types.
    LineTypes default Continuous {
        Center = 0, Center2 = 1, Continuous = 2, Hidden = 3, Hidden2 = 4, Phantom2 = 5,
    }
);

impl LineTypes {
    /// The line-type name sent to the engine and written to DXF (§2.7).
    #[must_use]
    pub fn engine_name(self) -> &'static str {
        match self {
            LineTypes::Center => "CENTER",
            LineTypes::Center2 => "CENTER2",
            LineTypes::Continuous => "Continuous",
            LineTypes::Hidden => "HIDDEN",
            LineTypes::Hidden2 => "HIDDEN2",
            LineTypes::Phantom2 => "PHANTOM2",
        }
    }

    /// The type for an engine line-type name (exact comparison, §2.7).
    #[must_use]
    pub fn from_engine_name(name: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|t| t.engine_name() == name)
    }
}

api_enum!(
    /// Predefined line-width triplets.
    LineWidthGroupTypes default VeryThin {
        VeryThin = 0, Thin = 1, Medium = 2, Thick = 3, VeryThick = 4, Custom = 5,
    }
);

api_enum!(
    /// Line-weight category of an object.
    LineWidthTypes default Thin { Thin = 0, Medium = 1, Thick = 2 }
);

api_enum!(
    /// ISO majority symbol representation.
    MajorityListTypes default Full { Full = 0, Simplified = 1 }
);

api_enum!(
    /// ASME weld method letters.
    MethodTypes default None { C = 0, G = 1, H = 2, M = 3, R = 4, U = 5, None = 6 }
);

api_enum!(
    /// Parts-list structure.
    PartsListStructureTypes default FirstLevel { FirstLevel = 0, AllLevel = 1 }
);

api_enum!(
    /// Which sheets a PDF export writes.
    PDFSheetsExport default All { All = 0, Selected = 1, Current = 2, Range = 3 }
);

api_enum!(
    /// Perspective lens length.
    PerspectiveLensLengthTypes default Lens90mm { Lens50mm = 0, Lens90mm = 1 }
);

impl PerspectiveLensLengthTypes {
    /// The focal length in millimetres (§4.2).
    #[must_use]
    pub fn millimeters(self) -> f64 {
        match self {
            PerspectiveLensLengthTypes::Lens50mm => 50.0,
            PerspectiveLensLengthTypes::Lens90mm => 90.0,
        }
    }
}

api_enum!(
    /// Projection angle.
    ProjectionAngleTypes default FirstAngle { FirstAngle = 0, ThirdAngle = 1 }
);

api_enum!(
    /// Sheet generation depth of automatic creation.
    SheetCreationTypes default FirstLevelOnly { FirstLevelOnly = 0, AllLevels = 1 }
);

api_enum!(
    /// Sheet orientation.
    SheetOrientationTypes default Landscape { Landscape = 0, Portrait = 1 }
);

api_enum!(
    /// Sheet sizes: custom, ISO A4..A0, ASME A..E.
    SheetSizes default A3Iso {
        Custom = 0, A4Iso = 1, A3Iso = 2, A2Iso = 3, A1Iso = 4, A0Iso = 5, AAsme = 6, BAsme = 7,
        CAsme = 8, DAsme = 9, EAsme = 10,
    }
);

impl SheetSizes {
    /// The portrait-neutral size in millimetres as the enum names it (short side, long side;
    /// §4.2). `None` for the custom size.
    #[must_use]
    pub fn dimensions_mm(self) -> Option<(f64, f64)> {
        const IN: f64 = 25.4;
        Some(match self {
            SheetSizes::Custom => return None,
            SheetSizes::A4Iso => (210.0, 297.0),
            SheetSizes::A3Iso => (297.0, 420.0),
            SheetSizes::A2Iso => (420.0, 594.0),
            SheetSizes::A1Iso => (594.0, 841.0),
            SheetSizes::A0Iso => (841.0, 1189.0),
            SheetSizes::AAsme => (8.5 * IN, 11.0 * IN),
            SheetSizes::BAsme => (11.0 * IN, 17.0 * IN),
            SheetSizes::CAsme => (17.0 * IN, 22.0 * IN),
            SheetSizes::DAsme => (22.0 * IN, 34.0 * IN),
            SheetSizes::EAsme => (34.0 * IN, 44.0 * IN),
        })
    }

    /// True for the ISO sizes A4..A0.
    #[must_use]
    pub fn is_iso(self) -> bool {
        (1..=5).contains(&(self as i32))
    }

    /// True for the ASME sizes A..E.
    #[must_use]
    pub fn is_asme(self) -> bool {
        (6..=10).contains(&(self as i32))
    }

    /// True when the size may be used on a drawing of the standard (the size/standard rule).
    #[must_use]
    pub fn valid_for_standard(self, standard: DrawingStandardTypes) -> bool {
        match standard {
            DrawingStandardTypes::Iso => self.is_iso(),
            DrawingStandardTypes::Asme => self.is_asme(),
        }
    }

    /// True when portrait is allowed (refused for ISO A0 and ASME E).
    #[must_use]
    pub fn portrait_allowed(self) -> bool {
        !matches!(self, SheetSizes::A0Iso | SheetSizes::EAsme)
    }

    /// The orientation the engine keeps for this size: portrait becomes landscape where it
    /// is not allowed.
    #[must_use]
    pub fn effective_orientation(self, requested: SheetOrientationTypes) -> SheetOrientationTypes {
        if requested == SheetOrientationTypes::Portrait && !self.portrait_allowed() {
            SheetOrientationTypes::Landscape
        } else {
            requested
        }
    }

    /// The base name of the size used in the sheet-size option (`A3`, `B`, ...).
    #[must_use]
    pub fn base_name(self) -> &'static str {
        match self {
            SheetSizes::Custom => "Custom",
            SheetSizes::A4Iso => "A4",
            SheetSizes::A3Iso => "A3",
            SheetSizes::A2Iso => "A2",
            SheetSizes::A1Iso => "A1",
            SheetSizes::A0Iso => "A0",
            SheetSizes::AAsme => "A",
            SheetSizes::BAsme => "B",
            SheetSizes::CAsme => "C",
            SheetSizes::DAsme => "D",
            SheetSizes::EAsme => "E",
        }
    }

    /// The default size of a standard: ISO A3, ASME B.
    #[must_use]
    pub fn default_for(standard: DrawingStandardTypes) -> Self {
        match standard {
            DrawingStandardTypes::Iso => SheetSizes::A3Iso,
            DrawingStandardTypes::Asme => SheetSizes::BAsme,
        }
    }
}

api_enum!(
    /// Surface-texture lay symbol.
    SurfaceTextureDirectionOfLayTypes default None {
        None = 0, Parallel = 1, Perpendicular = 2, Crossed = 3, MultiDirectional = 4,
        Circular = 5, Radial = 6, Particulate = 7,
    }
);

api_enum!(
    /// Surface-texture symbol kind.
    SurfaceTextureSymbolTypes default Basic {
        Basic = 0, MaterialRemovalRequired = 1, MaterialRemovalProhibited = 2,
    }
);

api_enum!(
    /// Symbol application modifier.
    SymbolApplicationModifierTypes default None { None = 0, AllAround = 1 }
);

api_enum!(
    /// The 83 palette tokens that can be appended to symbol and text content (§18.2).
    SymbolPaletteTypes default None {
        None = 0, Diameter = 1, PlusMinus = 2, Degree = 3, Square = 4, Centerline = 5,
        Position = 6, Counterbore = 7, Countersink = 8, Depth = 9, CircularSection = 10,
        CircularProjection = 11, NotEqual = 12, LowerDelta = 13, Section = 14,
        UpperLambda = 15, LowerLambda = 16, Delta = 17, Omega = 18, Number = 19, Squared = 20,
        Cubed = 21, OneQuarterFraction = 22, OneHalfFraction = 23, ThreeQuartersFraction = 24,
        EnvelopeRequirement = 25, FreeStateCondition = 26, LeastMaterialRequirement = 27,
        MaximumMaterialRequirement = 28, ProjectedToleranceZone = 29, TangentPlane = 30,
        RegardlessOfFeatureSize = 31, StatisticalTolerance = 32, Between = 33, CommonZone = 34,
        MinorDiameter = 35, MajorDiameter = 36, PitchDiameter = 37, LineElement = 38,
        NotConvex = 39, AnyCrossSection = 40, MedianFeature = 41, FromTo = 42,
        UnequallyDisposedToleranceZone = 43, AnyLongitudinalSection = 44,
        ContactingFeature = 45, VariableDistance = 46, Point = 47, StraightLine = 48,
        Plane = 49, ForOrientationConstraintOnly = 50, UnequallyDisposedProfile = 51,
        SeparateZone = 52, OrientationZone = 53, NumberOfRow = 54, NoModifier = 55,
        AllArounds = 56, AllOver = 57, TransmissionBand = 58, SpecifyShortLongValue = 59,
        CalculationType = 60, SpecifyCalculationType = 61, EvaluationLength = 62,
        SpecifyEvaluationLength = 63, RoughnessParameter = 64, SpecifySTDesignation = 65,
        ProcessingNotes = 66, SpecifyRequirement = 67, SpecifyApplicationModifier = 68,
        SubSymbolType = 69, SpecifySubSymbolType = 70, AllAroundQ = 71,
        SpecifyAllAroundType = 72, SymbolSupportsMultiOperationDescription = 73,
        ValidInToleranceIndicator = 74, AddToleranceRow = 75,
        InsertNewRowToleranceIndicator = 76, RemoveRowForPosition = 77, RemoveAllRow = 78,
        ReturnNumberOfToleranceRows = 79, DefineIndex = 80, AllAround = 81,
        NumberOfToleranceRow = 82,
    }
);

impl SymbolPaletteTypes {
    /// True for the tokens restricted to ISO drawings (25 and 34..50).
    #[must_use]
    pub fn is_iso_only(self) -> bool {
        let v = self as i32;
        v == 25 || (34..=50).contains(&v)
    }

    /// True for the tokens restricted to ASME drawings (30..32).
    #[must_use]
    pub fn is_asme_only(self) -> bool {
        (30..=32).contains(&(self as i32))
    }
}

api_enum!(
    /// Type tag of a placed drawing symbol.
    SymbolTypes default DatumIdentifier {
        DatumIdentifier = 0, FeatureControlFrame = 1, SurfaceTexture = 2, TaperSlope = 3,
        Edge = 4, Weld = 5,
    }
);

api_enum!(
    /// Growth direction of a table.
    TableDirectionTypes default Down { Down = 0, Up = 1 }
);

api_enum!(
    /// Sheet corner of an automatically placed table.
    TableLocationTypes default TopLeft { TopLeft = 0, TopRight = 1, BottomLeft = 2, BottomRight = 3 }
);

api_enum!(
    /// Tangent-edge display.
    TangentEdgeDisplayTypes default Off { Off = 0, FullLength = 1, Shortened = 2, Unknown = 3 }
);

api_enum!(
    /// Taper or slope glyph and its orientation.
    TaperSlopeSymbolTypes default TaperOneStandard {
        TaperOneStandard = 0, SlopeOneStandard = 1, SlopeTwoStandard = 2, TaperOneFlipped = 3,
        SlopeOneFlipped = 4, SlopeTwoFlipped = 5,
    }
);

api_enum!(
    /// Text alignment.
    TextAlignmentTypes default Undefined {
        Left = 0, Center = 1, Right = 2, Justified = 3, Distributed = 4, Mixed = 5,
        Undefined = 6,
    }
);

api_enum!(
    /// Text bullet kind.
    TextBulletTypes default Undefined {
        None = 0, Bulleted = 1, Numbered = 2, Lettered = 3, Undefined = 4,
    }
);

api_enum!(
    /// Predefined text-height triplets.
    TextHeightGroupTypes default Medium { Small = 0, Medium = 1, Large = 2, Custom = 3 }
);

api_enum!(
    /// Text-height category.
    TextHeightTypes default Small { Small = 0, Medium = 1, Large = 2 }
);

api_enum!(
    /// Source of a new title-block definition.
    TitleBlockSourceTypes default Existing { Existing = 0, Reference = 1, DrawingFile = 2 }
);

api_enum!(
    /// Undefined edge kind of an ISO edge symbol.
    UndefinedEdgeSymbolTypes default None { None = 0, BurrOrPassingPermitted = 1, UndercutRequired = 2 }
);

api_enum!(
    /// Kind of a view curve.
    ViewCurveTypes default Unknown {
        Line = 0, Arc = 1, Circle = 2, Ellipse = 3, Spline = 4, Polyline = 5, Unknown = 6,
    }
);

api_enum!(
    /// Orientation of a base or perspective view.
    ViewOrientationTypes default Front {
        Front = 0, Back = 1, Top = 2, Bottom = 3, Right = 4, Left = 5, IsoTopRight = 6,
        IsoTopLeft = 7, IsoBottomRight = 8, IsoBottomLeft = 9, Unknown = 10,
    }
);

api_enum!(
    /// Kind of a drawing view.
    ViewTypes default Unknown {
        Base = 0, Projected = 1, Section = 2, Detail = 3, Auxiliary = 4, FlatPattern = 5,
        Perspective = 6, Unknown = 7,
    }
);

api_enum!(
    /// Weld contour.
    WeldContourTypes default None {
        None = 0, Concave = 1, Convex = 2, FlatFlush = 3, ToesBlendedSmoothly = 4,
    }
);

api_enum!(
    /// Weld distance layout.
    WeldDistanceTypes default Continuous {
        Continuous = 0, Intermittent = 1, BetweenTwoPoints = 2, FromTo = 3, ToFrom = 4,
    }
);

api_enum!(
    /// ISO weld identification line.
    WeldIdentificationLineTypes default None { None = 0, ArrowSide = 1, OtherSide = 2 }
);

api_enum!(
    /// Weld process selector.
    WeldProcessTypes default First { First = 0, Second = 1 }
);

api_enum!(
    /// Weld stagger.
    WeldStaggerTypes default None { None = 0, OtherSide = 1, ArrowSide = 2, Move = 3 }
);

api_enum!(
    /// Weld glyph per side; 1..29 ISO, 30..49 ASME.
    WeldSymbolTypes default None {
        None = 0, Fillet = 1, SquareButt = 2, VButt = 3, VButtBroadRootFace = 4, BevelButt = 5,
        BevelButtBroadRootFace = 6, UButt = 7, JButt = 8, FlareV = 9, FlareBevel = 10,
        PlugCircularHoles = 11, PlugSlots = 12, ResistanceSpot = 13, FusionSpot = 14,
        ResistanceSeam = 15, FusionSeam = 16, Stud = 17, SteepFlankedVButt = 18,
        SteepFlankedBevelButt = 19, Edge = 20, FlangedButt = 21, Overlay = 22, Stake = 23,
        BackRunOrBacking = 24, RootReinforcement = 25, UnspecifiedBacking = 26,
        PermanentBacking = 27, RemovableTemporaryBacking = 28, ConsumableInsert = 29,
        FilletAsme = 30, SquareGroove = 31, ScarfGroove = 32, VGroove = 33, BevelGroove = 34,
        UGroove = 35, JGroove = 36, FlareVGroove = 37, FlareBevelGroove = 38, PlugAsme = 39,
        SlotAsme = 40, StudAsme = 41, SpotOrProjection = 42, SpotOnReferenceLine = 43,
        Seam = 44, SeamOnReferenceLine = 45, BackOrBacking = 46, Surfacing = 47,
        EdgeAsme = 48, NondestructiveExamination = 49,
    }
);

impl WeldSymbolTypes {
    /// True for the ASME glyphs 30..49.
    #[must_use]
    pub fn is_asme_family(self) -> bool {
        (30..=49).contains(&(self as i32))
    }
}

/// The sheet-border line widths in millimetres (§4.2, §9.6); the default is the first.
pub const SHEET_BORDER_WIDTHS_MM: [f64; 7] = [0.13, 0.18, 0.25, 0.35, 0.5, 0.7, 1.0];

/// The custom sheet size limit in millimetres.
pub const CUSTOM_SHEET_LIMIT_MM: f64 = 5000.0;

/// The custom sheet size limit in inches at creation.
pub const CUSTOM_SHEET_LIMIT_IN: f64 = 200.0;

/// The largest zone count of a custom sheet.
pub const MAX_ZONES: i32 = 1000;

/// The default keyword list of components omitted by automatic creation.
pub const DEFAULT_OMIT_KEYWORDS: &str = "Bolt,Screw,Nut,Washer";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_and_values() {
        assert_eq!(ArrowheadTypes::ALL.len(), 20);
        assert_eq!(ArrowheadTypes::None.to_raw(), 19);
        assert_eq!(CustomLineWidthMillimeterTypes::ALL.len(), 24);
        assert_eq!(SymbolPaletteTypes::ALL.len(), 83);
        assert_eq!(WeldSymbolTypes::ALL.len(), 50);
        assert_eq!(GeometricCharacteristicTypes::Coaxiality.to_raw(), 15);
        assert_eq!(ViewTypes::Unknown.to_raw(), 7);
        for (i, e) in SymbolPaletteTypes::ALL.iter().enumerate() {
            assert_eq!(e.to_raw(), i as i32);
        }
        assert_eq!(SheetSizes::from_raw(11), None);
        assert_eq!(SheetSizes::from_raw(-1), None);
        assert_eq!(SheetSizes::from_raw(5), Some(SheetSizes::A0Iso));
    }

    #[test]
    fn defaults_follow_the_semantics_table() {
        assert_eq!(DrawingStandardTypes::default(), DrawingStandardTypes::Iso);
        assert_eq!(DrawingUnitTypes::default(), DrawingUnitTypes::Millimeter);
        assert_eq!(
            PerspectiveLensLengthTypes::default(),
            PerspectiveLensLengthTypes::Lens90mm
        );
        assert_eq!(LineTypes::default(), LineTypes::Continuous);
        assert_eq!(
            EdgeSymbolDirectionTypes::default(),
            EdgeSymbolDirectionTypes::NoDefined
        );
        assert_eq!(SheetSizes::default(), SheetSizes::A3Iso);
    }

    #[test]
    fn sheet_size_rules() {
        assert!(SheetSizes::A4Iso.valid_for_standard(DrawingStandardTypes::Iso));
        assert!(!SheetSizes::A4Iso.valid_for_standard(DrawingStandardTypes::Asme));
        assert!(!SheetSizes::Custom.valid_for_standard(DrawingStandardTypes::Iso));
        assert!(!SheetSizes::Custom.valid_for_standard(DrawingStandardTypes::Asme));
        assert_eq!(
            SheetSizes::EAsme.effective_orientation(SheetOrientationTypes::Portrait),
            SheetOrientationTypes::Landscape
        );
        assert_eq!(
            SheetSizes::A4Iso.effective_orientation(SheetOrientationTypes::Portrait),
            SheetOrientationTypes::Portrait
        );
        let (w, h) = SheetSizes::BAsme.dimensions_mm().unwrap();
        assert!((w - 279.4).abs() < 1e-9 && (h - 431.8).abs() < 1e-9);
    }

    #[test]
    fn line_type_names_round_trip() {
        for t in LineTypes::ALL {
            assert_eq!(LineTypes::from_engine_name(t.engine_name()), Some(*t));
        }
        assert_eq!(LineTypes::from_engine_name("center"), None);
    }

    #[test]
    fn palette_and_weld_flags() {
        assert!(SymbolPaletteTypes::EnvelopeRequirement.is_iso_only());
        assert!(SymbolPaletteTypes::ForOrientationConstraintOnly.is_iso_only());
        assert!(!SymbolPaletteTypes::UnequallyDisposedProfile.is_iso_only());
        assert!(SymbolPaletteTypes::TangentPlane.is_asme_only());
        assert!(WeldSymbolTypes::FilletAsme.is_asme_family());
        assert!(!WeldSymbolTypes::ConsumableInsert.is_asme_family());
        assert_eq!(CustomLineWidthMillimeterTypes::W2_11.millimeters(), 2.11);
    }
}

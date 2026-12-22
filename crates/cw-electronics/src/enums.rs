//! The §4 enum reference: every enumeration with its exact API numeric values.
//!
//! Plain enums are `#[repr(i32)]` with [`value`](Self::value)/`from_i32` round-trips;
//! the four enums the spec marks *(flags)* are modelled as bit sets. `BendStyles`
//! additionally carries the corner computation of §4 (the polyline a wire follows
//! between two points). Defaults are modelled as `DEFAULT` constants only where the
//! spec states one (§4: `NextGateAddLevel`, `IOPortDirection`).

/// Generates a `#[repr(i32)]` enum with the API value accessors of §4.
macro_rules! api_enum {
    (
        $(#[$meta:meta])*
        $name:ident {
            $($(#[$vmeta:meta])* $variant:ident = $value:expr,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[repr(i32)]
        #[allow(missing_docs)]
        pub enum $name {
            $($(#[$vmeta])* $variant = $value,)*
        }

        impl $name {
            /// The numeric value the API uses for this member (§4).
            #[must_use]
            pub fn value(self) -> i32 {
                self as i32
            }

            /// The member for an API numeric value; `None` for numbers the §4 table
            /// does not list (e.g. `1` for `PolyPourConnectionStyles`, which has no
            /// value 1).
            #[must_use]
            pub fn from_i32(value: i32) -> Option<Self> {
                match value {
                    $($value => Some(Self::$variant),)*
                    _ => None,
                }
            }
        }
    };
}

/// Generates a bit-set enum (§4 "(flags)" entries) with the numeric bit accessors.
macro_rules! api_flags {
    (
        $(#[$meta:meta])*
        $name:ident {
            $($(#[$vmeta:meta])* $bit:ident = $value:expr,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
        #[allow(missing_docs)]
        pub struct $name(u8);

        #[allow(non_upper_case_globals)]
        impl $name {
            $($(#[$vmeta])* /// §4.
            pub const $bit: Self = Self($value);)*

            /// The numeric bit set (§4).
            #[must_use]
            pub fn value(self) -> u8 {
                self.0
            }

            /// Builds the set from a numeric bit value (§4).
            #[must_use]
            pub fn from_bits(bits: u8) -> Self {
                Self(bits)
            }

            /// True when every bit of `other` is set in this set.
            #[must_use]
            pub fn contains(self, other: Self) -> bool {
                (self.0 & other.0) == other.0
            }

            /// Adds the bits of `other`.
            pub fn insert(&mut self, other: Self) {
                self.0 |= other.0;
            }

            /// Removes the bits of `other`.
            pub fn remove(&mut self, other: Self) {
                self.0 &= !other.0;
            }

            /// Toggles the bits of `other`.
            pub fn toggle(&mut self, other: Self) {
                self.0 ^= other.0;
            }
        }
    };
}

api_enum! {
    /// `AttributeDisplayModes` (§4).
    AttributeDisplayModes {
        NoneAttributeDisplayMode = 0,
        ValueAttributeDisplayMode = 1,
        NameAttributeDisplayMode = 2,
        BothAttributeDisplayMode = 3,
    }
}

api_enum! {
    /// `AttributeLevels` (§4).
    AttributeLevels {
        DesignAttributeLevel = 0,
        TechnologyAttributeLevel = 1,
        DeviceAttributeLevel = 2,
        DeviceSetAttributeLevel = 3,
        LibraryAttributeLevel = 4,
    }
}

api_enum! {
    /// `BendStyles` (§4): how a wire with a corner between two points is bent.
    ///
    /// - `StraightBendStyle=0`: one straight wire.
    /// - `HorizontalThenVerticalBendStyle=1`: corner at (end.x, start.y).
    /// - `VerticalThenHorizontalBendStyle=2`: corner at (start.x, end.y).
    /// - `StraightThenDiagonalBendStyle=3`: axis-aligned run along the larger of
    ///   |dx|, |dy| for (larger − smaller), then 45°.
    /// - `DiagonalThenStraightBendStyle=4`: 45° for the smaller of |dx|, |dy|, then
    ///   straight.
    ///
    /// If dx = 0, dy = 0 or |dx| = |dy| every style gives one straight wire.
    BendStyles {
        StraightBendStyle = 0,
        HorizontalThenVerticalBendStyle = 1,
        VerticalThenHorizontalBendStyle = 2,
        StraightThenDiagonalBendStyle = 3,
        DiagonalThenStraightBendStyle = 4,
    }
}

api_enum! {
    /// `Caps` (§4).
    Caps {
        FlatCap = 0,
        RoundCap = 1,
    }
}

api_enum! {
    /// `ContactSolderMasks` (§4; read-only, set in the editor).
    ContactSolderMasks {
        AutoContactSolderMask = 0,
        OffContactSolderMask = 1,
        OffsetContactSolderMask = 2,
    }
}

api_enum! {
    /// `DimensionTypes` (§4).
    DimensionTypes {
        ParallelDimensionType = 0,
        HorizontalDimensionType = 1,
        VerticalDimensionType = 2,
        RadiusDimensionType = 3,
        DiameterDimensionType = 4,
        AngleDimensionType = 5,
        LeaderDimensionType = 6,
    }
}

api_enum! {
    /// `DrillSymbols` (§4); note the −1 for "none".
    DrillSymbols {
        NoneDrillSymbol = -1,
        PlusDrillSymbol = 0,
        CrossDrillSymbol = 1,
        SquareDrillSymbol = 2,
        DiamondDrillSymbol = 3,
        TriVDrillSymbol = 4,
        TriHDrillSymbol = 5,
        Tri45DrillSymbol = 6,
        Tri135DrillSymbol = 7,
        StarVDrillSymbol = 8,
        StarHDrillSymbol = 9,
        UpDrillSymbol = 10,
        DownDrillSymbol = 11,
        RightDrillSymbol = 12,
        LeftDrillSymbol = 13,
        CircleDrillSymbol = 14,
        Circle2DrillSymbol = 15,
        MarkDrillSymbol = 16,
        Mark2DrillSymbol = 17,
    }
}

api_enum! {
    /// `EcadCommandMessageSeverities` (§4).
    EcadCommandMessageSeverities {
        InfoEcadCommandMessageSeverity = 0,
        WarningEcadCommandMessageSeverity = 1,
        ErrorEcadCommandMessageSeverity = 2,
    }
}

api_enum! {
    /// `EcadCommandStatuses` (§4).
    EcadCommandStatuses {
        SucceededEcadCommandStatus = 0,
        SucceededWithWarningEcadCommandStatus = 1,
        FailedEcadCommandStatus = 2,
        NotExecutedEcadCommandStatus = 3,
    }
}

api_enum! {
    /// `ErrorStates` (§4).
    ErrorStates {
        ActiveErrorState = 0,
        ProcessedErrorState = 1,
        ApprovedErrorState = 2,
    }
}

api_enum! {
    /// `ErrorTypes` (§4).
    ErrorTypes {
        WarningErrorType = 0,
        FailureErrorType = 1,
        ConsistencyErrorType = 2,
        AirwireErrorType = 3,
    }
}

api_enum! {
    /// `FillPatterns` (§4): the numbering the board file format uses for fills.
    FillPatterns {
        EmptyFillPattern = 0,
        SolidFillPattern = 1,
        LineFillPattern = 2,
        LtSlashFillPattern = 3,
        SlashFillPattern = 4,
        BkSlashFillPattern = 5,
        LtBkSlashFillPattern = 6,
        HatchFillPattern = 7,
        XHatchFillPattern = 8,
        InterleaveFillPattern = 9,
        WideDotFillPattern = 10,
        CloseDotFillPattern = 11,
        Stipple1FillPattern = 12,
        Stipple2FillPattern = 13,
        Stipple3FillPattern = 14,
        Stipple4FillPattern = 15,
    }
}

api_enum! {
    /// `Fonts` (§4; read-only, chosen by family name in the editor).
    Fonts {
        VectorFont = 0,
        ProportionalFont = 1,
        FixedFont = 2,
        CustomFont = 3,
    }
}

api_enum! {
    /// `GateAddLevels` (§4).
    GateAddLevels {
        MustGateAddLevel = 0,
        CanGateAddLevel = 1,
        NextGateAddLevel = 2,
        RequestGateAddLevel = 3,
        AlwaysGateAddLevel = 4,
    }
}

impl GateAddLevels {
    /// The default gate add level (§4).
    pub const DEFAULT: Self = Self::NextGateAddLevel;
}

api_enum! {
    /// `GridUnits` (§4).
    GridUnits {
        MICGridUnit = 0,
        MMGridUnit = 1,
        MILGridUnit = 2,
        INCHGridUnit = 3,
    }
}

api_enum! {
    /// `LibraryComparison` (§4).
    LibraryComparison {
        EqualLibraryComparison = 0,
        NotEqualLibraryComparison = 1,
        LessLibraryComparison = 2,
        LessEqualLibraryComparison = 3,
        GreaterLibraryComparison = 4,
        GreaterEqualLibraryComparison = 5,
        ContainsLibraryComparison = 6,
        LikeLibraryComparison = 7,
        ExistsLibraryComparison = 8,
    }
}

api_enum! {
    /// `LibraryMountType` (§4).
    LibraryMountType {
        AnyLibraryMountType = 0,
        SmdLibraryMountType = 1,
        ThroughHoleLibraryMountType = 2,
        MixedLibraryMountType = 3,
        NoPadsLibraryMountType = 4,
    }
}

api_flags! {
    /// `LibrarySearchFields` (§4, flags).
    LibrarySearchFields {
        NameLibrarySearchField = 1,
        DescriptionLibrarySearchField = 2,
        LibraryLibrarySearchField = 4,
        PackageLibrarySearchField = 8,
        DeviceLibrarySearchField = 16,
        TechnologyLibrarySearchField = 32,
        AttributesLibrarySearchField = 64,
        AllLibrarySearchFields = 127,
    }
}

api_enum! {
    /// `LibrarySearchTarget` (§4).
    LibrarySearchTarget {
        ComponentsLibrarySearchTarget = 0,
        PackagesLibrarySearchTarget = 1,
    }
}

api_enum! {
    /// `LibrarySortField` (§4).
    LibrarySortField {
        RelevanceLibrarySortField = 0,
        NameLibrarySortField = 1,
        LibraryLibrarySortField = 2,
        PackageLibrarySortField = 3,
    }
}

api_enum! {
    /// `LibraryTextMatch` (§4).
    LibraryTextMatch {
        AllWordsLibraryTextMatch = 0,
        AnyWordLibraryTextMatch = 1,
        PhraseLibraryTextMatch = 2,
        WildcardLibraryTextMatch = 3,
    }
}

api_enum! {
    /// `LibraryType` (§4).
    LibraryType {
        LocalLibraryType = 0,
        ManagedLibraryType = 1,
        HubLibraryType = 2,
    }
}

api_flags! {
    /// `LibraryTypeFlags` (§4, flags).
    LibraryTypeFlags {
        LocalLibraryTypeFlag = 1,
        ManagedLibraryTypeFlag = 2,
        HubLibraryTypeFlag = 4,
        AllLibraryTypeFlags = 7,
    }
}

api_enum! {
    /// `NetMergePolicies` (§4): the merge policy of `Nets.addByPath`/`addByPins`
    /// (§9.1).
    NetMergePolicies {
        FailOnConflictNetMergePolicy = 0,
        MergeNetMergePolicy = 1,
    }
}

api_flags! {
    /// `PadFlags` (§4, flags).
    PadFlags {
        NonePadFlag = 0,
        StopPadFlag = 1,
        ThermalsPadFlag = 2,
        FirstPadFlag = 4,
    }
}

api_enum! {
    /// `PadShapes` (§4; `AnnulusPadShape` and `ThermalPadShape` are read-only, legacy).
    PadShapes {
        SquarePadShape = 0,
        RoundPadShape = 1,
        OctagonPadShape = 2,
        LongPadShape = 3,
        OffsetPadShape = 4,
        SlotPadShape = 5,
        AnnulusPadShape = 6,
        ThermalPadShape = 7,
    }
}

api_enum! {
    /// `PinDirections` (§4). Note `Sup` exists here but not on `PortDirections`.
    PinDirections {
        NCPinDirection = 0,
        InPinDirection = 1,
        OutPinDirection = 2,
        IOPinDirection = 3,
        OCPinDirection = 4,
        PwrPinDirection = 5,
        PasPinDirection = 6,
        HizPinDirection = 7,
        SupPinDirection = 8,
    }
}

api_enum! {
    /// `PinFunctions` (§4).
    PinFunctions {
        NonePinFunction = 0,
        DotPinFunction = 1,
        ClkPinFunction = 2,
        DotClkPinFunction = 3,
    }
}

api_enum! {
    /// `PinLengths` (§4): the enum values are 0..3; the parenthesised lengths are
    /// the wire lengths in internal units (see [`length_units`](Self::length_units)).
    PinLengths {
        /// 0 internal units.
        PointPinLength = 0,
        /// 812 800 internal units (0.1 inch).
        ShortPinLength = 1,
        /// 1 625 600 internal units (0.2 inch).
        MiddlePinLength = 2,
        /// 2 438 400 internal units (0.3 inch).
        LongPinLength = 3,
    }
}

impl PinLengths {
    /// The pin wire length in internal units (§4).
    #[must_use]
    pub fn length_units(self) -> i32 {
        match self {
            Self::PointPinLength => 0,
            Self::ShortPinLength => 812_800,
            Self::MiddlePinLength => 1_625_600,
            Self::LongPinLength => 2_438_400,
        }
    }
}

api_enum! {
    /// `PinVisibles` (§4).
    PinVisibles {
        OffPinVisible = 0,
        PadPinVisible = 1,
        PinPinVisible = 2,
        BothPinVisible = 3,
    }
}

api_enum! {
    /// `PolyPourConnectionStyles` (§4; note: no value 1).
    PolyPourConnectionStyles {
        ThermalPolyPourConnectionStyle = 0,
        DirectPolyPourConnectionStyle = 2,
    }
}

api_enum! {
    /// `PolyPourFillStyles` (§4).
    PolyPourFillStyles {
        SolidPolyPourFillStyle = 0,
        HatchPolyPourFillStyle = 1,
    }
}

api_enum! {
    /// `PortBorderSides` (§4).
    PortBorderSides {
        BottomBorderSide = 0,
        RightBorderSide = 1,
        TopBorderSide = 2,
        LeftBorderSide = 3,
    }
}

api_enum! {
    /// `PortDirections` (§4; no `Sup`, unlike `PinDirections`).
    PortDirections {
        NCPortDirection = 0,
        InPortDirection = 1,
        OutPortDirection = 2,
        IOPortDirection = 3,
        OCPortDirection = 4,
        PwrPortDirection = 5,
        PasPortDirection = 6,
        HizPortDirection = 7,
    }
}

impl PortDirections {
    /// The default port direction (§4; `Ports.add` defaults to IO).
    pub const DEFAULT: Self = Self::IOPortDirection;
}

api_enum! {
    /// `RouteConnect` (§4).
    RouteConnect {
        AllRouteConnect = 0,
        AnyRouteConnect = 1,
    }
}

api_flags! {
    /// `SmdFlags` (§4, flags).
    SmdFlags {
        NoneSmdFlag = 0,
        StopSmdFlag = 1,
        ThermalsSmdFlag = 2,
        CreamSmdFlag = 4,
    }
}

api_enum! {
    /// `TextAlignments` (§4).
    TextAlignments {
        BottomLeftTextAlignment = 0,
        BottomCenterTextAlignment = 1,
        BottomRightTextAlignment = 2,
        CenterLeftTextAlignment = 3,
        CenterTextAlignment = 4,
        CenterRightTextAlignment = 5,
        TopLeftTextAlignment = 6,
        TopCenterTextAlignment = 7,
        TopRightTextAlignment = 8,
    }
}

api_enum! {
    /// `VerticalTextModes` (§4).
    VerticalTextModes {
        UpVerticalTextMode = 0,
        DownVerticalTextMode = 1,
    }
}

api_enum! {
    /// `ViaFlags` (§4; `NoneViaFlag=0` means tented).
    ViaFlags {
        NoneViaFlag = 0,
        StopViaFlag = 1,
    }
}

api_enum! {
    /// `ViaShapes` (§4; inner layers are always round).
    ViaShapes {
        SquareViaShape = 0,
        RoundViaShape = 1,
        OctagonViaShape = 2,
    }
}

api_enum! {
    /// `ViaSolderMasks` (§4; read-only).
    ViaSolderMasks {
        AutoViaSolderMask = 0,
        TentedViaSolderMask = 1,
        OffsetViaSolderMask = 2,
    }
}

api_enum! {
    /// `WireStyles` (§4).
    WireStyles {
        ContinuousWireStyle = 0,
        LongDashWireStyle = 1,
        ShortDashWireStyle = 2,
        DashDotWireStyle = 3,
    }
}

impl BendStyles {
    /// The polyline (both endpoints included) a wire from `start` to `end` follows
    /// under this bend style (§4).
    ///
    /// Degenerate spans — dx = 0, dy = 0 or |dx| = |dy| — give one straight wire for
    /// every style; otherwise the corner/45° rules of §4 apply. Coordinates are
    /// exact integers, so every returned point is exact.
    #[must_use]
    pub fn wire_points(self, start: (i32, i32), end: (i32, i32)) -> Vec<(i32, i32)> {
        let dx = i64::from(end.0) - i64::from(start.0);
        let dy = i64::from(end.1) - i64::from(start.1);
        let adx = dx.abs();
        let ady = dy.abs();
        if dx == 0 || dy == 0 || adx == ady {
            return vec![start, end];
        }
        let sx_sign = if dx > 0 { 1 } else { -1 };
        let sy_sign = if dy > 0 { 1 } else { -1 };
        match self {
            Self::StraightBendStyle => vec![start, end],
            Self::HorizontalThenVerticalBendStyle => vec![start, (end.0, start.1), end],
            Self::VerticalThenHorizontalBendStyle => vec![start, (start.0, end.1), end],
            Self::StraightThenDiagonalBendStyle => {
                // Axis-aligned run along the larger axis for (larger − smaller).
                let (larger, smaller) = if adx > ady { (adx, ady) } else { (ady, adx) };
                let run = larger - smaller;
                let mid = if adx > ady {
                    (start.0 + (run * sx_sign) as i32, start.1)
                } else {
                    (start.0, start.1 + (run * sy_sign) as i32)
                };
                vec![start, mid, end]
            }
            Self::DiagonalThenStraightBendStyle => {
                // 45° run for the smaller component in both axes, then straight
                // along the larger one.
                let smaller = adx.min(ady);
                let mid = (
                    start.0 + (smaller * sx_sign) as i32,
                    start.1 + (smaller * sy_sign) as i32,
                );
                vec![start, mid, end]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_round_trip() {
        assert_eq!(BendStyles::StraightThenDiagonalBendStyle.value(), 3);
        assert_eq!(
            BendStyles::from_i32(3),
            Some(BendStyles::StraightThenDiagonalBendStyle)
        );
        assert_eq!(BendStyles::from_i32(5), None);
        assert_eq!(DrillSymbols::NoneDrillSymbol.value(), -1);
        assert_eq!(
            DrillSymbols::from_i32(-1),
            Some(DrillSymbols::NoneDrillSymbol)
        );
        assert_eq!(DrillSymbols::from_i32(-2), None);
        assert_eq!(DrillSymbols::Mark2DrillSymbol.value(), 17);
    }

    #[test]
    fn poly_pour_connection_styles_have_no_value_one() {
        assert_eq!(PolyPourConnectionStyles::from_i32(1), None);
        assert_eq!(
            PolyPourConnectionStyles::from_i32(2),
            Some(PolyPourConnectionStyles::DirectPolyPourConnectionStyle)
        );
    }

    #[test]
    fn pin_directions_carry_sup_and_port_directions_do_not() {
        assert_eq!(PinDirections::SupPinDirection.value(), 8);
        assert_eq!(PortDirections::from_i32(8), None);
        assert_eq!(PortDirections::DEFAULT, PortDirections::IOPortDirection);
        assert_eq!(GateAddLevels::DEFAULT, GateAddLevels::NextGateAddLevel);
    }

    #[test]
    fn pin_lengths_carry_their_unit_lengths() {
        assert_eq!(PinLengths::PointPinLength.length_units(), 0);
        assert_eq!(PinLengths::ShortPinLength.length_units(), 812_800);
        assert_eq!(PinLengths::MiddlePinLength.length_units(), 1_625_600);
        assert_eq!(PinLengths::LongPinLength.length_units(), 2_438_400);
    }

    #[test]
    fn flag_sets_combine() {
        let mut flags = PadFlags::NonePadFlag;
        flags.insert(PadFlags::StopPadFlag);
        flags.insert(PadFlags::ThermalsPadFlag);
        assert_eq!(flags.value(), 3);
        assert!(flags.contains(PadFlags::StopPadFlag));
        assert!(!flags.contains(PadFlags::FirstPadFlag));
        flags.toggle(PadFlags::FirstPadFlag);
        assert_eq!(flags.value(), 7);
        flags.remove(PadFlags::ThermalsPadFlag);
        assert_eq!(flags.value(), 5);
        assert!(
            LibrarySearchFields::AllLibrarySearchFields
                .contains(LibrarySearchFields::AttributesLibrarySearchField)
        );
        assert_eq!(LibraryTypeFlags::AllLibraryTypeFlags.value(), 7);
        let mut smd = SmdFlags::from_bits(5);
        smd.remove(SmdFlags::CreamSmdFlag);
        assert_eq!(smd.value(), 1);
    }

    #[test]
    fn bend_style_corners_follow_the_table() {
        use BendStyles::*;
        // Generic span: dx = 10, dy = 4.
        let start = (0, 0);
        let end = (10, 4);
        assert_eq!(
            StraightBendStyle.wire_points(start, end),
            vec![(0, 0), (10, 4)]
        );
        assert_eq!(
            HorizontalThenVerticalBendStyle.wire_points(start, end),
            vec![(0, 0), (10, 0), (10, 4)]
        );
        assert_eq!(
            VerticalThenHorizontalBendStyle.wire_points(start, end),
            vec![(0, 0), (0, 4), (10, 4)]
        );
        assert_eq!(
            StraightThenDiagonalBendStyle.wire_points(start, end),
            vec![(0, 0), (6, 0), (10, 4)]
        );
        assert_eq!(
            DiagonalThenStraightBendStyle.wire_points(start, end),
            vec![(0, 0), (4, 4), (10, 4)]
        );
        // Negative directions keep the signs.
        assert_eq!(
            StraightThenDiagonalBendStyle.wire_points((10, 10), (0, 4)),
            vec![(10, 10), (6, 10), (0, 4)]
        );
        assert_eq!(
            DiagonalThenStraightBendStyle.wire_points((0, 0), (4, 10)),
            vec![(0, 0), (4, 4), (4, 10)]
        );
    }

    #[test]
    fn degenerate_spans_are_straight_for_every_style() {
        for style in [
            BendStyles::StraightBendStyle,
            BendStyles::HorizontalThenVerticalBendStyle,
            BendStyles::VerticalThenHorizontalBendStyle,
            BendStyles::StraightThenDiagonalBendStyle,
            BendStyles::DiagonalThenStraightBendStyle,
        ] {
            // dx = 0.
            assert_eq!(style.wire_points((3, 3), (3, 9)), vec![(3, 3), (3, 9)]);
            // dy = 0.
            assert_eq!(style.wire_points((3, 3), (9, 3)), vec![(3, 3), (9, 3)]);
            // |dx| = |dy|.
            assert_eq!(style.wire_points((0, 0), (5, 5)), vec![(0, 0), (5, 5)]);
            assert_eq!(style.wire_points((0, 0), (5, -5)), vec![(0, 0), (5, -5)]);
            // dx = 0 and dy = 0.
            assert_eq!(style.wire_points((2, 2), (2, 2)), vec![(2, 2), (2, 2)]);
        }
    }
}

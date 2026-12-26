//! The integer codes stored in feature-face tags: what created a face (feature type), which
//! role the face plays in that feature (face tag type), the boolean operation of the feature
//! (operation type) and the pattern kind of a pattern tag.
//!
//! Records keep the raw integer, so values outside these tables survive a load and save
//! unchanged; the enums only give the known values a name.

macro_rules! coded_enum {
    (
        $(#[$meta:meta])*
        $name:ident { $($(#[$vmeta:meta])* $variant:ident = $value:expr,)+ }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$vmeta])* $variant,)+
        }

        impl $name {
            /// Every known value, in table order.
            pub const ALL: &[$name] = &[$($name::$variant,)+];

            /// The stored integer.
            pub const fn code(self) -> i32 {
                match self {
                    $($name::$variant => $value,)+
                }
            }

            /// The known value for a stored integer, or `None` for a value outside the table.
            pub fn from_code(code: i32) -> Option<Self> {
                match code {
                    $($value => Some($name::$variant),)+
                    _ => None,
                }
            }
        }
    };
}

coded_enum! {
    /// The kind of feature that created a tagged face. Flag-like codes below 10000, then
    /// sequential codes from 10000.
    FeatureType {
        /// Extrude.
        Extrude = 0x1,
        /// Revolve.
        Revolve = 0x2,
        /// Hole.
        Hole = 0x4,
        /// Fillet.
        Fillet = 0x8,
        /// Volume.
        Volume = 0x10,
        /// Chamfer.
        Chamfer = 0x20,
        /// Draft.
        Draft = 0x40,
        /// Rib.
        Rib = 0x80,
        /// Shell.
        Shell = 0x100,
        /// Sweep.
        Sweep = 0x200,
        /// Rectangular pattern.
        RectangularPattern = 0x400,
        /// Circular pattern.
        CircularPattern = 0x800,
        /// Complex pattern: stamped on its tags and tagged faces by the complex-pattern
        /// manager. The original's name table has no name for it and reports it as unknown.
        ComplexPattern = 0x801,
        /// Mirror.
        Mirror = 0x1000,
        /// Loft.
        Loft = 0x2000,
        /// Pattern along a path.
        PathPattern = 0x4000,
        /// Surface patch.
        Patch = 0x8000,
        /// Thicken.
        Thicken = 0x10000,
        /// Surface offset.
        Offset = 0x20000,
        /// Sculpt (form).
        Sculpt = 0x40000,
        /// Surface extend.
        Extend = 0x80000,
        /// Stitch.
        Stitch = 0x100000,
        /// Thread.
        Thread = 0x200000,
        /// Coil.
        Coil = 0x400000,
        /// Pipe.
        Pipe = 0x800000,
        /// Form pipe.
        TSplinePipe = 0x1000000,
        /// Ruled surface.
        Ruled = 0x2000000,
        /// Form match.
        TSplineMatch = 0x4000000,
        /// A user-defined feature.
        UserDefined = 10000,
        /// Offset faces.
        OffsetFaces = 0x2711,
        /// Box primitive.
        BoxPrimitive = 0x2712,
        /// Sphere primitive.
        SpherePrimitive = 0x2713,
        /// Cylinder primitive.
        CylinderPrimitive = 0x2714,
        /// Split body.
        SplitBody = 0x2715,
        /// Combine.
        Combine = 0x2716,
        /// Split face.
        SplitFace = 0x2717,
        /// Replace face.
        ReplaceFace = 0x2718,
        /// Delete face.
        DeleteFace = 0x2719,
        /// Parting-line split.
        PartingLineSplit = 0x271a,
        /// Surface delete face.
        SurfaceDeleteFace = 0x271b,
        /// Web.
        Web = 0x271c,
        /// Scale.
        Scale = 0x271d,
        /// Surface trim.
        SurfaceTrim = 0x271e,
        /// Surface gap fill.
        SurfaceGapFill = 0x2723,
        /// Mid-surface faces.
        MidSurfaceFaces = 0x2724,
        /// Surface shell.
        SurfaceShell = 0x2725,
        /// Remove faces.
        RemoveFaces = 0x2726,
        /// Remove details.
        RemoveDetails = 0x2727,
        /// Replace with primitive.
        ReplaceWithPrimitive = 0x2728,
        /// Enclosure.
        Enclosure = 0x2729,
        /// Emboss.
        Emboss = 0x272a,
        /// Surface untrim.
        SurfaceUntrim = 0x272b,
        /// Rip.
        Rip = 0x2737,
        /// Lofted flange.
        LoftedFlange = 0x273d,
        /// Boss.
        Boss = 0x2775,
        /// Snap fit.
        SnapFit = 0x2776,
        /// Rest.
        Rest = 0x2777,
        /// Lip.
        Lip = 0x2778,
        /// Stock model.
        StockModel = 0x2779,
        /// Projection into a sketch.
        SketchProject = 0x277b,
    }
}

coded_enum! {
    /// The role a tagged face plays in the feature that created it.
    FeatureFaceTagType {
        /// No particular role.
        General = 0,
        /// Extrude cap face.
        ExtrudeCap = 1,
        /// Extrude face that follows a profile curve.
        ExtrudeClue = 2,
        /// Extrude base face.
        ExtrudeBase = 3,
        /// Extrude side face.
        ExtrudeSide = 4,
        /// Extrude side face produced by an intersection.
        ExtrudeSideIntersection = 5,
        /// Extrude profile-curve face produced by an intersection.
        ExtrudeClueIntersection = 6,
        /// Hole wall.
        HoleFace = 0x65,
        /// Flat hole bottom.
        HoleBottomFlat = 0x66,
        /// Angled (drill point) hole bottom.
        HoleBottomAngle = 0x67,
        /// Counterbore wall.
        HoleCBore = 0x68,
        /// Counterbore floor.
        HoleCBoreFlat = 0x69,
        /// Countersink cone.
        HoleCSink = 0x6a,
        /// Countersink flat.
        HoleCSinkFlat = 0x6b,
        /// Tapered-thread tool body face.
        TaperThreadToolBody = 0x6d,
        /// Tapered-thread flat bottom.
        TaperThreadBottomFlat = 0x6e,
        /// Revolve side face.
        RevolveSide = 0xc9,
        /// Revolve side face that follows a profile curve.
        RevolveSideClue = 0xca,
        /// Revolve cap face of a join.
        RevolveJoin = 0xcb,
        /// Revolve cap face of a cut.
        RevolveCut = 0xcc,
        /// Fillet face.
        FilletSide = 0x12d,
        /// Fillet connecting face.
        FilletConnect = 0x12e,
        /// Chamfer base face.
        ChamferBase = 0x191,
        /// Chamfer face.
        ChamferSide = 0x192,
        /// Sweep profile face.
        SweepProfile = 0x259,
        /// Sweep side face.
        SweepSide = 0x25a,
        /// Sweep start cap.
        SweepStart = 0x25b,
        /// Sweep end cap.
        SweepEnd = 0x25c,
        /// Shell inner face.
        ShellBase = 0x2bd,
        /// Rib base face.
        RibBase = 0x2ee,
        /// Rib side face.
        RibSide = 0x2ef,
        /// Drafted face.
        Draft = 0x321,
        /// Loft start face.
        LoftStart = 0x70b,
        /// Loft lateral face.
        LoftLateral = 0x70c,
        /// Loft end face.
        LoftEnd = 0x70d,
        /// Patch face.
        Patch = 0x70e,
        /// Thicken face.
        Thicken = 0x70f,
        /// Offset face.
        Offset = 0x710,
        /// Sculpt face.
        Sculpt = 0x711,
        /// Face carrying a cosmetic (not modeled) thread.
        CosmeticThread = 0x76d,
        /// Face carrying a modeled thread.
        PhysicalThread = 0x76e,
    }
}

impl FeatureFaceTagType {
    /// Whether a stored face tag type marks a lateral face: extrude side, revolve side or
    /// sweep side.
    pub fn is_lateral_code(code: i32) -> bool {
        matches!(
            Self::from_code(code),
            Some(Self::ExtrudeSide | Self::RevolveSide | Self::SweepSide)
        )
    }
}

coded_enum! {
    /// The boolean operation of the feature that created a tagged face. The public API's
    /// operation values are these codes minus one.
    OperationType {
        /// Join.
        Join = 1,
        /// Cut.
        Cut = 2,
        /// Intersect.
        Intersect = 3,
        /// New body.
        NewBody = 4,
        /// New component.
        NewComponent = 5,
        /// No boolean operation; the payload default, used by every thread tag.
        Unspecified = 6,
    }
}

impl OperationType {
    /// The public API operation value for this code (join 0 … new component 4); `None` for
    /// [`OperationType::Unspecified`].
    pub fn api_value(self) -> Option<i32> {
        match self {
            Self::Unspecified => None,
            other => Some(other.code() - 1),
        }
    }
}

coded_enum! {
    /// The pattern kind stored in a pattern tag; the same codes as the pattern entries of
    /// [`FeatureType`].
    PatternType {
        /// Rectangular pattern.
        Rectangular = 0x400,
        /// Circular pattern.
        Circular = 0x800,
        /// Complex pattern.
        Complex = 0x801,
        /// Mirror.
        Mirror = 0x1000,
        /// Pattern along a path.
        Path = 0x4000,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip_through_the_tables() {
        for value in FeatureType::ALL {
            assert_eq!(FeatureType::from_code(value.code()), Some(*value));
        }
        for value in FeatureFaceTagType::ALL {
            assert_eq!(FeatureFaceTagType::from_code(value.code()), Some(*value));
        }
        assert_eq!(FeatureType::ALL.len(), 60);
        assert_eq!(
            FeatureType::from_code(0x801),
            Some(FeatureType::ComplexPattern)
        );
        assert_eq!(PatternType::from_code(0x801), Some(PatternType::Complex));
        assert_eq!(FeatureFaceTagType::ALL.len(), 41);
    }

    #[test]
    fn values_outside_the_tables_are_not_named() {
        assert_eq!(FeatureType::from_code(0), None);
        assert_eq!(FeatureType::from_code(0x271f), None);
        assert_eq!(FeatureFaceTagType::from_code(0x6c), None);
        assert_eq!(OperationType::from_code(0), None);
        assert_eq!(OperationType::from_code(7), None);
    }

    #[test]
    fn sequential_feature_codes_start_at_ten_thousand() {
        assert_eq!(FeatureType::UserDefined.code(), 0x2710);
        assert_eq!(FeatureType::Thread.code(), 0x200000);
        assert_eq!(FeatureType::StockModel.code(), 0x2779);
    }

    #[test]
    fn lateral_faces_are_the_three_side_types() {
        let lateral: Vec<i32> = FeatureFaceTagType::ALL
            .iter()
            .map(|t| t.code())
            .filter(|c| FeatureFaceTagType::is_lateral_code(*c))
            .collect();
        assert_eq!(lateral, vec![4, 0xc9, 0x25a]);
        assert!(!FeatureFaceTagType::is_lateral_code(12345));
    }

    #[test]
    fn operation_codes_are_api_values_plus_one() {
        assert_eq!(OperationType::Join.api_value(), Some(0));
        assert_eq!(OperationType::NewComponent.api_value(), Some(4));
        assert_eq!(OperationType::Unspecified.api_value(), None);
        assert_eq!(OperationType::Unspecified.code(), 6);
    }

    #[test]
    fn pattern_codes_match_the_feature_codes() {
        assert_eq!(
            PatternType::Rectangular.code(),
            FeatureType::RectangularPattern.code()
        );
        assert_eq!(
            PatternType::Circular.code(),
            FeatureType::CircularPattern.code()
        );
        assert_eq!(PatternType::Mirror.code(), FeatureType::Mirror.code());
        assert_eq!(PatternType::Path.code(), FeatureType::PathPattern.code());
    }
}

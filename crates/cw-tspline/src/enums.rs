//! The enumerations of the T-Spline layer (§3.1), with the raw values the
//! wire formats and the kernel carry. Ordinals are implicit C++ values that
//! start at 0; these integers are what crosses the API boundary.

/// `TSplineDisplayModes` (§3.1): the display mode of a T-Spline body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum DisplayMode {
    /// Raw 0: show the cage only.
    #[default]
    ControlFrameOnly = 0,
    /// Raw 1: show the cage and the smooth surface.
    ControlFrameAndSmooth = 1,
    /// Raw 2: the smooth surface only.
    Smooth = 2,
}

impl DisplayMode {
    /// The raw ordinal.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// Decodes a raw ordinal; values outside 0..=2 decode to raw 0.
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        match raw {
            1 => Self::ControlFrameAndSmooth,
            2 => Self::Smooth,
            _ => Self::ControlFrameOnly,
        }
    }
}

/// `FormInsertionModes` (§3.1): how a form insert places its entities.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum FormInsertionMode {
    /// Raw 0: add the fewest control points.
    #[default]
    Simple = 0,
    /// Raw 1: add extra control points so the limit surface is unchanged.
    Exact = 1,
}

impl FormInsertionMode {
    /// The raw ordinal.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// Decodes a raw ordinal; values outside 0..=1 decode to raw 0.
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        match raw {
            1 => Self::Exact,
            _ => Self::Simple,
        }
    }

    /// The API setters of §6.4 and §6.5 reject a value other than 0 or 1
    /// with code 3, so the API layer needs a strict decode.
    ///
    /// Returns `None` for values outside 0..=1.
    #[must_use]
    pub const fn try_from_raw(raw: i32) -> Option<Self> {
        match raw {
            0 => Some(Self::Simple),
            1 => Some(Self::Exact),
            _ => None,
        }
    }
}

/// `FormEdgeInsertionSides` (§3.1): which side of the input edge an
/// insertion takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum FormEdgeInsertionSide {
    /// Raw 0: new edges on one side.
    #[default]
    Single = 0,
    /// Raw 1: new edges on both sides.
    Both = 1,
}

impl FormEdgeInsertionSide {
    /// The raw ordinal.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// Decodes a raw ordinal; values outside 0..=1 decode to raw 0.
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        match raw {
            1 => Self::Both,
            _ => Self::Single,
        }
    }

    /// Strict API decode: `None` for values outside 0..=1 (the §6.4 setters
    /// reject those with code 3).
    #[must_use]
    pub const fn try_from_raw(raw: i32) -> Option<Self> {
        match raw {
            0 => Some(Self::Single),
            1 => Some(Self::Both),
            _ => None,
        }
    }
}

/// `TSplineRelationshipTypes` (§3.1): the relationship an input set has to
/// the entities [`getRelatedEntities`](crate::TSplineManager::get_related_entities)
/// returns. Raw values 0..14.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum RelationshipType {
    /// Raw 0: add immediate neighbours.
    Grow = 0,
    /// Raw 1: drop entities on the set boundary.
    Shrink = 1,
    /// Raw 2: full closed loop through the input.
    Loop = 2,
    /// Raw 3: extend the loop.
    LoopGrow = 3,
    /// Raw 4: retract the loop.
    LoopShrink = 4,
    /// Raw 5: one step +X (X from `transform`).
    NextX = 5,
    /// Raw 6: one step +Y.
    NextY = 6,
    /// Raw 7: one step −X.
    PreviousX = 7,
    /// Raw 8: one step −Y.
    PreviousY = 8,
    /// Raw 9: parallel edge ring.
    Ring = 9,
    /// Raw 10: extend the ring.
    RingGrow = 10,
    /// Raw 11: retract the ring.
    RingShrink = 11,
    /// Raw 12: all same-type entities not in the input.
    Invert = 12,
    /// Raw 13: entities spanning between inputs.
    Range = 13,
    /// Raw 14: faces of the strut/hole quad region.
    Feature = 14,
}

impl RelationshipType {
    /// The raw ordinal.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// Decodes a raw ordinal; values outside 0..=14 decode to raw 0.
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        match raw {
            1 => Self::Shrink,
            2 => Self::Loop,
            3 => Self::LoopGrow,
            4 => Self::LoopShrink,
            5 => Self::NextX,
            6 => Self::NextY,
            7 => Self::PreviousX,
            8 => Self::PreviousY,
            9 => Self::Ring,
            10 => Self::RingGrow,
            11 => Self::RingShrink,
            12 => Self::Invert,
            13 => Self::Range,
            14 => Self::Feature,
            _ => Self::Grow,
        }
    }

    /// Strict API decode: `None` for values outside 0..=14 (the §6.1 input
    /// check rejects those with code 3).
    #[must_use]
    pub const fn try_from_raw(raw: i32) -> Option<Self> {
        match raw {
            0 => Some(Self::Grow),
            1 => Some(Self::Shrink),
            2 => Some(Self::Loop),
            3 => Some(Self::LoopGrow),
            4 => Some(Self::LoopShrink),
            5 => Some(Self::NextX),
            6 => Some(Self::NextY),
            7 => Some(Self::PreviousX),
            8 => Some(Self::PreviousY),
            9 => Some(Self::Ring),
            10 => Some(Self::RingGrow),
            11 => Some(Self::RingShrink),
            12 => Some(Self::Invert),
            13 => Some(Self::Range),
            14 => Some(Self::Feature),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_modes_match_section_3_1() {
        assert_eq!(DisplayMode::ControlFrameOnly.raw(), 0);
        assert_eq!(DisplayMode::ControlFrameAndSmooth.raw(), 1);
        assert_eq!(DisplayMode::Smooth.raw(), 2);
        assert_eq!(DisplayMode::from_raw(0), DisplayMode::ControlFrameOnly);
        assert_eq!(DisplayMode::from_raw(1), DisplayMode::ControlFrameAndSmooth);
        assert_eq!(DisplayMode::from_raw(2), DisplayMode::Smooth);
        // Out-of-range raw values decode to raw 0's variant.
        assert_eq!(DisplayMode::from_raw(-1), DisplayMode::ControlFrameOnly);
        assert_eq!(DisplayMode::from_raw(3), DisplayMode::ControlFrameOnly);
    }

    #[test]
    fn form_insertion_modes_match_section_3_1() {
        assert_eq!(FormInsertionMode::Simple.raw(), 0);
        assert_eq!(FormInsertionMode::Exact.raw(), 1);
        assert_eq!(FormInsertionMode::from_raw(1), FormInsertionMode::Exact);
        assert_eq!(FormInsertionMode::from_raw(2), FormInsertionMode::Simple);
        assert_eq!(
            FormInsertionMode::try_from_raw(0),
            Some(FormInsertionMode::Simple)
        );
        assert_eq!(
            FormInsertionMode::try_from_raw(1),
            Some(FormInsertionMode::Exact)
        );
        assert_eq!(FormInsertionMode::try_from_raw(2), None);
        assert_eq!(FormInsertionMode::try_from_raw(-1), None);
    }

    #[test]
    fn form_edge_insertion_sides_match_section_3_1() {
        assert_eq!(FormEdgeInsertionSide::Single.raw(), 0);
        assert_eq!(FormEdgeInsertionSide::Both.raw(), 1);
        assert_eq!(
            FormEdgeInsertionSide::from_raw(1),
            FormEdgeInsertionSide::Both
        );
        assert_eq!(FormEdgeInsertionSide::try_from_raw(2), None);
    }

    #[test]
    fn relationship_types_match_section_3_1() {
        let expected = [
            (RelationshipType::Grow, 0),
            (RelationshipType::Shrink, 1),
            (RelationshipType::Loop, 2),
            (RelationshipType::LoopGrow, 3),
            (RelationshipType::LoopShrink, 4),
            (RelationshipType::NextX, 5),
            (RelationshipType::NextY, 6),
            (RelationshipType::PreviousX, 7),
            (RelationshipType::PreviousY, 8),
            (RelationshipType::Ring, 9),
            (RelationshipType::RingGrow, 10),
            (RelationshipType::RingShrink, 11),
            (RelationshipType::Invert, 12),
            (RelationshipType::Range, 13),
            (RelationshipType::Feature, 14),
        ];
        for (kind, raw) in expected {
            assert_eq!(kind.raw(), raw);
            assert_eq!(RelationshipType::from_raw(raw), kind);
            assert_eq!(RelationshipType::try_from_raw(raw), Some(kind));
        }
        // Out-of-range raw values: lenient decode falls back to raw 0, strict
        // decode refuses (§6.1 input check).
        assert_eq!(RelationshipType::from_raw(-1), RelationshipType::Grow);
        assert_eq!(RelationshipType::from_raw(15), RelationshipType::Grow);
        assert_eq!(RelationshipType::try_from_raw(-1), None);
        assert_eq!(RelationshipType::try_from_raw(15), None);
        assert_eq!(RelationshipType::try_from_raw(i32::MAX), None);
    }
}

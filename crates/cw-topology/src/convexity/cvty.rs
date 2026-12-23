//! The convexity flag set of a point or a stretch of an edge, and the edge
//! convexity classes it reduces to.

/// The convexity flags of a point or of a stretch of an edge. Several can
/// hold at once (a tangent point may also be convex in curvature).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Cvty(pub u32);

impl Cvty {
    /// The faces meet at a convex angle.
    pub const CONVEX: u32 = 0x1;
    /// The faces meet at a concave angle.
    pub const CONCAVE: u32 = 0x2;
    /// The faces meet tangentially.
    pub const TANGENT: u32 = 0x4;
    /// The across-curvatures change sign between the faces.
    pub const INFLECT: u32 = 0x8;
    /// Both convex and concave stretches occur.
    pub const MIXED: u32 = 0x10;
    /// The faces fold back on each other (opposite normals).
    pub const KNIFE: u32 = 0x20;
    /// Nothing could be decided.
    pub const UNKNOWN: u32 = 0x40;
    /// The faces' across-curvatures agree (with `TANGENT`: smooth to second
    /// order).
    pub const EQUAL_CURVATURES: u32 = 0x80;
    /// A face is flat across the edge.
    pub const FLAT: u32 = 0x100;

    /// No flag set.
    pub const UNSET: Self = Self(0);

    /// True when every flag of `mask` is set.
    #[must_use]
    pub const fn has(self, mask: u32) -> bool {
        self.0 & mask == mask
    }

    /// Sets or clears the flags of `mask`.
    pub fn set(&mut self, mask: u32, on: bool) {
        if on {
            self.0 |= mask;
        } else {
            self.0 &= !mask;
        }
    }

    /// Tangent and smooth to second order: sets both flags together.
    pub fn set_g2(&mut self, on: bool) {
        self.set(Self::TANGENT, on);
        self.set(Self::EQUAL_CURVATURES, on);
    }

    /// The edge class the flags reduce to: tangent first (smooth to second
    /// order when the curvatures agree), then knife, convex, concave, and
    /// unknown when none holds.
    #[must_use]
    pub const fn edge_class(self) -> EdgeConvexity {
        if self.0 & Self::TANGENT != 0 {
            if self.0 & Self::EQUAL_CURVATURES != 0 {
                return EdgeConvexity::SmoothG2;
            }
            return EdgeConvexity::Tangent;
        }
        if self.0 & Self::KNIFE != 0 {
            return EdgeConvexity::Knife;
        }
        if self.0 & Self::CONVEX != 0 {
            return EdgeConvexity::Convex;
        }
        if self.0 & Self::CONCAVE != 0 {
            return EdgeConvexity::Concave;
        }
        EdgeConvexity::Unknown
    }
}

/// The convexity class of an edge (or of one stretch of it), with the
/// numeric values the stored edge class uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EdgeConvexity {
    /// The faces meet at a concave angle.
    Concave = 0,
    /// The faces meet tangentially.
    Tangent = 2,
    /// The faces meet at a convex angle.
    Convex = 4,
    /// The faces fold back on each other.
    Knife = 6,
    /// Not decided (also what a stored class holds before it is computed).
    Unknown = 9,
    /// Tangent with agreeing across-curvatures.
    SmoothG2 = 11,
}

#[cfg(test)]
mod tests {
    use super::{Cvty, EdgeConvexity};

    #[test]
    fn tangent_outranks_every_other_flag() {
        let c = Cvty(Cvty::TANGENT | Cvty::CONVEX | Cvty::KNIFE);
        assert_eq!(c.edge_class(), EdgeConvexity::Tangent);
        let g2 = Cvty(Cvty::TANGENT | Cvty::EQUAL_CURVATURES);
        assert_eq!(g2.edge_class(), EdgeConvexity::SmoothG2);
    }

    #[test]
    fn knife_then_convex_then_concave_then_unknown() {
        assert_eq!(
            Cvty(Cvty::KNIFE | Cvty::CONVEX).edge_class(),
            EdgeConvexity::Knife
        );
        assert_eq!(
            Cvty(Cvty::CONVEX | Cvty::CONCAVE).edge_class(),
            EdgeConvexity::Convex
        );
        assert_eq!(Cvty(Cvty::CONCAVE).edge_class(), EdgeConvexity::Concave);
        assert_eq!(Cvty(Cvty::MIXED).edge_class(), EdgeConvexity::Unknown);
        assert_eq!(EdgeConvexity::SmoothG2 as i32, 11);
    }

    #[test]
    fn g2_sets_tangent_and_equal_curvatures() {
        let mut c = Cvty::UNSET;
        c.set_g2(true);
        assert!(c.has(Cvty::TANGENT | Cvty::EQUAL_CURVATURES));
        c.set_g2(false);
        assert_eq!(c, Cvty::UNSET);
    }
}

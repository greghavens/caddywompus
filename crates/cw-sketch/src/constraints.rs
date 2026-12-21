//! The minimal geometric-constraint records the sketch operations create.
//!
//! Fusion attaches constraints to entities through request objects; the sketch layer only
//! needs the constraint kinds its own operations are verified to submit: the midpoint
//! constraint `addByMidpoint` submits (internal code `0x1000`, the code
//! `GeometricConstraints.addMidPoint` uses), the symmetry constraints `mirror` submits
//! between each original and its mirror, and the coincident constraint split/trim submit
//! at the new boundary (kind settled by U-32 — registered in `UNCERTAIN.md`).

use crate::entity::EntityId;

/// A geometric constraint between entities of one sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometricConstraint {
    /// A midpoint constraint on a line: the point lies at the line's middle. `addByMidpoint`
    /// submits one of these (verified: the request pair is (a point, the new line) with
    /// internal code `0x1000`). Which point object is constrained — the caller's SketchPoint
    /// or the newly created middle point — is DT and registered in `UNCERTAIN.md`.
    MidPoint { line: EntityId, point: EntityId },
    /// A symmetry constraint between an original and its mirror. `mirror` adds one per
    /// mirrored pair; for lines these attach to the endpoint SketchPoints in Fusion — the
    /// crate models the pair at entity level and registers the attachment detail.
    Symmetry { first: EntityId, second: EntityId },
    /// A coincident constraint tying two pieces together at a shared boundary point.
    /// `split`/`trim` submit these when `createConstraints` is true; which constraint kinds
    /// they are (coincident, tangent or smooth) is U-32.
    Coincident { first: EntityId, second: EntityId },
}

impl GeometricConstraint {
    /// The entities this constraint references.
    #[must_use]
    pub fn entities(&self) -> [EntityId; 2] {
        match self {
            Self::MidPoint { line, point } => [*line, *point],
            Self::Symmetry { first, second } | Self::Coincident { first, second } => {
                [*first, *second]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constraint_entities_are_reported() {
        let c = GeometricConstraint::MidPoint { line: 1, point: 2 };
        assert_eq!(c.entities(), [1, 2]);
        let s = GeometricConstraint::Symmetry {
            first: 3,
            second: 4,
        };
        assert_eq!(s.entities(), [3, 4]);
    }
}

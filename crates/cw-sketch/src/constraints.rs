//! The minimal geometric-constraint records the sketch operations create.
//!
//! Fusion attaches constraints to entities through request objects; the sketch layer only
//! needs the constraint kinds its own operations are verified to submit: the midpoint
//! constraint `addByMidpoint` submits (internal code `0x1000`, the code
//! `GeometricConstraints.addMidPoint` uses), the symmetry constraints `mirror` submits
//! between each original and its mirror, the boundary constraints split/trim submit
//! (kinds verified per case — coincident at end trims, collinear between the pieces of a
//! middle line cut, concentric for split arcs and middle arc cuts; the raw codes come from
//! the constraint-name decoder @18017cc10), the tangent constraint the fillet creator
//! submits (two per fillet, one per trimmed pair), the
//! polygon constraint the polygon creators submit (internal code `0x2000`, §11.3) and
//! the smooth constraint the G2 blend creator submits (internal code `0x200`).

use crate::entity::EntityId;

/// A geometric constraint between entities of one sketch.
///
/// The polygon variant holds a variable-length entity list, so the enum cannot be `Copy`
/// (a forced rewrite of the reviewed enum — the other variants' shapes and semantics are
/// unchanged).
#[derive(Clone, Debug, PartialEq, Eq)]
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
    /// A coincident constraint tying two entities at a shared point. The trim end cuts
    /// submit one of these at the cut junction (raw code `1`, verified); the circle trim
    /// case submits one per arc endpoint. A line split adds none.
    Coincident { first: EntityId, second: EntityId },
    /// A concentric constraint between two curves sharing a centre (raw code `4`). Splitting
    /// an arc adds one between the original and the new piece; a middle cut of an arc adds
    /// one between the two new pieces (verified from the constraint-name decoder).
    Concentric { first: EntityId, second: EntityId },
    /// A collinear constraint between two curves on one line (raw code `2`). A middle cut of
    /// a line adds one between the two new pieces — the removed gap spans the cut, which the
    /// reference accepts (verified from the constraint-name decoder).
    Collinear { first: EntityId, second: EntityId },
    /// A tangent constraint between two curves touching at one point. The fillet creator
    /// records exactly two per fillet (one per trimmed input). The reference instead submits
    /// two type-`1` point-on-curve constraints (`addCoincidentConstraints` @18020a530) and
    /// the feature map records the result as two tangencies; the tangent point itself is not
    /// stored in the record (`UNCERTAIN.md` item 17).
    Tangent { first: EntityId, second: EntityId },
    /// A polygon constraint over a chain of lines with its centre point (§11.3, internal
    /// code `0x2000`). The polygon creators submit one of these on the chain's lines;
    /// a duplicate identical constraint makes the request fail (`SketchConstraintHasSameConstraint`).
    Polygon {
        /// The constrained lines, in chain order.
        vertices: Vec<EntityId>,
        /// The polygon's centre point.
        center: EntityId,
    },
    /// A smooth (G2) constraint between two curves matching in curvature at a shared
    /// boundary point. The G2 blend creator submits two of these (one per input pair);
    /// internal code `0x200`, verified from the producer list.
    Smooth { first: EntityId, second: EntityId },
}

impl GeometricConstraint {
    /// The entities this constraint references.
    #[must_use]
    pub fn entities(&self) -> Vec<EntityId> {
        match self {
            Self::MidPoint { line, point } => vec![*line, *point],
            Self::Symmetry { first, second }
            | Self::Coincident { first, second }
            | Self::Concentric { first, second }
            | Self::Collinear { first, second }
            | Self::Tangent { first, second }
            | Self::Smooth { first, second } => vec![*first, *second],
            Self::Polygon { vertices, center } => {
                let mut out = vertices.clone();
                out.push(*center);
                out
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
        assert_eq!(c.entities(), vec![1, 2]);
        let s = GeometricConstraint::Symmetry {
            first: 3,
            second: 4,
        };
        assert_eq!(s.entities(), vec![3, 4]);
    }

    #[test]
    fn tangent_and_polygon_constraints_report_their_entities() {
        let t = GeometricConstraint::Tangent {
            first: 7,
            second: 8,
        };
        assert_eq!(t.entities(), vec![7, 8]);
        let p = GeometricConstraint::Polygon {
            vertices: vec![10, 11, 12],
            center: 13,
        };
        assert_eq!(p.entities(), vec![10, 11, 12, 13]);
    }
}

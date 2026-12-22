//! The minimal geometric-constraint records the sketch operations create.
//!
//! The sketch layer only needs the constraint kinds its own operations are checked to
//! create: the midpoint constraint `addByMidpoint` creates (the same kind
//! `GeometricConstraints.addMidPoint` creates), the symmetry constraints `mirror` creates
//! between each original and its mirror, the boundary constraints split/trim create (kinds
//! checked per case — coincident at end trims, collinear between the pieces of a middle line
//! cut, concentric for split arcs and middle arc cuts), the tangent constraint the fillet
//! creator records (two per fillet, one per trimmed pair), the polygon constraint the polygon
//! creators create (§11.3) and the smooth constraint the G2 blend creator creates.
//!
//! The §11.2 `add*` creators also create the constraint kinds they name (parallel,
//! perpendicular, equal, …); those records are constructed by the creators in the
//! `constraint_creators` module.

use crate::entity::EntityId;

/// A geometric constraint between entities of one sketch.
///
/// The polygon variant holds a variable-length entity list, so the enum cannot be `Copy`
/// (a forced rewrite of the reviewed enum — the other variants' shapes and semantics are
/// unchanged).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GeometricConstraint {
    /// A midpoint constraint on a line: the point lies at the line's middle. `addByMidpoint`
    /// creates one of these between a point and the new line (checked 2026-12-21). Which
    /// point object is constrained — the caller's SketchPoint or the newly created middle
    /// point — is registered in `UNCERTAIN.md`.
    MidPoint { line: EntityId, point: EntityId },
    /// A symmetry constraint between an original and its mirror. `mirror` adds one per
    /// mirrored pair; for lines these attach to the endpoint SketchPoints in Fusion — the
    /// crate models the pair at entity level and registers the attachment detail.
    Symmetry { first: EntityId, second: EntityId },
    /// A coincident constraint tying two entities at a shared point. The trim end cuts
    /// create one of these at the cut junction (checked); the circle trim case creates one
    /// per arc endpoint. A line split adds none.
    Coincident { first: EntityId, second: EntityId },
    /// A concentric constraint between two curves sharing a centre. Splitting an arc adds
    /// one between the original and the new piece; a middle cut of an arc adds one between
    /// the two new pieces (checked).
    Concentric { first: EntityId, second: EntityId },
    /// A collinear constraint between two curves on one line. A middle cut of a line adds
    /// one between the two new pieces — the removed gap spans the cut, which the reference
    /// accepts (checked).
    Collinear { first: EntityId, second: EntityId },
    /// A tangent constraint between two curves touching at one point. The fillet creator
    /// records exactly two per fillet (one per trimmed input). Fusion instead ties the fillet
    /// to each input with a point-on-curve constraint and the result is recorded as two
    /// tangencies; the tangent point itself is not stored in the record (`UNCERTAIN.md`
    /// item 17).
    Tangent { first: EntityId, second: EntityId },
    /// A polygon constraint over a chain of lines with its centre point (§11.3). The polygon
    /// creators create one of these on the chain's lines; a duplicate identical constraint
    /// makes the call fail (`UNCERTAIN.md` item 14).
    Polygon {
        /// The constrained lines, in chain order.
        vertices: Vec<EntityId>,
        /// The polygon's centre point.
        center: EntityId,
    },
    /// A smooth (G2) constraint between two curves matching in curvature at a shared
    /// boundary point. The G2 blend creator creates two of these (one per input pair).
    Smooth { first: EntityId, second: EntityId },
    /// A parallel constraint between two lines (§11.2, `addParallel`). The public API's
    /// accessors are `lineOne`/`lineTwo`; the crate stores the pair.
    Parallel { first: EntityId, second: EntityId },
    /// A perpendicular constraint (§11.2, `addPerpendicular`/`addPerpendicular2`). The public
    /// API's accessors are `line` + `curve` (`addPerpendicular2`); the retired
    /// `addPerpendicular` takes two lines. The crate stores the pair.
    Perpendicular { first: EntityId, second: EntityId },
    /// An equal constraint between two curves: line–line (length) or arc/circle–arc/circle
    /// (radius) (§11.2, `addEqual`). The public API's accessors are `curveOne`/`curveTwo`;
    /// mismatched kinds are rejected by the creator.
    Equal { first: EntityId, second: EntityId },
    /// A point-on-curve constraint: the point lies on the curve. The public API has no
    /// `add*` member that creates it directly; Fusion's fillet ties its arc to the inputs
    /// with this kind (UNCERTAIN.md item 17). The crate's fillet records curve-level
    /// `Tangent` pairs instead (registered divergence (a) there).
    PointOn { point: EntityId, curve: EntityId },
    /// A point-on-surface constraint. The API family is `addCoincidentToSurface` /
    /// `addLineOnPlanarSurface` / `addLineParallelToPlanarSurface` /
    /// `addPerpendicularToSurface` (§11.2); every one of them takes a `Base` surface
    /// (BRepFace or ConstructionPlane) the crate has no representation for, so the record
    /// carries the point only and the surface absence is registered (`UNCERTAIN.md` item 21).
    /// The lost WIP named the variant `OnSurface`.
    OnSurface { point: EntityId },
    /// An axis constraint: the public API has no class and no `add*` member for it
    /// (§11.2/§11.3 list none). The record shape is inferred from the lost WIP and
    /// registered (`UNCERTAIN.md` item 21).
    Axis { entity: EntityId },
    /// A lock ("fix") constraint: the public API offers no way to create a fix constraint —
    /// entities are fixed through `SketchEntity.isFixed` (§11.2), and the crate's entities
    /// carry `is_fixed`. The variant exists because the lost WIP carried a solver-level
    /// record; its shape is registered (`UNCERTAIN.md` item 21).
    Lock { entity: EntityId },
    /// A horizontal constraint on a line (§11.2, `addHorizontal`): the line runs along the
    /// sketch X axis.
    Horizontal { line: EntityId },
    /// A vertical constraint on a line (§11.2, `addVertical`): the line runs along the
    /// sketch Y axis.
    Vertical { line: EntityId },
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
            | Self::Smooth { first, second }
            | Self::Parallel { first, second }
            | Self::Perpendicular { first, second }
            | Self::Equal { first, second } => vec![*first, *second],
            Self::PointOn { point, curve } => vec![*point, *curve],
            Self::OnSurface { point } => vec![*point],
            Self::Axis { entity } | Self::Lock { entity } => vec![*entity],
            Self::Horizontal { line } | Self::Vertical { line } => vec![*line],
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

    #[test]
    fn creator_less_variants_report_their_entities() {
        // The variants the §11.2 add* members construct are covered by the creator tests;
        // PointOn/OnSurface/Axis/Lock have no API producer (UNCERTAIN.md item 21) and are
        // constructed here directly so the deletion wiring sees them too.
        let point_on = GeometricConstraint::PointOn {
            point: 20,
            curve: 21,
        };
        assert_eq!(point_on.entities(), vec![20, 21]);
        let on_surface = GeometricConstraint::OnSurface { point: 22 };
        assert_eq!(on_surface.entities(), vec![22]);
        let axis = GeometricConstraint::Axis { entity: 23 };
        assert_eq!(axis.entities(), vec![23]);
        let lock = GeometricConstraint::Lock { entity: 24 };
        assert_eq!(lock.entities(), vec![24]);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn lost_variant_shapes_are_inferred() {
        // UNCERTAIN.md item 21: PointOn/OnSurface/Axis/Lock have no public API class and no
        // add* member (§11.2/§11.3 record none — the "fix" constraint has no API at all, and
        // the OnSurface family takes a Base surface the crate cannot represent). Their record
        // shapes are inferred from the lost WIP; differential confirmation against the
        // reference should replace them.
        let point_on = GeometricConstraint::PointOn { point: 1, curve: 2 };
        assert_eq!(point_on.entities(), vec![1, 2]);
        let on_surface = GeometricConstraint::OnSurface { point: 3 };
        assert_eq!(on_surface.entities(), vec![3]);
        let axis = GeometricConstraint::Axis { entity: 4 };
        assert_eq!(axis.entities(), vec![4]);
        let lock = GeometricConstraint::Lock { entity: 5 };
        assert_eq!(lock.entities(), vec![5]);
    }
}

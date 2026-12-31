//! The minimal geometric-constraint records the sketch operations create.
//!
//! The sketch layer only needs the constraint kinds its own operations are checked to
//! create: the midpoint constraint `addByMidpoint` creates (the same kind
//! `GeometricConstraints.addMidPoint` creates), the symmetry constraints `mirror` creates
//! between the mirrored points and curves and their sources, the boundary constraints split/trim create (kinds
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
    /// creates one of these between a point and the new line: the caller's SketchPoint when
    /// the midpoint input is one, otherwise a new point created at the line's middle.
    MidPoint { line: EntityId, point: EntityId },
    /// A symmetry constraint: `first` and `second` are mirror images about the sketch line
    /// `line`. `mirror` adds one for every mirrored point other than a centre point and one
    /// for every mirrored curve other than a line (a line is held symmetric through its
    /// two end points).
    Symmetry {
        first: EntityId,
        second: EntityId,
        line: EntityId,
    },
    /// A coincident constraint (§11.2, `addCoincident(point, sketchEntity)`): `first` is a
    /// sketch point and `second` is another point (the two coincide) or a curve (the point
    /// lies on it — there is no separate point-on-curve kind). Trim ties each new boundary
    /// point to the cutter that produced it with one of these.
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
    /// records exactly two per fillet (one per trimmed input); the default blend curve adds
    /// one per end.
    Tangent { first: EntityId, second: EntityId },
    /// A polygon constraint over a chain of lines with its centre point (§11.3). The polygon
    /// creators create one of these on the chain's lines; a duplicate identical constraint
    /// makes the call fail.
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
    /// A coincident-to-surface constraint (§11.2, `addCoincidentToSurface(point, surface)`):
    /// the point lies on a B-Rep face or construction plane. The surface argument has no
    /// representation in this crate yet, so the record carries the point only.
    CoincidentToSurface { point: EntityId },
    /// A horizontal constraint on a line (§11.2, `addHorizontal`): the line runs along the
    /// sketch X axis.
    Horizontal { line: EntityId },
    /// A vertical constraint on a line (§11.2, `addVertical`): the line runs along the
    /// sketch Y axis.
    Vertical { line: EntityId },
    /// Two points level with each other (§11.2, `addHorizontalPoints`): the same Y.
    HorizontalPoints { first: EntityId, second: EntityId },
    /// Two points above each other (§11.2, `addVerticalPoints`): the same X.
    VerticalPoints { first: EntityId, second: EntityId },
}

impl GeometricConstraint {
    /// The entities this constraint references.
    #[must_use]
    pub fn entities(&self) -> Vec<EntityId> {
        match self {
            Self::MidPoint { line, point } => vec![*line, *point],
            Self::Symmetry {
                first,
                second,
                line,
            } => vec![*first, *second, *line],
            Self::Coincident { first, second }
            | Self::Concentric { first, second }
            | Self::Collinear { first, second }
            | Self::Tangent { first, second }
            | Self::Smooth { first, second }
            | Self::Parallel { first, second }
            | Self::Perpendicular { first, second }
            | Self::HorizontalPoints { first, second }
            | Self::VerticalPoints { first, second }
            | Self::Equal { first, second } => vec![*first, *second],
            Self::CoincidentToSurface { point } => vec![*point],
            Self::Horizontal { line } | Self::Vertical { line } => vec![*line],
            Self::Polygon { vertices, center } => {
                let mut out = vertices.clone();
                out.push(*center);
                out
            }
        }
    }

    /// The same constraint with its two entities in each other's place, so that solving it
    /// moves the other one; `None` for a constraint that is not between two entities. An
    /// entity then may have the place of another kind of entity (a curve that of the point
    /// on it): solving takes either.
    #[must_use]
    pub(crate) fn exchanged(&self) -> Option<Self> {
        let (a, b) = match (self, self.entities().as_slice()) {
            (Self::Polygon { .. }, _) => return None,
            (_, [a, b, ..]) => (*a, *b),
            _ => return None,
        };
        Some(self.map_entities(|e| match e {
            e if e == a => b,
            e if e == b => a,
            e => e,
        }))
    }

    /// The same constraint with every referenced entity replaced through `f`.
    #[must_use]
    pub(crate) fn map_entities(&self, f: impl Fn(EntityId) -> EntityId) -> Self {
        match self {
            Self::MidPoint { line, point } => Self::MidPoint {
                line: f(*line),
                point: f(*point),
            },
            Self::Symmetry {
                first,
                second,
                line,
            } => Self::Symmetry {
                first: f(*first),
                second: f(*second),
                line: f(*line),
            },
            Self::Coincident { first, second } => Self::Coincident {
                first: f(*first),
                second: f(*second),
            },
            Self::Concentric { first, second } => Self::Concentric {
                first: f(*first),
                second: f(*second),
            },
            Self::Collinear { first, second } => Self::Collinear {
                first: f(*first),
                second: f(*second),
            },
            Self::Tangent { first, second } => Self::Tangent {
                first: f(*first),
                second: f(*second),
            },
            Self::Smooth { first, second } => Self::Smooth {
                first: f(*first),
                second: f(*second),
            },
            Self::Parallel { first, second } => Self::Parallel {
                first: f(*first),
                second: f(*second),
            },
            Self::Perpendicular { first, second } => Self::Perpendicular {
                first: f(*first),
                second: f(*second),
            },
            Self::Equal { first, second } => Self::Equal {
                first: f(*first),
                second: f(*second),
            },
            Self::CoincidentToSurface { point } => Self::CoincidentToSurface { point: f(*point) },
            Self::Horizontal { line } => Self::Horizontal { line: f(*line) },
            Self::Vertical { line } => Self::Vertical { line: f(*line) },
            Self::HorizontalPoints { first, second } => Self::HorizontalPoints {
                first: f(*first),
                second: f(*second),
            },
            Self::VerticalPoints { first, second } => Self::VerticalPoints {
                first: f(*first),
                second: f(*second),
            },
            Self::Polygon { vertices, center } => Self::Polygon {
                vertices: vertices.iter().map(|&v| f(v)).collect(),
                center: f(*center),
            },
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
            line: 5,
        };
        assert_eq!(s.entities(), vec![3, 4, 5]);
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
    fn coincident_to_surface_reports_its_point() {
        // The surface argument has no crate representation; the record reports the point.
        let c = GeometricConstraint::CoincidentToSurface { point: 22 };
        assert_eq!(c.entities(), vec![22]);
    }
}

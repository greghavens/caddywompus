//! The fully-constrained status of a sketch and of its points and curves
//! (`Sketch.isFullyConstrained`, `SketchEntity.isFullyConstrained`, `Sketch.compute`).
//!
//! The status is worked out afresh on every query, over the whole sketch:
//!
//! 1. **What takes part.** Every entity a geometric constraint or a dimension (driving or
//!    driven) refers to, every curve and point that is fixed, projected or a linked
//!    reference, the defining points of each curve so collected, and every curve one of
//!    whose defining points was collected.
//! 2. **Everything fixed.** When every point and curve of the sketch counts as fixed,
//!    every one of them is fully constrained and nothing is solved.
//! 3. **The analysis.** Otherwise the sketch goes into the solver and the solver's body
//!    freedom analysis (with its probe solves) decides what is settled: a point whose
//!    position cannot change, a circle whose centre cannot move and whose radius is
//!    decided, a line whose defining points are both settled. When the analysis fails, or
//!    stops before settling every body, or the sketch's radii cannot be decided, nothing is
//!    recorded.
//! 4. **An entity** is fully constrained when it took part and either the analysis
//!    settled it or it counts as fixed. An entity that did not take part (a free point, a
//!    line nothing refers to) is not.
//! 5. **The sketch** is fully constrained when every point and curve has a record and
//!    each record is settled or the entity counts as fixed.
//!
//! An entity counts as fixed when it is fixed or projected. Construction geometry is
//! treated as any other.
//!
//! The sketch's solver context does not cover every kind of geometry, constraint and
//! dimension (arcs, ellipses, splines, text, patterns and offsets, and the constraints and
//! dimensions the solver context declines), nor a sketch the 3D solver solves. For such a
//! sketch, unless every point and curve counts as fixed, the status cannot be worked out and
//! the queries return `None`.

use std::collections::{BTreeMap, BTreeSet};

use crate::dimensions::DimensionKind;
use crate::entity::{EntityId, SketchEntity};
use crate::sketch::Sketch;

/// The records of one status evaluation: an entity id is present when the entity took
/// part, with whether the solver settled it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Records(BTreeMap<EntityId, bool>);

/// Whether an entity counts as fixed: fixed, or projected.
fn counts_as_fixed(e: &SketchEntity) -> bool {
    match e {
        SketchEntity::Point(p) => p.is_fixed() || p.is_projected(),
        SketchEntity::Curve(c) => c.is_fixed() || c.is_projected(),
        SketchEntity::Text(_) => false,
    }
}

/// Whether an entity takes part by itself: fixed, projected or a linked reference.
fn takes_part(e: &SketchEntity) -> bool {
    match e {
        SketchEntity::Point(p) => p.is_fixed() || p.is_reference() || p.is_projected(),
        SketchEntity::Curve(c) => c.is_fixed() || c.is_reference() || c.is_projected(),
        SketchEntity::Text(_) => false,
    }
}

impl Sketch {
    /// The points and curves of the sketch (text is neither).
    fn points_and_curves(&self) -> impl Iterator<Item = &SketchEntity> {
        self.entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Point(_) | SketchEntity::Curve(_)))
    }

    /// The entities a dimension refers to.
    fn dimension_entities(kind: &DimensionKind) -> Vec<EntityId> {
        match kind {
            DimensionKind::Linear {
                entity_one,
                entity_two,
                ..
            }
            | DimensionKind::TangentDistance {
                entity_one,
                entity_two,
            } => vec![*entity_one, *entity_two],
            DimensionKind::Offset { line, entity_two }
            | DimensionKind::LinearDiameter { line, entity_two } => vec![*line, *entity_two],
            DimensionKind::Angular {
                line_one, line_two, ..
            } => vec![*line_one, *line_two],
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                ..
            } => vec![*vertex, *first, *second],
            DimensionKind::Diameter { entity } | DimensionKind::Radial { entity } => {
                vec![*entity]
            }
            DimensionKind::EllipseMajorRadius { ellipse }
            | DimensionKind::EllipseMinorRadius { ellipse } => vec![*ellipse],
            DimensionKind::ConcentricCircle {
                circle_one,
                circle_two,
            } => vec![*circle_one, *circle_two],
            DimensionKind::OffsetCurves { .. } => Vec::new(),
        }
    }

    /// The entities that take part (step 1 of the module docs).
    fn taking_part(&self) -> BTreeSet<EntityId> {
        let mut set: BTreeSet<EntityId> = BTreeSet::new();
        for c in &self.constraints {
            set.extend(c.entities());
        }
        for d in &self.dimensions {
            set.extend(Self::dimension_entities(&d.kind));
        }
        for e in self.points_and_curves() {
            if takes_part(e) {
                set.insert(e.id());
            }
        }
        let curves: Vec<EntityId> = set.iter().copied().collect();
        for id in curves {
            if let Some(SketchEntity::Curve(c)) = self.entity_by_id(id) {
                set.extend(c.point_refs().iter().copied());
            }
        }
        // A curve hangs on its defining points: one of them taking part brings it in.
        for e in &self.entities {
            if let SketchEntity::Curve(c) = e
                && c.point_refs().iter().any(|p| set.contains(p))
            {
                set.insert(c.id());
            }
        }
        set.retain(|id| {
            matches!(
                self.entity_by_id(*id),
                Some(SketchEntity::Point(_) | SketchEntity::Curve(_))
            )
        });
        set
    }

    /// One status evaluation (steps 1 to 3 of the module docs); `None` when the solver
    /// context cannot express the sketch.
    fn status_records(&self) -> Option<Records> {
        if self.points_and_curves().all(counts_as_fixed) {
            return Some(Records(
                self.points_and_curves().map(|e| (e.id(), true)).collect(),
            ));
        }
        let part = self.taking_part();
        if !self.patterns.is_empty() || !self.offsets.is_empty() {
            return None;
        }
        let mut ctx = match self.solver_context(None, None, &[])? {
            Ok(ctx) => ctx,
            // A sketch whose radii cannot be decided cannot be analysed either.
            Err(_) => return Some(Records::default()),
        };
        let Some(settled) = ctx.determined_entities(self) else {
            return Some(Records::default());
        };
        Some(Records(
            part.into_iter()
                .map(|id| (id, settled.get(&id).copied().unwrap_or(false)))
                .collect(),
        ))
    }

    /// `Sketch.isFullyConstrained`: whether every point and curve of the sketch is fully
    /// constrained (see the module docs). `None` when the status cannot be worked out.
    #[must_use]
    pub fn is_fully_constrained(&self) -> Option<bool> {
        let records = self.status_records()?;
        if records.0.len() < self.points_and_curves().count() {
            return Some(false);
        }
        Some(
            self.points_and_curves()
                .all(|e| records.0.get(&e.id()).copied().unwrap_or(true) || counts_as_fixed(e)),
        )
    }

    /// `SketchEntity.isFullyConstrained` for the point or curve `id` (see the module docs).
    /// `None` when the status cannot be worked out or `id` is not a point or curve of the
    /// sketch.
    #[must_use]
    pub fn entity_is_fully_constrained(&self, id: EntityId) -> Option<bool> {
        let e = self.entity_by_id(id)?;
        if !matches!(e, SketchEntity::Point(_) | SketchEntity::Curve(_)) {
            return None;
        }
        let records = self.status_records()?;
        Some(match records.0.get(&id) {
            None => false,
            Some(settled) => *settled || counts_as_fixed(e),
        })
    }

    /// The status the auto-constrain validator reads (the per-entity status kept on the
    /// geometry): true when the sketch has at least one point or curve and every one of
    /// them is fully constrained or counts as fixed. `None` when the status cannot be
    /// worked out.
    pub(crate) fn every_entity_fully_constrained(&self) -> Option<bool> {
        let records = self.status_records()?;
        let mut any = false;
        for e in self.points_and_curves() {
            any = true;
            if !records.0.get(&e.id()).copied().unwrap_or(false) && !counts_as_fixed(e) {
                return Some(false);
            }
        }
        Some(any)
    }

    /// `Sketch.compute`: brings the sketch's computed state up to date. The geometry is
    /// kept solved as it is edited and the fully-constrained status is worked out on every
    /// query, so there is nothing left to redo; it succeeds.
    pub fn compute(&mut self) -> bool {
        true
    }
}

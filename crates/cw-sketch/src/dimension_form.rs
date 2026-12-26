//! Which constraint form a linear dimension between two points takes in the solver.
//!
//! An aligned dimension between two points normally becomes a point-point distance. When
//! the two points lie on a common line whose direction cannot turn, the dimension is
//! measured along that line's normal instead: a helper line through the second point,
//! held at a quarter turn to the common line, and a signed distance from the first point
//! to the helper (see [`fix_direction`]).
//!
//! The tests below walk the sketch's constraint graph: the geometries are the vertices,
//! each geometric constraint and driving dimension joins the geometries it references.
//! "Fixed" geometry is geometry with the fixed property.

use std::collections::BTreeSet;

use crate::constraints::GeometricConstraint;
use crate::dimensions::DimensionKind;
use crate::entity::{CurveGeometry, EntityId, SketchEntity};
use crate::sketch::Sketch;

/// The constraint families the graph walks select by.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Family {
    Coincident,
    Parallel,
    Perpendicular,
    Horizontal,
    Vertical,
    Symmetric,
    MidPoint,
    AngularDim,
}

/// One edge of the constraint graph: its family and the geometries it joins.
struct Edge {
    family: Family,
    geometries: Vec<EntityId>,
}

/// The constraint graph of a sketch.
pub(crate) struct ConstraintGraph<'a> {
    sketch: &'a Sketch,
    edges: Vec<Edge>,
}

impl<'a> ConstraintGraph<'a> {
    /// The graph of `sketch`: its geometric constraints and its driving angular
    /// dimensions.
    pub(crate) fn new(sketch: &'a Sketch) -> Self {
        let mut edges = Vec::new();
        for c in &sketch.constraints {
            let family = match c {
                GeometricConstraint::Coincident { .. } => Family::Coincident,
                GeometricConstraint::Parallel { .. } => Family::Parallel,
                GeometricConstraint::Perpendicular { .. } => Family::Perpendicular,
                GeometricConstraint::Horizontal { .. } => Family::Horizontal,
                GeometricConstraint::Vertical { .. } => Family::Vertical,
                GeometricConstraint::Symmetry { .. } => Family::Symmetric,
                GeometricConstraint::MidPoint { .. } => Family::MidPoint,
                _ => continue,
            };
            edges.push(Edge {
                family,
                geometries: c.entities(),
            });
        }
        for d in &sketch.dimensions {
            if let DimensionKind::Angular {
                line_one, line_two, ..
            } = &d.kind
                && d.is_driving
            {
                edges.push(Edge {
                    family: Family::AngularDim,
                    geometries: vec![*line_one, *line_two],
                });
            }
        }
        Self { sketch, edges }
    }

    fn is_point(&self, id: EntityId) -> bool {
        matches!(self.sketch.entity_by_id(id), Some(SketchEntity::Point(_)))
    }

    fn is_line(&self, id: EntityId) -> bool {
        matches!(
            self.sketch.entity_by_id(id),
            Some(SketchEntity::Curve(c)) if matches!(c.curve, CurveGeometry::Line(_))
        )
    }

    /// Whether geometry `id` has the fixed property.
    fn is_fixed(&self, id: EntityId) -> bool {
        match self.sketch.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.is_fixed(),
            Some(SketchEntity::Curve(c)) => c.is_fixed(),
            _ => false,
        }
    }

    /// Whether geometry `id` is projected.
    fn is_projected(&self, id: EntityId) -> bool {
        match self.sketch.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.is_projected(),
            Some(SketchEntity::Curve(c)) => c.is_projected(),
            _ => false,
        }
    }

    /// The end points of line `id`.
    fn ends(&self, id: EntityId) -> Option<(EntityId, EntityId)> {
        match self.sketch.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) if matches!(c.curve, CurveGeometry::Line(_)) => {
                match c.point_refs() {
                    [s, e, ..] => Some((*s, *e)),
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// The edges of the families in `families` that touch geometry `id`.
    fn edges_on(&self, id: EntityId, families: &[Family]) -> impl Iterator<Item = &Edge> {
        let families = families.to_vec();
        self.edges
            .iter()
            .filter(move |e| families.contains(&e.family) && e.geometries.contains(&id))
    }

    /// Whether geometry `id` has a constraint of one of `families`.
    fn has(&self, id: EntityId, families: &[Family]) -> bool {
        self.edges_on(id, families).next().is_some()
    }

    /// The geometries reached from `start` through edges of `families`, `start` included.
    fn reach(&self, start: EntityId, families: &[Family]) -> Vec<EntityId> {
        let mut seen: Vec<EntityId> = vec![start];
        let mut i = 0;
        while i < seen.len() {
            let v = seen[i];
            i += 1;
            for e in self.edges_on(v, families) {
                for g in &e.geometries {
                    if !seen.contains(g) {
                        seen.push(*g);
                    }
                }
            }
        }
        seen
    }

    /// The lines point `id` lies on: the lines that end at it or at a point coincident
    /// with it, and the lines it or such a point is coincident with.
    pub(crate) fn lines_through(&self, id: EntityId) -> BTreeSet<EntityId> {
        let mut out = BTreeSet::new();
        let group: Vec<EntityId> = self
            .reach(id, &[Family::Coincident])
            .into_iter()
            .filter(|g| self.is_point(*g))
            .collect();
        for e in &self.sketch.entities {
            if let SketchEntity::Curve(c) = e
                && matches!(c.curve, CurveGeometry::Line(_))
                && c.point_refs().iter().any(|p| group.contains(p))
            {
                out.insert(c.id());
            }
        }
        for p in &group {
            for e in self.edges_on(*p, &[Family::Coincident]) {
                for g in &e.geometries {
                    if self.is_line(*g) {
                        out.insert(*g);
                    }
                }
            }
        }
        out
    }

    /// Whether point `id` cannot move: it is the midpoint of a line whose end points are
    /// both fixed, or it or a point coincident with it is fixed.
    fn point_not_movable(&self, id: EntityId) -> bool {
        for g in self.reach(id, &[Family::MidPoint]) {
            if let Some((s, e)) = self.ends(g)
                && self.is_fixed(s)
                && self.is_fixed(e)
            {
                return true;
            }
        }
        self.reach(id, &[Family::Coincident])
            .into_iter()
            .any(|g| self.is_point(g) && self.is_fixed(g))
    }

    /// Whether line `id` cannot turn:
    /// - it is fixed, or horizontal or vertical;
    /// - both its end points cannot move;
    /// - a line reached from it through parallels, perpendiculars and angular dimensions
    ///   is fixed, horizontal or vertical, or has, among its end points and the points
    ///   reached from `id` through coincidences and midpoints, two fixed points;
    /// - with `follow_symmetry`, the other geometries of one of its symmetries are all
    ///   lines that cannot turn (tested without following symmetries).
    fn line_not_rotatable(&self, id: EntityId, follow_symmetry: bool) -> bool {
        const DIRECTION: [Family; 2] = [Family::Horizontal, Family::Vertical];
        if self.is_fixed(id) || self.has(id, &DIRECTION) {
            return true;
        }
        if let Some((s, e)) = self.ends(id)
            && self.point_not_movable(s)
            && self.point_not_movable(e)
        {
            return true;
        }
        let tied = self.reach(
            id,
            &[Family::Parallel, Family::Perpendicular, Family::AngularDim],
        );
        let joined = self.reach(id, &[Family::Coincident, Family::MidPoint]);
        for g in tied {
            if !self.is_line(g) {
                continue;
            }
            if self.is_fixed(g) || self.has(g, &DIRECTION) {
                return true;
            }
            let mut points: BTreeSet<EntityId> = BTreeSet::new();
            if let Some((s, e)) = self.ends(g) {
                points.insert(s);
                points.insert(e);
            }
            points.extend(joined.iter().copied());
            let fixed = points
                .iter()
                .filter(|p| self.is_point(**p) && self.is_fixed(**p))
                .count();
            if fixed >= 2 {
                return true;
            }
        }
        if follow_symmetry {
            for e in self.edges_on(id, &[Family::Symmetric]) {
                let others: Vec<EntityId> =
                    e.geometries.iter().copied().filter(|g| *g != id).collect();
                if others
                    .iter()
                    .all(|g| self.is_line(*g) && self.line_not_rotatable(*g, false))
                {
                    return true;
                }
            }
        }
        false
    }

    /// Whether the direction of line `id` is fixed: a line reached from it through
    /// parallels and perpendiculars (itself included) cannot turn.
    fn need_fix_direction(&self, id: EntityId) -> bool {
        let mut seen: Vec<EntityId> = vec![id];
        let mut i = 0;
        while i < seen.len() {
            let v = seen[i];
            i += 1;
            if self.line_not_rotatable(v, true) {
                return true;
            }
            for e in self.edges_on(v, &[Family::Parallel, Family::Perpendicular]) {
                for g in &e.geometries {
                    if self.is_line(*g) && !seen.contains(g) {
                        seen.push(*g);
                    }
                }
            }
        }
        false
    }

    /// The common line along whose normal an aligned dimension between points `p1` and
    /// `p2` is measured, or `None` for a point-point distance. The lines both points lie
    /// on are tried in order: when both points are fixed or projected the first is taken;
    /// otherwise the first that is fixed or whose direction is fixed (see
    /// [`Self::need_fix_direction`]).
    pub(crate) fn fix_direction(&self, p1: EntityId, p2: EntityId) -> Option<EntityId> {
        let lines: Vec<EntityId> = self
            .lines_through(p1)
            .intersection(&self.lines_through(p2))
            .copied()
            .collect();
        let first = *lines.first()?;
        let held = |p: EntityId| self.is_fixed(p) || self.is_projected(p);
        if held(p1) && held(p2) {
            return Some(first);
        }
        lines
            .iter()
            .any(|l| self.is_fixed(*l) || self.need_fix_direction(*l))
            .then_some(first)
    }
}

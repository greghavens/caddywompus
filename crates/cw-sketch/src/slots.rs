//! Slots: the closed outline of two parallel lines (or two concentric arcs) joined by two
//! half-circle arcs, built around a centre line (`addCenterToCenterSlot`,
//! `addCenterPointSlot`, `addOverallSlot`) or a centre arc (`addCenterPointArcSlot`,
//! `addThreePointArcSlot`; see [`Sketch::add_center_point_arc_slot`]).
//!
//! Every linear slot is built the same way once its two arc centres are known:
//!
//! - The four corners lie half the width either side of the centre segment: with `d` the
//!   unit direction from the first centre to the second and `n` that direction turned a
//!   quarter turn clockwise about the sketch normal, the corners are `c0 = a + w/2·n`,
//!   `c1 = c0 + (b − a)`, `c2 = b − w/2·n` and `c3 = c2 + (a − b)`.
//! - The outline is `Line(c0, c1)`, the arc about the second centre from `c1` to `c2`,
//!   `Line(c2, c3)` and the arc about the first centre from `c3` to `c0`, each arc running
//!   counter-clockwise about the sketch normal. The four curves share their corner points.
//! - A construction centre line joins the two centres (centre-to-centre and centre-point
//!   slots) or the two overall ends (overall slot).
//! - The outline gets four tangent constraints (each line with the arc that follows it)
//!   and a parallel constraint between the two lines.
//! - With `createDimensions`, a diameter dimension goes on the second centre's arc. A
//!   length given as input always gets an aligned dimension, and an angle given as input
//!   always gets an angular dimension against a new construction line along the sketch x
//!   axis, whatever `createDimensions` says.
//!
//! The created curves come back in the order: first centre's arc, second centre's arc,
//! first line, second line, centre line, then the angle's construction line when one was
//! made, followed by the created dimensions.

use cw_geom::Arc3D;
use cw_math::{Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::dimensions::{DimensionId, DimensionOrientations};
use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchLine};
use crate::error::SketchError;
use crate::patterns::ValueInput;
use crate::sketch::{PointArg, Sketch};

/// One entry of a slot creator's result: a created curve or a created dimension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlotItem {
    /// A created sketch curve.
    Curve(EntityId),
    /// A created sketch dimension.
    Dimension(DimensionId),
}

/// The geometry-kernel absolute tolerance the slot checks use.
fn resabs() -> f64 {
    cw_math::tolerance::kernel::resabs()
}

/// `v` turned by `angle` about the unit axis `axis` (right-hand rule).
fn rotate_by(v: Vector3, angle: f64, axis: Vector3) -> Vector3 {
    let (s, c) = angle.sin_cos();
    v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c))
}

/// `v` scaled to unit length; a zero vector is returned unchanged.
fn unit(v: Vector3) -> Vector3 {
    let len = v.length();
    if len > 0.0 { v * (1.0 / len) } else { v }
}

/// Whether `a` and `b` point the same way: both non-zero and their unit vectors within
/// `tol` of each other.
fn is_codirectional(a: Vector3, b: Vector3, tol: f64) -> bool {
    let (la, lb) = (a.length(), b.length());
    if la <= 0.0 || lb <= 0.0 {
        return false;
    }
    (a * (1.0 / la) - b * (1.0 / lb)).length() <= tol
}

/// The angle from `a` to `b` measured counter-clockwise about `axis`, in `[0, 2π)`.
fn angle_about(a: Vector3, b: Vector3, axis: Vector3) -> f64 {
    let angle = a.angle_to(b);
    if a.cross(b).dot(axis) < 0.0 {
        std::f64::consts::TAU - angle
    } else {
        angle
    }
}

/// The slot direction for an angle input: the sketch x axis turned by `angle` about the
/// sketch normal, on the side `direction` lies (the angle is negated when `direction` turns
/// clockwise from the x axis, or points against it when the two are parallel).
fn angled_direction(direction: Vector3, angle: f64) -> Vector3 {
    let x_axis = Vector3::X;
    let normal = Vector3::Z;
    let tol = resabs();
    let cross = x_axis.cross(direction);
    let same_side = if cross.length() == 0.0 {
        is_codirectional(direction, x_axis, tol)
    } else {
        is_codirectional(cross, normal, tol)
    };
    let signed = if same_side { angle } else { -angle };
    rotate_by(x_axis, signed, normal)
}

/// The four corners of the slot whose arc centres are `a` and `b`, or `None` when the
/// half width is below the tolerance or the centres coincide.
fn slot_corners(a: Point3, b: Point3, width: f64) -> Option<[Point3; 4]> {
    let tol = resabs();
    let half = width / 2.0;
    if half < tol {
        return None;
    }
    let d = unit(b - a);
    let n = rotate_by(d, -std::f64::consts::FRAC_PI_2, Vector3::Z);
    let c0 = a + n * half;
    let c1 = c0 + (b - a);
    let c2 = b - n * half;
    let c3 = c2 + (a - b);
    if c1.distance_to(c0) <= tol || c3.distance_to(c0) <= tol {
        return None;
    }
    Some([c0, c1, c2, c3])
}

/// The arc about `center` from `start` to `end`, counter-clockwise about the sketch normal,
/// its radius the distance from the centre to `start`.
fn ccw_arc(center: Point3, start: Point3, end: Point3) -> Result<Arc3D, SketchError> {
    let from = start - center;
    let to = end - center;
    let radius = from.length();
    let a0 = from.y.atan2(from.x);
    let mut sweep = to.y.atan2(to.x) - a0;
    let tau = std::f64::consts::TAU;
    if sweep <= 0.0 {
        sweep += tau;
    }
    Arc3D::create_proper(center, Vector3::Z, unit(from), radius, 0.0, sweep)
        .map_err(|_| SketchError::SlotInput("creation_failed"))
}

/// What a linear slot's construction needs once its points are known.
struct LinearSlot {
    /// The four corners.
    corners: [Point3; 4],
    /// The first arc centre.
    first_center: Point3,
    /// The second arc centre.
    second_center: Point3,
    /// The overall ends (overall slot only): the centre line runs between them.
    overall_ends: Option<(Point3, Point3)>,
}

/// The created pieces of a linear slot.
struct BuiltSlot {
    /// `[line c0→c1, arc about the second centre, line c2→c3, arc about the first centre]`.
    curves: [EntityId; 4],
    /// The construction centre line.
    center_line: EntityId,
    /// The centre line's start and end points (the two centres, or the two overall ends).
    center_line_points: [EntityId; 2],
    /// The two arc-centre points.
    center_points: [EntityId; 2],
}

/// The slot's value inputs, evaluated.
struct SlotValues {
    width: f64,
    length: Option<f64>,
    angle: Option<f64>,
}

impl Sketch {
    /// Evaluates the width, the optional length and the optional angle, rejecting values
    /// out of range with `length_key` naming the length check.
    fn slot_values(
        &self,
        width: &ValueInput,
        length: Option<&ValueInput>,
        angle: Option<&ValueInput>,
        length_key: &'static str,
        angle_limit: f64,
    ) -> Result<SlotValues, SketchError> {
        let width = width.evaluate_in(&self.parameters, "DefaultDistance")?;
        if width <= 0.0 || width.is_nan() {
            return Err(SketchError::SlotInput("width_not_positive"));
        }
        let length = match length {
            Some(v) => {
                let l = v.evaluate_in(&self.parameters, "DefaultDistance")?;
                if l <= 0.0 || l.is_nan() {
                    return Err(SketchError::SlotInput(length_key));
                }
                Some(l)
            }
            None => None,
        };
        let angle = match angle {
            Some(v) => {
                let a = v.evaluate_in(&self.parameters, "deg")?;
                if angle_limit <= a || a <= 0.0 || a.is_nan() {
                    return Err(SketchError::SlotInput("angle_out_of_range"));
                }
                Some(a)
            }
            None => None,
        };
        Ok(SlotValues {
            width,
            length,
            angle,
        })
    }

    /// Resolves a slot's point input: a raw point, or a SketchPoint of this sketch (whose
    /// id is returned with it).
    fn slot_point(
        &self,
        arg: PointArg,
        foreign_key: &'static str,
    ) -> Result<(Point3, Option<EntityId>), SketchError> {
        match arg {
            PointArg::Raw(p) => Ok((p, None)),
            PointArg::Handle(h) => {
                if h.sketch() != self.id() {
                    return Err(SketchError::SlotInput(foreign_key));
                }
                match self.entity_by_id(h.id()) {
                    Some(crate::entity::SketchEntity::Point(p)) => Ok((p.geometry(), Some(h.id()))),
                    _ => Err(SketchError::InternalValidation("slot_point")),
                }
            }
        }
    }

    /// Builds the outline, the centre line and the shared points of a linear slot.
    fn build_linear_slot(&mut self, slot: &LinearSlot) -> Result<BuiltSlot, SketchError> {
        let [c0, c1, c2, c3] = slot.corners;
        let arc_second = ccw_arc(slot.second_center, c1, c2)?;
        let arc_first = ccw_arc(slot.first_center, c3, c0)?;
        let corner_ids = [
            self.add_raw_point(c0),
            self.add_raw_point(c1),
            self.add_raw_point(c2),
            self.add_raw_point(c3),
        ];
        let first_center = self.add_raw_point(slot.first_center);
        let second_center = self.add_raw_point(slot.second_center);
        let (line_start, line_end, line_points) = match slot.overall_ends {
            None => (
                slot.first_center,
                slot.second_center,
                [first_center, second_center],
            ),
            Some((s, e)) => {
                let s_id = self.add_raw_point(s);
                let e_id = self.add_raw_point(e);
                (s, e, [s_id, e_id])
            }
        };
        let line_one = self.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(c0, c1)),
            vec![corner_ids[0], corner_ids[1]],
        );
        let arc_two = self.push_curve(
            CurveKind::Arc,
            CurveGeometry::Arc(arc_second),
            vec![second_center, corner_ids[1], corner_ids[2]],
        );
        let line_three = self.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(c2, c3)),
            vec![corner_ids[2], corner_ids[3]],
        );
        let arc_four = self.push_curve(
            CurveKind::Arc,
            CurveGeometry::Arc(arc_first),
            vec![first_center, corner_ids[3], corner_ids[0]],
        );
        let center_line = self.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(line_start, line_end)),
            line_points.to_vec(),
        );
        self.set_construction_flag(center_line);
        Ok(BuiltSlot {
            curves: [line_one, arc_two, line_three, arc_four],
            center_line,
            center_line_points: line_points,
            center_points: [first_center, second_center],
        })
    }

    /// Marks the curve `id` as construction geometry.
    fn set_construction_flag(&mut self, id: EntityId) {
        if let Some(crate::entity::SketchEntity::Curve(c)) =
            self.entities.iter_mut().find(|e| e.id() == id)
        {
            c.set_is_construction(true);
        }
    }

    /// The tangent constraints around the outline and the parallel constraint between its
    /// two lines.
    fn constrain_slot_outline(&mut self, curves: [EntityId; 4]) -> Result<(), SketchError> {
        let [l1, a2, l3, a4] = curves;
        for (first, second) in [(l1, a2), (a2, l3), (l3, a4), (a4, l1)] {
            self.add_solved_constraint(GeometricConstraint::Tangent { first, second })?;
        }
        self.add_solved_constraint(GeometricConstraint::Parallel {
            first: l1,
            second: l3,
        })?;
        Ok(())
    }

    /// A coincident constraint between `point` and `entity`.
    fn slot_coincident(&mut self, point: EntityId, entity: EntityId) -> Result<(), SketchError> {
        self.add_solved_constraint(GeometricConstraint::Coincident {
            first: point,
            second: entity,
        })?;
        Ok(())
    }

    /// The slot's dimensions. The width is a diameter dimension on the second centre's arc,
    /// its text at that arc's start; the length an aligned dimension between the two
    /// centre-line points, its text the width away from the segment's midpoint on the left
    /// of the segment; the angle an angular dimension between the centre line and a new
    /// construction line from the centre line's start along the sketch x axis, `hline_len`
    /// long, its text midway between the two lines' midpoints.
    #[allow(clippy::too_many_arguments)]
    fn slot_dimensions(
        &mut self,
        built: &BuiltSlot,
        width: f64,
        length_points: Option<(EntityId, EntityId)>,
        angle_line_len: Option<f64>,
        create_dimensions: bool,
        dims: &mut Vec<DimensionId>,
    ) -> Result<Option<EntityId>, SketchError> {
        if create_dimensions {
            let arc = built.curves[1];
            let text = self
                .curve_start_point(arc)
                .ok_or(SketchError::InternalValidation("slot_arc"))?;
            dims.push(self.add_diameter_dimension(arc, text, true)?.id());
        }
        if let Some((p1, p2)) = length_points {
            let a = self.point_position(p1)?;
            let b = self.point_position(p2)?;
            let dir = unit(b - a);
            let n = Vector3::Z.cross(dir);
            let mid = Point3::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, (a.z + b.z) / 2.0);
            let text = mid + n * width;
            dims.push(
                self.add_distance_dimension(p1, p2, DimensionOrientations::Aligned, text, true)?
                    .id(),
            );
        }
        let mut hline = None;
        if let Some(len) = angle_line_len {
            let start_id = built.center_line_points[0];
            let start = self.point_position(start_id)?;
            let end = start + Vector3::X * len;
            let end_id = self.add_raw_point(end);
            let line = self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(start, end)),
                vec![start_id, end_id],
            );
            self.set_construction_flag(line);
            hline = Some(line);
            let (cs, ce) = self.line_ends(built.center_line)?;
            let mid_center = Point3::new(
                (cs.x + ce.x) / 2.0,
                (cs.y + ce.y) / 2.0,
                (cs.z + ce.z) / 2.0,
            );
            let mid_h = Point3::new(
                (start.x + end.x) / 2.0,
                (start.y + end.y) / 2.0,
                (start.z + end.z) / 2.0,
            );
            let text = Point3::new(
                (mid_center.x + mid_h.x) / 2.0,
                (mid_center.y + mid_h.y) / 2.0,
                (mid_center.z + mid_h.z) / 2.0,
            );
            dims.push(
                self.add_angular_dimension(built.center_line, line, text, true)?
                    .id(),
            );
        }
        Ok(hline)
    }

    /// The position of the sketch point `id`.
    fn point_position(&self, id: EntityId) -> Result<Point3, SketchError> {
        match self.entity_by_id(id) {
            Some(crate::entity::SketchEntity::Point(p)) => Ok(p.geometry()),
            _ => Err(SketchError::InternalValidation("slot_point")),
        }
    }

    /// The start of the curve `id`'s geometry.
    fn curve_start_point(&self, id: EntityId) -> Option<Point3> {
        match self.entity_by_id(id) {
            Some(crate::entity::SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Arc(a) => Some(a.start_point()),
                CurveGeometry::Line(l) => Some(l.start()),
                _ => None,
            },
            _ => None,
        }
    }

    /// The two ends of the line `id`.
    fn line_ends(&self, id: EntityId) -> Result<(Point3, Point3), SketchError> {
        match self.entity_by_id(id) {
            Some(crate::entity::SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(l) => Ok((l.start(), l.end())),
                _ => Err(SketchError::InternalValidation("slot_line")),
            },
            _ => Err(SketchError::InternalValidation("slot_line")),
        }
    }

    /// The result array: the first centre's arc, the second centre's arc, the two lines,
    /// the centre line, the angle's construction line, then the dimensions.
    fn slot_result(
        built: &BuiltSlot,
        hline: Option<EntityId>,
        dims: Vec<DimensionId>,
    ) -> Vec<SlotItem> {
        let [l1, a2, l3, a4] = built.curves;
        let mut out = vec![
            SlotItem::Curve(a4),
            SlotItem::Curve(a2),
            SlotItem::Curve(l1),
            SlotItem::Curve(l3),
            SlotItem::Curve(built.center_line),
        ];
        if let Some(h) = hline {
            out.push(SlotItem::Curve(h));
        }
        out.extend(dims.into_iter().map(SlotItem::Dimension));
        out
    }

    /// The slot direction: the angle input's direction when there is one (on the side the
    /// end point lies), otherwise the unit vector from `from` to `to`.
    fn slot_direction(from: Point3, to: Point3, angle: Option<f64>) -> Vector3 {
        let d = unit(to - from);
        match angle {
            Some(a) => angled_direction(d, a),
            None => d,
        }
    }

    /// `addCenterToCenterSlot(startPoint, endPoint, width, createDimensions, length,
    /// angle)`: a slot whose arc centres are `startPoint` and the end point. The end point
    /// may be omitted when both the length and the angle are given; then the slot runs
    /// along the sketch x axis turned by the angle. A given length moves the end along the
    /// slot direction to that distance; a given angle sets the direction from the x axis,
    /// on the side the end point lies. A SketchPoint input is not reused: a new point is
    /// made at its place and held to it by a coincident constraint.
    ///
    /// Checks, in order: a missing start point or width (code 3), a SketchPoint of another
    /// sketch (code 3), a width or length not above zero (code 3), an angle not strictly
    /// between zero and 180 (code 3), a missing end point while the length or the angle is
    /// missing (code 3), and a slot that cannot be built (code 2).
    pub fn add_center_to_center_slot(
        &mut self,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
        width: Option<&ValueInput>,
        create_dimensions: bool,
        length: Option<&ValueInput>,
        angle: Option<&ValueInput>,
    ) -> Result<Vec<SlotItem>, SketchError> {
        let start_arg = start_point.ok_or(SketchError::SlotInput("startPoint"))?;
        let width = width.ok_or(SketchError::SlotInput("width"))?;
        let (start, start_entity) = self.slot_point(start_arg, "start_not_on_sketch")?;
        let (end, end_entity) = match end_point {
            Some(arg) => {
                let (p, id) = self.slot_point(arg, "end_not_on_sketch")?;
                (Some(p), id)
            }
            None => (None, None),
        };
        let values = self.slot_values(width, length, angle, "length_not_positive", 180.0)?;
        if (values.length.is_none() || values.angle.is_none()) && end.is_none() {
            return Err(SketchError::SlotInput("endPoint"));
        }
        let (dir, len) = match end {
            Some(e) => (
                Self::slot_direction(start, e, values.angle),
                values.length.unwrap_or_else(|| (e - start).length()),
            ),
            None => (
                angled_direction(Vector3::X, values.angle.unwrap_or(0.0)),
                values.length.unwrap_or(0.0),
            ),
        };
        let end = start + dir * len;
        let corners = slot_corners(start, end, values.width)
            .ok_or(SketchError::InternalValidation("slot_corners"))?;
        let built = self.build_linear_slot(&LinearSlot {
            corners,
            first_center: start,
            second_center: end,
            overall_ends: None,
        })?;
        if let Some(id) = start_entity {
            self.slot_coincident(built.center_points[0], id)?;
        }
        if let Some(id) = end_entity {
            self.slot_coincident(built.center_points[1], id)?;
        }
        self.constrain_slot_outline(built.curves)?;
        let mut dims = Vec::new();
        let length_points = values
            .length
            .map(|_| (built.center_line_points[0], built.center_line_points[1]));
        let hline = self.slot_dimensions(
            &built,
            values.width,
            length_points,
            values.angle.map(|_| len),
            create_dimensions,
            &mut dims,
        )?;
        Ok(Self::slot_result(&built, hline, dims))
    }

    /// `addCenterPointSlot(centerPoint, endPoint, width, createDimensions, halfLength,
    /// angle)`: a slot centred on `centerPoint`, one arc centre at the end point and the
    /// other mirrored through the centre. The end point may be omitted when both the half
    /// length and the angle are given. The centre gets its own point, held at the middle of
    /// the centre line by a midpoint constraint.
    ///
    /// Checks as [`Self::add_center_to_center_slot`], the length check naming the half
    /// length.
    pub fn add_center_point_slot(
        &mut self,
        center_point: Option<PointArg>,
        end_point: Option<PointArg>,
        width: Option<&ValueInput>,
        create_dimensions: bool,
        half_length: Option<&ValueInput>,
        angle: Option<&ValueInput>,
    ) -> Result<Vec<SlotItem>, SketchError> {
        let center_arg = center_point.ok_or(SketchError::SlotInput("centerPoint"))?;
        let width = width.ok_or(SketchError::SlotInput("width"))?;
        let (center, center_entity) = self.slot_point(center_arg, "center_not_on_sketch")?;
        let (end, end_entity) = match end_point {
            Some(arg) => {
                let (p, id) = self.slot_point(arg, "end_not_on_sketch")?;
                (Some(p), id)
            }
            None => (None, None),
        };
        let values =
            self.slot_values(width, half_length, angle, "half_length_not_positive", 180.0)?;
        if (values.length.is_none() || values.angle.is_none()) && end.is_none() {
            return Err(SketchError::SlotInput("endPoint"));
        }
        let end = match end {
            Some(e) => e,
            None => {
                let dir = unit(rotate_by(
                    Vector3::X,
                    values.angle.unwrap_or(0.0),
                    Vector3::Z,
                ));
                center + dir * values.length.unwrap_or(0.0)
            }
        };
        let half = values.length.unwrap_or_else(|| (end - center).length());
        let dir = Self::slot_direction(center, end, values.angle);
        let first = center - dir * half;
        let second = center + dir * half;
        let corners = slot_corners(first, second, values.width)
            .ok_or(SketchError::InternalValidation("slot_corners"))?;
        let built = self.build_linear_slot(&LinearSlot {
            corners,
            first_center: first,
            second_center: second,
            overall_ends: None,
        })?;
        // The slot's own centre point, on the middle of the centre line.
        let center_id = self.add_raw_point(center);
        if let Some(id) = center_entity {
            self.slot_coincident(center_id, id)?;
        }
        if let Some(id) = end_entity {
            self.slot_coincident(built.center_points[1], id)?;
        }
        self.add_solved_constraint(GeometricConstraint::MidPoint {
            line: built.center_line,
            point: center_id,
        })?;
        self.constrain_slot_outline(built.curves)?;
        let mut dims = Vec::new();
        let hline = self.slot_dimensions(
            &built,
            values.width,
            values.length.map(|_| (center_id, built.center_points[1])),
            values.angle.map(|_| 2.0 * half),
            create_dimensions,
            &mut dims,
        )?;
        Ok(Self::slot_result(&built, hline, dims))
    }

    /// `addOverallSlot(startPoint, endPoint, width, createDimensions, length, angle)`: a
    /// slot whose outline runs from `startPoint` to the end point overall; its arc centres
    /// lie half the width inside each end. The end point may be omitted when both the
    /// length and the angle are given. The centre line joins the two ends, and the arc
    /// centres are held on it.
    ///
    /// Checks as [`Self::add_center_to_center_slot`].
    pub fn add_overall_slot(
        &mut self,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
        width: Option<&ValueInput>,
        create_dimensions: bool,
        length: Option<&ValueInput>,
        angle: Option<&ValueInput>,
    ) -> Result<Vec<SlotItem>, SketchError> {
        let start_arg = start_point.ok_or(SketchError::SlotInput("startPoint"))?;
        let width = width.ok_or(SketchError::SlotInput("width"))?;
        let (start, start_entity) = self.slot_point(start_arg, "start_not_on_sketch")?;
        let (end, end_entity) = match end_point {
            Some(arg) => {
                let (p, id) = self.slot_point(arg, "end_not_on_sketch")?;
                (Some(p), id)
            }
            None => (None, None),
        };
        let values = self.slot_values(width, length, angle, "length_not_positive", 180.0)?;
        if (values.length.is_none() || values.angle.is_none()) && end.is_none() {
            return Err(SketchError::SlotInput("endPoint"));
        }
        let end = match end {
            Some(e) => e,
            None => {
                let dir = unit(rotate_by(
                    Vector3::X,
                    values.angle.unwrap_or(0.0),
                    Vector3::Z,
                ));
                start + dir * values.length.unwrap_or(0.0)
            }
        };
        let total = values.length.unwrap_or_else(|| (end - start).length());
        let dir = Self::slot_direction(start, end, values.angle);
        let end = start + dir * total;
        let half = values.width * 0.5;
        let first = start + dir * half;
        let second = start + dir * (total - half);
        let corners = slot_corners(first, second, values.width)
            .ok_or(SketchError::InternalValidation("slot_corners"))?;
        let built = self.build_linear_slot(&LinearSlot {
            corners,
            first_center: first,
            second_center: second,
            overall_ends: Some((start, end)),
        })?;
        // Without a length input the angle's construction line is the width plus the
        // distance between the two arc centres long.
        let dimension_length = values
            .length
            .unwrap_or_else(|| values.width + (second - first).length());
        let [_, arc_second, _, arc_first] = built.curves;
        self.slot_coincident(built.center_line_points[0], arc_first)?;
        self.slot_coincident(built.center_line_points[1], arc_second)?;
        if let Some(id) = start_entity {
            self.slot_coincident(built.center_line_points[0], id)?;
        }
        if let Some(id) = end_entity {
            self.slot_coincident(built.center_line_points[1], id)?;
        }
        self.slot_coincident(built.center_points[0], built.center_line)?;
        self.slot_coincident(built.center_points[1], built.center_line)?;
        self.constrain_slot_outline(built.curves)?;
        let mut dims = Vec::new();
        let hline = self.slot_dimensions(
            &built,
            values.width,
            values
                .length
                .map(|_| (built.center_line_points[0], built.center_line_points[1])),
            values.angle.map(|_| dimension_length),
            create_dimensions,
            &mut dims,
        )?;
        Ok(Self::slot_result(&built, hline, dims))
    }
    /// Builds an arc slot's outline about the centre arc from `spine_start` to
    /// `spine_end` about `center` (radius `r`, counter-clockwise from start to end when
    /// `counter_clockwise`), the side arcs `half` either side of it. Returns the four
    /// outline arcs in creation order, the centre arc, and the start and end ends' arcs.
    #[allow(clippy::too_many_arguments)]
    fn build_arc_slot(
        &mut self,
        center: Point3,
        spine_start: Point3,
        spine_end: Point3,
        counter_clockwise: bool,
        r: f64,
        half: f64,
    ) -> Result<([EntityId; 4], EntityId, EntityId, EntityId), SketchError> {
        let du = unit(spine_start - center);
        let de = unit(spine_end - center);
        let outer = r + half;
        let inner = r - half;
        let start_outer = center + du * outer;
        let start_inner = center + du * inner;
        let end_outer = center + de * outer;
        let end_inner = center + de * inner;
        let points = if counter_clockwise {
            [
                end_inner,
                start_inner,
                start_outer,
                end_outer,
                spine_end,
                spine_start,
                center,
            ]
        } else {
            [
                start_outer,
                end_outer,
                end_inner,
                start_inner,
                spine_start,
                spine_end,
                center,
            ]
        };
        let ids = points.map(|p| self.add_raw_point(p));
        // Each arc runs counter-clockwise about the sketch normal from its second point
        // to its third, its radius the distance from its centre to its start.
        let plan: [(usize, usize, usize); 4] =
            if points[3].distance_to(center) < points[0].distance_to(center) {
                [(6, 1, 0), (5, 2, 1), (6, 2, 3), (4, 0, 3)]
            } else {
                [(6, 1, 0), (5, 1, 2), (6, 2, 3), (4, 3, 0)]
            };
        let mut curves = [EntityId::default(); 4];
        for (slot, (c, s, e)) in plan.into_iter().enumerate() {
            let geometry = ccw_arc(points[c], points[s], points[e])?;
            curves[slot] = self.push_curve(
                CurveKind::Arc,
                CurveGeometry::Arc(geometry),
                vec![ids[c], ids[s], ids[e]],
            );
        }
        let spine = ccw_arc(points[6], points[5], points[4])?;
        let spine_id = self.push_curve(
            CurveKind::Arc,
            CurveGeometry::Arc(spine),
            vec![ids[6], ids[5], ids[4]],
        );
        self.set_construction_flag(spine_id);
        let (start_cap, end_cap) = if counter_clockwise {
            (curves[1], curves[3])
        } else {
            (curves[3], curves[1])
        };
        Ok((curves, spine_id, start_cap, end_cap))
    }

    /// `addCenterPointArcSlot(centerPoint, startPoint, endPoint, width, radius, angle,
    /// createWidthDimension, createRadiusDimension, createAngleDimension)`: a slot bent
    /// along a centre arc about `centerPoint`.
    ///
    /// - A given radius moves the start point along the ray from the centre to that
    ///   distance.
    /// - A given angle turns the start point to that angle from the sketch x axis, keeping
    ///   its distance from the centre; the end point keeps its angle from the start point
    ///   and its own distance. Without an end point (allowed only when both the radius and
    ///   the angle are given) the end lies a quarter turn counter-clockwise from the start,
    ///   at the radius.
    /// - The centre arc runs from the start the shorter way round to the end point's
    ///   direction; the slot's two side arcs lie half the width either side of it, and an
    ///   arc about each end of the centre arc closes the outline.
    /// - No constraint ties the outline together, and SketchPoint inputs are not tied to the
    ///   slot.
    /// - `createWidthDimension` puts a diameter dimension on the start end's arc,
    ///   `createRadiusDimension` a radial dimension on the centre arc, and
    ///   `createAngleDimension` a construction line from the centre to the centre arc's
    ///   start, a horizontal construction line from the centre as long as the radius, and
    ///   an angular dimension between the two.
    ///
    /// The result holds the start end's arc, the end end's arc, the two side arcs, the
    /// centre arc, the two construction lines when the angle dimension was made, then the
    /// width, radius and angle dimensions that were made.
    #[allow(clippy::too_many_arguments)]
    pub fn add_center_point_arc_slot(
        &mut self,
        center_point: Option<PointArg>,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
        width: Option<&ValueInput>,
        radius: Option<&ValueInput>,
        angle: Option<&ValueInput>,
        create_width_dimension: bool,
        create_radius_dimension: bool,
        create_angle_dimension: bool,
    ) -> Result<Vec<SlotItem>, SketchError> {
        let center_arg = center_point.ok_or(SketchError::SlotInput("centerPoint"))?;
        let start_arg = start_point.ok_or(SketchError::SlotInput("startPoint"))?;
        let width = width.ok_or(SketchError::SlotInput("width"))?;
        let (center, _) = self.slot_point(center_arg, "center_not_on_sketch")?;
        let (mut start, _) = self.slot_point(start_arg, "start_not_on_sketch")?;
        let mut end = match end_point {
            Some(arg) => Some(self.slot_point(arg, "end_not_on_sketch")?.0),
            None => None,
        };
        let width = width.evaluate_in(&self.parameters, "DefaultDistance")?;
        if width <= 0.0 {
            return Err(SketchError::SlotInput("width_not_positive"));
        }
        let half = width * 0.5;
        let radius = match radius {
            Some(v) => {
                let r = v.evaluate_in(&self.parameters, "DefaultDistance")?;
                if r <= 0.0 {
                    return Err(SketchError::SlotInput("radius_not_positive"));
                }
                Some(r)
            }
            None => None,
        };
        let angle = match angle {
            Some(v) => {
                let a = v.evaluate_in(&self.parameters, "deg")?;
                if std::f64::consts::PI <= a || a <= 0.0 {
                    return Err(SketchError::SlotInput("angle_out_of_range"));
                }
                Some(a)
            }
            None => None,
        };
        if (radius.is_none() || angle.is_none()) && end.is_none() {
            return Err(SketchError::SlotInput("endPoint"));
        }
        let tol = resabs();
        let normal = Vector3::Z;
        if let Some(r) = radius {
            let v = start - center;
            if v.length() <= tol {
                return Err(SketchError::SlotInput("center_start_coincident_radius"));
            }
            start = center + unit(v) * r;
        }
        if let Some(a) = angle {
            let v = start - center;
            let l = v.length();
            if l <= tol {
                return Err(SketchError::SlotInput("center_start_coincident_angle"));
            }
            let dir = unit(rotate_by(Vector3::X, a, normal));
            match end {
                None => {
                    let quarter = unit(rotate_by(dir, std::f64::consts::FRAC_PI_2, normal));
                    end = Some(center + quarter * radius.unwrap_or(0.0));
                }
                Some(e) => {
                    let w = e - center;
                    let lw = w.length();
                    if tol < lw {
                        let turn = angle_about(unit(v), unit(w), normal);
                        let turned = unit(rotate_by(dir, turn, normal));
                        end = Some(center + turned * lw);
                    }
                }
            }
            start = center + dir * l;
        }
        let end = end.ok_or(SketchError::SlotInput("endPoint"))?;
        if center.distance_to(start) <= tol {
            return Err(SketchError::SlotInput("center_start_coincident"));
        }
        if center.distance_to(end) <= tol {
            return Err(SketchError::SlotInput("center_end_coincident"));
        }
        if start.distance_to(end) <= tol {
            return Err(SketchError::SlotInput("start_end_coincident"));
        }
        // The end point on the ray from the centre through the start.
        let ray = start - center;
        let ray_len_sq = ray.dot(ray);
        let along = (end - center).dot(ray) / ray_len_sq;
        let foot = center + ray * along;
        if foot.distance_to(end) <= tol && 0.0 <= along {
            return Err(SketchError::SlotInput("end_on_start_ray"));
        }
        let u = start - center;
        let w = end - center;
        let r = u.length();
        if r <= tol {
            return Err(SketchError::SlotInput("base_arc_degenerate"));
        }
        let u = unit(u);
        if r - tol <= half {
            return Err(SketchError::SlotInput("width_too_wide"));
        }
        let mut sweep = angle_about(u, w, normal);
        let counter_clockwise = sweep <= std::f64::consts::PI;
        let arc_normal = if counter_clockwise {
            normal
        } else {
            sweep = std::f64::consts::TAU - sweep;
            -normal
        };
        if sweep <= tol {
            return Err(SketchError::SlotInput("collinear"));
        }
        let spine_start = center + u * r;
        let spine_end = center + unit(rotate_by(u, sweep, arc_normal)) * r;
        let (curves, spine_id, start_cap, end_cap) =
            self.build_arc_slot(center, spine_start, spine_end, counter_clockwise, r, half)?;
        let mut width_dims = Vec::new();
        if create_width_dimension {
            let text = self
                .curve_start_point(start_cap)
                .ok_or(SketchError::InternalValidation("slot_arc"))?;
            width_dims.push(self.add_diameter_dimension(start_cap, text, true)?.id());
        }
        let mut radius_dims = Vec::new();
        if create_radius_dimension {
            let text = self
                .curve_start_point(spine_id)
                .ok_or(SketchError::InternalValidation("slot_arc"))?;
            radius_dims.push(self.add_radial_dimension(spine_id, text, true)?.id());
        }
        let mut lines = Vec::new();
        let mut angle_dims = Vec::new();
        if create_angle_dimension {
            let radius_start = self.add_raw_point(center);
            let radius_end = self.add_raw_point(spine_start);
            let radius_line = self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(center, spine_start)),
                vec![radius_start, radius_end],
            );
            self.set_construction_flag(radius_line);
            let h_end_pos = center + Vector3::X * r;
            let h_end = self.add_raw_point(h_end_pos);
            let hline = self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(center, h_end_pos)),
                vec![radius_start, h_end],
            );
            self.set_construction_flag(hline);
            let mid = |a: Point3, b: Point3| {
                Point3::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, (a.z + b.z) / 2.0)
            };
            let text = mid(mid(center, spine_start), mid(center, h_end_pos));
            angle_dims.push(
                self.add_angular_dimension(radius_line, hline, text, true)?
                    .id(),
            );
            self.add_solved_constraint(GeometricConstraint::Horizontal { line: hline })?;
            lines.push(radius_line);
            lines.push(hline);
        }
        let mut out = vec![
            SlotItem::Curve(start_cap),
            SlotItem::Curve(end_cap),
            SlotItem::Curve(curves[0]),
            SlotItem::Curve(curves[2]),
            SlotItem::Curve(spine_id),
        ];
        out.extend(lines.into_iter().map(SlotItem::Curve));
        out.extend(
            width_dims
                .into_iter()
                .chain(radius_dims)
                .chain(angle_dims)
                .map(SlotItem::Dimension),
        );
        Ok(out)
    }
    /// `addThreePointArcSlot(startPoint, endPoint, pointOnArc, width,
    /// createWidthDimension)`: a slot bent along the centre arc through the three points,
    /// from the start point through `pointOnArc` to the end point. Built like
    /// [`Self::add_center_point_arc_slot`] about that arc's centre: no constraint ties the
    /// outline together, and SketchPoint inputs are not tied to the slot.
    ///
    /// Checks, in order: a missing start point, end point, point on the arc or width
    /// (code 3), a SketchPoint of another sketch (code 3), a width not above zero, two of
    /// the three points coinciding, the point on the arc lying on the line through the
    /// other two, an arc without radius, and a width not below twice the arc's radius (all
    /// code 3).
    ///
    /// The result holds the start end's arc, the end end's arc, the two side arcs, the
    /// centre arc, then the width dimension when one was made.
    pub fn add_three_point_arc_slot(
        &mut self,
        start_point: Option<PointArg>,
        end_point: Option<PointArg>,
        point_on_arc: Option<Point3>,
        width: Option<&ValueInput>,
        create_width_dimension: bool,
    ) -> Result<Vec<SlotItem>, SketchError> {
        let start_arg = start_point.ok_or(SketchError::SlotInput("startPoint"))?;
        let end_arg = end_point.ok_or(SketchError::SlotInput("endPointRequired"))?;
        let on_arc = point_on_arc.ok_or(SketchError::SlotInput("pointOnArc"))?;
        let width = width.ok_or(SketchError::SlotInput("width"))?;
        let (start, _) = self.slot_point(start_arg, "start_not_on_sketch")?;
        let (end, _) = self.slot_point(end_arg, "end_not_on_sketch")?;
        let width = width.evaluate_in(&self.parameters, "DefaultDistance")?;
        if width <= 0.0 {
            return Err(SketchError::SlotInput("width_not_positive"));
        }
        let half = width * 0.5;
        let tol = resabs();
        if start.distance_to(end) <= tol {
            return Err(SketchError::SlotInput("start_end_coincident"));
        }
        if start.distance_to(on_arc) <= tol {
            return Err(SketchError::SlotInput("start_on_arc_coincident"));
        }
        if end.distance_to(on_arc) <= tol {
            return Err(SketchError::SlotInput("end_on_arc_coincident"));
        }
        let chord = end - start;
        let along = (on_arc - start).dot(chord) / chord.dot(chord);
        if (start + chord * along).distance_to(on_arc) <= tol {
            return Err(SketchError::SlotInput("three_points_collinear"));
        }
        let base = Arc3D::create_by_three_points(start, on_arc, end)
            .map_err(|_| SketchError::SlotInput("invalid_arc"))?;
        let center = base.center();
        let r = base.radius();
        if r <= tol {
            return Err(SketchError::SlotInput("invalid_arc"));
        }
        if r - tol <= half {
            return Err(SketchError::SlotInput("width_too_wide"));
        }
        let turn = (on_arc - start).cross(end - on_arc);
        let counter_clockwise = 0.0 < turn.dot(Vector3::Z);
        let (curves, spine_id, start_cap, end_cap) =
            self.build_arc_slot(center, start, end, counter_clockwise, r, half)?;
        let mut out = vec![
            SlotItem::Curve(start_cap),
            SlotItem::Curve(end_cap),
            SlotItem::Curve(curves[0]),
            SlotItem::Curve(curves[2]),
            SlotItem::Curve(spine_id),
        ];
        if create_width_dimension {
            let text = self
                .curve_start_point(start_cap)
                .ok_or(SketchError::InternalValidation("slot_arc"))?;
            out.push(SlotItem::Dimension(
                self.add_diameter_dimension(start_cap, text, true)?.id(),
            ));
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchEntity;
    use cw_math::Matrix4;

    fn sketch() -> Sketch {
        Sketch::new("Slots", Matrix4::IDENTITY)
    }

    fn raw(x: f64, y: f64) -> Option<PointArg> {
        Some(PointArg::Raw(Point3::new(x, y, 0.0)))
    }

    fn curve(s: &Sketch, item: SlotItem) -> crate::entity::SketchCurve {
        let SlotItem::Curve(id) = item else {
            panic!("not a curve: {item:?}")
        };
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.clone(),
            other => panic!("not a curve entity: {other:?}"),
        }
    }

    fn line_ends(c: &crate::entity::SketchCurve) -> (Point3, Point3) {
        match c.geometry() {
            CurveGeometry::Line(l) => (l.start(), l.end()),
            other => panic!("not a line: {other:?}"),
        }
    }

    fn arc(c: &crate::entity::SketchCurve) -> Arc3D {
        match c.geometry() {
            CurveGeometry::Arc(a) => *a,
            other => panic!("not an arc: {other:?}"),
        }
    }

    fn near(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-9
    }

    #[allow(clippy::too_many_arguments)]
    fn arc_slot(
        s: &mut Sketch,
        c: (f64, f64),
        st: (f64, f64),
        e: Option<(f64, f64)>,
        width: f64,
        radius: Option<f64>,
        angle: Option<f64>,
        flags: (bool, bool, bool),
    ) -> Result<Vec<SlotItem>, SketchError> {
        let w = ValueInput::Real(width);
        let r = radius.map(ValueInput::Real);
        let a = angle.map(ValueInput::Real);
        s.add_center_point_arc_slot(
            raw(c.0, c.1),
            raw(st.0, st.1),
            e.and_then(|e| raw(e.0, e.1)),
            Some(&w),
            r.as_ref(),
            a.as_ref(),
            flags.0,
            flags.1,
            flags.2,
        )
    }

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    #[test]
    fn center_point_arc_slot_counter_clockwise() {
        let mut s = sketch();
        let out = arc_slot(
            &mut s,
            (0.0, 0.0),
            (2.0, 0.0),
            Some((0.0, 2.0)),
            0.5,
            None,
            None,
            (false, false, false),
        )
        .unwrap();
        assert_eq!(out.len(), 5);
        // The start end's arc bulges back from the start, below the x axis.
        let start_cap = arc(&curve(&s, out[0]));
        assert!(near(start_cap.center(), p(2.0, 0.0)));
        assert!(near(start_cap.start_point(), p(1.75, 0.0)));
        assert!(near(start_cap.end_point(), p(2.25, 0.0)));
        assert!((start_cap.radius() - 0.25).abs() < 1e-12);
        assert!((start_cap.sweep() - std::f64::consts::PI).abs() < 1e-12);
        let end_cap = arc(&curve(&s, out[1]));
        assert!(near(end_cap.center(), p(0.0, 2.0)));
        assert!(near(end_cap.start_point(), p(0.0, 2.25)));
        assert!(near(end_cap.end_point(), p(0.0, 1.75)));
        let inner = arc(&curve(&s, out[2]));
        assert!(near(inner.center(), p(0.0, 0.0)));
        assert!(near(inner.start_point(), p(1.75, 0.0)));
        assert!(near(inner.end_point(), p(0.0, 1.75)));
        let outer = arc(&curve(&s, out[3]));
        assert!(near(outer.start_point(), p(2.25, 0.0)));
        assert!(near(outer.end_point(), p(0.0, 2.25)));
        let spine_curve = curve(&s, out[4]);
        assert!(spine_curve.is_construction());
        let spine = arc(&spine_curve);
        assert!(near(spine.start_point(), p(2.0, 0.0)));
        assert!(near(spine.end_point(), p(0.0, 2.0)));
        assert!((spine.sweep() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        // No constraint ties the outline together.
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn center_point_arc_slot_clockwise() {
        let mut s = sketch();
        let out = arc_slot(
            &mut s,
            (0.0, 0.0),
            (2.0, 0.0),
            Some((0.0, -2.0)),
            0.5,
            None,
            None,
            (false, false, false),
        )
        .unwrap();
        let start_cap = arc(&curve(&s, out[0]));
        assert!(near(start_cap.center(), p(2.0, 0.0)));
        assert!(near(start_cap.start_point(), p(2.25, 0.0)));
        assert!(near(start_cap.end_point(), p(1.75, 0.0)));
        let end_cap = arc(&curve(&s, out[1]));
        assert!(near(end_cap.center(), p(0.0, -2.0)));
        assert!(near(end_cap.start_point(), p(0.0, -1.75)));
        assert!(near(end_cap.end_point(), p(0.0, -2.25)));
        let outer = arc(&curve(&s, out[2]));
        assert!(near(outer.start_point(), p(0.0, -2.25)));
        assert!(near(outer.end_point(), p(2.25, 0.0)));
        let inner = arc(&curve(&s, out[3]));
        assert!(near(inner.start_point(), p(0.0, -1.75)));
        assert!(near(inner.end_point(), p(1.75, 0.0)));
        // The centre arc always runs counter-clockwise: here from the end to the start.
        let spine = arc(&curve(&s, out[4]));
        assert!(near(spine.start_point(), p(0.0, -2.0)));
        assert!(near(spine.end_point(), p(2.0, 0.0)));
    }

    #[test]
    fn center_point_arc_slot_radius_and_angle() {
        let mut s = sketch();
        // The radius moves the start along its ray; the angle turns it from the x axis
        // and, with no end point, puts the end a quarter turn further on.
        let out = arc_slot(
            &mut s,
            (0.0, 0.0),
            (5.0, 0.0),
            None,
            0.5,
            Some(2.0),
            Some(std::f64::consts::FRAC_PI_2),
            (true, true, true),
        )
        .unwrap();
        let spine = arc(&curve(&s, out[4]));
        assert!(near(spine.start_point(), p(0.0, 2.0)));
        assert!(near(spine.end_point(), p(-2.0, 0.0)));
        // Radius line from the centre to the centre arc's start, then the horizontal line.
        let (a, b) = line_ends(&curve(&s, out[5]));
        assert!(near(a, p(0.0, 0.0)) && near(b, p(0.0, 2.0)));
        let (a, b) = line_ends(&curve(&s, out[6]));
        assert!(near(a, p(0.0, 0.0)) && near(b, p(2.0, 0.0)));
        assert!(matches!(out[7], SlotItem::Dimension(_)));
        assert!(matches!(out[8], SlotItem::Dimension(_)));
        assert!(matches!(out[9], SlotItem::Dimension(_)));
        assert_eq!(out.len(), 10);
        let SlotItem::Curve(h) = out[6] else {
            unreachable!()
        };
        assert_eq!(
            s.constraints(),
            &[GeometricConstraint::Horizontal { line: h }]
        );
        // An end point keeps its angle from the start and its own distance.
        let mut s = sketch();
        let out = arc_slot(
            &mut s,
            (0.0, 0.0),
            (3.0, 0.0),
            Some((0.0, 4.0)),
            0.5,
            None,
            Some(std::f64::consts::FRAC_PI_4),
            (false, false, false),
        )
        .unwrap();
        let spine = arc(&curve(&s, out[4]));
        let h = 3.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!(near(spine.start_point(), p(h, h)));
        let e = spine.end_point();
        assert!(near(e, p(-h, h)), "{e:?}");
    }

    #[test]
    fn three_point_arc_slot() {
        let mut s = sketch();
        let w = ValueInput::Real(0.5);
        let r2 = std::f64::consts::FRAC_1_SQRT_2 * 2.0;
        // Counter-clockwise from (2, 0) through a point at 45° to (0, 2).
        let out = s
            .add_three_point_arc_slot(
                raw(2.0, 0.0),
                raw(0.0, 2.0),
                Some(p(r2, r2)),
                Some(&w),
                true,
            )
            .unwrap();
        assert_eq!(out.len(), 6);
        let start_cap = arc(&curve(&s, out[0]));
        assert!(near(start_cap.center(), p(2.0, 0.0)));
        assert!(near(start_cap.start_point(), p(1.75, 0.0)));
        let spine = arc(&curve(&s, out[4]));
        assert!(near(spine.center(), p(0.0, 0.0)));
        assert!(near(spine.start_point(), p(2.0, 0.0)));
        assert!(near(spine.end_point(), p(0.0, 2.0)));
        assert!(matches!(out[5], SlotItem::Dimension(_)));
        // Clockwise: the same points the other way round.
        let mut s = sketch();
        let out = s
            .add_three_point_arc_slot(
                raw(0.0, 2.0),
                raw(2.0, 0.0),
                Some(p(r2, r2)),
                Some(&w),
                false,
            )
            .unwrap();
        assert_eq!(out.len(), 5);
        let start_cap = arc(&curve(&s, out[0]));
        assert!(near(start_cap.center(), p(0.0, 2.0)));
        assert!(near(start_cap.start_point(), p(0.0, 2.25)));
        let spine = arc(&curve(&s, out[4]));
        assert!(near(spine.start_point(), p(2.0, 0.0)));
        assert!(near(spine.end_point(), p(0.0, 2.0)));
        assert!(s.constraints().is_empty());
    }

    #[test]
    fn three_point_arc_slot_checks() {
        let mut s = sketch();
        let w = ValueInput::Real(0.5);
        let wide = ValueInput::Real(4.0);
        let mut fail = |a, b, m: Option<Point3>, w: &ValueInput| {
            s.add_three_point_arc_slot(a, b, m, Some(w), false)
                .unwrap_err()
        };
        let m = Some(p(0.0, 2.0));
        assert_eq!(
            fail(None, raw(1.0, 0.0), m, &w),
            SketchError::SlotInput("startPoint")
        );
        assert_eq!(
            fail(raw(1.0, 0.0), None, m, &w),
            SketchError::SlotInput("endPointRequired")
        );
        assert_eq!(
            fail(raw(2.0, 0.0), raw(-2.0, 0.0), None, &w),
            SketchError::SlotInput("pointOnArc")
        );
        assert_eq!(
            fail(raw(2.0, 0.0), raw(2.0, 0.0), m, &w),
            SketchError::SlotInput("start_end_coincident")
        );
        assert_eq!(
            fail(raw(0.0, 2.0), raw(-2.0, 0.0), m, &w),
            SketchError::SlotInput("start_on_arc_coincident")
        );
        assert_eq!(
            fail(raw(2.0, 0.0), raw(0.0, 2.0), m, &w),
            SketchError::SlotInput("end_on_arc_coincident")
        );
        assert_eq!(
            fail(raw(2.0, 0.0), raw(-2.0, 0.0), Some(p(5.0, 0.0)), &w),
            SketchError::SlotInput("three_points_collinear")
        );
        assert_eq!(
            fail(raw(2.0, 0.0), raw(-2.0, 0.0), m, &wide),
            SketchError::SlotInput("width_too_wide")
        );
    }
    #[test]
    fn center_point_arc_slot_checks() {
        let mut s = sketch();
        let none = (false, false, false);
        let fail = |s: &mut Sketch, st, e, w, r, a| {
            arc_slot(s, (0.0, 0.0), st, e, w, r, a, none).unwrap_err()
        };
        assert_eq!(
            fail(&mut s, (2.0, 0.0), None, 0.5, Some(2.0), None),
            SketchError::SlotInput("endPoint")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((0.0, 2.0)), 0.0, None, None),
            SketchError::SlotInput("width_not_positive")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((0.0, 2.0)), 0.5, Some(-1.0), None),
            SketchError::SlotInput("radius_not_positive")
        );
        assert_eq!(
            fail(
                &mut s,
                (2.0, 0.0),
                Some((0.0, 2.0)),
                0.5,
                None,
                Some(std::f64::consts::PI)
            ),
            SketchError::SlotInput("angle_out_of_range")
        );
        assert_eq!(
            fail(&mut s, (0.0, 0.0), Some((0.0, 2.0)), 0.5, Some(1.0), None),
            SketchError::SlotInput("center_start_coincident_radius")
        );
        assert_eq!(
            fail(&mut s, (0.0, 0.0), Some((0.0, 2.0)), 0.5, None, Some(1.0)),
            SketchError::SlotInput("center_start_coincident_angle")
        );
        assert_eq!(
            fail(&mut s, (0.0, 0.0), Some((0.0, 2.0)), 0.5, None, None),
            SketchError::SlotInput("center_start_coincident")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((0.0, 0.0)), 0.5, None, None),
            SketchError::SlotInput("center_end_coincident")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((2.0, 0.0)), 0.5, None, None),
            SketchError::SlotInput("start_end_coincident")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((3.0, 0.0)), 0.5, None, None),
            SketchError::SlotInput("end_on_start_ray")
        );
        assert_eq!(
            fail(&mut s, (2.0, 0.0), Some((0.0, 2.0)), 4.0, None, None),
            SketchError::SlotInput("width_too_wide")
        );
        // Nothing was created by the failures.
        assert_eq!(s.entity_count(), sketch().entity_count());
    }

    #[test]
    fn center_to_center_slot_outline() {
        let mut s = sketch();
        let w = ValueInput::Real(2.0);
        let items = s
            .add_center_to_center_slot(raw(0.0, 0.0), raw(4.0, 0.0), Some(&w), false, None, None)
            .expect("slot");
        assert_eq!(items.len(), 5);
        // First centre's arc, second centre's arc, the two lines, the centre line.
        let a_first = arc(&curve(&s, items[0]));
        let a_second = arc(&curve(&s, items[1]));
        assert!(near(a_first.center(), Point3::new(0.0, 0.0, 0.0)));
        assert!(near(a_first.start_point(), Point3::new(0.0, 1.0, 0.0)));
        assert!(near(a_first.end_point(), Point3::new(0.0, -1.0, 0.0)));
        assert!(near(a_second.center(), Point3::new(4.0, 0.0, 0.0)));
        assert!(near(a_second.start_point(), Point3::new(4.0, -1.0, 0.0)));
        assert!(near(a_second.end_point(), Point3::new(4.0, 1.0, 0.0)));
        let (s1, e1) = line_ends(&curve(&s, items[2]));
        assert!(near(s1, Point3::new(0.0, -1.0, 0.0)) && near(e1, Point3::new(4.0, -1.0, 0.0)));
        let (s2, e2) = line_ends(&curve(&s, items[3]));
        assert!(near(s2, Point3::new(4.0, 1.0, 0.0)) && near(e2, Point3::new(0.0, 1.0, 0.0)));
        let centre = curve(&s, items[4]);
        assert!(centre.is_construction());
        let (cs, ce) = line_ends(&centre);
        assert!(near(cs, Point3::ORIGIN) && near(ce, Point3::new(4.0, 0.0, 0.0)));
        // Four tangents and one parallel; no dimension without createDimensions.
        let tangents = s
            .constraints()
            .iter()
            .filter(|c| matches!(c, GeometricConstraint::Tangent { .. }))
            .count();
        let parallels = s
            .constraints()
            .iter()
            .filter(|c| matches!(c, GeometricConstraint::Parallel { .. }))
            .count();
        assert_eq!((tangents, parallels), (4, 1));
        assert!(s.dimensions().is_empty());
        // The outline shares its four corners: the line ends are the arcs' point refs.
        let l1 = curve(&s, items[2]);
        let a2 = curve(&s, items[1]);
        assert_eq!(l1.point_refs()[1], a2.point_refs()[1]);
    }

    #[test]
    fn center_to_center_slot_dimensions_and_angle() {
        let mut s = sketch();
        let w = ValueInput::Real(1.0);
        let angle = ValueInput::Real(std::f64::consts::FRAC_PI_6);
        // The end lies clockwise from the x axis, so the angle is taken clockwise.
        let items = s
            .add_center_to_center_slot(
                raw(0.0, 0.0),
                raw(0.0, -3.0),
                Some(&w),
                true,
                None,
                Some(&angle),
            )
            .expect("slot");
        // Five curves, the angle's construction line, the diameter and angular dimensions.
        assert_eq!(items.len(), 8);
        let (cs, ce) = line_ends(&curve(&s, items[4]));
        assert!(near(cs, Point3::ORIGIN));
        let expected = Point3::new(3.0 * (30f64).to_radians().cos(), -1.5, 0.0);
        assert!(near(ce, expected), "{ce:?}");
        let hline = curve(&s, items[5]);
        assert!(hline.is_construction());
        let (hs, he) = line_ends(&hline);
        assert!(near(hs, Point3::ORIGIN) && near(he, Point3::new(3.0, 0.0, 0.0)));
        assert_eq!(items[6], SlotItem::Dimension(s.dimensions()[0].id()));
        assert!((s.dimensions()[0].value() - 1.0).abs() < 1e-12);
        assert!((s.dimensions()[1].value() - std::f64::consts::FRAC_PI_6).abs() < 1e-9);
    }

    #[test]
    fn length_and_angle_dimensions_are_made_without_create_dimensions() {
        let mut s = sketch();
        let w = ValueInput::Real(1.0);
        let len = ValueInput::Real(5.0);
        let angle = ValueInput::Real(std::f64::consts::FRAC_PI_4);
        let items = s
            .add_center_to_center_slot(
                raw(1.0, 1.0),
                None,
                Some(&w),
                false,
                Some(&len),
                Some(&angle),
            )
            .expect("slot");
        // No diameter dimension, but the length and the angle are dimensioned.
        assert_eq!(s.dimensions().len(), 2);
        assert!((s.dimensions()[0].value() - 5.0).abs() < 1e-9);
        let (_, ce) = line_ends(&curve(&s, items[4]));
        let r = 5.0 / 2f64.sqrt();
        assert!(near(ce, Point3::new(1.0 + r, 1.0 + r, 0.0)));
    }

    #[test]
    fn slot_input_checks() {
        let mut s = sketch();
        let w = ValueInput::Real(1.0);
        let zero = ValueInput::Real(0.0);
        assert_eq!(
            s.add_center_to_center_slot(None, raw(1.0, 0.0), Some(&w), false, None, None),
            Err(SketchError::SlotInput("startPoint"))
        );
        assert_eq!(
            s.add_center_to_center_slot(raw(0.0, 0.0), raw(1.0, 0.0), None, false, None, None),
            Err(SketchError::SlotInput("width"))
        );
        assert_eq!(
            s.add_center_to_center_slot(
                raw(0.0, 0.0),
                raw(1.0, 0.0),
                Some(&zero),
                false,
                None,
                None
            ),
            Err(SketchError::SlotInput("width_not_positive"))
        );
        assert_eq!(
            s.add_center_to_center_slot(raw(0.0, 0.0), None, Some(&w), false, Some(&w), None),
            Err(SketchError::SlotInput("endPoint"))
        );
        let big = ValueInput::Real(180.0);
        assert_eq!(
            s.add_center_to_center_slot(
                raw(0.0, 0.0),
                raw(1.0, 0.0),
                Some(&w),
                false,
                None,
                Some(&big)
            ),
            Err(SketchError::SlotInput("angle_out_of_range"))
        );
        // Coincident centres cannot be built: an internal check, code 2.
        assert_eq!(
            s.add_center_to_center_slot(raw(0.0, 0.0), raw(0.0, 0.0), Some(&w), false, None, None),
            Err(SketchError::InternalValidation("slot_corners"))
        );
    }

    #[test]
    fn sketch_point_inputs_get_coincident_constraints() {
        let mut s = sketch();
        let p = s
            .add_point(Some(Point3::new(2.0, 2.0, 0.0)))
            .expect("point");
        let handle = PointArg::Handle(crate::sketch::SketchPointHandle::new(
            s.id(),
            p,
            Point3::new(2.0, 2.0, 0.0),
        ));
        let w = ValueInput::Real(1.0);
        s.add_center_to_center_slot(Some(handle), raw(5.0, 2.0), Some(&w), false, None, None)
            .expect("slot");
        let coincident = s
            .constraints()
            .iter()
            .filter(|c| matches!(c, GeometricConstraint::Coincident { second, .. } if *second == p))
            .count();
        assert_eq!(coincident, 1);
    }

    #[test]
    fn center_point_slot() {
        let mut s = sketch();
        let w = ValueInput::Real(1.0);
        let items = s
            .add_center_point_slot(raw(1.0, 0.0), raw(3.0, 0.0), Some(&w), false, None, None)
            .expect("slot");
        let (cs, ce) = line_ends(&curve(&s, items[4]));
        assert!(near(cs, Point3::new(-1.0, 0.0, 0.0)) && near(ce, Point3::new(3.0, 0.0, 0.0)));
        assert!(
            s.constraints()
                .iter()
                .any(|c| matches!(c, GeometricConstraint::MidPoint { .. }))
        );
        // A half length gives the half-length dimension from the centre to the end centre.
        let mut s = sketch();
        let half = ValueInput::Real(2.5);
        s.add_center_point_slot(
            raw(0.0, 0.0),
            raw(1.0, 0.0),
            Some(&w),
            false,
            Some(&half),
            None,
        )
        .expect("slot");
        assert_eq!(s.dimensions().len(), 1);
        assert!((s.dimensions()[0].value() - 2.5).abs() < 1e-9);
    }

    #[test]
    fn overall_slot() {
        let mut s = sketch();
        let w = ValueInput::Real(2.0);
        let items = s
            .add_overall_slot(raw(0.0, 0.0), raw(6.0, 0.0), Some(&w), false, None, None)
            .expect("slot");
        let a_first = arc(&curve(&s, items[0]));
        let a_second = arc(&curve(&s, items[1]));
        assert!(near(a_first.center(), Point3::new(1.0, 0.0, 0.0)));
        assert!(near(a_second.center(), Point3::new(5.0, 0.0, 0.0)));
        let (cs, ce) = line_ends(&curve(&s, items[4]));
        assert!(near(cs, Point3::ORIGIN) && near(ce, Point3::new(6.0, 0.0, 0.0)));
        // The ends on the arcs and the arc centres on the centre line: four coincidents.
        let coincident = s
            .constraints()
            .iter()
            .filter(|c| matches!(c, GeometricConstraint::Coincident { .. }))
            .count();
        assert_eq!(coincident, 4);
    }
}

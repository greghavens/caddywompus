//! The geometry a sketch entry holds: its plane, its curves, the geometric constraints and
//! driving dimensions between them, and the profiles the closed curves bound; and the
//! profile input of a feature made from a sketch profile.
//!
//! Every change is a journalled [`SketchOp`], so a rebuild replays the sketch exactly. The
//! sketch content itself is a `cw-sketch` sketch placed by the plane frame: sketch X is the
//! plane's U direction, sketch Y its V direction and sketch Z their cross product. Curves
//! are addressed by their creation index within the sketch; a driving dimension owns a
//! model parameter of the sketch entry, and the dimension's value is that parameter's value.

use std::collections::BTreeMap;

use cw_math::{Matrix4, Point3, Vector3};
use cw_sketch::{
    CurveGeometry as SketchCurveGeometry, DimensionId, EntityId, PointArg, Sketch, SketchEntity,
};
use serde::{Deserialize, Serialize};

pub use cw_sketch::{CurveKind, DimensionKind, DimensionOrientations, GeometricConstraint};

use crate::construction::entity::Target;
use crate::construction::{
    ConstructionEntity, ConstructionKey, CurveGeometry, PlaneFrame, SketchCurveRef,
};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::events::DesignEvent;
use crate::journal::Op;
use crate::recompute::DEP_INPUT;
use crate::state::{EntryData, State};
use crate::types::{EntryKey, ParamKey, SketchDimensionKind};
use cw_features::FeatureClass;

/// A point of a sketch curve, by the curve's creation index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SketchPointRef {
    /// The start point of a line or arc.
    Start(usize),
    /// The end point of a line or arc.
    End(usize),
    /// The centre point of a circle or arc.
    Center(usize),
    /// The sketch origin point (the projected model origin).
    Origin,
    /// A live point by entity id in this sketch.
    Entity(EntityId),
}

/// A geometric constraint between sketch curves and points.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SketchConstraint {
    /// `addCoincident(point, point)`.
    CoincidentPoints(SketchPointRef, SketchPointRef),
    /// `addCoincident(point, curve)`.
    CoincidentToCurve(SketchPointRef, usize),
    /// `addParallel(lineOne, lineTwo)`.
    Parallel(usize, usize),
    /// `addPerpendicular(lineOne, lineTwo)`.
    Perpendicular(usize, usize),
    /// `addConcentric(entityOne, entityTwo)`.
    Concentric(usize, usize),
    /// `addHorizontal(line)`.
    Horizontal(usize),
    /// `addVertical(line)`.
    Vertical(usize),
    /// `addCollinear(lineOne, lineTwo)`.
    Collinear(usize, usize),
    /// `addEqual(curveOne, curveTwo)`.
    Equal(usize, usize),
    /// A line perpendicular to another curve at the intersection.
    PerpendicularToCurve(usize, usize),
    /// `addHorizontalPoints(pointOne, pointTwo)`.
    HorizontalPoints(SketchPointRef, SketchPointRef),
    /// `addVerticalPoints(pointOne, pointTwo)`.
    VerticalPoints(SketchPointRef, SketchPointRef),
    /// `addMidPoint(point, midPointCurve)`.
    MidPoint(SketchPointRef, usize),
    /// `addTangent(curveOne, curveTwo)`.
    Tangent(usize, usize),
    /// `addSmooth(curveOne, curveTwo)`.
    Smooth(usize, usize),
    /// `addSymmetry(entityOne, entityTwo, symmetryLine)` of two curves.
    SymmetricCurves(usize, usize, usize),
    /// `addSymmetry(entityOne, entityTwo, symmetryLine)` of two points.
    SymmetricPoints(SketchPointRef, SketchPointRef, usize),
}

/// Direction of a point-to-point distance in the sketch frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SketchDistanceAxis {
    /// Measure along the segment.
    Aligned,
    /// Measure along sketch X.
    Horizontal,
    /// Measure along sketch Y.
    Vertical,
}

/// A driving dimension, with its text position in sketch space.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchDimensionInput {
    /// `addOffsetDimension(line, entityTwo, textPoint)`: the distance between two parallel
    /// lines.
    Offset {
        /// The line measured from.
        line: usize,
        /// The parallel line measured to.
        other: usize,
        /// The text position.
        text: [f64; 3],
    },
    /// `addDiameterDimension(entity, textPoint)`.
    Diameter {
        /// The circle or arc.
        curve: usize,
        /// The text position.
        text: [f64; 3],
    },
    /// Distance between two sketch points.
    Distance {
        /// The points measured.
        points: [SketchPointRef; 2],
        /// The direction of measurement.
        axis: SketchDistanceAxis,
        /// Label position.
        text: [f64; 3],
    },
    /// Perpendicular distance between a line and a point.
    PointOffset {
        /// The baseline.
        line: usize,
        /// The point.
        point: SketchPointRef,
        /// Label position.
        text: [f64; 3],
    },
    /// Angle between two lines, in radians.
    Angular {
        /// The two lines.
        lines: [usize; 2],
        /// Label location selecting the angle.
        text: [f64; 3],
    },
    /// Radius of an arc or circle.
    Radial {
        /// Curve creation index.
        curve: usize,
        /// Label position.
        text: [f64; 3],
    },
    /// Radius of one axis of an ellipse.
    EllipseRadius {
        /// Ellipse creation index.
        curve: usize,
        /// Major axis when true, minor otherwise.
        major: bool,
        /// Label position.
        text: [f64; 3],
    },
    /// `addConcentricCircleDimension(circleOne, circleTwo, textPoint)`: the gap between two
    /// circles or arcs of one centre.
    ConcentricCircles {
        /// The two curves.
        circles: [usize; 2],
        /// Label position.
        text: [f64; 3],
    },
    /// `addLinearDiameterDimension(centerLine, entityTwo, textPoint)`: twice the distance
    /// from a centre line.
    LinearDiameter {
        /// The centre line.
        line: usize,
        /// The point or parallel line.
        entity: SketchItem,
        /// Label position.
        text: [f64; 3],
    },
    /// Angle at the second of three points, between the rays to the others, in radians.
    AngularPoints {
        /// The three points, the vertex in the middle.
        points: [SketchPointRef; 3],
        /// Label location selecting the angle.
        text: [f64; 3],
    },
}

/// One journalled sketch-geometry operation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchOp {
    /// Place a sketch entry on a plane (the construction entry it depends on, when it is
    /// not an origin plane).
    Place {
        /// The sketch entry index.
        sketch: u64,
        /// The construction plane entry index, `None` for an origin plane.
        plane_entry: Option<u64>,
        /// The plane frame.
        frame: PlaneFrame,
        /// The construction plane the sketch is on (`None` for a sketch placed on a bare
        /// frame).
        #[serde(default)]
        target: Option<Target>,
    },
    /// `Sketch.redefine` / `Sketch.referencePlane`: the sketch moves onto another
    /// construction plane. Its content keeps its sketch-space coordinates.
    Redefine {
        /// The sketch entry index.
        sketch: u64,
        /// The new construction plane entry index, `None` for an origin plane.
        plane_entry: Option<u64>,
        /// The new plane.
        target: Target,
        /// The new plane frame.
        frame: PlaneFrame,
    },
    /// `SketchLines.addByTwoPoints(Point3D, Point3D)`, in sketch space.
    Line {
        /// The sketch entry index.
        sketch: u64,
        /// The start point.
        start: [f64; 3],
        /// The end point.
        end: [f64; 3],
    },
    /// `SketchCircles.addByCenterRadius(Point3D, radius)`, in sketch space.
    Circle {
        /// The sketch entry index.
        sketch: u64,
        /// The centre.
        center: [f64; 3],
        /// The radius (cm).
        radius: f64,
    },
    /// `SketchCurve.isConstruction`.
    SetConstruction {
        /// The sketch entry index.
        sketch: u64,
        /// The curve's creation index.
        curve: usize,
        /// The new state.
        construction: bool,
    },
    /// Removes sketch curves (their creation indexes stay taken).
    DeleteCurves {
        /// The sketch entry index.
        sketch: u64,
        /// The curves' creation indexes.
        curves: Vec<usize>,
    },
    /// A geometric constraint.
    Constraint {
        /// The sketch entry index.
        sketch: u64,
        /// The constraint.
        constraint: SketchConstraint,
    },
    /// A driving dimension and the model parameter that drives it.
    Dimension {
        /// The sketch entry index.
        sketch: u64,
        /// The dimension.
        dimension: SketchDimensionInput,
        /// The parameter's expression.
        expression: String,
    },
    /// A curve from one of the sketch layer's other creators.
    Curve {
        /// The sketch entry index.
        sketch: u64,
        /// The curve.
        curve: crate::sketch_edits::SketchCurveInput,
    },
    /// A sketch edit.
    Edit {
        /// The sketch entry index.
        sketch: u64,
        /// The edit.
        edit: crate::sketch_edits::SketchEdit,
    },
    /// The sketch profile a feature consumes, and its operation (API value).
    ProfileInput {
        /// The feature entry index.
        feature: u64,
        /// The sketch entry index.
        sketch: u64,
        /// The profile's index in the sketch's profile collection.
        profile: usize,
        /// The feature operation (API value).
        operation: i32,
    },
    /// Add one independent sketch point.
    Point {
        /// Owner sketch entry.
        sketch: u64,
        /// Position in sketch coordinates.
        position: [f64; 3],
    },
    /// Open a sketch for editing: the timeline rolls so that it is the last live entry.
    Open {
        /// The sketch entry index.
        sketch: u64,
    },
    /// Close the open sketch: the timeline rolls to where it was.
    Close,
    /// A closed chain of lines that share their corner points.
    ClosedLines {
        /// The sketch entry index.
        sketch: u64,
        /// The corners, in order.
        corners: Vec<[f64; 2]>,
    },
    /// `SketchLine.isCenterLine`.
    SetCenterline {
        /// The sketch entry index.
        sketch: u64,
        /// The line's creation index.
        line: usize,
        /// The new state.
        centerline: bool,
    },
    /// `SketchEntity.isFixed`.
    SetFixed {
        /// The sketch entry index.
        sketch: u64,
        /// The curve or point.
        entity: SketchItem,
        /// The new state.
        fixed: bool,
    },
    /// A curve or point dragged with the pointer.
    Drag {
        /// The sketch entry index.
        sketch: u64,
        /// The curve or point.
        entity: SketchItem,
        /// Where the pointer took it, in sketch space.
        from: [f64; 2],
        /// Where the pointer let it go.
        to: [f64; 2],
    },
    /// Removes a geometric constraint; the geometry stays.
    DeleteConstraint {
        /// The sketch entry index.
        sketch: u64,
        /// Its place among the sketch's constraints now.
        index: usize,
    },
    /// Removes a dimension and the parameter that drove it.
    DeleteDimension {
        /// The sketch entry index.
        sketch: u64,
        /// The parameter index.
        parameter: u64,
    },
}

impl SketchOp {
    /// The sketch whose curves the operation changes.
    pub(crate) const fn changed_sketch(&self) -> Option<u64> {
        match self {
            Self::Line { sketch, .. }
            | Self::Circle { sketch, .. }
            | Self::SetConstruction { sketch, .. }
            | Self::DeleteCurves { sketch, .. }
            | Self::Constraint { sketch, .. }
            | Self::Dimension { sketch, .. }
            | Self::Curve { sketch, .. }
            | Self::Edit { sketch, .. }
            | Self::ClosedLines { sketch, .. }
            | Self::SetCenterline { sketch, .. }
            | Self::Drag { sketch, .. } => Some(*sketch),
            Self::Place { .. }
            | Self::Redefine { .. }
            | Self::ProfileInput { .. }
            | Self::Point { .. }
            | Self::Open { .. }
            | Self::Close
            | Self::SetFixed { .. }
            | Self::DeleteConstraint { .. }
            | Self::DeleteDimension { .. } => None,
        }
    }
}

/// A curve or point of a sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SketchItem {
    /// A curve, by creation index.
    Curve(usize),
    /// A point.
    Point(SketchPointRef),
}

/// The flags of a sketch curve.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SketchCurveFlags {
    /// Construction geometry: no part of a profile.
    pub construction: bool,
    /// A centre line.
    pub centerline: bool,
    /// Held in place by Fix.
    pub fixed: bool,
}

/// The geometry of one sketch entry.
#[derive(Debug)]
pub(crate) struct SketchGeometry {
    /// The plane frame.
    pub(crate) frame: PlaneFrame,
    /// The construction plane the sketch is on, when it is on one.
    pub(crate) target: Option<Target>,
    /// The user construction plane entry the sketch depends on, when it is on one.
    pub(crate) plane_entry: Option<u64>,
    /// Whether the sketch origin is the point of the plane nearest the component origin (a
    /// redefined sketch), not the plane's own origin.
    pub(crate) nearest_origin: bool,
    /// The sketch content.
    pub(crate) sketch: Sketch,
    /// The curves, in creation order.
    pub(crate) curves: Vec<EntityId>,
    /// The driving dimensions and the parameter index driving each.
    pub(crate) dimensions: Vec<(DimensionId, u64)>,
}

/// A feature's profile input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProfileInput {
    /// The sketch entry index.
    pub sketch: u64,
    /// The profile's index.
    pub profile: usize,
    /// The feature operation (API value).
    pub operation: i32,
}

/// The sketch geometry of a design.
#[derive(Debug, Default)]
pub(crate) struct SketchStore {
    /// The geometry of each placed sketch, by entry index.
    pub(crate) sketches: BTreeMap<u64, SketchGeometry>,
    /// The profile input of each feature made from a profile, by entry index.
    pub(crate) profile_inputs: BTreeMap<u64, ProfileInput>,
    /// The profiles each feature takes, as they were last found, by entry index.
    pub(crate) taken: BTreeMap<u64, Vec<Option<crate::profile_marks::Taken>>>,
    /// Whether the history is being applied again: what it holds was accepted once.
    pub(crate) replaying: bool,
}

fn p3(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The sketch placement of a plane frame: sketch X along U, sketch Y along V.
fn placement(frame: &PlaneFrame) -> Matrix4 {
    let u = Vector3::new(
        frame.u_direction[0],
        frame.u_direction[1],
        frame.u_direction[2],
    );
    let v = Vector3::new(
        frame.v_direction[0],
        frame.v_direction[1],
        frame.v_direction[2],
    );
    Matrix4::from_coordinate_system(p3(frame.origin), u, v, u.cross(v))
}

fn sketch_failure(e: &cw_sketch::SketchError) -> DesignError {
    DesignError::bad_call(e.to_string())
}

impl SketchGeometry {
    pub(crate) fn curve_id(&self, index: usize) -> DesignResult<EntityId> {
        self.curves
            .get(index)
            .copied()
            .ok_or_else(|| DesignError::bad_call("the sketch curve does not exist"))
    }

    fn item_id(&self, item: SketchItem) -> DesignResult<EntityId> {
        match item {
            SketchItem::Curve(i) => self.curve_id(i),
            SketchItem::Point(p) => self.point_id(p),
        }
    }

    fn point_id(&self, point: SketchPointRef) -> DesignResult<EntityId> {
        let index = match point {
            SketchPointRef::Start(i) | SketchPointRef::Center(i) | SketchPointRef::End(i) => i,
            SketchPointRef::Entity(id) => {
                if matches!(self.sketch.entity_by_id(id), Some(SketchEntity::Point(_))) {
                    return Ok(id);
                }
                return Err(DesignError::bad_call("the sketch point does not exist"));
            }
            SketchPointRef::Origin => {
                // The projected origin is the sketch's first entity.
                return self
                    .sketch
                    .iter()
                    .next()
                    .map(SketchEntity::id)
                    .ok_or_else(|| DesignError::internal("a sketch without its origin point"));
            }
        };
        let id = self.curve_id(index)?;
        match self.sketch.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => {
                let slot = match (point, c.kind()) {
                    (
                        SketchPointRef::Center(_),
                        cw_sketch::CurveKind::Circle
                        | cw_sketch::CurveKind::Arc
                        | cw_sketch::CurveKind::Ellipse,
                    ) => 0,
                    (SketchPointRef::Start(_), cw_sketch::CurveKind::Line) => 0,
                    (SketchPointRef::End(_), cw_sketch::CurveKind::Line)
                    | (SketchPointRef::Start(_), cw_sketch::CurveKind::Arc) => 1,
                    (SketchPointRef::End(_), cw_sketch::CurveKind::Arc) => 2,
                    _ => return Err(DesignError::bad_call("the sketch curve has no such point")),
                };
                c.point_refs()
                    .get(slot)
                    .copied()
                    .ok_or_else(|| DesignError::bad_call("the sketch curve has no such point"))
            }
            _ => Err(DesignError::bad_call("the sketch curve does not exist")),
        }
    }
}

impl State {
    fn sketch_geometry_mut(&mut self, sketch: u64) -> DesignResult<&mut SketchGeometry> {
        self.sketches
            .sketches
            .get_mut(&sketch)
            .ok_or_else(|| DesignError::internal("sketch geometry on an unplaced sketch"))
    }

    /// Places a sketch on its construction plane where that plane is now; its content keeps
    /// its sketch-space coordinates.
    pub(crate) fn follow_sketch_plane(&mut self, sketch: u64) {
        let Some(g) = self.sketches.sketches.get(&sketch) else {
            return;
        };
        // An origin plane does not move.
        let (Some(target @ Target::User(_)), nearest) = (g.target, g.nearest_origin) else {
            return;
        };
        let Some(crate::construction::compute::Shape::Plane(plane)) = self.target_shape(target)
        else {
            return;
        };
        let mut frame = sketch_frame_of(plane, &target);
        if nearest {
            frame.origin = nearest_to_origin(&frame);
        }
        if let Some(g) = self.sketches.sketches.get_mut(&sketch)
            && g.frame != frame
            && g.sketch.set_placement(placement(&frame)).is_ok()
        {
            g.frame = frame;
        }
    }

    /// Applies one sketch-geometry operation.
    pub(crate) fn apply_sketch_op(
        &mut self,
        op: &SketchOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        self.change_sketch(op, events)?;
        if let Some(sketch) = op.changed_sketch() {
            self.follow_profiles(sketch);
        }
        Ok(())
    }

    fn change_sketch(&mut self, op: &SketchOp, events: &mut Vec<DesignEvent>) -> DesignResult<()> {
        match op {
            SketchOp::Place {
                sketch,
                plane_entry,
                frame,
                target,
            } => {
                let name = match self.entry(*sketch).map(|e| &e.data) {
                    Some(EntryData::Sketch { name, .. }) => name.clone(),
                    _ => return Err(DesignError::internal("placing a non-sketch entry")),
                };
                self.sketches.sketches.insert(
                    *sketch,
                    SketchGeometry {
                        frame: *frame,
                        target: *target,
                        plane_entry: *plane_entry,
                        nearest_origin: false,
                        sketch: Sketch::new(name, placement(frame)),
                        curves: Vec::new(),
                        dimensions: Vec::new(),
                    },
                );
            }
            SketchOp::Redefine {
                sketch,
                plane_entry,
                target,
                frame,
            } => {
                let own = matches!(self.target_shape(*target),
                    Some(crate::construction::compute::Shape::Plane(p)) if p.origin == frame.origin);
                let g = self.sketch_geometry_mut(*sketch)?;
                g.nearest_origin = !own;
                g.sketch
                    .set_placement(placement(frame))
                    .map_err(|e| sketch_failure(&e))?;
                let old = g.plane_entry;
                g.frame = *frame;
                g.target = Some(*target);
                g.plane_entry = *plane_entry;
                // The sketch no longer consumes the plane it left.
                if let Some(old) = old {
                    self.deps.retain(|d| {
                        !(d.consumer == *sketch && d.supplier == old && d.bits == DEP_INPUT)
                    });
                }
                self.edited.insert(crate::state::Node::Entry(*sketch));
            }
            SketchOp::Line { sketch, start, end } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g
                    .sketch
                    .add_line_by_two_points(
                        Some(PointArg::Raw(p3(*start))),
                        Some(PointArg::Raw(p3(*end))),
                    )
                    .map_err(|e| sketch_failure(&e))?;
                g.curves.push(id);
            }
            SketchOp::Circle {
                sketch,
                center,
                radius,
            } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g
                    .sketch
                    .add_circle_by_center_radius(Some(PointArg::Raw(p3(*center))), *radius)
                    .map_err(|e| sketch_failure(&e))?;
                g.curves.push(id);
            }
            SketchOp::SetConstruction {
                sketch,
                curve,
                construction,
            } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g.curve_id(*curve)?;
                g.sketch
                    .set_construction_state(
                        &[id],
                        if *construction {
                            cw_sketch::sketch::SketchCurveConstructionState::Construction
                        } else {
                            cw_sketch::sketch::SketchCurveConstructionState::Normal
                        },
                    )
                    .map_err(|e| sketch_failure(&e))?;
            }
            SketchOp::DeleteCurves { sketch, curves } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let ids = curves
                    .iter()
                    .map(|c| g.curve_id(*c))
                    .collect::<DesignResult<Vec<_>>>()?;
                for id in ids {
                    g.sketch.delete_entity(id);
                }
            }
            SketchOp::Constraint { sketch, constraint } => {
                let replaying = self.sketches.replaying;
                let g = self.sketch_geometry_mut(*sketch)?;
                g.sketch.set_replaying(replaying);
                let result = match *constraint {
                    SketchConstraint::CoincidentPoints(a, b) => {
                        let (a, b) = (g.point_id(a)?, g.point_id(b)?);
                        g.sketch.add_coincident(Some(a), Some(b))
                    }
                    SketchConstraint::CoincidentToCurve(a, c) => {
                        let (a, c) = (g.point_id(a)?, g.curve_id(c)?);
                        g.sketch.add_coincident(Some(a), Some(c))
                    }
                    SketchConstraint::Parallel(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_parallel(Some(a), Some(b))
                    }
                    SketchConstraint::Perpendicular(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_perpendicular(Some(a), Some(b))
                    }
                    SketchConstraint::PerpendicularToCurve(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_perpendicular2(Some(a), Some(b))
                    }
                    SketchConstraint::Concentric(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_concentric(Some(a), Some(b))
                    }
                    SketchConstraint::Horizontal(a) => {
                        let a = g.curve_id(a)?;
                        g.sketch.add_horizontal(Some(a))
                    }
                    SketchConstraint::Vertical(a) => {
                        let a = g.curve_id(a)?;
                        g.sketch.add_vertical(Some(a))
                    }
                    SketchConstraint::Collinear(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_collinear(Some(a), Some(b))
                    }
                    SketchConstraint::Equal(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_equal(Some(a), Some(b))
                    }
                    SketchConstraint::HorizontalPoints(a, b) => {
                        let (a, b) = (g.point_id(a)?, g.point_id(b)?);
                        g.sketch.add_horizontal_points(Some(a), Some(b))
                    }
                    SketchConstraint::VerticalPoints(a, b) => {
                        let (a, b) = (g.point_id(a)?, g.point_id(b)?);
                        g.sketch.add_vertical_points(Some(a), Some(b))
                    }
                    SketchConstraint::MidPoint(p, c) => {
                        let (p, c) = (g.point_id(p)?, g.curve_id(c)?);
                        g.sketch.add_mid_point(Some(p), Some(c))
                    }
                    SketchConstraint::Tangent(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_tangent(Some(a), Some(b))
                    }
                    SketchConstraint::Smooth(a, b) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        g.sketch.add_smooth(Some(a), Some(b))
                    }
                    SketchConstraint::SymmetricCurves(a, b, line) => {
                        let (a, b) = (g.curve_id(a)?, g.curve_id(b)?);
                        let line = g.curve_id(line)?;
                        g.sketch.add_symmetry(Some(a), Some(b), Some(line))
                    }
                    SketchConstraint::SymmetricPoints(a, b, line) => {
                        let (a, b) = (g.point_id(a)?, g.point_id(b)?);
                        let line = g.curve_id(line)?;
                        g.sketch.add_symmetry(Some(a), Some(b), Some(line))
                    }
                };
                g.sketch.set_replaying(false);
                result.map_err(|e| sketch_failure(&e))?;
            }
            SketchOp::Dimension {
                sketch,
                dimension,
                expression,
            } => {
                let kind = match dimension {
                    SketchDimensionInput::Offset { .. }
                    | SketchDimensionInput::PointOffset { .. }
                    | SketchDimensionInput::ConcentricCircles { .. }
                    | SketchDimensionInput::LinearDiameter { .. }
                    | SketchDimensionInput::Distance { .. } => SketchDimensionKind::Linear,
                    SketchDimensionInput::Angular { .. }
                    | SketchDimensionInput::AngularPoints { .. } => SketchDimensionKind::Angular,
                    SketchDimensionInput::Radial { .. }
                    | SketchDimensionInput::EllipseRadius { .. } => SketchDimensionKind::Radial,
                    SketchDimensionInput::Diameter { .. } => SketchDimensionKind::Diameter,
                };
                let param = self.next_index;
                let g = self.sketch_geometry_mut(*sketch)?;
                let made = match *dimension {
                    SketchDimensionInput::Offset { line, other, text } => {
                        let (l, o) = (g.curve_id(line)?, g.curve_id(other)?);
                        g.sketch.add_offset_dimension(l, o, p3(text), true)
                    }
                    SketchDimensionInput::Distance {
                        points: [a, b],
                        axis,
                        text,
                    } => {
                        use cw_sketch::DimensionOrientations;
                        let orientation = match axis {
                            SketchDistanceAxis::Aligned => DimensionOrientations::Aligned,
                            SketchDistanceAxis::Horizontal => DimensionOrientations::Horizontal,
                            SketchDistanceAxis::Vertical => DimensionOrientations::Vertical,
                        };
                        g.sketch.add_distance_dimension(
                            g.point_id(a)?,
                            g.point_id(b)?,
                            orientation,
                            p3(text),
                            true,
                        )
                    }
                    SketchDimensionInput::PointOffset { line, point, text } => {
                        g.sketch.add_offset_dimension(
                            g.curve_id(line)?,
                            g.point_id(point)?,
                            p3(text),
                            true,
                        )
                    }
                    SketchDimensionInput::Angular {
                        lines: [a, b],
                        text,
                    } => g.sketch.add_angular_dimension(
                        g.curve_id(a)?,
                        g.curve_id(b)?,
                        p3(text),
                        true,
                    ),
                    SketchDimensionInput::AngularPoints {
                        points: [a, vertex, b],
                        text,
                    } => g.sketch.add_three_point_angular_dimension(
                        g.point_id(a)?,
                        g.point_id(vertex)?,
                        g.point_id(b)?,
                        p3(text),
                        true,
                    ),
                    SketchDimensionInput::Radial { curve, text } => {
                        g.sketch
                            .add_radial_dimension(g.curve_id(curve)?, p3(text), true)
                    }
                    SketchDimensionInput::EllipseRadius { curve, major, text } => {
                        let c = g.curve_id(curve)?;
                        if major {
                            g.sketch
                                .add_ellipse_major_radius_dimension(c, p3(text), true)
                        } else {
                            g.sketch
                                .add_ellipse_minor_radius_dimension(c, p3(text), true)
                        }
                    }
                    SketchDimensionInput::ConcentricCircles {
                        circles: [a, b],
                        text,
                    } => g.sketch.add_concentric_circle_dimension(
                        g.curve_id(a)?,
                        g.curve_id(b)?,
                        p3(text),
                        true,
                    ),
                    SketchDimensionInput::LinearDiameter { line, entity, text } => {
                        g.sketch.add_linear_diameter_dimension(
                            g.curve_id(line)?,
                            g.item_id(entity)?,
                            p3(text),
                            true,
                        )
                    }
                    SketchDimensionInput::Diameter { curve, text } => {
                        let c = g.curve_id(curve)?;
                        g.sketch.add_diameter_dimension(c, p3(text), true)
                    }
                }
                .map_err(|e| sketch_failure(&e))?;
                // A dimension created without an explicit target measures the
                // geometry in this transaction, before the parameter drives it.
                let initial;
                let expression = if expression.is_empty() {
                    let unit = if kind.is_angle() { "rad" } else { "cm" };
                    initial = format!("{} {unit}", made.value());
                    &initial
                } else {
                    expression
                };
                self.apply_sketch_dimension(*sketch, kind, expression, events)?;
                let value = self
                    .params
                    .value(param)
                    .ok_or_else(|| DesignError::internal("dimension without a parameter"))?;
                let g = self.sketch_geometry_mut(*sketch)?;
                if (made.value() - value).abs() > f64::EPSILON * value.abs().max(1.0) {
                    g.sketch
                        .set_dimension_value(made.id(), value)
                        .map_err(|e| sketch_failure(&e))?;
                }
                g.dimensions.push((made.id(), param));
            }
            SketchOp::Point { sketch, position } => {
                self.sketch_geometry_mut(*sketch)?
                    .sketch
                    .add_point(Some(p3(*position)))
                    .map_err(|e| sketch_failure(&e))?;
            }
            SketchOp::Open { sketch } => self.open_sketch(*sketch)?,
            SketchOp::Close => {
                let sketch = self.open_sketch.map(|o| o.sketch);
                self.close_sketch()?;
                if let Some(sketch) = sketch {
                    self.follow_profiles(sketch);
                }
            }
            SketchOp::SetCenterline {
                sketch,
                line,
                centerline,
            } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g.curve_id(*line)?;
                g.sketch
                    .set_centerline_state(
                        &[id],
                        if *centerline {
                            cw_sketch::sketch::SketchLineCenterlineState::Centerline
                        } else {
                            cw_sketch::sketch::SketchLineCenterlineState::Normal
                        },
                    )
                    .map_err(|e| sketch_failure(&e))?;
            }
            SketchOp::SetFixed {
                sketch,
                entity,
                fixed,
            } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g.item_id(*entity)?;
                g.sketch
                    .set_is_fixed(id, *fixed)
                    .map_err(|e| sketch_failure(&e))?;
            }
            SketchOp::Drag {
                sketch,
                entity,
                from,
                to,
            } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let id = g.item_id(*entity)?;
                g.sketch
                    .drag(id, p3([from[0], from[1], 0.0]), p3([to[0], to[1], 0.0]))
                    .map_err(|e| sketch_failure(&e))?;
                self.edited.insert(crate::state::Node::Entry(*sketch));
            }
            SketchOp::DeleteConstraint { sketch, index } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                if !g.sketch.delete_constraint(*index) {
                    return Err(DesignError::bad_call("the constraint no longer exists"));
                }
            }
            SketchOp::DeleteDimension { sketch, parameter } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let at = g
                    .dimensions
                    .iter()
                    .position(|(_, p)| p == parameter)
                    .ok_or_else(|| DesignError::bad_call("the dimension no longer exists"))?;
                let (id, _) = g.dimensions.remove(at);
                g.sketch.delete_dimension(id);
                // A parameter another expression reads stays, without the dimension.
                self.params.release(vec![*parameter]);
                self.edited.remove(&crate::state::Node::Param(*parameter));
                self.edited.insert(crate::state::Node::Entry(*sketch));
            }
            SketchOp::ClosedLines { sketch, corners } => {
                let g = self.sketch_geometry_mut(*sketch)?;
                let n = corners.len();
                let mut ends: Vec<EntityId> = Vec::with_capacity(n);
                for k in 0..n {
                    let at = |i: usize| p3([corners[i][0], corners[i][1], 0.0]);
                    let arg = |s: &Sketch, point: Option<&EntityId>, i: usize| match point {
                        Some(id) => {
                            PointArg::Handle(cw_sketch::SketchPointHandle::new(s.id(), *id, at(i)))
                        }
                        None => PointArg::Raw(at(i)),
                    };
                    // Each line starts at the end point of the one before it, and the last
                    // ends at the first one's start.
                    let last = k + 1 == n;
                    let start = arg(&g.sketch, if k == 0 { None } else { ends.last() }, k);
                    let end = arg(
                        &g.sketch,
                        if last { ends.first() } else { None },
                        (k + 1) % n,
                    );
                    let id = g
                        .sketch
                        .add_line_by_two_points(Some(start), Some(end))
                        .map_err(|e| sketch_failure(&e))?;
                    g.curves.push(id);
                    let refs = match g.sketch.entity_by_id(id) {
                        Some(SketchEntity::Curve(c)) => c.point_refs().to_vec(),
                        _ => Vec::new(),
                    };
                    if k == 0 {
                        ends.extend(refs.first());
                    }
                    ends.extend(refs.get(1));
                }
            }
            SketchOp::Curve { sketch, curve } => {
                self.sketch_geometry_mut(*sketch)?
                    .apply_curve_input(curve)?;
            }
            SketchOp::Edit { sketch, edit } => {
                self.sketch_geometry_mut(*sketch)?.apply_edit(edit)?;
            }
            SketchOp::ProfileInput {
                feature,
                sketch,
                profile,
                operation,
            } => {
                if !self.sketches.sketches.contains_key(sketch) {
                    return Err(DesignError::internal("profile of an unplaced sketch"));
                }
                self.sketches.profile_inputs.insert(
                    *feature,
                    ProfileInput {
                        sketch: *sketch,
                        profile: *profile,
                        operation: *operation,
                    },
                );
                self.note_profiles(*feature);
            }
        }
        Ok(())
    }
}

/// The point of a frame's plane nearest the origin: the origin projected along the plane
/// normal.
fn nearest_to_origin(frame: &PlaneFrame) -> [f64; 3] {
    let u = Vector3::new(
        frame.u_direction[0],
        frame.u_direction[1],
        frame.u_direction[2],
    );
    let v = Vector3::new(
        frame.v_direction[0],
        frame.v_direction[1],
        frame.v_direction[2],
    );
    let n = u.cross(v);
    let len = n.length();
    if len == 0.0 {
        return frame.origin;
    }
    let n = n * (1.0 / len);
    // The plane's signed distance from the origin, measured along the normal.
    let o = p3(frame.origin);
    let d = (o.x * n.x + o.y * n.y) + o.z * n.z;
    [n.x * d, n.y * d, n.z * d]
}

/// The sketch axes on a plane. A sketch on the XZ origin plane has its X along model X
/// and its Y along model −Z (normal +Y); one on the YZ origin plane has its X along model
/// −Z and its Y along model Y (normal +X). Both are given relative to the plane's frame,
/// so an origin plane seen through an occurrence keeps the same orientation. Every other
/// plane places sketch X along its U direction and sketch Y along its V direction.
fn sketch_frame_of(frame: PlaneFrame, target: &crate::construction::entity::Target) -> PlaneFrame {
    use crate::construction::entity::{OriginItem, Target};
    let neg = |v: [f64; 3]| [-v[0], -v[1], -v[2]];
    match target {
        // The XZ plane's frame runs U along X and V along Z.
        Target::Origin(_, OriginItem::XzPlane) => PlaneFrame {
            origin: frame.origin,
            u_direction: frame.u_direction,
            v_direction: neg(frame.v_direction),
        },
        // The YZ plane's frame runs U along Y and V along Z.
        Target::Origin(_, OriginItem::YzPlane) => PlaneFrame {
            origin: frame.origin,
            u_direction: neg(frame.v_direction),
            v_direction: frame.u_direction,
        },
        _ => frame,
    }
}

/// What a finished sketch draws of its curves and points.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchShown {
    /// The creation indexes of the curves it keeps hidden.
    pub hidden: std::collections::BTreeSet<usize>,
    /// The points it shows: entity id and position.
    pub points: Vec<(usize, [f64; 2])>,
}

impl Design {
    /// The creation indexes of the curves a finished sketch keeps hidden, and the points it
    /// shows: those of the curves shown, unless its points are hidden, and always those no
    /// curve uses. The open sketch hides nothing.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_shown(&self, sketch: EntryKey) -> DesignResult<SketchShown> {
        let display = self.sketch_display(sketch)?;
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            let mut shown = SketchShown::default();
            if self.state.open_sketch.is_some_and(|o| o.sketch == index) {
                return Ok(shown);
            }
            // The points of curves, and whether a curve that is shown has them.
            let mut used = BTreeMap::new();
            for e in g.sketch.iter() {
                let SketchEntity::Curve(c) = e else {
                    continue;
                };
                let hides = (c.is_construction() && !display.construction)
                    || (c.is_projected() && !display.projected);
                for p in c.point_refs() {
                    *used.entry(*p).or_insert(false) |= !hides;
                }
                if hides && let Some(i) = g.curves.iter().position(|id| *id == e.id()) {
                    shown.hidden.insert(i);
                }
            }
            shown.points.extend(g.sketch.iter().filter_map(|e| {
                let SketchEntity::Point(p) = e else {
                    return None;
                };
                let on = used
                    .get(&e.id())
                    .is_none_or(|shown| *shown && display.points)
                    && p.is_visible()
                    && (display.projected || !p.is_projected());
                let at = p.geometry();
                on.then_some((e.id(), [at.x, at.y]))
            }));
            Ok(shown)
        })
    }

    /// Whether the geometry has the value of the sketch dimension a parameter drives; true
    /// for any other parameter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn sketch_dimension_is_met(&self, parameter: ParamKey) -> DesignResult<bool> {
        let index = self.param_index(parameter)?;
        Ok(self.state.sketches.sketches.values().all(|g| {
            g.dimensions
                .iter()
                .filter(|(_, p)| *p == index)
                .all(|(dim, _)| g.sketch.dimension_is_met(*dim))
        }))
    }
}

impl State {
    /// Refuses a value of the parameter `index` of a sketch dimension that the sketch does
    /// not take; `params` are the parameters with the new value.
    pub(crate) fn check_sketch_dimension(
        &self,
        index: u64,
        params: &crate::params::ParamStore,
    ) -> DesignResult<()> {
        let Some((dim, g)) = self.sketches.sketches.values().find_map(|g| {
            let (dim, _) = g.dimensions.iter().find(|(_, p)| *p == index)?;
            Some((*dim, g))
        }) else {
            return Ok(());
        };
        let (Some(value), Some(d)) = (params.value(index), g.sketch.dimension_by_id(dim)) else {
            return Ok(());
        };
        if !d.is_driving() || (d.value() - value).abs() <= f64::EPSILON * value.abs().max(1.0) {
            return Ok(());
        }
        g.sketch
            .clone()
            .set_dimension_value(dim, value)
            .map_err(|e| sketch_failure(&e))
    }
}

/// Drives every sketch dimension whose model parameter's value changed: the sketch
/// geometry follows the parameter, the sketch's constraints held. A value the sketch
/// cannot reach leaves that sketch's geometry as it was.
pub(crate) fn drive_sketch_dimensions(state: &mut State) {
    let params = &state.params;
    let mut changed = Vec::new();
    for (index, g) in &mut state.sketches.sketches {
        for (dim, param) in g.dimensions.clone() {
            let Some(value) = params.value(param) else {
                continue;
            };
            let Some(current) = g.sketch.dimension_by_id(dim).map(|d| d.value()) else {
                continue;
            };
            if (current - value).abs() > f64::EPSILON * value.abs().max(1.0)
                && g.sketch.set_dimension_value(dim, value).is_ok()
            {
                changed.push(*index);
            }
        }
    }
    changed.dedup();
    for index in changed {
        state.follow_profiles(index);
    }
}

/// A profile's boundary as exact curves in sketch space.
#[derive(Clone, Debug)]
pub struct ProfileBoundary {
    /// The profile's area (cm²), holes taken off.
    pub area: f64,
    /// Its loops: the holes, then the outer loop.
    pub loops: Vec<ProfileBoundaryLoop>,
}

/// A closed loop of a [`ProfileBoundary`].
#[derive(Clone, Debug)]
pub struct ProfileBoundaryLoop {
    /// Whether this is the profile's outer loop.
    pub is_outer: bool,
    /// The curves in the order the loop runs, each with the parameters it runs from and to
    /// (from the larger one to the smaller when it runs against its curve).
    pub curves: Vec<(cw_geom::Curve3D, f64, f64)>,
}

impl Design {
    fn placed_sketch(&self, sketch: EntryKey) -> DesignResult<(u64, &SketchGeometry)> {
        let index = self.entry_index(sketch)?;
        let g = self
            .state
            .sketches
            .sketches
            .get(&index)
            .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?;
        Ok((index, g))
    }

    fn sketch_op(&mut self, label: &str, op: SketchOp) -> DesignResult<()> {
        self.commit(label, true, vec![Op::Sketch(op)])
    }

    /// `Sketches.add(planarEntity)` for a construction plane: adds a sketch at the marker,
    /// placed on the plane (sketch X along the plane's U direction, sketch Y along its V
    /// direction; the XZ and YZ origin planes orient their sketches as
    /// [`sketch_frame_of`] says). A user construction plane becomes an input of the
    /// sketch.
    ///
    /// # Errors
    /// Code 3 in a direct design, for an empty explicit name, or for a key that is not a
    /// plane of this design.
    pub fn add_sketch_on_plane(
        &mut self,
        name: Option<&str>,
        plane: &ConstructionKey,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if name.is_some_and(str::is_empty) {
                return Err(DesignError::bad_call("a sketch name must not be empty"));
            }
            let frame = sketch_frame_of(self.construction_plane_geometry(plane)?, &plane.target);
            let plane_entry = match &plane.target {
                crate::construction::entity::Target::User(i) => Some(*i),
                crate::construction::entity::Target::Origin(..) => None,
            };
            let sketch = self.state.next_index;
            let mut ops = vec![
                Op::AddSketch(name.map(str::to_owned)),
                Op::Sketch(SketchOp::Place {
                    sketch,
                    plane_entry,
                    frame,
                    target: Some(plane.target),
                }),
            ];
            if let Some(supplier) = plane_entry {
                ops.push(Op::AddDependency {
                    supplier,
                    consumer: sketch,
                    bits: DEP_INPUT,
                });
            }
            self.commit("create sketch", true, ops)?;
            Ok(self.state.entry_key(sketch))
        })
    }

    /// `Sketch.modelToSketchSpace`.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_model_to_sketch(&self, sketch: EntryKey, p: [f64; 3]) -> DesignResult<[f64; 3]> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            Ok(arr(g.sketch.model_to_sketch_space(p3(p))))
        })
    }

    /// `Sketch.sketchToModelSpace`.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_to_model(&self, sketch: EntryKey, p: [f64; 3]) -> DesignResult<[f64; 3]> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            Ok(arr(g.sketch.sketch_to_model_space(p3(p))))
        })
    }

    /// The plane frame a sketch is placed on.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_plane_frame(&self, sketch: EntryKey) -> DesignResult<PlaneFrame> {
        api(|| Ok(self.placed_sketch(sketch)?.1.frame))
    }

    /// `Sketch.referencePlane`: the construction plane the sketch is on, `None` for a
    /// sketch placed on a bare frame.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_reference_plane(
        &self,
        sketch: EntryKey,
    ) -> DesignResult<Option<ConstructionKey>> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            Ok(g.target
                .map(|t| self.construction_key(crate::construction::ConstructionKind::Plane, t)))
        })
    }

    /// `Sketch.redefine(planarEntity)`: moves the sketch onto another construction plane.
    /// The sketch content keeps its sketch-space coordinates, so it moves with the sketch.
    ///
    /// The new sketch axes are the ones a new sketch on that plane gets. Except on a plane
    /// placed along a path, the sketch origin then moves to the point of the plane nearest
    /// the component origin. The sketch stops consuming the plane it left and consumes the
    /// new one.
    ///
    /// # Errors
    /// Code 3 in a direct design (redefinition needs the timeline), for a key that is not a
    /// plane of this design, or for a stale sketch handle.
    pub fn redefine_sketch(
        &mut self,
        sketch: EntryKey,
        plane: &ConstructionKey,
    ) -> DesignResult<bool> {
        api(|| {
            let (index, _) = self.placed_sketch(sketch)?;
            if !self.state.parametric() {
                return Err(DesignError::bad_call(
                    "the sketch cannot be redefined in this environment",
                ));
            }
            let geometry = self
                .construction_plane_geometry(plane)
                .map_err(|_| DesignError::bad_call("the planar entity is not valid"))?;
            let mut frame = sketch_frame_of(geometry, &plane.target);
            if !self.plane_along_path(plane)? {
                frame.origin = nearest_to_origin(&frame);
            }
            let plane_entry = match &plane.target {
                crate::construction::entity::Target::User(i) => Some(*i),
                crate::construction::entity::Target::Origin(..) => None,
            };
            let mut ops = vec![Op::Sketch(SketchOp::Redefine {
                sketch: index,
                plane_entry,
                target: plane.target,
                frame,
            })];
            if let Some(supplier) = plane_entry {
                ops.push(Op::AddDependency {
                    supplier,
                    consumer: index,
                    bits: DEP_INPUT,
                });
            }
            self.commit("Redefine sketch", true, ops)?;
            Ok(true)
        })
    }

    /// `Sketch.referencePlane` setter: the same move as [`Design::redefine_sketch`].
    ///
    /// # Errors
    /// As [`Design::redefine_sketch`].
    pub fn set_sketch_reference_plane(
        &mut self,
        sketch: EntryKey,
        plane: &ConstructionKey,
    ) -> DesignResult<bool> {
        self.redefine_sketch(sketch, plane)
    }

    /// `SketchLines.addByTwoPoints` with two sketch-space points: the curve's creation
    /// index.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane or points the sketch refuses.
    pub fn add_sketch_line(
        &mut self,
        sketch: EntryKey,
        start: [f64; 3],
        end: [f64; 3],
    ) -> DesignResult<usize> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            let next = g.curves.len();
            self.sketch_op(
                "create line",
                SketchOp::Line {
                    sketch: index,
                    start,
                    end,
                },
            )?;
            Ok(next)
        })
    }

    /// `SketchCircles.addByCenterRadius` with a sketch-space centre: the curve's creation
    /// index.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane or a radius the sketch refuses.
    pub fn add_sketch_circle(
        &mut self,
        sketch: EntryKey,
        center: [f64; 3],
        radius: f64,
    ) -> DesignResult<usize> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            let next = g.curves.len();
            self.sketch_op(
                "create circle",
                SketchOp::Circle {
                    sketch: index,
                    center,
                    radius,
                },
            )?;
            Ok(next)
        })
    }

    /// `SketchCurve.isConstruction` setter.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve.
    pub fn set_sketch_curve_construction(
        &mut self,
        sketch: EntryKey,
        curve: usize,
        construction: bool,
    ) -> DesignResult<()> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            g.curve_id(curve)?;
            self.sketch_op(
                "set construction",
                SketchOp::SetConstruction {
                    sketch: index,
                    curve,
                    construction,
                },
            )
        })
    }

    /// `Sketch.setCenterlineState` / `SketchLine.isCenterLine` setter.
    ///
    /// # Errors
    /// Code 3 for a stale handle, an unknown curve or one that is not a line.
    pub fn set_sketch_line_centerline(
        &mut self,
        sketch: EntryKey,
        line: usize,
        centerline: bool,
    ) -> DesignResult<()> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            let id = g.curve_id(line)?;
            if !matches!(g.sketch.entity_by_id(id), Some(SketchEntity::Curve(c))
                if c.kind() == cw_sketch::CurveKind::Line)
            {
                return Err(DesignError::bad_call("only a sketch line is a centre line"));
            }
            self.sketch_op(
                "set centerline",
                SketchOp::SetCenterline {
                    sketch: index,
                    line,
                    centerline,
                },
            )
        })
    }

    /// The sketch as it is after a drag of a curve or point; `None` when the drag moves
    /// nothing.
    fn dragged(
        &self,
        sketch: EntryKey,
        entity: SketchItem,
        from: [f64; 2],
        to: [f64; 2],
    ) -> DesignResult<Option<(&SketchGeometry, Sketch)>> {
        let (_, g) = self.placed_sketch(sketch)?;
        let id = g.item_id(entity)?;
        let mut moved = g.sketch.clone();
        Ok(moved
            .drag(id, p3([from[0], from[1], 0.0]), p3([to[0], to[1], 0.0]))
            .map_err(|e| sketch_failure(&e))?
            .then_some((g, moved)))
    }

    /// The curves of a sketch while one of its curves or points is dragged, before the
    /// drag ends; `None` when its constraints and dimensions let nothing move.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve or point.
    pub fn sketch_drag_preview(
        &self,
        sketch: EntryKey,
        entity: SketchItem,
        from: [f64; 2],
        to: [f64; 2],
    ) -> DesignResult<Option<Vec<crate::geometry::SketchCurve>>> {
        api(|| {
            Ok(self.dragged(sketch, entity, from, to)?.map(|(g, moved)| {
                g.curves
                    .iter()
                    .filter_map(|id| match moved.entity_by_id(*id) {
                        Some(SketchEntity::Curve(c)) => {
                            Some(crate::geometry::curve_shape(c.geometry()))
                        }
                        _ => None,
                    })
                    .collect()
            }))
        })
    }

    /// Drags a curve or point of a sketch with the pointer from one place to another, as
    /// one undo step: what is tied to it follows, and fixed geometry, constraints and
    /// dimensions hold. False, without a step, when they let nothing move.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve or point.
    pub fn drag_sketch_item(
        &mut self,
        sketch: EntryKey,
        entity: SketchItem,
        from: [f64; 2],
        to: [f64; 2],
    ) -> DesignResult<bool> {
        api(|| {
            if self.dragged(sketch, entity, from, to)?.is_none() {
                return Ok(false);
            }
            let index = self.entry_index(sketch)?;
            self.sketch_op(
                "drag",
                SketchOp::Drag {
                    sketch: index,
                    entity,
                    from,
                    to,
                },
            )?;
            Ok(true)
        })
    }

    /// `GeometricConstraint.deleteMe` of the constraint at a place in
    /// [`Self::sketch_constraints`]: the geometry stays where it is.
    ///
    /// # Errors
    /// Code 3 for a stale handle or no such constraint.
    pub fn delete_sketch_constraint(&mut self, sketch: EntryKey, index: usize) -> DesignResult<()> {
        api(|| {
            let (entry, _) = self.placed_sketch(sketch)?;
            self.sketch_op(
                "delete constraint",
                SketchOp::DeleteConstraint {
                    sketch: entry,
                    index,
                },
            )
        })
    }

    /// `SketchDimension.deleteMe` of the dimension a parameter drives: the geometry stays
    /// where it is, and the parameter goes unless another expression reads it.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a parameter that drives no dimension of the sketch.
    pub fn delete_sketch_dimension(
        &mut self,
        sketch: EntryKey,
        parameter: ParamKey,
    ) -> DesignResult<()> {
        api(|| {
            let (entry, g) = self.placed_sketch(sketch)?;
            let index = g
                .dimensions
                .iter()
                .map(|(_, p)| *p)
                .find(|p| self.state.param_key(*p) == parameter)
                .ok_or_else(|| DesignError::bad_call("the dimension does not exist"))?;
            self.sketch_op(
                "delete dimension",
                SketchOp::DeleteDimension {
                    sketch: entry,
                    parameter: index,
                },
            )
        })
    }

    /// `SketchEntity.isFixed` setter.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve or point.
    pub fn set_sketch_item_fixed(
        &mut self,
        sketch: EntryKey,
        entity: SketchItem,
        fixed: bool,
    ) -> DesignResult<()> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            g.item_id(entity)?;
            self.sketch_op(
                if fixed { "fix" } else { "unfix" },
                SketchOp::SetFixed {
                    sketch: index,
                    entity,
                    fixed,
                },
            )
        })
    }

    /// `SketchEntity.isFixed`.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve or point.
    pub fn sketch_item_is_fixed(&self, sketch: EntryKey, entity: SketchItem) -> DesignResult<bool> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            let id = g.item_id(entity)?;
            g.sketch
                .entity_by_id(id)
                .map(SketchEntity::is_fixed)
                .ok_or_else(|| DesignError::bad_call("the sketch entity does not exist"))
        })
    }

    /// The construction, centre line and fixed flags of a sketch curve.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve.
    pub fn sketch_curve_flags(
        &self,
        sketch: EntryKey,
        curve: usize,
    ) -> DesignResult<SketchCurveFlags> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            match g.sketch.entity_by_id(g.curve_id(curve)?) {
                Some(SketchEntity::Curve(c)) => Ok(SketchCurveFlags {
                    construction: c.is_construction(),
                    centerline: c.is_centerline(),
                    fixed: c.is_fixed(),
                }),
                _ => Err(DesignError::bad_call("the sketch curve does not exist")),
            }
        })
    }

    /// Removes sketch curves by creation index, as one undo step; the other curves keep
    /// their indexes.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane, no curves or an unknown or
    /// already removed curve.
    pub fn delete_sketch_curves(&mut self, sketch: EntryKey, curves: &[usize]) -> DesignResult<()> {
        api(|| {
            let (index, g) = self.placed_sketch(sketch)?;
            if curves.is_empty() {
                return Err(DesignError::bad_call("no curves to remove"));
            }
            for c in curves {
                let id = g.curve_id(*c)?;
                if g.sketch.entity_by_id(id).is_none() {
                    return Err(DesignError::bad_call("the sketch curve does not exist"));
                }
            }
            self.sketch_op(
                "delete curves",
                SketchOp::DeleteCurves {
                    sketch: index,
                    curves: curves.to_vec(),
                },
            )
        })
    }

    /// Adds a geometric constraint; the second entity moves to satisfy it.
    ///
    /// # Errors
    /// Code 3 for a stale handle, unknown curves or points, wrong entity kinds, or a
    /// constraint that conflicts with the sketch's other constraints and dimensions.
    pub fn add_sketch_constraint(
        &mut self,
        sketch: EntryKey,
        constraint: SketchConstraint,
    ) -> DesignResult<()> {
        api(|| {
            let (index, _) = self.placed_sketch(sketch)?;
            self.sketch_op(
                "create constraint",
                SketchOp::Constraint {
                    sketch: index,
                    constraint,
                },
            )
        })
    }

    /// Adds a driving dimension whose model parameter takes the given expression
    /// or the current measurement for an empty expression; the geometry
    /// moves to the parameter's value.
    ///
    /// # Errors
    /// Code 3 for a stale handle, unknown curves, curves the dimension does not accept or
    /// an expression that does not evaluate to a length.
    pub fn add_sketch_dimension_between(
        &mut self,
        sketch: EntryKey,
        dimension: SketchDimensionInput,
        expression: &str,
    ) -> DesignResult<ParamKey> {
        api(|| {
            let (index, _) = self.placed_sketch(sketch)?;
            let param = self.state.next_index;
            self.sketch_op(
                "add dimension",
                SketchOp::Dimension {
                    sketch: index,
                    dimension,
                    expression: expression.to_owned(),
                },
            )?;
            Ok(self.state.param_key(param))
        })
    }

    /// Live dimensions with the model parameter that drives each.
    pub fn sketch_dimensions(
        &self,
        sketch: EntryKey,
    ) -> DesignResult<Vec<(ParamKey, &cw_sketch::SketchDimension)>> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            Ok(g.dimensions
                .iter()
                .filter_map(|&(id, index)| {
                    g.sketch
                        .dimension_by_id(id)
                        .map(|dim| (self.state.param_key(index), dim))
                })
                .collect())
        })
    }

    /// The model-space geometry of a sketch curve as a construction entity (a sketch
    /// line or curve reference for a path).
    ///
    /// # Errors
    /// Code 3 for a stale handle or an unknown curve.
    pub fn sketch_curve_entity(
        &self,
        sketch: EntryKey,
        curve: usize,
    ) -> DesignResult<ConstructionEntity> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            let id = g.curve_id(curve)?;
            let geometry = match g.sketch.entity_by_id(id) {
                Some(SketchEntity::Curve(c)) => match c.geometry() {
                    SketchCurveGeometry::Line(l) => CurveGeometry::Line {
                        start: arr(g.sketch.sketch_to_model_space(l.start())),
                        end: arr(g.sketch.sketch_to_model_space(l.end())),
                    },
                    _ => {
                        return Err(DesignError::bad_call(
                            "only sketch lines are paths in this design layer",
                        ));
                    }
                },
                _ => return Err(DesignError::bad_call("the sketch curve does not exist")),
            };
            Ok(ConstructionEntity::SketchCurve(SketchCurveRef {
                sketch,
                id: u32::try_from(id).unwrap_or(u32::MAX),
                curve: geometry,
            }))
        })
    }

    /// Add an independent point in sketch space as a single undo step.
    pub fn add_sketch_point(
        &mut self,
        sketch: EntryKey,
        position: [f64; 3],
    ) -> DesignResult<EntityId> {
        api(|| {
            let (index, _) = self.placed_sketch(sketch)?;
            self.sketch_op(
                "add sketch point",
                SketchOp::Point {
                    sketch: index,
                    position,
                },
            )?;
            self.placed_sketch(sketch)?
                .1
                .sketch
                .iter()
                .next_back()
                .map(SketchEntity::id)
                .ok_or_else(|| DesignError::internal("missing sketch point"))
        })
    }

    /// Resolve the current defining point of a live curve or the sketch origin.
    pub fn sketch_point_id(
        &self,
        sketch: EntryKey,
        point: SketchPointRef,
    ) -> DesignResult<EntityId> {
        api(|| self.placed_sketch(sketch)?.1.point_id(point))
    }

    /// The current point in sketch space, including any constraint solve.
    pub fn sketch_point(
        &self,
        sketch: EntryKey,
        id: EntityId,
    ) -> DesignResult<&cw_sketch::SketchPoint> {
        api(
            || match self.placed_sketch(sketch)?.1.sketch.entity_by_id(id) {
                Some(SketchEntity::Point(point)) => Ok(point),
                _ => Err(DesignError::bad_call("the sketch point does not exist")),
            },
        )
    }

    /// Geometric relations in the current sketch, including relations created by edits.
    pub fn sketch_constraints(
        &self,
        sketch: EntryKey,
    ) -> DesignResult<&[cw_sketch::GeometricConstraint]> {
        api(|| Ok(self.placed_sketch(sketch)?.1.sketch.constraints()))
    }

    /// Live points in sketch collection order.
    pub fn sketch_point_ids(&self, sketch: EntryKey) -> DesignResult<Vec<EntityId>> {
        api(|| {
            Ok(self
                .placed_sketch(sketch)?
                .1
                .sketch
                .points()
                .iter()
                .map(cw_sketch::SketchPoint::id)
                .collect())
        })
    }

    /// Live curves in creation order, with stable id, creation index, kind and construction flag.
    pub fn sketch_curves(
        &self,
        sketch: EntryKey,
    ) -> DesignResult<Vec<(EntityId, usize, cw_sketch::CurveKind, bool)>> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            Ok(g.curves
                .iter()
                .enumerate()
                .filter_map(|(index, &id)| {
                    let SketchEntity::Curve(curve) = g.sketch.entity_by_id(id)? else {
                        return None;
                    };
                    Some((id, index, curve.kind(), curve.is_construction()))
                })
                .collect())
        })
    }

    /// The number of curves a sketch holds.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_curve_count(&self, sketch: EntryKey) -> DesignResult<usize> {
        api(|| Ok(self.placed_sketch(sketch)?.1.curves.len()))
    }

    /// `Sketch.profiles.count`.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_profile_count(&self, sketch: EntryKey) -> DesignResult<usize> {
        api(|| Ok(self.placed_sketch(sketch)?.1.sketch.profiles().count()))
    }

    /// `Profile.areaProperties().area` of the profile at `index`, at the default
    /// accuracy (cm²).
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane or an index out of range.
    pub fn sketch_profile_area(&self, sketch: EntryKey, index: usize) -> DesignResult<f64> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            let profiles = g.sketch.profiles();
            let profile = profiles
                .item(index)
                .map_err(|_| DesignError::bad_call("profile index out of range"))?;
            Ok(profile
                .area_properties(cw_sketch::CalculationAccuracy::default())
                .area())
        })
    }

    /// The boundaries of a sketch's profiles, in profile order. A profile with a curve that
    /// cannot be built is left out.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_profile_boundaries(
        &self,
        sketch: EntryKey,
    ) -> DesignResult<Vec<ProfileBoundary>> {
        api(|| {
            let (_, g) = self.placed_sketch(sketch)?;
            let profiles = g.sketch.profiles();
            Ok(profiles
                .iter()
                .filter_map(|profile| {
                    let loops = profile
                        .profile_loops()
                        .iter()
                        .map(|l| {
                            let curves = l
                                .profile_curves()
                                .iter()
                                .map(|c| {
                                    let curve = c.geometry().to_curve3d()?;
                                    Some((curve, c.start_parameter(), c.end_parameter()))
                                })
                                .collect::<Option<Vec<_>>>()?;
                            Some(ProfileBoundaryLoop {
                                is_outer: l.is_outer(),
                                curves,
                            })
                        })
                        .collect::<Option<Vec<_>>>()?;
                    let area = profile
                        .area_properties(cw_sketch::CalculationAccuracy::default())
                        .area();
                    Some(ProfileBoundary { area, loops })
                })
                .collect())
        })
    }

    /// `ExtrudeFeatures.addSimple(profile, distance, operation)`: an extrude of one sketch
    /// profile by a distance expression, with an operation (API value), at the marker.
    ///
    /// # Errors
    /// Code 3 in a direct design, for a stale handle, a profile index out of range or a
    /// distance that does not evaluate to a length.
    pub fn add_extrude_simple(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        distance: &str,
        operation: i32,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let (index, g) = self.placed_sketch(sketch)?;
            if profile >= g.sketch.profiles().count() {
                return Err(DesignError::bad_call("the profile does not exist"));
            }
            let class = FeatureClass::Extrude;
            let feature = self.state.next_index;
            let roles: Vec<String> = class
                .initial_parameter_roles()
                .iter()
                .map(|r| (*r).to_owned())
                .collect();
            self.commit(
                &format!("create {}", class.default_name()),
                true,
                vec![
                    Op::AddFeature {
                        class: class.index(),
                        roles,
                        expressions: vec![distance.to_owned()],
                    },
                    Op::Sketch(SketchOp::ProfileInput {
                        feature,
                        sketch: index,
                        profile,
                        operation,
                    }),
                    Op::AddDependency {
                        supplier: index,
                        consumer: feature,
                        bits: DEP_INPUT,
                    },
                ],
            )?;
            Ok(self.state.entry_key(feature))
        })
    }

    /// The profile input of a feature made from a sketch profile: the sketch, the
    /// profile's index and the operation.
    ///
    /// # Errors
    /// Code 3 for a stale handle.
    pub fn feature_profile_input(
        &self,
        feature: EntryKey,
    ) -> DesignResult<Option<(EntryKey, usize, i32)>> {
        api(|| {
            let index = self.entry_index(feature)?;
            Ok(self
                .state
                .sketches
                .profile_inputs
                .get(&index)
                .map(|p| (self.state.entry_key(p.sketch), p.profile, p.operation)))
        })
    }

    /// `UnitsManager.evaluateExpression(expression, units)`: the value in internal units.
    ///
    /// # Errors
    /// Code 3 for a bad unit string; the expression's error when it does not evaluate or
    /// its dimension does not fit `units`.
    pub fn evaluate_expression(&self, expression: &str, units: &str) -> DesignResult<f64> {
        api(|| {
            cw_expr::evaluate_expression(
                expression,
                units,
                &self.state.units.context(),
                self.state.params.table(),
            )
            .map_err(|e| DesignError::bad_call(e.to_string()))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NewDesignOptions;
    use crate::construction::OriginItem;

    fn rectangle(d: &mut Design, sketch: EntryKey) {
        let c = [
            [-2.0, -1.5, 0.0],
            [2.0, -1.5, 0.0],
            [2.0, 1.5, 0.0],
            [-2.0, 1.5, 0.0],
        ];
        for k in 0..4 {
            d.add_sketch_line(sketch, c[k], c[(k + 1) % 4])
                .expect("line");
        }
        for k in 0..4 {
            d.add_sketch_constraint(
                sketch,
                SketchConstraint::CoincidentPoints(
                    SketchPointRef::End(k),
                    SketchPointRef::Start((k + 1) % 4),
                ),
            )
            .expect("coincident");
        }
        d.add_sketch_constraint(sketch, SketchConstraint::Parallel(0, 2))
            .expect("parallel");
        d.add_sketch_constraint(sketch, SketchConstraint::Parallel(3, 1))
            .expect("parallel");
        d.add_sketch_constraint(sketch, SketchConstraint::Perpendicular(0, 1))
            .expect("perpendicular");
    }

    #[test]
    fn angular_and_radial_measurements_survive_replay_and_redo() {
        let mut d = Design::new(NewDesignOptions::default());
        let root = d.root_component_key();
        let plane = d.origin_construction(root, OriginItem::XyPlane).unwrap();
        let k = d.add_sketch_on_plane(None, &plane).unwrap();
        let a = d.add_sketch_line(k, [0.; 3], [1., 0., 0.]).unwrap();
        let b = d.add_sketch_line(k, [0.; 3], [0., 1., 0.]).unwrap();
        let c = d.add_sketch_circle(k, [3., 0., 0.], 2.).unwrap();
        let angle = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Angular {
                    lines: [a, b],
                    text: [0.5, 0.5, 0.],
                },
                "",
            )
            .unwrap();
        assert!((d.parameter_value(angle).unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-10);
        let radius = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Radial {
                    curve: c,
                    text: [4., 1., 0.],
                },
                "",
            )
            .unwrap();
        assert!((d.parameter_value(radius).unwrap() - 2.).abs() < 1e-10);
        d.set_parameter_expression(radius, "35 mm").unwrap();
        let measure = |design: &Design, key| design.sketch_dimensions(key).unwrap()[1].1.value();
        assert!((measure(&d, k) - 3.5).abs() < 1e-9);
        assert!(d.undo().unwrap());
        assert!((measure(&d, k) - 2.).abs() < 1e-9);
        assert!(d.redo().unwrap());
        let loaded = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
        let key = loaded
            .component_entries(loaded.root_component_key())
            .unwrap()[0];
        assert!((measure(&loaded, key) - 3.5).abs() < 1e-9);
    }

    #[test]
    fn the_curve_flags_and_the_later_constraints_replay_with_the_history() {
        let mut d = Design::new(NewDesignOptions::default());
        let root = d.root_component_key();
        let plane = d.origin_construction(root, OriginItem::XyPlane).unwrap();
        let k = d.add_sketch_on_plane(None, &plane).unwrap();
        let l = d.add_sketch_line(k, [0.; 3], [10., 0., 0.]).unwrap();
        let c = d.add_sketch_circle(k, [4., 5., 0.], 2.).unwrap();
        d.add_sketch_constraint(k, SketchConstraint::Tangent(l, c))
            .unwrap();
        let p = d.add_sketch_point(k, [9., 9., 0.]).unwrap();
        d.add_sketch_constraint(k, SketchConstraint::MidPoint(SketchPointRef::Entity(p), l))
            .unwrap();
        d.add_sketch_constraint(
            k,
            SketchConstraint::VerticalPoints(SketchPointRef::Entity(p), SketchPointRef::Center(c)),
        )
        .unwrap();
        d.set_sketch_line_centerline(k, l, true).unwrap();
        assert!(d.set_sketch_line_centerline(k, c, true).is_err());
        d.set_sketch_item_fixed(k, SketchItem::Curve(c), true)
            .unwrap();
        assert!(
            d.sketch_item_is_fixed(k, SketchItem::Point(SketchPointRef::Center(c)))
                .unwrap()
        );
        let loaded = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
        for d in [&d, &loaded] {
            let k = d.entries()[0];
            let shapes = d.sketch_shapes(k).unwrap();
            let crate::geometry::SketchCurve::Circle { center, .. } = &shapes.curves[c] else {
                panic!("a circle")
            };
            assert!((center[0] - 5.).abs() < 1e-9 && (center[1] - 2.).abs() < 1e-9);
            assert!(d.sketch_curve_flags(k, l).unwrap().centerline);
            assert!(d.sketch_curve_flags(k, c).unwrap().fixed);
        }
    }

    #[test]
    fn a_rectangle_on_an_origin_plane_extrudes_from_its_profile() {
        let mut d = Design::new(NewDesignOptions::default());
        let root = d.root_component_key();
        let xz = d
            .origin_construction(root, OriginItem::XzPlane)
            .expect("xz");
        let sketch = d.add_sketch_on_plane(None, &xz).expect("sketch");
        assert_eq!(d.entry_name(sketch).as_deref(), Ok("Sketch1"));
        assert_eq!(
            d.sketch_to_model(sketch, [1.0, 2.0, 0.0]).expect("model"),
            [1.0, 0.0, -2.0]
        );
        let yz = d
            .origin_construction(root, OriginItem::YzPlane)
            .expect("yz");
        let on_yz = d.add_sketch_on_plane(None, &yz).expect("sketch");
        assert_eq!(
            d.sketch_to_model(on_yz, [1.0, 2.0, 0.0]).expect("model"),
            [0.0, 2.0, -1.0]
        );
        rectangle(&mut d, sketch);
        assert_eq!(d.sketch_profile_count(sketch), Ok(1));
        let width = d
            .add_sketch_dimension_between(
                sketch,
                SketchDimensionInput::Offset {
                    line: 0,
                    other: 2,
                    text: [0.0, 0.0, 0.0],
                },
                "3 cm",
            )
            .expect("dimension");
        assert_eq!(d.parameter_expression(width).as_deref(), Ok("3 cm"));
        let extrude = d.add_extrude_simple(sketch, 0, "2 cm", 3).expect("extrude");
        assert_eq!(d.entry_name(extrude).as_deref(), Ok("Extrude1"));
        assert_eq!(d.feature_profile_input(extrude), Ok(Some((sketch, 0, 3))));
        assert!(d.has_bodies());
        let bodies = d.feature_bodies(extrude).expect("bodies");
        assert_eq!(bodies.len(), 1);
        assert_eq!(d.body_name(bodies[0]).as_deref(), Ok("Body1"));
    }

    #[test]
    fn a_profile_index_past_the_profiles_is_refused() {
        let mut d = Design::new(NewDesignOptions::default());
        let root = d.root_component_key();
        let xy = d
            .origin_construction(root, OriginItem::XyPlane)
            .expect("xy");
        let sketch = d.add_sketch_on_plane(None, &xy).expect("sketch");
        assert_eq!(d.sketch_profile_count(sketch), Ok(0));
        assert!(d.add_extrude_simple(sketch, 0, "1 cm", 3).is_err());
        assert!(d.sketch_profile_area(sketch, 0).is_err());
    }

    #[test]
    fn a_sketch_and_its_profile_carry_tokens_and_the_profile_its_area() {
        let mut d = Design::new(NewDesignOptions::default());
        let root = d.root_component_key();
        let xy = d
            .origin_construction(root, OriginItem::XyPlane)
            .expect("xy");
        let sketch = d.add_sketch_on_plane(None, &xy).expect("sketch");
        rectangle(&mut d, sketch);
        let area = d.sketch_profile_area(sketch, 0).expect("area");
        assert!((area - 12.0).abs() < 1e-9, "{area}");
        let token = d.entry_token(sketch).expect("token");
        assert_eq!(d.find_entity_by_token(Some(&token)), Ok(vec![sketch]));
        let profile = d.sketch_profile_token(sketch, 0).expect("profile token");
        assert_ne!(profile, token);
        assert!(d.component_token(root).is_some());
    }
}

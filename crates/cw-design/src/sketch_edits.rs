//! Sketch curves made by the sketch layer's other creators (arcs, ellipses, conics,
//! splines, text) and the sketch edits (fillets, chamfers, blend curves, offsets, trims,
//! breaks, scaling), each one undo step.
//!
//! An edit can remove curves and make new ones; every new curve takes the next creation
//! index, so the curves made before keep theirs.

use cw_math::Point3;
use cw_sketch::creators::SplinePointArg;
use cw_sketch::{PointArg, SketchEntity};
use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::sketch_geometry::{SketchGeometry, SketchOp};
use crate::types::EntryKey;

/// A transient position or an existing point in the receiving sketch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchPointInput {
    /// Coordinates in sketch space.
    Position([f64; 3]),
    /// Entity id shared with another sketch entity.
    Existing(cw_sketch::EntityId),
}

impl SketchPointInput {
    fn resolve(self, s: &cw_sketch::Sketch) -> DesignResult<PointArg> {
        match self {
            Self::Position(p) => Ok(PointArg::Raw(p3(p))),
            Self::Existing(id) => {
                let Some(SketchEntity::Point(point)) = s.entity_by_id(id) else {
                    return Err(DesignError::bad_call("missing sketch point"));
                };
                Ok(PointArg::Handle(cw_sketch::SketchPointHandle::new(
                    s.id(),
                    id,
                    point.geometry(),
                )))
            }
        }
    }
}

/// A sketch curve from one of the sketch layer's creators, in sketch space (cm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchCurveInput {
    /// `SketchLines.addByTwoPoints`.
    Line {
        /// The start point.
        start: [f64; 3],
        /// The end point.
        end: [f64; 3],
    },
    /// `SketchArcs.addByCenterStartEnd`.
    ArcCenterStartEnd {
        /// The centre.
        center: [f64; 3],
        /// The start point.
        start: [f64; 3],
        /// The end point.
        end: [f64; 3],
    },
    /// `SketchArcs.addByCenterStartSweep`: the sweep in radians, counterclockwise.
    ArcCenterStartSweep {
        /// The centre.
        center: [f64; 3],
        /// The start point.
        start: [f64; 3],
        /// The sweep (rad).
        sweep: f64,
    },
    /// `SketchEllipses.add`.
    Ellipse {
        /// The centre.
        center: [f64; 3],
        /// A point at the end of the major axis.
        major: [f64; 3],
        /// A point on the ellipse.
        point: [f64; 3],
    },
    /// `SketchConicCurves.add`.
    Conic {
        /// The start point.
        start: [f64; 3],
        /// The end point.
        end: [f64; 3],
        /// The apex the end tangents meet at.
        apex: [f64; 3],
        /// The rho value.
        rho: f64,
    },
    /// `SketchFittedSplines.add` through fit points.
    FittedSpline {
        /// The fit points.
        points: Vec<[f64; 3]>,
    },
    /// `SketchControlPointSplines.add`.
    ControlPointSpline {
        /// The control points.
        points: Vec<[f64; 3]>,
        /// The degree (3 or 5).
        degree: u32,
    },
    /// `SketchTexts.add` with a text, a height and a position.
    Text {
        /// The text.
        text: String,
        /// The height (cm).
        height: f64,
        /// The position.
        position: [f64; 3],
    },
    /// Circle with the given diameter endpoints.
    TwoPointCircle {
        /// Opposite points on the circumference.
        points: [[f64; 3]; 2],
    },
    /// Circle passing through three non-collinear points.
    ThreePointCircle {
        /// The three circumference points.
        points: [[f64; 3]; 3],
    },
    /// Arc passing through a point between its endpoints.
    ThreePointArc {
        /// Start, intermediate and end points in traversal order.
        points: [[f64; 3]; 3],
    },
    /// Line with one or both endpoints shared.
    SharedLine {
        /// Start and end inputs.
        points: [SketchPointInput; 2],
    },
    /// Circle centred on a sketch point.
    SharedCircle {
        /// The existing centre.
        center: cw_sketch::EntityId,
        /// Radius in cm.
        radius: f64,
    },
    /// Arc counterclockwise from its start to its end, any of its points shared.
    SharedArc {
        /// Centre, start and end inputs.
        points: [SketchPointInput; 3],
        /// The counterclockwise turn from the start to the end (radians). Absent in designs
        /// saved before it was recorded: their arc takes the shorter way.
        #[serde(default)]
        sweep: Option<f64>,
    },
}

/// A sketch edit on curves by creation index; picked points are in sketch space (cm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchEdit {
    /// `SketchArcs.addFillet` between two curves near the picked points.
    Fillet {
        /// The two curves and the point picked on each.
        curves: [(usize, [f64; 3]); 2],
        /// The radius.
        radius: f64,
    },
    /// A chamfer of two lines by two distances (equal for an equal-distance chamfer).
    DistanceChamfer {
        /// The two lines and the point picked on each.
        lines: [(usize, [f64; 3]); 2],
        /// The distance along the first line.
        one: f64,
        /// The distance along the second line.
        two: f64,
    },
    /// A chamfer of two lines by a distance and an angle (rad).
    AngleChamfer {
        /// The two lines and the point picked on each.
        lines: [(usize, [f64; 3]); 2],
        /// The distance along the first line.
        distance: f64,
        /// The angle.
        angle: f64,
    },
    /// A blend curve between the picked ends of two curves.
    Blend {
        /// The two curves and the point picked on each.
        curves: [(usize, [f64; 3]); 2],
        /// Curvature (G2) continuity, otherwise tangent (G1).
        curvature: bool,
    },
    /// `GeometricConstraints.addOffset`: copies of curves at a signed distance, the sign
    /// choosing the side.
    Offset {
        /// The curves.
        curves: Vec<usize>,
        /// The signed distance.
        distance: f64,
        /// A point on one of the curves.
        base: [f64; 3],
    },
    /// `SketchCurve.trim`: removes the segment of a curve at a point.
    Trim {
        /// The curve.
        curve: usize,
        /// A point on the segment.
        point: [f64; 3],
    },
    /// `SketchCurve.split`: breaks a curve in two at a point.
    Break {
        /// The curve.
        curve: usize,
        /// The point.
        point: [f64; 3],
    },
    /// `Sketch.scale`: curves scaled about a point.
    Scale {
        /// The curves.
        curves: Vec<usize>,
        /// The reference point.
        origin: [f64; 3],
        /// The factor.
        factor: f64,
    },
}

fn p3(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn failure(e: &cw_sketch::SketchError) -> DesignError {
    DesignError::bad_call(e.to_string())
}

impl SketchGeometry {
    /// Gives every curve the sketch has that no creation index names yet the next one.
    fn adopt_new_curves(&mut self) {
        let new: Vec<_> = self
            .sketch
            .iter()
            .filter(|e| matches!(e, SketchEntity::Curve(_) | SketchEntity::Text(_)))
            .map(SketchEntity::id)
            .filter(|id| !self.curves.contains(id))
            .collect();
        self.curves.extend(new);
    }

    fn live_curve(&self, index: usize) -> DesignResult<cw_sketch::EntityId> {
        let id = self.curve_id(index)?;
        match self.sketch.entity_by_id(id) {
            Some(SketchEntity::Curve(_) | SketchEntity::Text(_)) => Ok(id),
            _ => Err(DesignError::bad_call("the sketch curve does not exist")),
        }
    }

    /// Makes a curve from a creator.
    pub(crate) fn apply_curve_input(&mut self, input: &SketchCurveInput) -> DesignResult<()> {
        let s = &mut self.sketch;
        match input {
            SketchCurveInput::Line { start, end } => s
                .add_line_by_two_points(
                    Some(PointArg::Raw(p3(*start))),
                    Some(PointArg::Raw(p3(*end))),
                )
                .map(drop),
            SketchCurveInput::SharedLine { points } => s
                .add_line_by_two_points(Some(points[0].resolve(s)?), Some(points[1].resolve(s)?))
                .map(drop),
            SketchCurveInput::SharedArc {
                points,
                sweep: None,
            } => s
                .add_arc_by_center_start_end(
                    Some(points[0].resolve(s)?),
                    Some(points[1].resolve(s)?),
                    Some(points[2].resolve(s)?),
                    None,
                )
                .map(drop),
            SketchCurveInput::SharedArc {
                points,
                sweep: Some(sweep),
            } => {
                // The turn says which of the two arcs between the ends it is; the shared
                // points then take the places of the arc's own.
                let made = s.add_arc_by_center_start_sweep(
                    Some(points[0].resolve(s)?),
                    Some(points[1].resolve(s)?),
                    *sweep,
                );
                made.and_then(|arc| {
                    points.iter().enumerate().try_for_each(|(slot, p)| match p {
                        SketchPointInput::Existing(id) => s.share_arc_point(arc, slot, *id),
                        SketchPointInput::Position(_) => Ok(()),
                    })
                })
            }
            SketchCurveInput::SharedCircle { center, radius } => s
                .add_circle_by_center_radius(
                    Some(SketchPointInput::Existing(*center).resolve(s)?),
                    *radius,
                )
                .map(drop),
            SketchCurveInput::TwoPointCircle { points } => s
                .add_two_point_circle(p3(points[0]), p3(points[1]))
                .map(drop),
            SketchCurveInput::ThreePointCircle { points } => s
                .add_three_point_circle(p3(points[0]), p3(points[1]), p3(points[2]))
                .map(drop),
            SketchCurveInput::ThreePointArc { points } => s
                .add_three_point_arc(
                    PointArg::Raw(p3(points[0])),
                    p3(points[1]),
                    PointArg::Raw(p3(points[2])),
                )
                .map(drop),
            SketchCurveInput::ArcCenterStartEnd { center, start, end } => s
                .add_arc_by_center_start_end(
                    Some(PointArg::Raw(p3(*center))),
                    Some(PointArg::Raw(p3(*start))),
                    Some(PointArg::Raw(p3(*end))),
                    None,
                )
                .map(drop),
            SketchCurveInput::ArcCenterStartSweep {
                center,
                start,
                sweep,
            } => s
                .add_arc_by_center_start_sweep(
                    Some(PointArg::Raw(p3(*center))),
                    Some(PointArg::Raw(p3(*start))),
                    *sweep,
                )
                .map(drop),
            SketchCurveInput::Ellipse {
                center,
                major,
                point,
            } => s
                .add_ellipse(PointArg::Raw(p3(*center)), p3(*major), p3(*point))
                .map(drop),
            SketchCurveInput::Conic {
                start,
                end,
                apex,
                rho,
            } => s.add_conic(p3(*start), p3(*end), p3(*apex), *rho).map(drop),
            SketchCurveInput::FittedSpline { points } => {
                let args: Vec<_> = points.iter().map(|p| SplinePointArg::Raw(p3(*p))).collect();
                s.add_fitted_spline(&args).map(drop)
            }
            SketchCurveInput::ControlPointSpline { points, degree } => {
                let args: Vec<_> = points.iter().map(|p| SplinePointArg::Raw(p3(*p))).collect();
                s.add_control_point_spline(&args, *degree).map(drop)
            }
            SketchCurveInput::Text {
                text,
                height,
                position,
            } => cw_sketch::text::SketchTextInput::create_input(text, *height, p3(*position))
                .and_then(|input| s.add_text(input))
                .map(drop),
        }
        .map_err(|e| failure(&e))?;
        self.adopt_new_curves();
        Ok(())
    }

    /// Runs an edit.
    pub(crate) fn apply_edit(&mut self, edit: &SketchEdit) -> DesignResult<()> {
        match edit {
            SketchEdit::Fillet { curves, radius } => {
                let (a, b) = (self.live_curve(curves[0].0)?, self.live_curve(curves[1].0)?);
                self.sketch
                    .add_fillet(
                        Some(a),
                        PointArg::Raw(p3(curves[0].1)),
                        Some(b),
                        PointArg::Raw(p3(curves[1].1)),
                        *radius,
                    )
                    .map(drop)
            }
            SketchEdit::DistanceChamfer { lines, one, two } => {
                let (a, b) = (self.live_curve(lines[0].0)?, self.live_curve(lines[1].0)?);
                self.sketch
                    .add_distance_chamfer(
                        Some(a),
                        PointArg::Raw(p3(lines[0].1)),
                        Some(b),
                        PointArg::Raw(p3(lines[1].1)),
                        *one,
                        *two,
                    )
                    .map(drop)
            }
            SketchEdit::AngleChamfer {
                lines,
                distance,
                angle,
            } => {
                let (a, b) = (self.live_curve(lines[0].0)?, self.live_curve(lines[1].0)?);
                self.sketch
                    .add_angle_chamfer(
                        Some(a),
                        PointArg::Raw(p3(lines[0].1)),
                        Some(b),
                        PointArg::Raw(p3(lines[1].1)),
                        *distance,
                        *angle,
                    )
                    .map(drop)
            }
            SketchEdit::Blend { curves, curvature } => {
                let (a, b) = (self.live_curve(curves[0].0)?, self.live_curve(curves[1].0)?);
                self.sketch
                    .add_blend_curve(
                        Some(a),
                        PointArg::Raw(p3(curves[0].1)),
                        Some(b),
                        PointArg::Raw(p3(curves[1].1)),
                        *curvature,
                    )
                    .map(drop)
            }
            SketchEdit::Offset {
                curves,
                distance,
                base,
            } => {
                let mut list = Vec::with_capacity(curves.len());
                for c in curves {
                    let id = self.live_curve(*c)?;
                    if let Some(SketchEntity::Curve(curve)) = self.sketch.entity_by_id(id) {
                        list.push(curve.clone());
                    }
                }
                self.sketch
                    .add_offset(
                        &list,
                        &cw_sketch::patterns::ValueInput::Real(*distance),
                        p3(*base),
                    )
                    .map(drop)
            }
            SketchEdit::Trim { curve, point } => {
                let id = self.live_curve(*curve)?;
                self.sketch.trim(id, p3(*point), true).map(drop)
            }
            SketchEdit::Break { curve, point } => {
                let id = self.live_curve(*curve)?;
                self.sketch.split(id, p3(*point), true).map(drop)
            }
            SketchEdit::Scale {
                curves,
                origin,
                factor,
            } => {
                let ids = curves
                    .iter()
                    .map(|c| self.live_curve(*c))
                    .collect::<DesignResult<Vec<_>>>()?;
                self.sketch
                    .scale_entities(&ids, Some(p3(*origin)), *factor)
                    .map(drop)
            }
        }
        .map_err(|e| failure(&e))?;
        self.adopt_new_curves();
        Ok(())
    }
}

impl Design {
    /// Sketch curves from the sketch layer's creators, as one undo step: the creation
    /// index of the first.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane, no curves, or curves the
    /// sketch refuses.
    pub fn add_sketch_curve_inputs(
        &mut self,
        sketch: EntryKey,
        curves: &[SketchCurveInput],
        label: &str,
    ) -> DesignResult<usize> {
        api(|| {
            let index = self.entry_index(sketch)?;
            let first = self
                .state
                .sketches
                .sketches
                .get(&index)
                .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?
                .curves
                .len();
            if curves.is_empty() {
                return Err(DesignError::bad_call("no curves to add"));
            }
            let ops = curves
                .iter()
                .map(|c| {
                    Op::Sketch(SketchOp::Curve {
                        sketch: index,
                        curve: c.clone(),
                    })
                })
                .collect();
            self.commit(label, true, ops)?;
            Ok(first)
        })
    }

    /// A sketch edit, as one undo step: the creation indexes of the curves it made.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane, a removed or unknown curve,
    /// or an edit the sketch refuses.
    pub fn edit_sketch(
        &mut self,
        sketch: EntryKey,
        edit: SketchEdit,
        label: &str,
    ) -> DesignResult<std::ops::Range<usize>> {
        api(|| {
            let index = self.entry_index(sketch)?;
            let count = |d: &Self| {
                d.state
                    .sketches
                    .sketches
                    .get(&index)
                    .map(|g| g.curves.len())
                    .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))
            };
            let before = count(self)?;
            self.commit(
                label,
                true,
                vec![Op::Sketch(SketchOp::Edit {
                    sketch: index,
                    edit,
                })],
            )?;
            Ok(before..count(self)?)
        })
    }
}

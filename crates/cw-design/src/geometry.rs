//! The shapes of a sketch's curves and profiles, the geometric inputs of holes and
//! circular patterns, and the solid bodies the timeline builds from profile extrudes,
//! holes and circular patterns.
//!
//! A sketch's content is the sketch layer's (`cw-sketch`, held by
//! [`crate::sketch_geometry`]); every closed region its curves bound is one profile, its
//! outer loop plus the void loops inside it, read here as lines-and-circles shapes in
//! sketch space (centimetres).
//!
//! The bodies are rebuilt from the live timeline in order: an extrude sweeps a profile
//! along the sketch normal by its `AlongDistance` and adds, joins, cuts or intersects;
//! a blind drill cuts a cylinder followed by the conical point given by `TipAngle`;
//! a circular pattern repeats the tool bodies of its features around an axis `countU`
//! times over `TotalAngle`. The solid operations run in the B-Rep layer (`cw-brep`).

use cw_brep::{BRepBody, BRepBodyDefinition, BRepEntity, BooleanType, TemporaryBRepManager};
use cw_geom::{
    Arc3D, Curve3D, Cylinder, EllipticalArc3D, EllipticalCylinder, Line3D, Plane, Surface,
};
use cw_math::{CurveEvaluator, Matrix4, Point3, SurfaceEvaluator, Vector3};
use cw_sketch::{CurveGeometry, Sketch};
use serde::{Deserialize, Serialize};

/// The plane a sketch lies on: an origin and two perpendicular unit axes (cm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SketchPlane {
    /// The plane origin.
    pub origin: [f64; 3],
    /// The sketch X axis.
    pub x_axis: [f64; 3],
    /// The sketch Y axis.
    pub y_axis: [f64; 3],
}

impl Default for SketchPlane {
    fn default() -> Self {
        Self::XY
    }
}

impl SketchPlane {
    /// The XY origin plane.
    pub const XY: Self = Self {
        origin: [0.0; 3],
        x_axis: [1.0, 0.0, 0.0],
        y_axis: [0.0, 1.0, 0.0],
    };
    /// The XZ origin plane (normal −Y, as the product orients it).
    pub const XZ: Self = Self {
        origin: [0.0; 3],
        x_axis: [1.0, 0.0, 0.0],
        y_axis: [0.0, 0.0, -1.0],
    };
    /// The YZ origin plane.
    pub const YZ: Self = Self {
        origin: [0.0; 3],
        x_axis: [0.0, 1.0, 0.0],
        y_axis: [0.0, 0.0, 1.0],
    };

    /// A plane through `origin` with normal `normal`: its X axis is the world axis least
    /// aligned with the normal projected into the plane. `None` for a zero normal.
    #[must_use]
    pub fn from_normal(origin: [f64; 3], normal: [f64; 3]) -> Option<Self> {
        let n = Vector3::new(normal[0], normal[1], normal[2]);
        let len = n.length();
        if !exceeds(len, 1e-12) {
            return None;
        }
        let n = n * (1.0 / len);
        let seed = if n.x.abs() < 0.9 {
            Vector3::X
        } else {
            Vector3::Y
        };
        let x = seed - n * seed.dot(n);
        let x = x * (1.0 / x.length());
        let y = n.cross(x);
        Some(Self {
            origin,
            x_axis: [x.x, x.y, x.z],
            y_axis: [y.x, y.y, y.z],
        })
    }

    /// The unit normal (X × Y).
    #[must_use]
    pub fn normal(&self) -> [f64; 3] {
        let n = vec3(self.x_axis).cross(vec3(self.y_axis));
        [n.x, n.y, n.z]
    }

    /// The world point of a sketch point.
    #[must_use]
    pub fn to_world(&self, p: [f64; 2]) -> [f64; 3] {
        let w = vec3(self.origin) + vec3(self.x_axis) * p[0] + vec3(self.y_axis) * p[1];
        [w.x, w.y, w.z]
    }

    /// The sketch point of a world point (its projection onto the plane).
    #[must_use]
    pub fn to_sketch(&self, p: [f64; 3]) -> [f64; 2] {
        let d = vec3(p) - vec3(self.origin);
        [d.dot(vec3(self.x_axis)), d.dot(vec3(self.y_axis))]
    }
}

/// The shape of one sketch curve, in sketch space (cm).
#[derive(Clone, Debug, PartialEq)]
pub enum SketchCurve {
    /// A line segment.
    Line {
        /// The start point.
        start: [f64; 2],
        /// The end point.
        end: [f64; 2],
    },
    /// A circle.
    Circle {
        /// The centre.
        center: [f64; 2],
        /// The radius.
        radius: f64,
    },
    /// A curve of another kind (an arc, a spline), drawn through sample points.
    Polyline(
        /// The points.
        Vec<[f64; 2]>,
    ),
}

/// The shapes of a placed sketch: its plane, its curves in creation order and its profiles
/// in the sketch layer's order.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchShapes {
    /// The plane.
    pub plane: SketchPlane,
    /// The curves.
    pub curves: Vec<SketchCurve>,
    /// The profiles.
    pub profiles: Vec<SketchProfile>,
}

/// One closed loop of a profile, in sketch space.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ProfileLoop {
    /// A polygon through the points, in loop order.
    Polygon(Vec<[f64; 2]>),
    /// A circle.
    Circle {
        /// The centre.
        center: [f64; 2],
        /// The radius.
        radius: f64,
    },
    /// A loop with curved spans, in loop order, each running the way the loop runs.
    Spans(Vec<ProfileSpan>),
}

impl ProfileLoop {
    /// The loop as points: a polygon's points, a curved loop's span starts with points
    /// along its curved spans, or points around a circle.
    #[must_use]
    pub fn points(&self) -> Vec<[f64; 2]> {
        match self {
            Self::Polygon(p) => p.clone(),
            Self::Spans(spans) => spans.iter().flat_map(ProfileSpan::points).collect(),
            Self::Circle { center, radius } => (0..CIRCLE_POINTS)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let t = std::f64::consts::TAU * i as f64 / CIRCLE_POINTS as f64;
                    [center[0] + radius * t.cos(), center[1] + radius * t.sin()]
                })
                .collect(),
        }
    }
}

/// Points [`ProfileLoop::points`] puts around a circle.
const CIRCLE_POINTS: usize = 64;

/// One span of a curved profile loop, in sketch space. A curved span runs from angle
/// `from` to angle `to` (`from` < `to`) anticlockwise about its normal, which is the
/// sketch's +z when `normal_up` and −z otherwise; its frame's second axis is the normal
/// crossed with the first.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ProfileSpan {
    /// A straight span from `start` to where the next span starts.
    Line {
        /// The start.
        start: [f64; 2],
    },
    /// A circular arc.
    Arc {
        /// The centre.
        center: [f64; 2],
        /// Whether the normal is the sketch's +z.
        normal_up: bool,
        /// The unit direction of angle 0.
        reference: [f64; 2],
        /// The radius.
        radius: f64,
        /// The start angle.
        from: f64,
        /// The end angle.
        to: f64,
    },
    /// An elliptical arc.
    EllipticalArc {
        /// The centre.
        center: [f64; 2],
        /// Whether the normal is the sketch's +z.
        normal_up: bool,
        /// The unit major axis (angle 0).
        major: [f64; 2],
        /// The major radius.
        major_radius: f64,
        /// The minor radius.
        minor_radius: f64,
        /// The start angle.
        from: f64,
        /// The end angle.
        to: f64,
    },
}

impl ProfileSpan {
    /// The frame axes of a curved span: angle 0 and a quarter turn about its normal.
    fn axes(first: [f64; 2], normal_up: bool) -> ([f64; 2], [f64; 2]) {
        let second = if normal_up {
            [-first[1], first[0]]
        } else {
            [first[1], -first[0]]
        };
        (first, second)
    }

    /// The point at angle `t` of a curved span (a straight span's start).
    fn point_at(&self, t: f64) -> [f64; 2] {
        match self {
            Self::Line { start } => *start,
            Self::Arc {
                center,
                normal_up,
                reference,
                radius,
                ..
            } => {
                let (x, y) = Self::axes(*reference, *normal_up);
                let (c, s) = (radius * t.cos(), radius * t.sin());
                [
                    center[0] + c * x[0] + s * y[0],
                    center[1] + c * x[1] + s * y[1],
                ]
            }
            Self::EllipticalArc {
                center,
                normal_up,
                major,
                major_radius,
                minor_radius,
                ..
            } => {
                let (x, y) = Self::axes(*major, *normal_up);
                let (c, s) = (major_radius * t.cos(), minor_radius * t.sin());
                [
                    center[0] + c * x[0] + s * y[0],
                    center[1] + c * x[1] + s * y[1],
                ]
            }
        }
    }

    /// The start angle and end angle of a curved span.
    fn range(&self) -> Option<(f64, f64)> {
        match self {
            Self::Line { .. } => None,
            Self::Arc { from, to, .. } | Self::EllipticalArc { from, to, .. } => Some((*from, *to)),
        }
    }

    /// Where the span starts.
    #[must_use]
    pub fn start(&self) -> [f64; 2] {
        match self.range() {
            None => self.point_at(0.0),
            Some((from, _)) => self.point_at(from),
        }
    }

    /// Where a curved span ends (`None` for a straight span, which ends where the next
    /// span starts).
    #[must_use]
    pub fn end(&self) -> Option<[f64; 2]> {
        self.range().map(|(_, to)| self.point_at(to))
    }

    /// The span's start and points along it, up to (not including) its end.
    fn points(&self) -> Vec<[f64; 2]> {
        match self.range() {
            None => vec![self.start()],
            Some((a, b)) => (0..ARC_SPAN_POINTS)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let t = a + (b - a) * i as f64 / ARC_SPAN_POINTS as f64;
                    self.point_at(t)
                })
                .collect(),
        }
    }

    /// The span run the other way, a straight span starting at `end`.
    #[must_use]
    fn reversed(&self, end: [f64; 2]) -> Self {
        match self {
            Self::Line { .. } => Self::Line { start: end },
            Self::Arc {
                center,
                normal_up,
                reference,
                radius,
                from,
                to,
            } => Self::Arc {
                center: *center,
                normal_up: !normal_up,
                reference: *reference,
                radius: *radius,
                from: -to,
                to: -from,
            },
            Self::EllipticalArc {
                center,
                normal_up,
                major,
                major_radius,
                minor_radius,
                from,
                to,
            } => Self::EllipticalArc {
                center: *center,
                normal_up: !normal_up,
                major: *major,
                major_radius: *major_radius,
                minor_radius: *minor_radius,
                from: -to,
                to: -from,
            },
        }
    }

    /// The span mirrored across the line x = y.
    #[must_use]
    fn swapped(&self) -> Self {
        let sw = |q: [f64; 2]| [q[1], q[0]];
        match self {
            Self::Line { start } => Self::Line { start: sw(*start) },
            Self::Arc {
                center,
                normal_up,
                reference,
                radius,
                from,
                to,
            } => Self::Arc {
                center: sw(*center),
                normal_up: !normal_up,
                reference: sw(*reference),
                radius: *radius,
                from: *from,
                to: *to,
            },
            Self::EllipticalArc {
                center,
                normal_up,
                major,
                major_radius,
                minor_radius,
                from,
                to,
            } => Self::EllipticalArc {
                center: sw(*center),
                normal_up: !normal_up,
                major: sw(*major),
                major_radius: *major_radius,
                minor_radius: *minor_radius,
                from: *from,
                to: *to,
            },
        }
    }
}

/// A curved loop run the other way round.
fn reversed_spans(spans: &[ProfileSpan]) -> Vec<ProfileSpan> {
    let m = spans.len();
    (0..m)
        .rev()
        .map(|i| {
            let end = spans[i].end().unwrap_or_else(|| spans[(i + 1) % m].start());
            spans[i].reversed(end)
        })
        .collect()
}

/// A profile of a sketch: the outer loop and the void loops inside it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SketchProfile {
    /// The outer loop.
    pub outer: ProfileLoop,
    /// The void loops.
    pub voids: Vec<ProfileLoop>,
}

/// The profiles of a sketch, in the sketch layer's enumeration order; arc and elliptical
/// arc spans go in as points along them. A profile with a loop of other curve kinds (a
/// spline) is left out.
#[must_use]
pub(crate) fn profiles_of(sketch: &Sketch) -> Vec<SketchProfile> {
    let profiles = sketch.profiles();
    profiles
        .iter()
        .filter_map(|profile| {
            let mut outer = None;
            let mut voids = Vec::new();
            for lp in profile.profile_loops().iter() {
                let shape = loop_shape(lp.profile_curves().iter())?;
                if lp.is_outer() {
                    outer = Some(shape);
                } else {
                    voids.push(shape);
                }
            }
            Some(SketchProfile {
                outer: outer?,
                voids,
            })
        })
        .collect()
}

/// The shape of a sketch curve's geometry in sketch space.
#[must_use]
pub(crate) fn curve_shape(geometry: &CurveGeometry) -> SketchCurve {
    match geometry {
        CurveGeometry::Line(l) => SketchCurve::Line {
            start: [l.start().x, l.start().y],
            end: [l.end().x, l.end().y],
        },
        CurveGeometry::Circle(c) => SketchCurve::Circle {
            center: [c.center().x, c.center().y],
            radius: c.radius(),
        },
        CurveGeometry::Arc(a) => SketchCurve::Polyline(sample(a)),
        CurveGeometry::Ellipse(e) => SketchCurve::Polyline(sample(e)),
        CurveGeometry::EllipticalArc(e) => SketchCurve::Polyline(sample(e)),
        other => SketchCurve::Polyline(
            other
                .spline_points()
                .unwrap_or_default()
                .into_iter()
                .map(|p| [p.x, p.y])
                .collect(),
        ),
    }
}

/// Points along a bounded curve, in sketch space.
fn sample<C: CurveEvaluator<Point = Point3>>(curve: &C) -> Vec<[f64; 2]> {
    let range = curve.parameter_range();
    let (a, b) = (range.start, range.end);
    if !a.is_finite() || !b.is_finite() {
        return Vec::new();
    }
    (0..=48)
        .filter_map(|i| {
            let t = a + (b - a) * f64::from(i) / 48.0;
            let p = curve.evaluate(t, 0).ok()?.point;
            Some([p.x, p.y])
        })
        .collect()
}

impl From<crate::construction::PlaneFrame> for SketchPlane {
    fn from(f: crate::construction::PlaneFrame) -> Self {
        Self {
            origin: f.origin,
            x_axis: f.u_direction,
            y_axis: f.v_direction,
        }
    }
}

impl From<SketchPlane> for crate::construction::PlaneFrame {
    fn from(p: SketchPlane) -> Self {
        Self {
            origin: p.origin,
            u_direction: p.x_axis,
            v_direction: p.y_axis,
        }
    }
}

impl BodyOperation {
    /// The operation of an API `FeatureOperations` value (a new component counts as a new
    /// body).
    #[must_use]
    pub const fn from_api(value: i32) -> Self {
        match value {
            0 => Self::Join,
            1 => Self::Cut,
            2 => Self::Intersect,
            _ => Self::NewBody,
        }
    }

    /// The API `FeatureOperations` value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        match self {
            Self::Join => 0,
            Self::Cut => 1,
            Self::Intersect => 2,
            Self::NewBody => 3,
        }
    }
}

/// The ends of a profile span: where it starts and where it ends.
type SpanEnds = ([f64; 2], [f64; 2]);

/// One profile curve as a span run from parameter `a` to `b`, with the points it starts
/// and ends at. A span running against its curve's parameter has its angles negated and
/// its normal turned over, so that it runs from `from` up to `to`. A whole ellipse is a
/// span only when it is its loop's one curve.
fn profile_span(
    geometry: &CurveGeometry,
    a: f64,
    b: f64,
    loop_len: usize,
) -> Option<(ProfileSpan, SpanEnds)> {
    let (forward, from, to) = if a <= b {
        (true, a, b)
    } else {
        (false, -a, -b)
    };
    let xy = |v: Vector3| [v.x, v.y];
    let span = match geometry {
        CurveGeometry::Line(line) => {
            let carrier = Line3D::create_proper(line.start(), line.end()).ok()?;
            let p = carrier.point_at(a).ok()?;
            let q = carrier.point_at(b).ok()?;
            return Some((
                ProfileSpan::Line { start: [p.x, p.y] },
                ([p.x, p.y], [q.x, q.y]),
            ));
        }
        CurveGeometry::Arc(arc) => {
            let c = arc.center();
            ProfileSpan::Arc {
                center: [c.x, c.y],
                normal_up: (arc.normal().z > 0.0) == forward,
                reference: xy(arc.reference_vector()),
                radius: arc.radius(),
                from,
                to,
            }
        }
        // The part of a circle between the curves that cross it.
        CurveGeometry::Circle(circle) => {
            let c = circle.center();
            ProfileSpan::Arc {
                center: [c.x, c.y],
                normal_up: (circle.normal().z > 0.0) == forward,
                reference: xy(circle.reference_vector()),
                radius: circle.radius(),
                from,
                to,
            }
        }
        CurveGeometry::EllipticalArc(arc) => {
            let c = arc.center();
            ProfileSpan::EllipticalArc {
                center: [c.x, c.y],
                normal_up: (arc.normal().z > 0.0) == forward,
                major: xy(arc.major_axis().normalized()),
                major_radius: arc.major_radius(),
                minor_radius: arc.minor_radius(),
                from,
                to,
            }
        }
        CurveGeometry::Ellipse(e) if loop_len == 1 => {
            let c = e.center();
            ProfileSpan::EllipticalArc {
                center: [c.x, c.y],
                normal_up: (e.normal().z > 0.0) == forward,
                major: xy(e.major_axis().normalized()),
                major_radius: e.major_radius(),
                minor_radius: e.minor_radius(),
                from,
                to,
            }
        }
        _ => return None,
    };
    let ends = (span.start(), span.end()?);
    Some((span, ends))
}

/// The points an arc span of a profile loop goes in as.
const ARC_SPAN_POINTS: usize = 16;

/// The shape of one profile loop from its curve spans.
pub(crate) fn loop_shape<'a>(
    curves: impl Iterator<Item = &'a cw_sketch::ProfileCurve>,
) -> Option<ProfileLoop> {
    let curves: Vec<_> = curves.collect();
    if let [single] = curves.as_slice()
        && let CurveGeometry::Circle(circle) = single.geometry()
    {
        let c = circle.center();
        return Some(ProfileLoop::Circle {
            center: [c.x, c.y],
            radius: circle.radius(),
        });
    }
    // A loop's curves come in loop order, but each keeps its own direction: a span runs
    // the way that meets its neighbours, start to the previous span's end.
    let mut built = Vec::with_capacity(curves.len());
    for span in &curves {
        let (a, b) = (span.start_parameter(), span.end_parameter());
        let forward = profile_span(span.geometry(), a, b, curves.len())?;
        let backward = profile_span(span.geometry(), b, a, curves.len())?;
        built.push((forward, backward));
    }
    let close = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= 1e-7;
    let mut spans: Vec<ProfileSpan> = Vec::with_capacity(built.len());
    let mut last_end: Option<[f64; 2]> = None;
    for (i, ((fwd, fwd_ends), (bwd, bwd_ends))) in built.iter().enumerate() {
        let run_forward = match last_end {
            Some(end) => close(fwd_ends.0, end),
            // The first span runs forward unless only its start meets the next span.
            None => match built.get(i + 1) {
                Some(((_, next), _)) if built.len() > 1 => {
                    close(fwd_ends.1, next.0) || close(fwd_ends.1, next.1)
                }
                _ => true,
            },
        };
        let (span, ends) = if run_forward {
            (fwd.clone(), *fwd_ends)
        } else {
            (bwd.clone(), *bwd_ends)
        };
        last_end = Some(ends.1);
        spans.push(span);
    }
    if spans.iter().all(|s| matches!(s, ProfileSpan::Line { .. })) {
        let points: Vec<[f64; 2]> = spans.iter().map(ProfileSpan::start).collect();
        return (points.len() >= 3).then_some(ProfileLoop::Polygon(points));
    }
    Some(ProfileLoop::Spans(spans))
}

/// How an extrude's body combines with the bodies before it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum BodyOperation {
    /// Join the bodies it touches.
    Join,
    /// Cut from the bodies it touches.
    Cut,
    /// Keep only what it shares with the bodies it touches.
    Intersect,
    /// A new body.
    #[default]
    NewBody,
}

/// Cross-section of a pipe. Size denotes diameter for a circle, side length otherwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PipeSection {
    /// Circular tube or rod.
    Circular,
    /// Four equal sides.
    Square,
    /// Three equal sides.
    Triangular,
}

/// Section and path of a pipe or solid sweep. Each curve is a sketch
/// timeline index and a creation index, independent of deleted neighbours.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum PathSection {
    /// The profile sketch and region.
    Profile(u64, usize),
    /// Standard pipe with optional wall thickness.
    Pipe(PipeSection, bool),
}

/// Document-local links supplying live pattern directions and mirror planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PatternGuide {
    /// A coordinate axis or a created construction entity.
    Construction(crate::construction::entity::Target),
    /// A sketch line by entry and creation index.
    Line(u64, usize),
    /// No link: this direction is the one the layout has, whatever the others are. The
    /// directions after the last link have no entry at all.
    Own,
}

/// Placement of solid instances. The seed always has element id zero.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BodyPattern {
    /// Angular copies about an axis.
    Circular {
        /// Point on the axis, cm.
        origin: [f64; 3],
        /// Axis direction.
        axis: [f64; 3],
        /// Distribute copies about the seed.
        symmetric: bool,
    },
    /// An array along one or two straight lines.
    Rectangular {
        /// Direction in each dimension.
        directions: [[f64; 3]; 2],
        /// Measure the gap between neighbours instead of the entire span.
        spacing: bool,
        /// Distribute each row or column about the source.
        symmetric: [bool; 2],
    },
    /// Reflect a solid through a plane.
    Reflection {
        /// Point on the plane, cm.
        origin: [f64; 3],
        /// Normal to the plane.
        normal: [f64; 3],
        /// Fuse each result with its source.
        combine: bool,
    },
}

impl BodyPattern {
    pub(crate) fn placements(&self, parameters: &[(String, f64)]) -> Option<Vec<Matrix4>> {
        use cw_features::{
            path_pattern::PatternDistanceType, rectangular_pattern::RectangularPatternState,
        };
        let count = |key| {
            let n = role(parameters, key)?;
            ((1.0..=10000.).contains(&n) && n.fract().abs() < 1e-9).then_some(n as u64)
        };
        let mut result = vec![Matrix4::IDENTITY];
        match self {
            Self::Circular {
                origin,
                axis,
                symmetric,
            } => {
                let n = count("countU")?;
                let angle = role(parameters, "TotalAngle")?;
                let source = if *symmetric { n / 2 } else { 0 };
                let step = cw_features::circular_pattern::element_step(angle, n as i64);
                let direction = vec3(*axis).try_normalized()?;
                for i in 0..n {
                    if i != source {
                        let delta = i as f64 - source as f64;
                        result.push(Matrix4::rotation(step * delta, direction, point3(*origin)));
                    }
                }
            }
            Self::Rectangular {
                directions,
                spacing,
                symmetric,
            } => {
                let u = count("countU")?;
                let v = count("CountV")?;
                if u * v > 10000 {
                    return None;
                }
                let ty = if *spacing {
                    PatternDistanceType::SpacingPatternDistanceType
                } else {
                    PatternDistanceType::ExtentPatternDistanceType
                };
                let offsets = |i: usize, n: u64, name: &str| -> Option<Vec<Vector3>> {
                    if n == 1 {
                        return Some(vec![Vector3::new(0., 0., 0.)]);
                    }
                    let axis = vec3(directions[i]).try_normalized()?;
                    let length = role(parameters, name)?;
                    let step = if symmetric[i] {
                        RectangularPatternState::symmetric_instance_spacing(length, n as i64, ty)
                    } else {
                        RectangularPatternState::instance_spacing(length, n as i64, ty)
                    };
                    Some(
                        (0..n)
                            .map(|slot| {
                                let position = cw_features::pattern_elements::grid_position(
                                    slot,
                                    n,
                                    symmetric[i],
                                );
                                axis * (step * position as f64)
                            })
                            .collect(),
                    )
                };
                let row = offsets(0, u, "uSpaceDistance")?;
                let column = offsets(1, v, "vSpaceDistance")?;
                for y in column {
                    for x in &row {
                        let displacement = *x + y;
                        if displacement.length() > 1e-12 {
                            result.push(Matrix4::from_translation(displacement));
                        }
                    }
                }
                if result.len() != (u * v) as usize {
                    return None;
                }
            }
            Self::Reflection { origin, normal, .. } => {
                let unit = vec3(*normal).try_normalized()?;
                let n = [unit.x, unit.y, unit.z];
                let h = 2. * vec3(*origin).dot(unit);
                let mut reflection = Matrix4::IDENTITY.as_array();
                for i in 0..3 {
                    for j in 0..3 {
                        reflection[4 * i + j] -= 2. * n[i] * n[j];
                    }
                    reflection[4 * i + 3] = h * n[i];
                }
                result.push(Matrix4::from_array(&reflection).ok()?);
            }
        }
        Some(result)
    }
}

/// The geometric inputs of a feature entry, besides its parameters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum FeatureGeometry {
    /// A base feature holding one imported solid in the local B-Rep exchange format.
    ImportedBody(Vec<u8>),
    /// A recipe combine retains base-feature references across identity occurrences.
    ImportedCombine {
        target: u64,
        tools: Vec<u64>,
        operation: BodyOperation,
        keep_tools: bool,
    },
    /// An extrude of a sketch profile.
    Extrude {
        /// The sketch entry index.
        sketch: u64,
        /// The profile index in the sketch's profile order.
        profile: usize,
        /// The body operation.
        operation: BodyOperation,
    },
    /// A simple hole drilled at a point along a direction into the material.
    Hole {
        /// The hole's top centre (cm).
        point: [f64; 3],
        /// The drilling direction (into the material).
        direction: [f64; 3],
        /// The face it was placed on: the body's place among the component's bodies before
        /// the hole and the face's in the body. Absent for a hole placed at a point.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face: Option<(usize, usize)>,
    },
    /// A constant-radius fillet or an equal-distance chamfer of straight edges between
    /// two planar faces.
    EdgeBlend {
        /// Whether it is a chamfer (otherwise a fillet).
        chamfer: bool,
        /// The edges.
        edges: Vec<BlendEdge>,
    },
    /// A box, cylinder, sphere or torus standing on a plane, centred on its origin.
    Primitive {
        /// The shape.
        shape: PrimitiveShape,
        /// The plane it stands on.
        plane: SketchPlane,
        /// The body operation.
        operation: BodyOperation,
    },
    /// A rectangular pattern of feature entries along one or two directions: `countU`
    /// copies spread over `distanceU` along the first, `countV` over `distanceV` along
    /// the second (a zero second direction: none).
    RectangularPattern {
        /// The patterned feature entry indexes.
        features: Vec<u64>,
        /// The two directions.
        directions: [[f64; 3]; 2],
    },
    /// A combine of bodies: the target body joined with, cut by or intersected with the
    /// tool bodies, by their indexes in the component's bodies at that point.
    Combine {
        /// The target body.
        target: usize,
        /// The tool bodies.
        tools: Vec<usize>,
        /// Join, cut or intersect.
        operation: BodyOperation,
        /// Whether the tool bodies stay.
        keep_tools: bool,
    },
    /// A split of a body by a plane into the parts on either side, by its index in the
    /// component's bodies at that point.
    SplitBody {
        /// The body.
        body: usize,
        /// A point on the splitting plane (cm).
        origin: [f64; 3],
        /// The splitting plane's normal.
        normal: [f64; 3],
    },
    /// A mirror of feature entries across a plane.
    Mirror {
        /// The mirrored feature entry indexes.
        features: Vec<u64>,
        /// A point on the mirror plane (cm).
        origin: [f64; 3],
        /// The mirror plane's normal.
        normal: [f64; 3],
    },
    /// A revolve of a sketch profile about an axis, by `AlongAngle`.
    Revolve {
        /// The sketch entry index.
        sketch: u64,
        /// The profile index in the sketch's profile order.
        profile: usize,
        /// A point on the axis (cm).
        origin: [f64; 3],
        /// The axis direction.
        axis: [f64; 3],
        /// Live axis line as sketch entry and curve creation index. Coordinate
        /// axes and files predating line references use the stored vector.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        line: Option<(u64, usize)>,
        /// The body operation.
        operation: BodyOperation,
    },
    /// A shell of a body, by its index in the component's bodies at that point: the faces
    /// at the open points removed and the walls `InsideThickness` thick.
    Shell {
        /// The body.
        body: usize,
        /// A point on each face left open.
        open: Vec<[f64; 3]>,
    },
    /// Bodies moved, or copies of them, by a row-major 4×4 transform.
    MoveBodies {
        /// The bodies.
        bodies: Vec<usize>,
        /// The transform.
        matrix: [f64; 16],
        /// Whether copies move and the bodies stay.
        copy: bool,
    },
    /// Bodies scaled by `ScaleFactor` about a point.
    ScaleBodies {
        /// The bodies.
        bodies: Vec<usize>,
        /// The point (cm).
        origin: [f64; 3],
    },
    /// Bodies taken out of the design.
    RemoveBodies {
        /// The bodies.
        bodies: Vec<usize>,
    },
    /// A circular pattern of feature entries around an axis.
    CircularPattern {
        /// The patterned feature entry indexes.
        features: Vec<u64>,
        /// A point on the axis (cm).
        origin: [f64; 3],
        /// The axis direction.
        axis: [f64; 3],
    },
    /// A solid through sketch profiles in the order selected.
    Loft {
        /// Pairs of sketch timeline id and zero-based profile index.
        sections: Vec<(u64, usize)>,
        /// How the resulting solid acts on the component's bodies.
        operation: BodyOperation,
    },
    /// A pipe or sweep rebuilt along a live sketch chain.
    AlongPath {
        /// Ordered pairs of sketch id and curve creation index.
        path: Vec<(u64, usize)>,
        /// The cross-section.
        section: PathSection,
        /// How the resulting solid acts on the component.
        operation: BodyOperation,
    },
    /// Bores drilled along the normal of a placed sketch using its live points.
    SketchHoles {
        /// Owning sketch entry.
        sketch: u64,
        /// Point entity ids in the sketch.
        points: Vec<usize>,
        /// Drill along the normal instead of into its back side.
        reverse: bool,
        /// Drill through all intersected material instead of using the depth parameter.
        through: bool,
    },
    /// Split multiple bodies together with a referenced construction plane.
    PlaneSplit {
        /// Local slots in selection order.
        bodies: Vec<usize>,
        /// Model-local construction reference.
        plane: crate::construction::entity::Target,
        /// Whether the tool may be extended.
        extend: bool,
        /// Evaluated plane point, retained in derived geometry.
        origin: [f64; 3],
        /// Evaluated plane normal.
        normal: [f64; 3],
    },
    /// XYZ motion controlled by three independent distances.
    TranslateBodies {
        /// Component-local slots.
        bodies: Vec<usize>,
        /// Whether coordinates use the design axes.
        design_space: bool,
    },
    /// Translation along or rotation around an axis.
    AxisMove {
        /// Component-local slots.
        bodies: Vec<usize>,
        /// Initial axis origin, cm.
        origin: [f64; 3],
        /// Initial direction.
        axis: [f64; 3],
        /// Optional sketch and line index supplying the current axis.
        line: Option<(u64, usize)>,
        /// Use the angle parameter for rotation or the distance for translation.
        rotate: bool,
    },
    /// Bodies scaled around a sketch point that follows the sketch solution.
    ScaleAtPoint {
        /// Component-local body slots.
        bodies: Vec<usize>,
        /// Sketch entry.
        sketch: u64,
        /// Stable point identifier.
        point: usize,
    },
    /// A pattern of finished solids, independent of the generating tools.
    BodyPattern {
        /// The seeds by their component-local slot before the operation.
        bodies: Vec<usize>,
        /// Copy transforms driven by the parameters.
        layout: BodyPattern,
        /// The link of each selected direction, or of the mirror plane.
        #[serde(default)]
        guides: Vec<PatternGuide>,
        /// Omitted elements, excluding the original.
        suppressed: Vec<usize>,
    },
    /// Selected straight edges on one solid, resolved again at the input marker.
    SolidBlend {
        /// Constant radius or equal-distance bevel.
        chamfer: bool,
        /// Each size drives a set of (local solid slot, edge slot) pairs.
        groups: Vec<Vec<(usize, usize)>>,
    },
    /// Hollow a body using the original face selection.
    SolidShell {
        /// Component-local body slot.
        body: usize,
        /// Face positions to open, empty for a closed hollow.
        openings: Vec<usize>,
        /// Include tangent faces of the selected openings.
        chain: bool,
    },
    /// Editable T-spline bodies of a single timeline form.
    Form(Vec<crate::forms::FormBodyData>),
    /// A ruled sheet placed on a closed sketch region.
    BaseFlange {
        /// Driving sketch history id.
        sketch: u64,
        /// Closed region ordinal.
        profile: usize,
        /// Positive, negative or centred relative to the sketch normal.
        side: crate::sheet_metal::SheetSide,
        /// Source material preset at creation, absent on early sheets.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rule: Option<String>,
    },
    /// A plate swept normal to a planar open chain with formed corners.
    ContourFlange {
        /// Driving sketch history id.
        sketch: u64,
        /// Indices of connected sketch curves in traversal order.
        chain: Vec<usize>,
        /// Extent on each side of the path.
        symmetric: bool,
        /// Material side of the path.
        side: crate::sheet_metal::SheetSide,
        /// Source material preset at creation, absent on early sheets.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rule: Option<String>,
    },
    /// Full-width bends from exposed edges of a preceding sheet feature.
    EdgeFlange {
        /// The sheet feature immediately upstream of this operation.
        source: u64,
        /// Component-local body slot.
        body: usize,
        /// Input edge positions in creation order.
        edges: Vec<usize>,
        /// Reverse the bend.
        flipped: bool,
    },
    /// A finished return at an exposed edge of an earlier sheet operation.
    Hem {
        /// Upstream sheet feature.
        source: u64,
        /// Component-local body slot.
        body: usize,
        /// Edge index on the folded body.
        edge: usize,
        /// Cross section of the return.
        style: crate::sheet_metal::HemStyle,
        /// Reverse the return relative to the reference face.
        flipped: bool,
        /// Start the roll tangent to the side face rather than at the edge.
        tangent: bool,
    },
    /// Bend a flat wall along a live sketch line.
    SheetBend {
        /// Last sheet feature.
        source: u64,
        /// Component-local sheet slot.
        body: usize,
        /// Stationary skin on the folded sheet.
        face: usize,
        /// Driving sketch.
        sketch: u64,
        /// Line index in the sketch.
        line: usize,
        /// Bend placement or a two-bend offset.
        mode: crate::sheet_metal::BendMode,
    },
    /// A selection of bends developed about a stationary face.
    Unfold {
        /// Upstream sheet feature.
        source: u64,
        /// Component-local body slot.
        body: usize,
        /// Stationary planar face.
        stationary: usize,
        /// Cylindrical faces, empty to develop every bend.
        bends: Vec<usize>,
    },
    /// Restore the last unpaired set of bends on this sheet.
    Refold {
        /// Upstream sheet feature.
        source: u64,
        /// Component-local body slot.
        body: usize,
    },
    /// A set of thickness edges with an equal corner treatment.
    SheetCorners {
        /// Previous sheet operation.
        source: u64,
        /// Component-local body slot.
        body: usize,
        /// Thickness edges on the folded sheet.
        edges: Vec<usize>,
        /// Round or clip the selected corners.
        kind: crate::sheet_metal::CornerTreatment,
    },
    /// Trim two adjacent walls with a symmetric gap or an overlap.
    CornerClosure {
        /// Last sheet operation.
        source: u64,
        /// Local body slot.
        body: usize,
        /// Leading edge followed by the mating edge.
        edges: [usize; 2],
        /// Overlap direction, absent for a symmetric gap.
        overlap: Option<bool>,
    },
    /// Material formed between two sketch planes.
    LoftedFlange {
        /// Start and finish sections in selection order.
        sections: [(u64, crate::sheet_metal::SheetSection); 2],
        /// Brake facet control or a smooth die.
        forming: crate::sheet_metal::LoftForm,
        /// Direction of material from the reference surfaces.
        side: crate::sheet_metal::SheetSide,
        /// Material library template.
        rule: Option<String>,
    },
    /// Remove a sheet wall or cut an opening along a bend or between points.
    SheetRip {
        /// Previous operation on the selected sheet.
        source: u64,
        /// Component-local body slot.
        body: usize,
        /// Folded selections in the parent body's local order.
        cut: crate::sheet_metal::RipKind,
    },
    /// Connect two exposed sheet edges with a bend, retaining the first panel.
    JoinBend {
        /// Previous feature of the stationary panel.
        source: u64,
        /// Component-local stationary body slot.
        body: usize,
        /// Previous feature of the other panel.
        other: u64,
        /// Component-local slot of the panel consumed by the bend.
        mate: usize,
        /// Edge index on each wall in pick order.
        edges: [usize; 2],
    },
    /// Paired supports facing the nearest stock on the chosen sides.
    Boss {
        /// Parting sketch.
        sketch: u64,
        /// Live point entity ids.
        points: Vec<usize>,
        /// Swap the screw head and receiving sides.
        reverse: bool,
    },
    /// A raised landing supported by hollow walls.
    Rest {
        /// Local participant.
        body: usize,
        /// Live profile sketch.
        sketch: u64,
        /// Region ordinal.
        profile: usize,
    },
    /// A raised rim or a matching recessed groove along a sketch chain.
    Lip {
        /// Local participant.
        body: usize,
        /// Ordered sketch curve references.
        path: Vec<(u64, usize)>,
        /// Cut the receiving groove.
        groove: bool,
        /// Reverse the pull direction.
        reverse: bool,
    },
    /// Locate snaps by sketch points in part coordinates.
    SnapFit {
        /// Local participant slot.
        body: usize,
        /// Live sketch owning the positions.
        sketch: u64,
        /// Point ids, in pick order.
        points: Vec<usize>,
        /// Cross section and boolean operation.
        style: crate::plastics::SnapStyle,
        /// Flip the beam axis.
        reverse: bool,
    },
    /// Wall placement and per-edge width modes. The older full-width record
    /// remains readable at its original history tag.
    DetailedFlange {
        /// Upstream folded feature.
        source: u64,
        /// Local slot of the folded body.
        body: usize,
        /// Folded edge ordinals.
        edges: Vec<usize>,
        /// Width mode of each corresponding edge.
        modes: Vec<crate::sheet_metal::WidthMode>,
        /// Bend position, reference faces and direction.
        placement: crate::sheet_metal::WallPlacement,
    },
    /// Boss with a restricted search for mating walls.
    SelectedBoss {
        /// Parting sketch.
        sketch: u64,
        /// Live sketch points.
        points: Vec<usize>,
        /// Swap the fastener and receiver sides.
        reverse: bool,
        /// Eligible component-local stock slots, in selection order.
        bodies: Vec<usize>,
    },
}

impl FeatureGeometry {
    /// Upstream timeline key and component-local slot of a sheet operation.
    pub(crate) fn sheet_input(&self) -> Option<(u64, usize)> {
        match self {
            Self::DetailedFlange { source, body, .. }
            | Self::EdgeFlange { source, body, .. }
            | Self::Hem { source, body, .. }
            | Self::SheetBend { source, body, .. }
            | Self::Unfold { source, body, .. }
            | Self::Refold { source, body }
            | Self::SheetCorners { source, body, .. }
            | Self::CornerClosure { source, body, .. }
            | Self::SheetRip { source, body, .. }
            | Self::JoinBend { source, body, .. } => Some((*source, *body)),
            _ => None,
        }
    }

    pub(crate) fn section_sketches(&self) -> std::collections::BTreeSet<u64> {
        match self {
            Self::LoftedFlange { sections, .. } => sections.iter().map(|s| s.0).collect(),
            Self::BaseFlange { sketch, .. }
            | Self::ContourFlange { sketch, .. }
            | Self::SheetBend { sketch, .. } => [*sketch].into_iter().collect(),
            Self::BodyPattern { guides, .. } => guides
                .iter()
                .filter_map(|g| match g {
                    PatternGuide::Line(k, _) => Some(*k),
                    PatternGuide::Construction(crate::construction::entity::Target::User(k)) => {
                        Some(*k)
                    }
                    _ => None,
                })
                .collect(),
            Self::AxisMove { line, .. } => line.iter().map(|q| q.0).collect(),
            Self::Lip { path, .. } => path.iter().map(|i| i.0).collect(),
            Self::Rest { sketch, .. }
            | Self::ScaleAtPoint { sketch, .. }
            | Self::SnapFit { sketch, .. }
            | Self::Boss { sketch, .. }
            | Self::SelectedBoss { sketch, .. }
            | Self::SketchHoles { sketch, .. } => [*sketch].into_iter().collect(),
            Self::Revolve { sketch, line, .. } => {
                std::iter::once(*sketch).chain(line.map(|q| q.0)).collect()
            }
            Self::Loft { sections, .. } => sections.iter().map(|p| p.0).collect(),
            Self::AlongPath { section, path, .. } => {
                let mut keys: std::collections::BTreeSet<_> = path.iter().map(|p| p.0).collect();
                if let PathSection::Profile(k, _) = section {
                    keys.insert(*k);
                }
                keys
            }
            _ => std::collections::BTreeSet::new(),
        }
    }
}

/// The shape of a primitive and the parameter roles it reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PrimitiveShape {
    /// `Length` along the plane's X axis, `Width` along its Y axis and `Height` along
    /// its normal.
    Box,
    /// `Diameter` and `Height` along the normal.
    Cylinder,
    /// `Diameter`, centred on the plane origin.
    Sphere,
    /// `Diameter` (of the circle through the tube's centre) and `TorusDiameter` (of the
    /// tube), about the plane normal.
    Torus,
}

impl PrimitiveShape {
    /// The parameter roles, in creation order.
    #[must_use]
    pub const fn roles(self) -> &'static [&'static str] {
        match self {
            Self::Box => &["Length", "Width", "Height"],
            Self::Cylinder => &["Diameter", "Height"],
            Self::Sphere => &["Diameter"],
            Self::Torus => &["Diameter", "TorusDiameter"],
        }
    }
}

/// A straight edge between two planar faces, as a blend reads it: its ends, each
/// face's outward normal and a point inside each face (cm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlendEdge {
    /// The edge's start.
    pub start: [f64; 3],
    /// The edge's end.
    pub end: [f64; 3],
    /// The outward normals of the two faces.
    pub normals: [[f64; 3]; 2],
    /// A point inside each face, off the edge.
    pub inside: [[f64; 3]; 2],
}

/// What a tool body was built from, so a mirror can build its mirror image anew (a
/// reflected body comes out inside out).
#[derive(Clone, Debug)]
enum ToolSource {
    /// A profile swept along its plane's normal.
    Extrude {
        plane: SketchPlane,
        profile: SketchProfile,
        distance: f64,
    },
    /// A simple hole.
    Hole {
        point: [f64; 3],
        direction: [f64; 3],
        diameter: f64,
        depth: f64,
        tip: f64,
        sink: Option<(f64, f64)>,
    },
    /// A primitive.
    Primitive {
        shape: PrimitiveShape,
        plane: SketchPlane,
        values: Vec<f64>,
    },
    /// A blend's cut.
    Blend {
        edge: BlendEdge,
        size: f64,
        chamfer: bool,
    },
}

impl ToolSource {
    /// The tool body, and the padded body of an extrude.
    fn build(&self) -> Option<(BRepBody, Option<BRepBody>)> {
        match self {
            Self::Extrude {
                plane,
                profile,
                distance,
            } => {
                let body = extrude_body(plane, profile, *distance, 0.0)?;
                let pad = distance.abs() * 1e-4 + 1e-5;
                Some((body, extrude_body(plane, profile, *distance, pad)))
            }
            Self::Hole {
                point,
                direction,
                diameter,
                depth,
                tip,
                ..
            } => Some((
                hole_body(*point, *direction, *diameter, *depth, *tip)?,
                None,
            )),
            Self::Primitive {
                shape,
                plane,
                values,
            } => Some((primitive_body(*shape, plane, values)?, None)),
            Self::Blend {
                edge,
                size,
                chamfer,
            } => Some((blend_tool(edge, *size, *chamfer)?, None)),
        }
    }

    /// The source moved by `point` and `vector` maps; `improper` for a reflection, where
    /// a plane's axes swap (and the sketch coordinates with them) to keep it right-handed.
    fn mapped(
        &self,
        point: &dyn Fn([f64; 3]) -> [f64; 3],
        vector: &dyn Fn([f64; 3]) -> [f64; 3],
        improper: bool,
    ) -> Self {
        let plane_map = |p: &SketchPlane| {
            if improper {
                SketchPlane {
                    origin: point(p.origin),
                    x_axis: vector(p.y_axis),
                    y_axis: vector(p.x_axis),
                }
            } else {
                SketchPlane {
                    origin: point(p.origin),
                    x_axis: vector(p.x_axis),
                    y_axis: vector(p.y_axis),
                }
            }
        };
        let swap = |q: [f64; 2]| if improper { [q[1], q[0]] } else { q };
        let loop_map = |l: &ProfileLoop| match l {
            ProfileLoop::Polygon(ps) => ProfileLoop::Polygon(ps.iter().map(|q| swap(*q)).collect()),
            ProfileLoop::Circle { center, radius } => ProfileLoop::Circle {
                center: swap(*center),
                radius: *radius,
            },
            ProfileLoop::Spans(spans) => ProfileLoop::Spans(
                spans
                    .iter()
                    .map(|s| if improper { s.swapped() } else { s.clone() })
                    .collect(),
            ),
        };
        match self {
            Self::Extrude {
                plane,
                profile,
                distance,
            } => Self::Extrude {
                plane: plane_map(plane),
                profile: SketchProfile {
                    outer: loop_map(&profile.outer),
                    voids: profile.voids.iter().map(loop_map).collect(),
                },
                distance: *distance,
            },
            Self::Hole {
                point: p,
                direction,
                diameter,
                depth,
                tip,
                sink,
            } => Self::Hole {
                point: point(*p),
                direction: vector(*direction),
                diameter: *diameter,
                depth: *depth,
                tip: *tip,
                sink: *sink,
            },
            Self::Primitive {
                shape,
                plane,
                values,
            } => {
                let mut values = values.clone();
                // The box's length and width follow its swapped axes.
                if improper && *shape == PrimitiveShape::Box && values.len() >= 2 {
                    values.swap(0, 1);
                }
                Self::Primitive {
                    shape: *shape,
                    plane: plane_map(plane),
                    values,
                }
            }
            Self::Blend {
                edge,
                size,
                chamfer,
            } => Self::Blend {
                edge: BlendEdge {
                    start: point(edge.start),
                    end: point(edge.end),
                    normals: edge.normals.map(vector),
                    inside: edge.inside.map(point),
                },
                size: *size,
                chamfer: *chamfer,
            },
        }
    }
}

/// A tool body and how it combines.
#[derive(Clone, Debug)]
struct Tool {
    body: BRepBody,
    /// What it was built from.
    source: Option<ToolSource>,
    /// The same tool reaching a little past its ends, for faces the kernel cannot
    /// resolve where they coincide with a target's.
    padded: Option<BRepBody>,
    operation: BodyOperation,
}

/// The live feature inputs the body build reads, in timeline order: the geometry record
/// and the parameter values by role.
#[derive(Clone)]
pub(crate) struct LiveFeature<'a> {
    pub sheet_rules: Option<&'a str>,
    pub index: u64,
    pub geometry: &'a FeatureGeometry,
    pub parameters: Vec<(String, f64)>,
    /// The bodies it was given, by what made them.
    pub given: Option<&'a [Option<(u64, u32)>]>,
}

/// A sketch segment frozen in a derived model. Open lines carry an
/// explicit endpoint since there may be no next span.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct PathSegment {
    pub plane: SketchPlane,
    span: ProfileSpan,
    end: [f64; 2],
}

impl PathSegment {
    pub(crate) fn line_axis(&self) -> Option<([f64; 3], [f64; 3])> {
        let ProfileSpan::Line { start } = self.span else {
            return None;
        };
        let origin = self.plane.to_world(start);
        let end = self.plane.to_world(self.end);
        let direction = std::array::from_fn(|i| end[i] - origin[i]);
        exceeds(direction.iter().map(|v| v * v).sum(), 1e-24).then_some((origin, direction))
    }
    pub(crate) fn endpoints(&self) -> (Point3, Point3) {
        let at = |p| {
            let [x, y, z] = self.plane.to_world(p);
            Point3::new(x, y, z)
        };
        (at(self.span.start()), at(self.end))
    }
    pub(crate) fn curve(&self) -> Option<Curve3D> {
        span_curve(
            &self.plane,
            &[self.span.clone(), ProfileSpan::Line { start: self.end }],
            0,
            0.,
        )
    }
}

pub(crate) fn path_segment(
    g: &crate::sketch_geometry::SketchGeometry,
    i: usize,
) -> Option<PathSegment> {
    let cw_sketch::SketchEntity::Curve(c) = g.sketch.entity_by_id(*g.curves.get(i)?)? else {
        return None;
    };
    let (span, end) = match c.geometry() {
        CurveGeometry::Line(l) => {
            let (a, b) = (l.start(), l.end());
            (ProfileSpan::Line { start: [a.x, a.y] }, [b.x, b.y])
        }
        CurveGeometry::Arc(arc) => {
            let (span, (_, end)) =
                profile_span(c.geometry(), arc.start_angle(), arc.end_angle(), 1)?;
            (span, end)
        }
        CurveGeometry::Circle(circle) => {
            let p = circle.center();
            let v = circle.reference_vector();
            let span = ProfileSpan::Arc {
                center: [p.x, p.y],
                normal_up: circle.normal().z > 0.,
                reference: [v.x, v.y],
                radius: circle.radius(),
                from: 0.,
                to: std::f64::consts::TAU,
            };
            let end = span.start();
            (span, end)
        }
        _ => return None,
    };
    Some(PathSegment {
        plane: g.frame.into(),
        span,
        end,
    })
}

/// Independent source geometry in a derived component. Each layer uses its own
/// feature and sketch indices, including when deriving from another working model.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DerivedSolids {
    pub(crate) layers: Vec<SolidLayer>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(crate) struct SolidLayer {
    pub features: Vec<DerivedFeature>,
    pub sketches: std::collections::BTreeMap<u64, (SketchPlane, Vec<SketchProfile>)>,
    pub selected: Option<Vec<usize>>,
    #[serde(default)]
    pub paths: std::collections::BTreeMap<u64, Vec<PathSegment>>,
    #[serde(default)]
    pub drills: std::collections::BTreeMap<u64, DrillLocations>,
}

type DerivedFeature = (u64, FeatureGeometry, Vec<(String, f64)>);

impl DerivedSolids {
    pub(crate) fn build(&self) -> Vec<BRepBody> {
        let mut bodies = Vec::new();
        for layer in &self.layers {
            let features: Vec<_> = layer
                .features
                .iter()
                .map(|(index, geometry, parameters)| LiveFeature {
                    sheet_rules: None,
                    index: *index,
                    geometry,
                    parameters: parameters.clone(),
                    given: None,
                })
                .collect();
            let imported = imported_bodies(features.iter().map(|f| (f.index, f.geometry)));
            bodies = build_bodies(
                bodies,
                &features,
                &imported,
                &|i| layer.sketches.get(&i).cloned(),
                &|index, _| layer.paths.get(&index).cloned(),
                &|index, _, _| layer.drills.get(&index).cloned(),
                &mut Course::default(),
            );
            if let Some(indices) = &layer.selected {
                bodies = bodies
                    .into_iter()
                    .enumerate()
                    .filter_map(|(i, b)| indices.binary_search(&i).is_ok().then_some(b))
                    .collect();
            }
        }
        bodies
    }
}

/// Captured model-space hole centres and the forward sketch normal.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct DrillLocations {
    pub centers: Vec<[f64; 3]>,
    pub normal: [f64; 3],
    #[serde(default)]
    pub x_axis: [f64; 3],
}

type DrillLookup<'a> = dyn Fn(u64, u64, &[usize]) -> Option<DrillLocations> + 'a;
pub(crate) type PathLookup<'a> = dyn Fn(u64, &[(u64, usize)]) -> Option<Vec<PathSegment>> + 'a;

pub(crate) fn split_parts(
    target: &BRepBody,
    origin: [f64; 3],
    normal: [f64; 3],
) -> Option<[BRepBody; 2]> {
    let plane = SketchPlane::from_normal(origin, normal)?;
    // A slab on the plane's positive side, wider and deeper than the body.
    let bb = target.bounding_box();
    let reach = 2.0
        * ((bb.max.x - bb.min.x).powi(2)
            + (bb.max.y - bb.min.y).powi(2)
            + (bb.max.z - bb.min.z).powi(2))
        .sqrt()
        + 1.0;
    let centre = vec3([
        (bb.min.x + bb.max.x) / 2.0,
        (bb.min.y + bb.max.y) / 2.0,
        (bb.min.z + bb.max.z) / 2.0,
    ]);
    let n = vec3(plane.normal());
    let (x, y) = (vec3(plane.x_axis), vec3(plane.y_axis));
    let o = vec3(plane.origin);
    // The plane point nearest the body's centre.
    let foot = centre - n * (centre - o).dot(n);
    let corners = [
        foot - x * reach - y * reach,
        foot + x * reach - y * reach,
        foot + x * reach + y * reach,
        foot - x * reach + y * reach,
    ];
    let slab = prism(&corners, n, 0.0, reach)?;
    let manager = TemporaryBRepManager::get();
    let (mut above, mut below) = (target.clone(), target.clone());
    if manager
        .boolean_operation(
            Some(&mut above),
            Some(&slab),
            BooleanType::Intersection.to_raw(),
        )
        .is_err()
        || manager
            .boolean_operation(
                Some(&mut below),
                Some(&slab),
                BooleanType::Difference.to_raw(),
            )
            .is_err()
    {
        return None;
    }

    if above.faces().is_empty() || below.faces().is_empty() {
        return None;
    }
    Some([below, above])
}

fn repeat_solids(
    bodies: &mut Vec<BRepBody>,
    changes: &mut Vec<BodyChange>,
    selected: &[usize],
    layout: &BodyPattern,
    instances: &[Matrix4],
    suppressed: &[usize],
) {
    if instances.len().saturating_mul(selected.len()) > 10000
        || selected.iter().any(|&slot| slot >= bodies.len())
    {
        return;
    }
    let mut copies = Vec::new();
    let manager = TemporaryBRepManager::get();
    for (id, matrix) in instances.iter().enumerate().skip(1) {
        if suppressed.contains(&id) {
            continue;
        }
        for (seed, &slot) in selected.iter().enumerate() {
            let mut body = bodies[slot].clone();
            if let BodyPattern::Reflection {
                origin,
                normal,
                combine,
            } = layout
            {
                if manager
                    .mirror(&mut body, point3(*origin), vec3(*normal))
                    .is_err()
                {
                    return;
                }
                if *combine {
                    let mut joined = bodies[slot].clone();
                    if manager
                        .boolean_operation(
                            Some(&mut joined),
                            Some(&body),
                            BooleanType::Union.to_raw(),
                        )
                        .is_err()
                    {
                        return;
                    }
                    body = joined;
                }
            } else if manager.transform(Some(&mut body), Some(*matrix)).is_err() {
                return;
            }
            copies.push((slot, ((id - 1) * selected.len() + seed) as u32, body));
        }
    }
    for (slot, ordinal, b) in copies {
        if matches!(layout, BodyPattern::Reflection { combine: true, .. }) {
            changes.push(BodyChange::Modify(slot));
            bodies[slot] = b;
        } else {
            changes.push(BodyChange::Instance(bodies.len(), ordinal));
            bodies.push(b);
        }
    }
}

fn transform_slots(
    bodies: &mut Vec<BRepBody>,
    changes: &mut Vec<BodyChange>,
    selected: &[usize],
    matrix: &[f64; 16],
    copy: bool,
) {
    let Some(results) = selected
        .iter()
        .map(|&slot| crate::feature_bridge::transformed(bodies.get(slot)?, matrix))
        .collect::<Option<Vec<_>>>()
    else {
        return;
    };
    for (&slot, moved) in selected.iter().zip(results) {
        if copy {
            changes.push(BodyChange::Insert(bodies.len()));
            bodies.push(moved);
        } else {
            changes.push(BodyChange::Modify(slot));
            bodies[slot] = moved;
        }
    }
}

fn split_selected(
    bodies: &mut Vec<BRepBody>,
    changes: &mut Vec<BodyChange>,
    selected: &[usize],
    origin: [f64; 3],
    normal: [f64; 3],
) {
    let Some(parts) = selected
        .iter()
        .map(|&slot| Some((slot, split_parts(bodies.get(slot)?, origin, normal)?)))
        .collect::<Option<Vec<_>>>()
    else {
        return;
    };
    let mut prior = Vec::new();
    for (slot, halves) in parts {
        // Insert after the original while retaining selection order for body ordinals.
        let at = slot + prior.iter().filter(|&&old| old < slot).count();
        changes.push(BodyChange::Modify(at));
        changes.push(BodyChange::Insert(at + 1));
        bodies.splice(at..=at, halves);
        prior.push(slot);
    }
}

/// Component-local slots in the order the kernel changed them.
#[derive(Clone, Copy, Debug)]
pub(crate) enum BodyChange {
    /// Copy with an ordinal that survives suppression of its neighbours.
    Instance(usize, u32),
    Insert(usize),
    Remove(usize),
    Modify(usize),
    /// Body slot, side and index into the input sketch point list.
    BossPoint(usize, bool, usize),
}

pub(crate) type BodyChanges = std::collections::BTreeMap<u64, Vec<BodyChange>>;

/// A feature with the places among `ids` of the bodies it was given, and those places.
/// `None` when it names other bodies than were recorded.
fn placed(
    geometry: &FeatureGeometry,
    given: &[Option<(u64, u32)>],
    ids: &[(u64, u32)],
) -> Option<(FeatureGeometry, Vec<usize>)> {
    let mut out = geometry.clone();
    let slots = out.body_slots_mut();
    if slots.is_empty() || slots.len() != given.len() {
        return None;
    }
    let mut places = Vec::with_capacity(given.len());
    for (slot, body) in slots.into_iter().zip(given) {
        if let Some(body) = body {
            // One that is not there has no place.
            *slot = ids.iter().position(|id| id == body).unwrap_or(usize::MAX);
        }
        places.push(*slot);
    }
    Some((out, places))
}

/// Carries on what made each body, `ids`, through the changes of a feature. False when they
/// do not fit the bodies.
pub(crate) fn follow_changes(
    ids: &mut Vec<(u64, u32)>,
    feature: u64,
    changes: &[BodyChange],
) -> bool {
    let (mut fits, mut ordinal) = (true, 0);
    for edit in changes {
        match *edit {
            BodyChange::Insert(slot) | BodyChange::Instance(slot, _) if slot <= ids.len() => {
                let output = if let BodyChange::Instance(_, i) = *edit {
                    i
                } else {
                    ordinal
                };
                ids.insert(slot, (feature, output));
                ordinal += 1;
            }
            BodyChange::Remove(slot) if slot < ids.len() => {
                ids.remove(slot);
            }
            BodyChange::Modify(_) | BodyChange::BossPoint(..) => {}
            _ => fits = false,
        }
    }
    fits
}

/// What is followed while the bodies of a component are built.
#[derive(Debug, Default)]
pub(crate) struct Course {
    /// What each feature did to the bodies.
    pub changes: BodyChanges,
    /// What made each body there is: before the first feature, then before the last one.
    pub ids: Vec<(u64, u32)>,
    /// The places of the bodies of each feature that has them recorded.
    pub places: std::collections::BTreeMap<u64, Vec<usize>>,
}

/// Builds the solid bodies of the live timeline. A feature whose geometry does not build
/// (a profile that no longer exists, a solid operation the kernel refuses) is skipped.
pub(crate) fn build_bodies<'a>(
    mut bodies: Vec<BRepBody>,
    features: &[LiveFeature<'a>],
    imported: &std::collections::BTreeMap<u64, BRepBody>,
    sketch: &dyn Fn(u64) -> Option<(SketchPlane, Vec<SketchProfile>)>,
    path_inputs: &PathLookup<'_>,
    drill_inputs: &DrillLookup<'_>,
    course: &mut Course,
) -> Vec<BRepBody> {
    // A rip can leave several live panels with the same timeline id.
    let mut sheets = Vec::<(u64, usize, crate::sheet_metal::Folded)>::new();
    let mut tools: Vec<(u64, Tool)> = Vec::new();
    let Course {
        changes: history,
        ids,
        places,
    } = course;
    let mut known = ids.len() == bodies.len();
    for (n, f) in features.iter().enumerate() {
        if let Some(prior) = n.checked_sub(1).map(|p| features[p].index)
            && let Some(changes) = history.get(&prior)
        {
            known &= follow_changes(ids, prior, changes);
        }
        // The feature with its bodies where they are now.
        let moved = f.given.filter(|_| known && ids.len() == bodies.len());
        let moved = moved.and_then(|given| placed(f.geometry, given, ids));
        if let Some((_, now)) = &moved {
            places.insert(f.index, now.clone());
        }
        let geometry = moved.as_ref().map_or(f.geometry, |m| &m.0);
        let changes = history.entry(f.index).or_default();
        match geometry {
            FeatureGeometry::BaseFlange { .. }
            | FeatureGeometry::ContourFlange { .. }
            | FeatureGeometry::LoftedFlange { .. } => {
                let Ok(sheet) = crate::sheet_metal::Folded::start(
                    geometry,
                    f.sheet_rules,
                    sketch,
                    &f.parameters,
                    path_inputs,
                ) else {
                    continue;
                };
                let slot = bodies.len();
                let Some(shape) = sheet.shape() else { continue };
                changes.push(BodyChange::Insert(slot));
                bodies.push(shape);
                sheets.push((f.index, slot, sheet));
            }
            FeatureGeometry::JoinBend {
                source,
                body,
                other,
                mate,
                edges,
            } => {
                if body == mate {
                    continue;
                }
                let find = |parent: u64, slot: usize| {
                    sheets
                        .iter()
                        .position(|(index, at, _)| (*index, *at) == (parent, slot))
                };
                let (Some(first), Some(second)) = (find(*source, *body), find(*other, *mate))
                else {
                    continue;
                };
                let Ok(sheet) = sheets[first]
                    .2
                    .join(&sheets[second].2, *edges, &f.parameters)
                else {
                    continue;
                };
                let Some(shape) = sheet.shape() else {
                    continue;
                };
                bodies[*body] = shape;
                changes.push(BodyChange::Modify(*body));
                bodies.remove(*mate);
                changes.push(BodyChange::Remove(*mate));
                sheets.swap_remove(first.max(second));
                sheets.swap_remove(first.min(second));
                let kept = *body - usize::from(mate < body);
                sheets.push((f.index, kept, sheet));
            }
            step @ (FeatureGeometry::DetailedFlange { source, body, .. }
            | FeatureGeometry::EdgeFlange { source, body, .. }
            | FeatureGeometry::Hem { source, body, .. }
            | FeatureGeometry::SheetBend { source, body, .. }
            | FeatureGeometry::Unfold { source, body, .. }
            | FeatureGeometry::Refold { source, body }
            | FeatureGeometry::SheetCorners { source, body, .. }
            | FeatureGeometry::CornerClosure { source, body, .. }
            | FeatureGeometry::SheetRip { source, body, .. }) => {
                let Some(pos) = sheets
                    .iter()
                    .position(|(id, slot, _)| *id == *source && slot == body)
                else {
                    continue;
                };
                let (_, slot, mut sheet) = sheets.swap_remove(pos);
                let Ok(extra) = sheet.apply(step, &f.parameters, path_inputs) else {
                    continue;
                };
                let Some(shape) = sheet.shape() else {
                    continue;
                };
                let Some(parts) = extra
                    .into_iter()
                    .map(|part| Some((part.shape()?, part)))
                    .collect::<Option<Vec<_>>>()
                else {
                    continue;
                };
                bodies[slot] = shape;
                changes.push(BodyChange::Modify(slot));
                sheets.push((f.index, slot, sheet));
                for (solid, panel) in parts {
                    let next = bodies.len();
                    changes.push(BodyChange::Insert(next));
                    bodies.push(solid);
                    sheets.push((f.index, next, panel));
                }
            }
            FeatureGeometry::Form(stored) => {
                if let Ok(collection) = crate::forms::load_form(f.index, stored)
                    && let Some(solids) = collection
                        .bodies()
                        .iter()
                        .map(|b| b.cage().limit_brep().ok())
                        .collect::<Option<Vec<_>>>()
                {
                    changes.extend(
                        (bodies.len()..bodies.len() + solids.len()).map(BodyChange::Insert),
                    );
                    bodies.extend(solids);
                }
            }
            FeatureGeometry::ImportedBody(_) => {
                if let Some(body) = imported.get(&f.index) {
                    changes.push(BodyChange::Insert(bodies.len()));
                    bodies.push(body.clone());
                }
            }
            FeatureGeometry::ImportedCombine { .. } => {}
            FeatureGeometry::Extrude {
                sketch: s,
                profile,
                operation,
            } => {
                let Some(distance) = role(&f.parameters, "AlongDistance") else {
                    continue;
                };
                let Some((plane, profiles)) = sketch(*s) else {
                    continue;
                };
                let Some(profile) = profiles.into_iter().nth(*profile) else {
                    continue;
                };
                let Some(body) = extrude_body(&plane, &profile, distance, 0.0) else {
                    continue;
                };
                let pad = distance.abs() * 1e-4 + 1e-5;
                let tool = Tool {
                    body,
                    padded: extrude_body(&plane, &profile, distance, pad),
                    operation: *operation,
                    source: Some(ToolSource::Extrude {
                        plane,
                        profile,
                        distance,
                    }),
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::Boss {
                sketch,
                points,
                reverse,
            }
            | FeatureGeometry::SelectedBoss {
                sketch,
                points,
                reverse,
                ..
            } => {
                let candidates = match geometry {
                    FeatureGeometry::SelectedBoss { bodies, .. } => Some(bodies.as_slice()),
                    _ => None,
                };
                if let Some(locations) = drill_inputs(f.index, *sketch, points)
                    && let Some(parts) = crate::plastics::bosses(
                        &locations,
                        *reverse,
                        &f.parameters,
                        &mut bodies,
                        candidates,
                    )
                {
                    let mut touched = std::collections::BTreeSet::new();
                    for part in parts {
                        touched.insert(part.participant);
                        for index in part.positions {
                            changes.push(BodyChange::BossPoint(
                                part.participant,
                                part.is_geometry_opposite,
                                index,
                            ));
                        }
                    }
                    changes.extend(touched.into_iter().map(BodyChange::Modify));
                }
            }
            FeatureGeometry::SnapFit {
                body,
                sketch,
                points,
                style,
                reverse,
            } => {
                if let Some(locations) = drill_inputs(f.index, *sketch, points)
                    && let Some(stock) = bodies.get(*body)
                    && let Some(shape) = style.form(stock, &locations, *reverse, &f.parameters)
                {
                    bodies[*body] = shape;
                    changes.push(BodyChange::Modify(*body));
                }
            }
            FeatureGeometry::Rest {
                sketch: key,
                profile,
                body,
            } => {
                if let Some((plane, profiles)) = sketch(*key)
                    && let Some(region) = profiles.get(*profile)
                    && let Some(stock) = bodies.get(*body)
                    && let Some(result) =
                        crate::plastics::platform(stock, &plane, region, &f.parameters)
                {
                    bodies[*body] = result;
                    changes.push(BodyChange::Modify(*body));
                }
            }
            FeatureGeometry::Lip {
                body,
                path,
                groove,
                reverse,
            } => {
                if let Some(chain) = path_inputs(f.index, path)
                    && let Some(stock) = bodies.get(*body)
                    && let Some(result) =
                        crate::plastics::rim(stock, &chain, *groove, *reverse, &f.parameters)
                {
                    bodies[*body] = result;
                    changes.push(BodyChange::Modify(*body));
                }
            }
            FeatureGeometry::SketchHoles {
                sketch,
                points,
                reverse,
                through,
            } => {
                let Some(locations) = drill_inputs(f.index, *sketch, points) else {
                    continue;
                };
                let Some(diameter) = role(&f.parameters, "HoleDiameter") else {
                    continue;
                };
                let angle = role(&f.parameters, "TipAngle").unwrap_or(std::f64::consts::PI);
                let seat = role(&f.parameters, "CBDiameter")
                    .zip(role(&f.parameters, "CBDepth"))
                    .map(|(d, h)| DrillSeat::Flat(d, h))
                    .or_else(|| {
                        role(&f.parameters, "CSDiameter")
                            .zip(role(&f.parameters, "CSAngle"))
                            .map(|(d, a)| DrillSeat::Conical(d, a))
                    });
                if let Some((cutters, edits)) = locations.cut(
                    &mut bodies,
                    *reverse,
                    diameter,
                    if *through {
                        None
                    } else {
                        let Some(depth) = role(&f.parameters, "HoleDepth") else {
                            continue;
                        };
                        Some(depth)
                    },
                    angle,
                    seat,
                ) {
                    changes.extend(edits);
                    tools.extend(cutters.into_iter().map(|tool| (f.index, tool)));
                }
            }
            FeatureGeometry::Hole {
                point,
                direction,
                face,
            } => {
                let (Some(diameter), Some(depth)) = (
                    role(&f.parameters, "HoleDiameter"),
                    role(&f.parameters, "HoleDepth"),
                ) else {
                    continue;
                };
                let tip = role(&f.parameters, "TipAngle").unwrap_or(std::f64::consts::PI);
                // The hole starts on its face as the face is now.
                let (point, direction) = face
                    .and_then(|(body, face)| face_plane(bodies.get(body)?, face))
                    .map(|plane| drill_on(&plane, *point))
                    .unwrap_or((*point, *direction));
                let Some(tool) = make_drill(point, direction, diameter, depth, tip) else {
                    continue;
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::Primitive {
                shape,
                plane,
                operation,
            } => {
                let values: Option<Vec<f64>> = shape
                    .roles()
                    .iter()
                    .map(|r| role(&f.parameters, r))
                    .collect();
                let Some(values) = values else {
                    continue;
                };
                let Some(body) = primitive_body(*shape, plane, &values) else {
                    continue;
                };
                let tool = Tool {
                    body,
                    padded: None,
                    operation: *operation,
                    source: Some(ToolSource::Primitive {
                        shape: *shape,
                        plane: *plane,
                        values,
                    }),
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::SolidBlend { chamfer, groups } => {
                let name = if *chamfer { "Distance" } else { "Radius" };
                let dimensions: Vec<_> = f
                    .parameters
                    .iter()
                    .filter_map(|(r, v)| (r == name).then_some(*v))
                    .collect();
                if let Some(edits) = stage_blends(&bodies, groups, &dimensions, *chamfer) {
                    for (slot, solid) in edits {
                        bodies[slot] = solid;
                        changes.push(BodyChange::Modify(slot));
                    }
                }
            }
            FeatureGeometry::SolidShell {
                body,
                openings,
                chain,
            } => {
                let inner = role(&f.parameters, "InsideThickness").unwrap_or(0.);
                let outer = role(&f.parameters, "OutsideThickness").unwrap_or(0.);
                if let Some(target) = bodies.get(*body)
                    && let Some(shell) =
                        crate::feature_bridge::shell_slots(target, openings, inner, outer, *chain)
                {
                    bodies[*body] = shell;
                    changes.push(BodyChange::Modify(*body));
                }
            }
            FeatureGeometry::EdgeBlend { chamfer, edges } => {
                let value = if *chamfer {
                    role(&f.parameters, "Distance")
                } else {
                    role(&f.parameters, "Radius")
                };
                let Some(value) = value else {
                    continue;
                };
                for edge in edges {
                    let Some(body) = blend_tool(edge, value, *chamfer) else {
                        continue;
                    };
                    let tool = Tool {
                        body,
                        padded: None,
                        operation: BodyOperation::Cut,
                        source: Some(ToolSource::Blend {
                            edge: *edge,
                            size: value,
                            chamfer: *chamfer,
                        }),
                    };
                    apply_tool(&mut bodies, &tool, changes);
                    tools.push((f.index, tool));
                }
            }
            FeatureGeometry::AlongPath {
                path,
                section,
                operation,
            } => {
                let Some(curves) = path_inputs(f.index, path) else {
                    continue;
                };
                let region = match section {
                    PathSection::Profile(key, index) => {
                        sketch(*key).and_then(|(plane, profiles)| {
                            Some((plane, profiles.into_iter().nth(*index)?))
                        })
                    }
                    PathSection::Pipe(..) => None,
                };
                let Some(body) = crate::feature_bridge::path_body(
                    &curves,
                    section,
                    region.as_ref(),
                    &f.parameters,
                ) else {
                    continue;
                };
                let tool = Tool {
                    body,
                    padded: None,
                    operation: *operation,
                    source: None,
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::Loft {
                sections,
                operation,
            } => {
                let Some(profiles) = sections
                    .iter()
                    .map(|&(index, k)| {
                        let (plane, profiles) = sketch(index)?;
                        Some((plane, profiles.into_iter().nth(k)?))
                    })
                    .collect::<Option<Vec<_>>>()
                else {
                    continue;
                };
                let Some(body) = crate::feature_bridge::loft_body(&profiles) else {
                    continue;
                };
                let tool = Tool {
                    body,
                    padded: None,
                    operation: *operation,
                    source: None,
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::Revolve {
                sketch: s,
                profile,
                origin,
                axis,
                line,
                operation,
            } => {
                let Some(angle) = role(&f.parameters, "AlongAngle") else {
                    continue;
                };
                let Some((plane, profiles)) = sketch(*s) else {
                    continue;
                };
                let Some(profile) = profiles.into_iter().nth(*profile) else {
                    continue;
                };
                let (origin, axis) = if let Some(reference) = line {
                    let Some(z) = path_inputs(f.index, std::slice::from_ref(reference))
                        .and_then(|list| list.first()?.line_axis())
                    else {
                        continue;
                    };
                    z
                } else {
                    (*origin, *axis)
                };
                let against = role(&f.parameters, "AgainstAngle");
                let Some(body) = crate::feature_bridge::revolve_body(
                    &plane, &profile, origin, axis, angle, against,
                ) else {
                    continue;
                };
                let tool = Tool {
                    body,
                    padded: None,
                    operation: *operation,
                    source: None,
                };
                apply_tool(&mut bodies, &tool, changes);
                tools.push((f.index, tool));
            }
            FeatureGeometry::Shell { body, open } => {
                let Some(t) = role(&f.parameters, "InsideThickness") else {
                    continue;
                };
                let Some(target) = bodies.get(*body) else {
                    continue;
                };
                if let Some(mut out) = crate::feature_bridge::shell_bodies(target, open, t)
                    && !out.is_empty()
                {
                    let first = out.remove(0);
                    changes.push(BodyChange::Modify(*body));
                    bodies[*body] = first;
                    changes
                        .extend((bodies.len()..bodies.len() + out.len()).map(BodyChange::Insert));
                    bodies.extend(out);
                }
            }
            FeatureGeometry::BodyPattern {
                bodies: which,
                layout,
                suppressed,
                ..
            } => {
                if let Some(instances) = layout.placements(&f.parameters) {
                    repeat_solids(&mut bodies, changes, which, layout, &instances, suppressed);
                }
            }
            FeatureGeometry::MoveBodies {
                bodies: which,
                matrix,
                copy,
            } => {
                transform_slots(&mut bodies, changes, which, matrix, *copy);
            }
            FeatureGeometry::TranslateBodies { bodies: which, .. } => {
                let (Some(x), Some(y), Some(z)) = (
                    role(&f.parameters, "TranslateX"),
                    role(&f.parameters, "TranslateY"),
                    role(&f.parameters, "TranslateZ"),
                ) else {
                    continue;
                };
                let m = Matrix4::from_translation(Vector3::new(x, y, z));
                transform_slots(&mut bodies, changes, which, &m.as_array(), false);
            }
            FeatureGeometry::AxisMove {
                bodies: which,
                origin,
                axis,
                line,
                rotate,
            } => {
                let (o, dir) = if let Some(ref_id) = line {
                    let Some(line) = path_inputs(f.index, &[*ref_id])
                        .and_then(|segments| segments.first()?.line_axis())
                    else {
                        continue;
                    };
                    line
                } else {
                    (*origin, *axis)
                };
                let Some(amount) = role(
                    &f.parameters,
                    if *rotate {
                        "RotateAngle"
                    } else {
                        "TranslateDistance"
                    },
                ) else {
                    continue;
                };
                let dir = vec3(dir);
                if !exceeds(dir.length(), 1e-12) {
                    continue;
                }
                let unit = dir * (1. / dir.length());
                let m = if *rotate {
                    Matrix4::rotation(amount, unit, point3(o))
                } else {
                    Matrix4::from_translation(unit * amount)
                };
                transform_slots(&mut bodies, changes, which, &m.as_array(), false);
            }
            FeatureGeometry::ScaleBodies { bodies: which, .. }
            | FeatureGeometry::ScaleAtPoint { bodies: which, .. } => {
                let origin = match geometry {
                    FeatureGeometry::ScaleBodies { origin, .. } => *origin,
                    FeatureGeometry::ScaleAtPoint { sketch, point, .. } => {
                        let Some(p) = drill_inputs(f.index, *sketch, &[*point])
                            .and_then(|v| v.centers.first().copied())
                        else {
                            continue;
                        };
                        p
                    }
                    _ => unreachable!(),
                };
                let matrix = if let Some(factor) = role(&f.parameters, "ScaleFactor") {
                    if factor <= 0. {
                        continue;
                    }
                    crate::feature_bridge::scale_matrix(origin, factor)
                } else {
                    let mut matrix = Matrix4::IDENTITY.as_array();
                    for (i, name) in ["ScaleX", "ScaleY", "ScaleZ"].iter().enumerate() {
                        let factor = role(&f.parameters, name).unwrap_or(0.);
                        matrix[i * 5] = factor;
                        matrix[i * 4 + 3] = origin[i] * (1. - factor);
                    }
                    matrix
                };
                if [0, 5, 10].iter().all(|&i| matrix[i] > 0.) {
                    transform_slots(&mut bodies, changes, which, &matrix, false);
                }
            }
            FeatureGeometry::RemoveBodies { bodies: which } => {
                let mut gone: Vec<usize> = which.clone();
                gone.sort_unstable();
                gone.dedup();
                for b in gone.into_iter().rev() {
                    if b < bodies.len() {
                        changes.push(BodyChange::Remove(b));
                        bodies.remove(b);
                    }
                }
            }
            FeatureGeometry::SplitBody {
                body,
                origin,
                normal,
            } => {
                split_selected(&mut bodies, changes, &[*body], *origin, *normal);
            }
            FeatureGeometry::PlaneSplit {
                bodies: selected,
                origin,
                normal,
                ..
            } => {
                split_selected(&mut bodies, changes, selected, *origin, *normal);
            }
            FeatureGeometry::Mirror {
                features: inputs,
                origin,
                normal,
            } => {
                let n = vec3(*normal);
                let l = n.length();
                if !exceeds(l, 1e-12) {
                    continue;
                }
                let n = n * (1.0 / l);
                let d = vec3(*origin).dot(n);
                let sources: Vec<Tool> = inputs
                    .iter()
                    .flat_map(|i| {
                        tools
                            .iter()
                            .filter(move |(k, _)| k == i)
                            .map(|(_, t)| t.clone())
                    })
                    .collect();
                let mut added = Vec::new();
                for source in &sources {
                    let Some(from) = &source.source else {
                        continue;
                    };
                    let point = |p: [f64; 3]| {
                        let k = vec3(p).dot(n) - d;
                        [
                            p[0] - 2.0 * k * n.x,
                            p[1] - 2.0 * k * n.y,
                            p[2] - 2.0 * k * n.z,
                        ]
                    };
                    let vector = |v: [f64; 3]| {
                        let k = vec3(v).dot(n);
                        [
                            v[0] - 2.0 * k * n.x,
                            v[1] - 2.0 * k * n.y,
                            v[2] - 2.0 * k * n.z,
                        ]
                    };
                    let image = from.mapped(&point, &vector, true);
                    let Some((body, padded)) = image.build() else {
                        continue;
                    };
                    let tool = Tool {
                        body,
                        padded,
                        operation: source.operation,
                        source: Some(image),
                    };
                    apply_tool(&mut bodies, &tool, changes);
                    added.push(tool);
                }
                for tool in added {
                    tools.push((f.index, tool));
                }
            }
            FeatureGeometry::Combine {
                target,
                tools: with,
                operation,
                keep_tools,
            } => {
                let kind = match operation {
                    BodyOperation::Cut => BooleanType::Difference,
                    BodyOperation::Intersect => BooleanType::Intersection,
                    _ => BooleanType::Union,
                };
                let Some(mut result) = bodies.get(*target).cloned() else {
                    continue;
                };
                let mut ok = true;
                for t in with {
                    let Some(tool) = bodies.get(*t).filter(|_| t != target) else {
                        ok = false;
                        break;
                    };
                    if TemporaryBRepManager::get()
                        .boolean_operation(Some(&mut result), Some(tool), kind.to_raw())
                        .is_err()
                    {
                        ok = false;
                        break;
                    }
                }
                if !ok {
                    continue;
                }
                changes.push(BodyChange::Modify(*target));
                bodies[*target] = result;
                if !keep_tools {
                    let mut gone: Vec<usize> = with.clone();
                    gone.sort_unstable();
                    gone.dedup();
                    for t in gone.into_iter().rev() {
                        if t < bodies.len() {
                            changes.push(BodyChange::Remove(t));
                            bodies.remove(t);
                        }
                    }
                }
                for slot in (0..bodies.len()).rev() {
                    if bodies[slot].faces().is_empty() {
                        changes.push(BodyChange::Remove(slot));
                        bodies.remove(slot);
                    }
                }
            }
            FeatureGeometry::RectangularPattern {
                features: inputs,
                directions,
            } => {
                let count = |r: &str| {
                    role(&f.parameters, r)
                        .map(f64::round)
                        .filter(|c| *c >= 1.0 && *c <= 10_000.0)
                };
                let (Some(nu), Some(du)) = (
                    count("countU"),
                    role(&f.parameters, "uSpaceDistance")
                        .or_else(|| role(&f.parameters, "distanceU")),
                ) else {
                    continue;
                };
                let nv = count("CountV").or_else(|| count("countV")).unwrap_or(1.0);
                let dv = role(&f.parameters, "vSpaceDistance")
                    .or_else(|| role(&f.parameters, "distanceV"))
                    .unwrap_or(0.0);
                let unit = |v: [f64; 3]| {
                    let v = vec3(v);
                    let l = v.length();
                    if exceeds(l, 1e-12) {
                        v * (1.0 / l)
                    } else {
                        v * 0.0
                    }
                };
                let (u, v) = (unit(directions[0]), unit(directions[1]));
                // The copies spread over the whole distance (the extent).
                let step = |d: f64, n: f64| if n > 1.5 { d / (n - 1.0) } else { 0.0 };
                let (su, sv) = (step(du, nu), step(dv, nv));
                let sources: Vec<Tool> = inputs
                    .iter()
                    .flat_map(|i| {
                        tools
                            .iter()
                            .filter(move |(k, _)| k == i)
                            .map(|(_, t)| t.clone())
                    })
                    .collect();
                let mut added = Vec::new();
                for i in 0..nu as usize {
                    for j in 0..nv as usize {
                        if i == 0 && j == 0 {
                            continue;
                        }
                        let offset = u * (su * i as f64) + v * (sv * j as f64);
                        let matrix = Matrix4::from_translation(offset);
                        for source in &sources {
                            let shift = |b: &BRepBody| {
                                let mut b = b.clone();
                                TemporaryBRepManager::get()
                                    .transform(Some(&mut b), Some(matrix))
                                    .ok()
                                    .map(|_| b)
                            };
                            let Some(body) = shift(&source.body) else {
                                continue;
                            };
                            let tool = Tool {
                                body,
                                padded: source.padded.as_ref().and_then(shift),
                                operation: source.operation,
                                source: source.source.as_ref().map(|s| {
                                    s.mapped(
                                        &|p| [p[0] + offset.x, p[1] + offset.y, p[2] + offset.z],
                                        &|v| v,
                                        false,
                                    )
                                }),
                            };
                            apply_tool(&mut bodies, &tool, changes);
                            added.push(tool);
                        }
                    }
                }
                for tool in added {
                    tools.push((f.index, tool));
                }
            }
            FeatureGeometry::CircularPattern {
                features: inputs,
                origin,
                axis,
            } => {
                let (Some(count), Some(angle)) = (
                    role(&f.parameters, "countU"),
                    role(&f.parameters, "TotalAngle"),
                ) else {
                    continue;
                };
                let count = count.round();
                if !exceeds(count, 1.5) || count > 10_000.0 {
                    continue;
                }
                let count = count as usize;
                // A full turn spreads the copies evenly without repeating the first;
                // a partial angle puts the last copy at its end.
                let full = (angle.abs() - std::f64::consts::TAU).abs() < 1e-9;
                let step = if full {
                    angle / count as f64
                } else {
                    angle / (count - 1) as f64
                };
                let axis_v = vec3(*axis);
                if !exceeds(axis_v.length(), 1e-12) {
                    continue;
                }
                let sources: Vec<Tool> = inputs
                    .iter()
                    .flat_map(|i| {
                        tools
                            .iter()
                            .filter(move |(k, _)| k == i)
                            .map(|(_, t)| t.clone())
                    })
                    .collect();
                let mut added = Vec::new();
                for k in 1..count {
                    let matrix = Matrix4::rotation(step * k as f64, axis_v, point3(*origin));
                    for source in &sources {
                        let turn = |b: &BRepBody| {
                            let mut b = b.clone();
                            TemporaryBRepManager::get()
                                .transform(Some(&mut b), Some(matrix))
                                .ok()
                                .map(|_| b)
                        };
                        let Some(body) = turn(&source.body) else {
                            continue;
                        };
                        let tool = Tool {
                            body,
                            padded: source.padded.as_ref().and_then(turn),
                            operation: source.operation,
                            source: source.source.as_ref().map(|s| {
                                let pt = |p: [f64; 3]| {
                                    let q = point3(p).transformed(&matrix);
                                    [q.x, q.y, q.z]
                                };
                                let vc = |v: [f64; 3]| {
                                    let w = matrix.transform_vector(vec3(v));
                                    [w.x, w.y, w.z]
                                };
                                s.mapped(&pt, &vc, false)
                            }),
                        };
                        apply_tool(&mut bodies, &tool, changes);
                        added.push(tool);
                    }
                }
                for tool in added {
                    tools.push((f.index, tool));
                }
            }
        }
        // Features that remove, split or reshape a blank terminate its
        // bend history. Never transfer a flange to a different solid.
        if !sheets.is_empty() {
            for change in changes.iter() {
                sheets.retain_mut(|(id, slot, _)| {
                    *id == f.index
                        || match *change {
                            BodyChange::Modify(at) => at != *slot,
                            BodyChange::Remove(at) if at == *slot => false,
                            BodyChange::Remove(at) if at < *slot => {
                                *slot -= 1;
                                true
                            }
                            BodyChange::Insert(at) | BodyChange::Instance(at, _) if at <= *slot => {
                                *slot += 1;
                                true
                            }
                            _ => true,
                        }
                });
            }
        }
    }
    bodies
}

/// The value of a parameter role.
fn role(parameters: &[(String, f64)], role: &str) -> Option<f64> {
    parameters
        .iter()
        .find(|(r, _)| r == role)
        .map(|(_, v)| *v)
        .filter(|v| v.is_finite())
}

/// Combines a tool with the bodies: a new body is added; join, cut and intersect act on
/// every body whose box meets the tool's (a join that meets none adds the tool).
fn apply_tool(bodies: &mut Vec<BRepBody>, tool: &Tool, changes: &mut Vec<BodyChange>) {
    let manager = TemporaryBRepManager::get();
    let kind = match tool.operation {
        BodyOperation::NewBody => {
            changes.push(BodyChange::Insert(bodies.len()));
            bodies.push(tool.body.clone());
            return;
        }
        BodyOperation::Join => BooleanType::Union,
        BodyOperation::Cut => BooleanType::Difference,
        BodyOperation::Intersect => BooleanType::Intersection,
    };
    let mut touched = false;
    let mut k = 0;
    while k < bodies.len() {
        if !boxes_meet(&bodies[k], &tool.body) {
            if tool.operation == BodyOperation::Intersect {
                changes.push(BodyChange::Remove(k));
                bodies.remove(k);
                continue;
            }
            k += 1;
            continue;
        }
        touched = true;
        // A cut or intersect reaches a little past its ends first: faces that coincide
        // with the target's are what the kernel resolves least well, and the cut reads
        // the same.
        let order: Vec<&BRepBody> = match (&tool.padded, tool.operation) {
            (Some(p), BodyOperation::Cut | BodyOperation::Intersect) => vec![p, &tool.body],
            (Some(p), _) => vec![&tool.body, p],
            (None, _) => vec![&tool.body],
        };
        let mut target = bodies[k].clone();
        let mut done = false;
        for candidate in order {
            target = bodies[k].clone();
            if manager
                .boolean_operation(Some(&mut target), Some(candidate), kind.to_raw())
                .is_ok()
                && finish_drill(&mut target, tool).is_some()
            {
                done = true;
                break;
            }
        }
        if done {
            if target.faces().is_empty() {
                changes.push(BodyChange::Remove(k));
                bodies.remove(k);
                continue;
            }
            changes.push(BodyChange::Modify(k));
            bodies[k] = target;
        }
        k += 1;
    }
    if tool.operation == BodyOperation::Join && !touched {
        changes.push(BodyChange::Insert(bodies.len()));
        bodies.push(tool.body.clone());
    }
    // Joined bodies that now overlap merge into one.
    if tool.operation == BodyOperation::Join {
        let mut i = 0;
        while i < bodies.len() {
            let mut j = i + 1;
            while j < bodies.len() {
                if boxes_meet(&bodies[i], &bodies[j]) {
                    let other = bodies[j].clone();
                    let mut target = bodies[i].clone();
                    if manager
                        .boolean_operation(Some(&mut target), Some(&other), kind.to_raw())
                        .is_ok()
                        && target.shells().len() == 1
                    {
                        changes.push(BodyChange::Modify(i));
                        bodies[i] = target;
                        changes.push(BodyChange::Remove(j));
                        bodies.remove(j);
                        continue;
                    }
                }
                j += 1;
            }
            i += 1;
        }
    }
}

/// Whether two bodies' boxes overlap (touching counts).
pub(crate) fn boxes_meet(a: &BRepBody, b: &BRepBody) -> bool {
    let (a, b) = (a.bounding_box(), b.bounding_box());
    const TOL: f64 = 1e-7;
    a.min.x <= b.max.x + TOL
        && b.min.x <= a.max.x + TOL
        && a.min.y <= b.max.y + TOL
        && b.min.y <= a.max.y + TOL
        && a.min.z <= b.max.z + TOL
        && b.min.z <= a.max.z + TOL
}

/// The solid an extrude of a profile sweeps, reaching `pad` past both ends: the outer
/// loop's prism or cylinder less the void loops'.
fn extrude_body(
    plane: &SketchPlane,
    profile: &SketchProfile,
    distance: f64,
    pad: f64,
) -> Option<BRepBody> {
    if !exceeds(distance.abs(), 1e-9) {
        return None;
    }
    let (start, end) = if distance > 0.0 {
        (-pad, distance + pad)
    } else {
        (distance - pad, pad)
    };
    let mut body = loop_solid(plane, &profile.outer, start, end)?;
    for void in &profile.voids {
        // The void is extruded a little past both ends so the cut is clean.
        let pad = (end - start) * 1e-3 + 1e-4;
        if let Some(tool) = loop_solid(plane, void, start - pad, end + pad) {
            let mut target = body.clone();
            if TemporaryBRepManager::get()
                .boolean_operation(
                    Some(&mut target),
                    Some(&tool),
                    BooleanType::Difference.to_raw(),
                )
                .is_ok()
            {
                body = target;
            }
        }
    }
    Some(body)
}

/// The solid of one loop swept from `start` to `end` along the plane normal.
fn loop_solid(plane: &SketchPlane, shape: &ProfileLoop, start: f64, end: f64) -> Option<BRepBody> {
    let n = vec3(plane.normal());
    match shape {
        ProfileLoop::Circle { center, radius } => {
            let c = vec3(plane.to_world(*center));
            TemporaryBRepManager::get()
                .create_cylinder_or_cone(
                    point3v(c + n * start),
                    *radius,
                    point3v(c + n * end),
                    *radius,
                )
                .ok()
        }
        ProfileLoop::Polygon(points) => {
            let mut pts: Vec<[f64; 2]> = points.clone();
            // The polygon runs counter-clockwise about the normal.
            if signed_area(&pts) < 0.0 {
                pts.reverse();
            }
            let world: Vec<Vector3> = pts.iter().map(|p| vec3(plane.to_world(*p))).collect();
            prism(&world, n, start, end)
        }
        ProfileLoop::Spans(spans) => {
            // The loop runs anticlockwise about the normal.
            let spans = if signed_area(&shape.points()) < 0.0 {
                reversed_spans(spans)
            } else {
                spans.clone()
            };
            curved_prism(plane, &spans, start, end)
        }
    }
}

/// The exact contour in winding order, with the material to the left.
pub(crate) fn revolve_curves(
    plane: &SketchPlane,
    profile: &ProfileLoop,
    void: bool,
) -> Option<Vec<Curve3D>> {
    let ProfileLoop::Spans(spans) = profile else {
        return Some(Vec::new());
    };
    let reversed;
    let spans = if (signed_area(&profile.points()) < 0.) != void {
        reversed = reversed_spans(spans);
        &reversed
    } else {
        spans
    };
    (0..spans.len())
        .map(|i| span_curve(plane, spans, i, 0.))
        .collect()
}

fn span_curve(plane: &SketchPlane, spans: &[ProfileSpan], i: usize, h: f64) -> Option<Curve3D> {
    let count = spans.len();
    let n = vec3(plane.normal());
    let (xa, ya) = (vec3(plane.x_axis), vec3(plane.y_axis));
    let at = |p: [f64; 2], h: f64| vec3(plane.to_world(p)) + n * h;
    let dir = |v: [f64; 2]| xa * v[0] + ya * v[1];
    let up = |normal_up: bool| if normal_up { n } else { n * -1.0 };
    let j = (i + 1) % count;
    match &spans[i] {
        ProfileSpan::Line { start: a } => {
            Line3D::create(point3v(at(*a, h)), point3v(at(spans[j].start(), h)))
                .ok()
                .map(Curve3D::Line)
        }
        ProfileSpan::Arc {
            center,
            normal_up,
            reference,
            radius,
            from,
            to,
        } => Arc3D::create_proper(
            point3v(at(*center, h)),
            up(*normal_up),
            dir(*reference),
            *radius,
            *from,
            *to,
        )
        .ok()
        .map(Curve3D::Arc),
        ProfileSpan::EllipticalArc {
            center,
            normal_up,
            major,
            major_radius,
            minor_radius,
            from,
            to,
        } => EllipticalArc3D::create_proper(
            point3v(at(*center, h)),
            up(*normal_up),
            dir(*major),
            *major_radius,
            *minor_radius,
            *from,
            *to,
        )
        .ok()
        .map(Curve3D::EllipticalArc),
    }
}

/// A closed prism over an anticlockwise (about the plane normal) loop of straight and
/// curved spans, from `start` to `end` along the normal: a plane on each straight span,
/// a cylinder or elliptical cylinder on each curved one, its material on the side the
/// loop encloses.
fn curved_prism(
    plane: &SketchPlane,
    spans: &[ProfileSpan],
    start: f64,
    end: f64,
) -> Option<BRepBody> {
    let count = spans.len();
    if count == 0 {
        return None;
    }
    let n = vec3(plane.normal());
    let (xa, ya) = (vec3(plane.x_axis), vec3(plane.y_axis));
    let at = |p: [f64; 2], h: f64| vec3(plane.to_world(p)) + n * h;
    let dir = |v: [f64; 2]| xa * v[0] + ya * v[1];
    let def = BRepBodyDefinition::create();
    let starts: Vec<[f64; 2]> = spans.iter().map(ProfileSpan::start).collect();
    let vb: Vec<_> = starts
        .iter()
        .map(|p| def.create_vertex_definition(point3v(at(*p, start))))
        .collect();
    let vt: Vec<_> = starts
        .iter()
        .map(|p| def.create_vertex_definition(point3v(at(*p, end))))
        .collect();
    let span_curve = |i, h| span_curve(plane, spans, i, h);
    let mut eb = Vec::with_capacity(count);
    let mut et = Vec::with_capacity(count);
    let mut ev = Vec::with_capacity(count);
    for i in 0..count {
        let j = (i + 1) % count;
        eb.push(def.create_edge_definition_by_curve(
            vb[i].clone(),
            vb[j].clone(),
            span_curve(i, start)?,
        ));
        et.push(def.create_edge_definition_by_curve(
            vt[i].clone(),
            vt[j].clone(),
            span_curve(i, end)?,
        ));
        ev.push(def.create_edge_definition_by_curve(
            vb[i].clone(),
            vt[i].clone(),
            Curve3D::Line(
                Line3D::create(point3v(at(starts[i], start)), point3v(at(starts[i], end))).ok()?,
            ),
        ));
    }
    let shell = def.lump_definitions().add().shell_definitions().add();
    let cap = |h: f64, normal: Vector3| -> Option<Surface> {
        Plane::create(point3v(at(starts[0], h)), normal)
            .ok()
            .map(Surface::Plane)
    };
    // The bottom cap faces −n: its loop runs the bottom edges backwards.
    let face = shell.face_definitions().add(cap(start, n * -1.0)?, false);
    let lp = face.loop_definitions().add();
    for i in (0..count).rev() {
        lp.b_rep_co_edge_definitions().add(eb[i].clone(), true);
    }
    // The top cap faces +n.
    let face = shell.face_definitions().add(cap(end, n)?, false);
    let lp = face.loop_definitions().add();
    for e in &et {
        lp.b_rep_co_edge_definitions().add(e.clone(), false);
    }
    // Each side faces out of the loop. A curved span turning anticlockwise about the
    // plane normal bulges out (the surface's own normal, away from its axis); one turning
    // clockwise is hollow, its face reversed.
    for i in 0..count {
        let j = (i + 1) % count;
        let (surface, reversed) = match &spans[i] {
            ProfileSpan::Line { start: a } => {
                let d = at(starts[j], start) - at(*a, start);
                let out = d.cross(n);
                let len = out.length();
                if !exceeds(len, 1e-12) {
                    return None;
                }
                (
                    Surface::Plane(Plane::create(point3v(at(*a, start)), out * (1.0 / len)).ok()?),
                    false,
                )
            }
            ProfileSpan::Arc {
                center,
                normal_up,
                reference,
                radius,
                ..
            } => {
                let mut c = Cylinder::create(point3v(at(*center, start)), n, *radius).ok()?;
                c.set_reference_direction(dir(*reference)).ok()?;
                (Surface::Cylinder(c), !normal_up)
            }
            ProfileSpan::EllipticalArc {
                center,
                normal_up,
                major,
                major_radius,
                minor_radius,
                ..
            } => (
                Surface::EllipticalCylinder(
                    EllipticalCylinder::create(
                        point3v(at(*center, start)),
                        n,
                        dir(*major),
                        *major_radius,
                        *minor_radius,
                    )
                    .ok()?,
                ),
                !normal_up,
            ),
        };
        let face = shell.face_definitions().add(surface, reversed);
        let lp = face.loop_definitions().add();
        let co = lp.b_rep_co_edge_definitions();
        co.add(eb[i].clone(), false);
        co.add(ev[j].clone(), false);
        co.add(et[i].clone(), true);
        co.add(ev[i].clone(), true);
    }
    def.create_body()
}

/// Twice the signed area of a 2D polygon (positive counter-clockwise).
fn signed_area(points: &[[f64; 2]]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum()
}

/// A closed prism over a counter-clockwise polygon (about `n`) from `start` to `end`.
fn prism(polygon: &[Vector3], n: Vector3, start: f64, end: f64) -> Option<BRepBody> {
    let count = polygon.len();
    let def = BRepBodyDefinition::create();
    let bottom: Vec<Vector3> = polygon.iter().map(|p| *p + n * start).collect();
    let top: Vec<Vector3> = polygon.iter().map(|p| *p + n * end).collect();
    let vb: Vec<_> = bottom
        .iter()
        .map(|p| def.create_vertex_definition(point3v(*p)))
        .collect();
    let vt: Vec<_> = top
        .iter()
        .map(|p| def.create_vertex_definition(point3v(*p)))
        .collect();
    let line = |a: Vector3, b: Vector3| -> Option<Curve3D> {
        Line3D::create(point3v(a), point3v(b))
            .ok()
            .map(Curve3D::Line)
    };
    let mut eb = Vec::with_capacity(count);
    let mut et = Vec::with_capacity(count);
    let mut ev = Vec::with_capacity(count);
    for i in 0..count {
        let j = (i + 1) % count;
        eb.push(def.create_edge_definition_by_curve(
            vb[i].clone(),
            vb[j].clone(),
            line(bottom[i], bottom[j])?,
        ));
        et.push(def.create_edge_definition_by_curve(
            vt[i].clone(),
            vt[j].clone(),
            line(top[i], top[j])?,
        ));
        ev.push(def.create_edge_definition_by_curve(
            vb[i].clone(),
            vt[i].clone(),
            line(bottom[i], top[i])?,
        ));
    }
    let shell = def.lump_definitions().add().shell_definitions().add();
    let plane = |origin: Vector3, normal: Vector3| -> Option<Surface> {
        Plane::create(point3v(origin), normal)
            .ok()
            .map(Surface::Plane)
    };
    // The bottom cap faces −n: its loop runs the bottom edges backwards.
    let face = shell
        .face_definitions()
        .add(plane(bottom[0], n * -1.0)?, false);
    let lp = face.loop_definitions().add();
    for i in (0..count).rev() {
        lp.b_rep_co_edge_definitions().add(eb[i].clone(), true);
    }
    // The top cap faces +n.
    let face = shell.face_definitions().add(plane(top[0], n)?, false);
    let lp = face.loop_definitions().add();
    for e in &et {
        lp.b_rep_co_edge_definitions().add(e.clone(), false);
    }
    // Each side faces outward: the edge direction crossed with the normal.
    for i in 0..count {
        let j = (i + 1) % count;
        let d = bottom[j] - bottom[i];
        let out = d.cross(n);
        let len = out.length();
        if !exceeds(len, 1e-12) {
            return None;
        }
        let face = shell
            .face_definitions()
            .add(plane(bottom[i], out * (1.0 / len))?, false);
        let lp = face.loop_definitions().add();
        let co = lp.b_rep_co_edge_definitions();
        co.add(eb[i].clone(), false);
        co.add(ev[j].clone(), false);
        co.add(et[i].clone(), true);
        co.add(ev[i].clone(), true);
    }
    def.create_body()
}

/// The solid of a primitive from its parameter values in role order.
fn primitive_body(shape: PrimitiveShape, plane: &SketchPlane, v: &[f64]) -> Option<BRepBody> {
    if v.iter().any(|x| !exceeds(*x, 1e-9)) {
        return None;
    }
    let o = vec3(plane.origin);
    let n = vec3(plane.normal());
    let manager = TemporaryBRepManager::get();
    match shape {
        PrimitiveShape::Box => {
            let (x, y) = (vec3(plane.x_axis), vec3(plane.y_axis));
            let (hl, hw) = (v[0] / 2.0, v[1] / 2.0);
            let corners = [
                o - x * hl - y * hw,
                o + x * hl - y * hw,
                o + x * hl + y * hw,
                o - x * hl + y * hw,
            ];
            prism(&corners, n, 0.0, v[2])
        }
        PrimitiveShape::Cylinder => manager
            .create_cylinder_or_cone(point3v(o), v[0] / 2.0, point3v(o + n * v[1]), v[0] / 2.0)
            .ok(),
        PrimitiveShape::Sphere => manager.create_sphere(point3v(o), v[0] / 2.0).ok(),
        PrimitiveShape::Torus => {
            let (major, minor) = (v[0] / 2.0, v[1] / 2.0);
            if minor >= major {
                return None;
            }
            manager.create_torus(point3v(o), n, major, minor).ok()
        }
    }
}

/// The plane of a body's planar face, by its place among the faces: origin and outward
/// normal.
fn face_plane(body: &BRepBody, face: usize) -> Option<([f64; 3], [f64; 3])> {
    let id = *body.faces().get(face)?;
    let Surface::Plane(plane) = &body.topology().face(id)?.surface else {
        return None;
    };
    let (o, n) = (plane.origin(), plane.normal());
    let n = if body.is_param_reversed(id) { -n } else { n };
    Some(([o.x, o.y, o.z], [n.x, n.y, n.z]))
}

/// Where a drill placed at `point` starts on the face with this plane, and which way it
/// goes: the point projected onto the plane, against its normal, however the face turned.
#[must_use]
pub fn drill_on((origin, normal): &([f64; 3], [f64; 3]), point: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let off: f64 = (0..3).map(|i| (point[i] - origin[i]) * normal[i]).sum();
    (
        std::array::from_fn(|i| point[i] - normal[i] * off),
        normal.map(|c| -c),
    )
}

/// Resolve a straight boundary together with points on the material side
/// of its two incident faces. Test trims near the midpoint so that a hole
/// or a concave outline cannot put the chosen point on the wrong side.
pub(crate) fn edge_frame(body: &BRepBody, slot: usize) -> Option<BlendEdge> {
    let topo = body.topology();
    let id = *body.edges().get(slot)?;
    let edge = topo.edge(id)?;
    if !matches!(edge.curve, Some(Curve3D::Line(_))) {
        return None;
    }
    let a = topo.vertex(edge.start)?.point;
    let b = topo.vertex(edge.end)?.point;
    let dir = (b - a).try_normalized()?;
    let middle = a + (b - a) * 0.5;
    let faces = topo.edge_faces(id);
    let [one, two] = faces.as_slice() else {
        return None;
    };
    let side = |f| {
        let Surface::Plane(plane) = &topo.face(f)?.surface else {
            return None;
        };
        let eval = body.face_evaluator(f)?;
        let n = if body.is_param_reversed(f) {
            -plane.normal()
        } else {
            plane.normal()
        };
        let delta = dir.cross(n) * (a.distance_to(b).min(1.) * 1e-3);
        for sign in [1., -1.] {
            let probe = middle + delta * sign;
            if eval
                .parameter_at_point(probe)
                .is_ok_and(|uv| eval.is_parameter_on_face(uv))
            {
                return Some(([n.x, n.y, n.z], [probe.x, probe.y, probe.z]));
            }
        }
        None
    };
    let (n1, p1) = side(*one)?;
    let (n2, p2) = side(*two)?;
    Some(BlendEdge {
        start: [a.x, a.y, a.z],
        end: [b.x, b.y, b.z],
        normals: [n1, n2],
        inside: [p1, p2],
    })
}

/// Full-length parallel edges of an extrusion share one planar section.
/// Build the trimmed section once, with tangent analytic arcs. This avoids
/// resolving a tangency between a cutter and two coincident stock faces.
fn prismatic_blend(
    body: &BRepBody,
    groups: &[Vec<usize>],
    sizes: &[f64],
    chamfer: bool,
) -> Option<BRepBody> {
    let topology = body.topology();
    let first = edge_frame(body, *groups.first()?.first()?)?;
    let direction = vec3(first.end) - vec3(first.start);
    let height = direction.length();
    let axis = direction.try_normalized()?;
    let plane = SketchPlane::from_normal(first.start, [axis.x, axis.y, axis.z])?;
    let edges = body.edges();
    let mut ring = Vec::new();
    let mut rails = Vec::new();
    for id in edges.iter() {
        let edge = topology.edge(*id)?;
        if !matches!(edge.curve, Some(Curve3D::Line(_))) {
            return None;
        }
        let (a, b) = (
            topology.vertex(edge.start)?.point,
            topology.vertex(edge.end)?.point,
        );
        let (mut a, mut b) = (vec3([a.x, a.y, a.z]), vec3([b.x, b.y, b.z]));
        let z = |p: Vector3| (p - vec3(first.start)).dot(axis);
        if z(a) > z(b) {
            std::mem::swap(&mut a, &mut b);
        }
        if (z(a) - z(b)).abs() < 1e-8 {
            if z(a).abs() > 1e-8 && (z(a) - height).abs() > 1e-8 {
                return None;
            }
            continue;
        }
        if z(a).abs() > 1e-8 || (b - a - direction).length() > 1e-8 {
            return None;
        }
        rails.push((a, *id));
    }
    let n = rails.len();
    if n < 3 || edges.len() != 3 * n || body.faces().len() != n + 2 {
        return None;
    }
    let cap = body.faces().into_iter().find(|&f| {
        let Some(face) = topology.face(f) else {
            return false;
        };
        let Surface::Plane(p) = &face.surface else {
            return false;
        };
        p.normal().dot(axis).abs() > 1. - 1e-10 && p.distance_to(point3(first.start)) < 1e-8
    })?;
    let [lp] = topology.face(cap)?.loops.as_slice() else {
        return None;
    };
    for &co in &topology.loop_(*lp)?.coedges {
        let co = topology.coedge(co)?;
        let edge = topology.edge(co.edge)?;
        let pos = topology
            .vertex(if co.forward { edge.start } else { edge.end })?
            .point;
        let p = vec3([pos.x, pos.y, pos.z]);
        let j = rails.iter().position(|(q, _)| (*q - p).length() < 1e-8)?;
        let (_, id) = rails.swap_remove(j);
        ring.push((plane.to_sketch([pos.x, pos.y, pos.z]), id));
    }
    if !rails.is_empty() {
        return None;
    }
    if signed_area(&ring.iter().map(|e| e.0).collect::<Vec<_>>()) < 0. {
        ring.reverse();
    }
    let mut weights = vec![0.; n];
    for (selection, &size) in groups.iter().zip(sizes) {
        if selection.is_empty() || size <= 0. || !size.is_finite() {
            return None;
        }
        for &slot in selection {
            let seed = *edges.get(slot)?;
            let i = ring.iter().position(|p| p.1 == seed)?;
            weights[i] = size;
        }
    }
    let mut section = Vec::new();
    let mut trim = vec![0.; n];
    let mut spans = vec![0.; n];
    for i in 0..n {
        let p = ring[i].0;
        let delta = |j: usize| [ring[j].0[0] - p[0], ring[j].0[1] - p[1]];
        let prev = delta((i + n - 1) % n);
        let next = delta((i + 1) % n);
        let before = prev[0].hypot(prev[1]);
        let after = next[0].hypot(next[1]);
        if before <= 1e-9 || after <= 1e-9 {
            return None;
        }
        spans[i] = after;
        let amount = weights[i];
        if amount == 0. {
            section.push(ProfileSpan::Line { start: p });
            continue;
        }
        let [x, y] = [-prev[0] / before, -prev[1] / before];
        let (u, v) = (next[0] / after, next[1] / after);
        let turn = (x * v - y * u).atan2(x * u + y * v);
        if turn <= 1e-9 {
            return None;
        }
        let t = if chamfer {
            amount
        } else {
            amount * (turn / 2.).tan()
        };
        trim[i] = t;
        let start = [p[0] - t * x, p[1] - t * y];
        section.push(if chamfer {
            ProfileSpan::Line { start }
        } else {
            ProfileSpan::Arc {
                center: [start[0] - amount * y, start[1] + amount * x],
                normal_up: true,
                reference: [y, -x],
                radius: amount,
                from: 0.,
                to: turn,
            }
        });
        section.push(ProfileSpan::Line {
            start: [p[0] + u * t, p[1] + v * t],
        });
    }
    if (0..n).any(|i| trim[i] + trim[(i + 1) % n] >= spans[i] - 1e-9) {
        return None;
    }
    curved_prism(&plane, &section, 0., height)
}

/// Partition selected slots before cutting so the tools never cut overlapping
/// neighbours. Commit the new shapes together only after all cuts succeed.
pub(crate) fn stage_blends(
    bodies: &[BRepBody],
    groups: &[Vec<(usize, usize)>],
    dimensions: &[f64],
    chamfer: bool,
) -> Option<Vec<(usize, BRepBody)>> {
    use std::collections::BTreeMap;
    if groups.is_empty() || groups.len() != dimensions.len() {
        return None;
    }
    let mut inputs = BTreeMap::<usize, BTreeMap<usize, Vec<usize>>>::new();
    for (i, group) in groups.iter().enumerate() {
        for &(solid, edge) in group {
            inputs
                .entry(solid)
                .or_default()
                .entry(i)
                .or_default()
                .push(edge);
        }
    }
    inputs
        .into_iter()
        .map(|(slot, sets)| {
            let (lengths, selected): (Vec<_>, Vec<_>) = sets
                .into_iter()
                .map(|(idx, edges)| (dimensions[idx], edges))
                .unzip();
            Some((
                slot,
                blend_selected(bodies.get(slot)?, &selected, &lengths, chamfer)?,
            ))
        })
        .collect()
}

/// Resolve every edge on the original solid before any cuts change its
/// topology. Discard the staged solid if any member cannot be cut.
pub(crate) fn blend_selected(
    body: &BRepBody,
    groups: &[Vec<usize>],
    dimensions: &[f64],
    chamfer: bool,
) -> Option<BRepBody> {
    if groups.len() != dimensions.len() || groups.is_empty() {
        return None;
    }
    let manager = TemporaryBRepManager::get();
    if let Some(result) = prismatic_blend(body, groups, dimensions, chamfer) {
        return Some(result);
    }
    let mut result = copy_body(body)?;
    for (selection, &size) in groups.iter().zip(dimensions) {
        if selection.is_empty() || !size.is_finite() || size <= 0. {
            return None;
        }
        for &slot in selection {
            let edge = edge_frame(body, slot)?;
            let cutter = blend_tool(&edge, size, chamfer)?;
            manager
                .boolean_operation(
                    Some(&mut result),
                    Some(&cutter),
                    BooleanType::Difference.to_raw(),
                )
                .ok()?;
            if result.faces().is_empty() {
                return None;
            }
        }
    }
    let before = body.volume(1e-6).ok()?;
    let after = result.volume(1e-6).ok()?;
    (after > 0. && after < before).then_some(result)
}

/// The material a blend of a convex edge removes: for a chamfer the wedge between the
/// edge and the two points `size` into each face; for a fillet the corner between the
/// two tangent lines less the rolling-ball cylinder of radius `size`. `None` for an
/// edge that is not convex, faces that are parallel, or a zero size.
fn blend_tool(edge: &BlendEdge, size: f64, chamfer: bool) -> Option<BRepBody> {
    if !exceeds(size, 1e-9) {
        return None;
    }
    let (a, b) = (vec3(edge.start), vec3(edge.end));
    let along = b - a;
    let length = along.length();
    if !exceeds(length, 1e-9) {
        return None;
    }
    let e = along * (1.0 / length);
    let unit = |v: [f64; 3]| {
        let v = vec3(v);
        let l = v.length();
        exceeds(l, 1e-12).then(|| v * (1.0 / l))
    };
    let (n1, n2) = (unit(edge.normals[0])?, unit(edge.normals[1])?);
    // The direction from the edge into each face, across the edge.
    let into = |p: [f64; 3]| {
        let d = vec3(p) - a;
        unit_v(d - e * d.dot(e))
    };
    let (t1, t2) = (into(edge.inside[0])?, into(edge.inside[1])?);
    // A convex edge: moving into one face goes inside the other.
    if t1.dot(n2) >= -1e-9 || t2.dot(n1) >= -1e-9 {
        return None;
    }
    let k = n1.dot(n2);
    if !exceeds(1.0 + k, 1e-9) {
        return None;
    }
    let pad = size * 1e-2 + 1e-4;
    let corner = a + (n1 + n2) * pad;
    let section: Vec<Vector3> = if chamfer {
        let (p1, p2) = (a + t1 * size, a + t2 * size);
        vec![p1, p1 + n1 * pad, corner, p2 + n2 * pad, p2]
    } else {
        let center = a - (n1 + n2) * (size / (1.0 + k));
        let (p1, p2) = (center + n1 * size, center + n2 * size);
        vec![center, p1, p1 + n1 * pad, corner, p2 + n2 * pad, p2]
    };
    // The section runs counter-clockwise about the edge direction.
    let mut section = section;
    let turn: f64 = (0..section.len())
        .map(|i| {
            let (p, q) = (section[i] - a, section[(i + 1) % section.len()] - a);
            p.cross(q).dot(e)
        })
        .sum();
    if turn < 0.0 {
        section.reverse();
    }
    let mut body = prism(&section, e, -pad, length + pad)?;
    if !chamfer {
        let center = a - (n1 + n2) * (size / (1.0 + k));
        let cylinder = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                point3v(center - e * (2.0 * pad)),
                size,
                point3v(center + e * (length + 2.0 * pad)),
                size,
            )
            .ok()?;
        let mut target = body.clone();
        TemporaryBRepManager::get()
            .boolean_operation(
                Some(&mut target),
                Some(&cylinder),
                BooleanType::Difference.to_raw(),
            )
            .ok()?;
        body = target;
    }
    Some(body)
}

/// A vector scaled to unit length; `None` for a zero vector.
fn unit_v(v: Vector3) -> Option<Vector3> {
    let l = v.length();
    exceeds(l, 1e-12).then(|| v * (1.0 / l))
}

#[derive(Clone, Copy)]
pub(crate) enum DrillSeat {
    Flat(f64, f64),
    Conical(f64, f64),
}

impl DrillLocations {
    /// Stage the entire point set before replacing stock. A failed kernel cut
    /// or a drill pointing away from the material cancels the group.
    fn cut(
        &self,
        bodies: &mut Vec<BRepBody>,
        reverse: bool,
        diameter: f64,
        depth: Option<f64>,
        tip: f64,
        seat: Option<DrillSeat>,
    ) -> Option<(Vec<Tool>, Vec<BodyChange>)> {
        let mut edits = Vec::new();
        let mut staged = bodies.clone();
        let axis = self.normal.map(|c| if reverse { c } else { -c });
        let mut tools = Vec::with_capacity(self.centers.len());
        for &point in &self.centers {
            let length = match depth {
                Some(n) => n,
                None => through_depth(bodies, point, axis, diameter)?,
            };
            let angle = if depth.is_some() {
                tip
            } else {
                std::f64::consts::PI
            };
            // Make the wider seat before drilling the shaft. The floor
            // of the seat becomes an annulus when the smaller tool passes.
            if let Some(DrillSeat::Flat(outer, h)) = seat {
                if !exceeds(outer, diameter) || !exceeds(length, h) {
                    return None;
                }
                let tool = make_drill(point, axis, outer, h, std::f64::consts::PI)?;
                apply_drill(&mut staged, &mut edits, &tool, point, axis, outer)?;
                tools.push(tool);
            }
            let mut tool = make_drill(point, axis, diameter, length, angle)?;
            if let Some(DrillSeat::Conical(outer, included)) = seat {
                let Some(ToolSource::Hole { sink, .. }) = &mut tool.source else {
                    unreachable!()
                };
                *sink = Some((outer, included));
            }
            apply_drill(&mut staged, &mut edits, &tool, point, axis, diameter)?;
            tools.push(tool);
        }
        *bodies = staged;
        Some((tools, edits))
    }

    pub(crate) fn can_cut(
        &self,
        stock: &mut Vec<BRepBody>,
        reverse: bool,
        diameter: f64,
        depth: Option<f64>,
        tip: f64,
        seat: Option<DrillSeat>,
    ) -> bool {
        self.cut(stock, reverse, diameter, depth, tip, seat)
            .is_some()
    }
}

/// The seat widens the top rim of the finished bore, so no internal
/// planar seam remains between the conical entry and the shank.
fn finish_drill(body: &mut BRepBody, tool: &Tool) -> Option<()> {
    if let Some(ToolSource::Hole {
        point,
        direction,
        diameter,
        sink: Some((outer, angle)),
        ..
    }) = &tool.source
    {
        *body = body.countersink(
            point3(*point),
            vec3(*direction),
            0.5 * diameter,
            0.5 * outer,
            *angle,
        )?;
    }
    Some(())
}

fn apply_drill(
    staged: &mut Vec<BRepBody>,
    edits: &mut Vec<BodyChange>,
    tool: &Tool,
    point: [f64; 3],
    axis: [f64; 3],
    diameter: f64,
) -> Option<()> {
    let mut intersects = false;
    for (slot, body) in staged.iter_mut().enumerate() {
        // Entry clearance is outside the intended cutting interval.
        // A face normal pointing away must not shave the surface.
        if !boxes_meet(body, &tool.body)
            || through_depth(std::slice::from_ref(body), point, axis, diameter).is_none()
        {
            continue;
        }
        let before = body.volume(1e-7).ok()?;
        TemporaryBRepManager::get()
            .boolean_operation(
                Some(body),
                Some(&tool.body),
                BooleanType::Difference.to_raw(),
            )
            .ok()?;
        finish_drill(body, tool)?;
        let after = if body.faces().is_empty() {
            0.
        } else {
            body.volume(1e-7).ok()?
        };
        if exceeds(before - after, 1e-12 * before.abs().max(1.)) {
            edits.push(BodyChange::Modify(slot));
            intersects = true;
        }
    }
    if !intersects {
        return None;
    }
    for slot in (0..staged.len()).rev() {
        if staged[slot].faces().is_empty() {
            edits.push(BodyChange::Remove(slot));
            staged.remove(slot);
        }
    }
    Some(())
}

/// Project the far support point of every stock box onto the drilling axis.
fn through_depth(
    stock: &[BRepBody],
    start: [f64; 3],
    axis: [f64; 3],
    diameter: f64,
) -> Option<f64> {
    let far = stock
        .iter()
        .map(|body| {
            let b = body.bounding_box();
            let low = [b.min.x, b.min.y, b.min.z];
            let high = [b.max.x, b.max.y, b.max.z];
            (0..3)
                .map(|i| {
                    axis[i]
                        * if axis[i] >= 0. {
                            high[i] - start[i]
                        } else {
                            low[i] - start[i]
                        }
                })
                .sum::<f64>()
        })
        .fold(0., f64::max);
    exceeds(far, 1e-9).then_some(far + diameter.max(1e-4))
}

fn make_drill(
    point: [f64; 3],
    direction: [f64; 3],
    diameter: f64,
    depth: f64,
    tip: f64,
) -> Option<Tool> {
    Some(Tool {
        body: hole_body(point, direction, diameter, depth, tip)?,
        padded: None,
        operation: BodyOperation::Cut,
        source: Some(ToolSource::Hole {
            point,
            direction,
            diameter,
            depth,
            tip,
            sink: None,
        }),
    })
}

/// Revolve a single closed tool profile so the bore and drill tip share a circular edge.
fn hole_body(
    point: [f64; 3],
    direction: [f64; 3],
    diameter: f64,
    depth: f64,
    tip: f64,
) -> Option<BRepBody> {
    let d = vec3(direction);
    let len = d.length();
    if !exceeds(len, 1e-12) || !exceeds(diameter, 1e-9) || !exceeds(depth, 1e-9) {
        return None;
    }
    let d = d * (1.0 / len);
    let p = vec3(point);
    // The bore starts a little above the face so the cut opens it cleanly.
    let pad = depth * 1e-3 + 1e-4;
    let radius = diameter / 2.;
    if tip >= std::f64::consts::PI {
        return TemporaryBRepManager::get()
            .create_cylinder_or_cone(point3v(p - d * pad), radius, point3v(p + d * depth), radius)
            .ok();
    }
    if !exceeds(tip, 1e-12) {
        return None;
    }
    let height = radius / (tip * 0.5).tan();
    let axis = [d.x, d.y, d.z];
    let plane = SketchPlane {
        origin: point,
        x_axis: SketchPlane::from_normal(point, axis)?.x_axis,
        y_axis: axis,
    };
    let section = SketchProfile {
        outer: ProfileLoop::Polygon(vec![
            [0., -pad],
            [radius, -pad],
            [radius, depth],
            [0., depth + height],
        ]),
        voids: vec![],
    };
    crate::feature_bridge::revolve_body(&plane, &section, point, axis, std::f64::consts::TAU, None)
}

#[test]
fn drill_tool_volume_includes_the_point_and_entry_overlap() {
    let a = 118_f64.to_radians();
    let tool = hole_body([0., 0., 5.], [0., 0., -1.], 1., 2., a).expect("drill tool");
    assert!(tool.validate().is_empty(), "{:?}", tool.validate());
    let expected = std::f64::consts::PI * 0.25 * (2.0021 + 0.5 / (a * 0.5).tan() / 3.);
    let v = tool.volume(1e-7).unwrap();
    assert!((v - expected).abs() < 1e-7, "{v} vs {expected}");
}

/// A copy of a body (the kernel's own copy, so the result is temporary).
#[must_use]
pub fn copy_body(body: &BRepBody) -> Option<BRepBody> {
    TemporaryBRepManager::get()
        .copy(BRepEntity::Body(body))
        .ok()
}

fn vec3(v: [f64; 3]) -> Vector3 {
    Vector3::new(v[0], v[1], v[2])
}

fn point3(v: [f64; 3]) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

fn point3v(v: Vector3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

/// Whether `value` is above `limit` (false for NaN).
pub(crate) fn exceeds(value: f64, limit: f64) -> bool {
    value > limit
}

/// Replay the imported portion of an assembly before evaluating each component's
/// native edits. A shared tool keeps its original component and source index.
pub(crate) fn imported_bodies<'a>(
    features: impl Iterator<Item = (u64, &'a FeatureGeometry)>,
) -> std::collections::BTreeMap<u64, BRepBody> {
    let mut bodies = std::collections::BTreeMap::new();
    for (index, geometry) in features {
        match geometry {
            FeatureGeometry::ImportedBody(bytes) => {
                if let Ok(mut imported) = cw_brep::bodies_from_bytes(bytes)
                    && let Some(body) = imported.pop()
                {
                    bodies.insert(index, body);
                }
            }
            FeatureGeometry::ImportedCombine {
                target,
                tools,
                operation,
                keep_tools,
            } => {
                if let Some(body) = combine_imports(&bodies, *target, tools, *operation) {
                    bodies.insert(*target, body);
                    if !keep_tools {
                        for tool in tools {
                            bodies.remove(tool);
                        }
                    }
                }
            }
            _ => {}
        }
    }
    bodies
}

pub(crate) fn combine_imports(
    bodies: &std::collections::BTreeMap<u64, BRepBody>,
    target: u64,
    tools: &[u64],
    operation: BodyOperation,
) -> Option<BRepBody> {
    let mut result = bodies.get(&target)?.clone();
    let kind = match operation {
        BodyOperation::Cut => BooleanType::Difference,
        BodyOperation::Intersect => BooleanType::Intersection,
        _ => BooleanType::Union,
    };
    for key in tools {
        let tool = bodies.get(key)?;
        if *key == target {
            return None;
        }
        if kind == BooleanType::Difference && !boxes_meet(&result, tool) {
            continue;
        }
        TemporaryBRepManager::get()
            .boolean_operation(Some(&mut result), Some(tool), kind.to_raw())
            .ok()?;
    }
    Some(result)
}

#[cfg(test)]
mod curved_profile_tests {
    use super::*;
    use cw_sketch::patterns::ValueInput;
    use cw_sketch::sketch::PointArg;

    fn raw(x: f64, y: f64) -> Option<PointArg> {
        Some(PointArg::Raw(Point3::new(x, y, 0.0)))
    }

    fn sketch() -> Sketch {
        Sketch::new("S", Matrix4::IDENTITY)
    }

    /// The one profile's outer loop, extruded `h` along +z.
    fn extruded(s: &Sketch, h: f64) -> (SketchProfile, BRepBody) {
        let profiles = profiles_of(s);
        let p = profiles.into_iter().max_by(|a, b| {
            signed_area(&a.outer.points())
                .abs()
                .total_cmp(&signed_area(&b.outer.points()).abs())
        });
        let p = p.expect("a profile");
        let body = extrude_body(&SketchPlane::XY, &p, h, 0.0).expect("a body");
        (p, body)
    }

    fn kinds(body: &BRepBody) -> Vec<cw_geom::SurfaceType> {
        let mut k: Vec<_> = body
            .faces()
            .into_iter()
            .map(|f| body.face(f).expect("face").surface.surface_type())
            .collect();
        k.sort_by_key(|t| *t as i32);
        k
    }

    /// A slot's two end arcs extrude to two cylinder faces, and the body has the exact
    /// slot volume, not that of a polygon through points on the arcs.
    #[test]
    fn a_slot_extrudes_to_cylinder_faces() {
        use cw_geom::SurfaceType::{Cylinder, Plane};
        let mut s = sketch();
        s.add_center_to_center_slot(
            raw(0.0, 0.0),
            raw(4.0, 0.0),
            Some(&ValueInput::Real(2.0)),
            false,
            None,
            None,
        )
        .expect("slot");
        let (p, body) = extruded(&s, 3.0);
        assert!(matches!(p.outer, ProfileLoop::Spans(_)));
        assert_eq!(
            kinds(&body),
            [Plane, Plane, Plane, Plane, Cylinder, Cylinder]
        );
        let v = body.volume(1e-6).expect("volume");
        let exact = (4.0 * 2.0 + std::f64::consts::PI) * 3.0;
        assert!((v - exact).abs() < 1e-6 * exact, "{v} {exact}");
    }

    /// An arc bowing into the loop makes a hollow side: its cylinder face is reversed and
    /// the volume is the rectangle's less the half disc.
    #[test]
    fn a_notch_arc_makes_a_reversed_cylinder_face() {
        let mut s = sketch();
        let l = |s: &mut Sketch, a: (f64, f64), b: (f64, f64)| {
            s.add_line_by_two_points(raw(a.0, a.1), raw(b.0, b.1))
                .expect("line");
        };
        l(&mut s, (0.0, 0.0), (1.0, 0.0));
        l(&mut s, (3.0, 0.0), (4.0, 0.0));
        l(&mut s, (4.0, 0.0), (4.0, 3.0));
        l(&mut s, (4.0, 3.0), (0.0, 3.0));
        l(&mut s, (0.0, 3.0), (0.0, 0.0));
        s.add_arc_by_center_start_sweep(raw(2.0, 0.0), raw(3.0, 0.0), std::f64::consts::PI)
            .expect("arc");
        let (p, body) = extruded(&s, 2.0);
        assert!(matches!(p.outer, ProfileLoop::Spans(_)));
        let cyl: Vec<_> = body
            .faces()
            .into_iter()
            .filter(|&f| matches!(body.face(f).unwrap().surface, Surface::Cylinder(_)))
            .collect();
        assert_eq!(cyl.len(), 1);
        assert!(body.is_param_reversed(cyl[0]));
        let v = body.volume(1e-6).expect("volume");
        let exact = (12.0 - std::f64::consts::PI / 2.0) * 2.0;
        assert!((v - exact).abs() < 1e-6 * exact, "{v} {exact}");
    }

    /// A whole ellipse extrudes to one elliptical side face and the exact elliptic
    /// cylinder's volume.
    #[test]
    fn an_ellipse_extrudes_to_its_exact_volume() {
        let mut s = sketch();
        s.add_ellipse(
            PointArg::Raw(Point3::new(1.0, 2.0, 0.0)),
            Point3::new(4.0, 2.0, 0.0),
            Point3::new(1.0, 3.5, 0.0),
        )
        .expect("ellipse");
        let (p, body) = extruded(&s, 2.0);
        assert!(matches!(p.outer, ProfileLoop::Spans(_)));
        assert_eq!(body.faces().len(), 3);
        let v = body.volume(1e-6).expect("volume");
        let exact = std::f64::consts::PI * 3.0 * 1.5 * 2.0;
        assert!((v - exact).abs() < 1e-6 * exact, "{v} {exact}");
    }

    /// A curved loop's points are its span starts and points on the sketch's own curves,
    /// whichever way the loop runs them.
    #[test]
    fn curved_loop_points_lie_on_the_sketch_curves() {
        let mut s = sketch();
        s.add_center_to_center_slot(
            raw(0.0, 0.0),
            raw(4.0, 0.0),
            Some(&ValueInput::Real(2.0)),
            false,
            None,
            None,
        )
        .expect("slot");
        let (p, _) = extruded(&s, 1.0);
        let ProfileLoop::Spans(spans) = &p.outer else {
            panic!("a curved loop");
        };
        for pts in [
            p.outer.points(),
            ProfileLoop::Spans(reversed_spans(spans)).points(),
        ] {
            for q in pts {
                // On a side line (y = ±1 between the centres) or an end arc of radius 1.
                let on_side =
                    (q[1].abs() - 1.0).abs() < 1e-9 && (-1e-9..=4.0 + 1e-9).contains(&q[0]);
                let on_end = [0.0, 4.0]
                    .iter()
                    .any(|c| ((q[0] - c).hypot(q[1]) - 1.0).abs() < 1e-9);
                assert!(on_side || on_end, "{q:?}");
            }
        }
    }
}

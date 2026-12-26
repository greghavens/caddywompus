//! The sketch entity model: points, curves and text, with the per-type state flags.
//!
//! Models the public API's `SketchEntity` base and its three families (points, curves,
//! text). State flags follow the spec's member tables and match the reference behaviour:
//! `isReference` only transitions true→false, `isFixed` is a plain settable boolean,
//! `isConstruction` exists on curves only, and `isVisible` is read-only and false for
//! automatically added geometry (origin point, projected face edges).

use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D, NurbsCurve3};
use cw_math::{Matrix4, Point3, Tolerance, Vector3};

/// `is2D` epsilon for points: a point is 3D when `1e-6 < |z|`, so a
/// point is 2D when its sketch-space z is within `1e-6` of zero, boundary inclusive.
pub const IS_2D_POINT_TOLERANCE: f64 = 1e-6;

/// `is2D` tolerance for curves, splines and plane-based text: the modelling kernel's absolute
/// positional tolerance (1e-6 cm), used both as the point part (distance to the sketch X-Y
/// plane) and as the vector part (deviation of a unit direction or normal) of the
/// coplanarity test. The sketch never changes it, so it is a constant here.
pub const IS_2D_CURVE_TOLERANCE: f64 = 1e-6;

/// `is2D` epsilon for a legacy text placement matrix: two matrices count as equal when, for
/// each of the four columns of the upper 3×4 block, the sum of that column's squared cell
/// differences is ≤ `1e-12` squared; the homogeneous last row is never compared.
pub const IS_2D_MATRIX_TOLERANCE: f64 = 1e-12;

/// The line rule of the `is2D` coplanarity test: the start point lies within
/// [`IS_2D_CURVE_TOLERANCE`] of the sketch X-Y plane and the z component of the unit
/// direction (start → end) is within the same tolerance. The end point's z is never tested
/// on its own, so a long line may end slightly further off the plane than a short one. A
/// zero-length line has no direction and is decided by its start point alone.
#[must_use]
pub(crate) fn line_is_in_sketch_plane(start: Point3, end: Point3) -> bool {
    if start.z * start.z > IS_2D_CURVE_TOLERANCE * IS_2D_CURVE_TOLERANCE {
        return false;
    }
    match (end - start).try_normalized() {
        Some(d) => d.z.abs() <= IS_2D_CURVE_TOLERANCE,
        None => true,
    }
}

/// The plane rule of the `is2D` coplanarity test (circles, arcs, ellipses, elliptical arcs,
/// planar splines and plane-based text): the sketch origin lies within
/// [`IS_2D_CURVE_TOLERANCE`] of the plane through `point` with normal `normal`, and the unit
/// normal, turned to the +Z side, differs from +Z by at most the same tolerance.
#[must_use]
pub(crate) fn plane_is_sketch_plane(point: Point3, normal: Vector3) -> bool {
    let Some(mut n) = normal.try_normalized() else {
        return false;
    };
    if n.z < 0.0 {
        n = -n;
    }
    let origin_distance = n.dot(point.as_vector()).abs();
    origin_distance <= IS_2D_CURVE_TOLERANCE && (n - Vector3::Z).length() <= IS_2D_CURVE_TOLERANCE
}

/// The generic coplanarity test of a control polygon: collinear control points follow the
/// line rule (first point and the direction to the farthest point); otherwise the points
/// must lie within [`IS_2D_CURVE_TOLERANCE`] of their common plane, and that plane must pass
/// the plane rule.
fn control_polygon_is_in_sketch_plane(points: &[Point3]) -> bool {
    let Some(&first) = points.first() else {
        return true;
    };
    let Some(&far) = points
        .iter()
        .max_by(|a, b| first.distance_to(**a).total_cmp(&first.distance_to(**b)))
    else {
        return true;
    };
    let Some(axis) = (far - first).try_normalized() else {
        return line_is_in_sketch_plane(first, first);
    };
    // How far the polygon strays from the line through `first` along `axis`: collinear
    // points have no plane of their own and follow the line rule.
    let off_axis = |p: &Point3| {
        let d = *p - first;
        d - axis * axis.dot(d)
    };
    let spread = points
        .iter()
        .map(|p| off_axis(p).length())
        .fold(0.0_f64, f64::max);
    if spread <= IS_2D_CURVE_TOLERANCE {
        return line_is_in_sketch_plane(first, far);
    }
    // The plane's normal: the axis crossed with the point farthest from the axis.
    let Some(widest) = points
        .iter()
        .max_by(|a, b| off_axis(a).length().total_cmp(&off_axis(b).length()))
    else {
        return true;
    };
    let Some(n) = axis.cross(*widest - first).try_normalized() else {
        return line_is_in_sketch_plane(first, far);
    };
    points
        .iter()
        .all(|p| n.dot(*p - first).abs() <= IS_2D_CURVE_TOLERANCE)
        && plane_is_sketch_plane(first, n)
}

/// The spline/conic `is2D` rule: a spline is 3D only when its control polygon fails the
/// generic coplanarity test AND at least one control point lies strictly more than
/// [`IS_2D_CURVE_TOLERANCE`] off the sketch plane.
fn spline_is_2d(points: &[Point3]) -> bool {
    points.iter().all(|p| p.z.abs() <= IS_2D_CURVE_TOLERANCE)
        || control_polygon_is_in_sketch_plane(points)
}

/// Identifies an entity inside its sketch. API entities carry opaque handles; the crate uses
/// dense ids assigned at creation in the order entities enter the sketch. Ids are stable: a
/// removed entity's id is never reused, so collection indices (which shift on removal) are a
/// separate concept from entity ids.
pub type EntityId = usize;

/// Identifies a sketch. Assigned from a process-wide counter at construction so that
/// cross-sketch references (a SketchPoint handle naming its owning sketch) can be checked
/// against the receiving sketch.
pub type SketchId = usize;

/// Which flavour of curve an entity is: the public API's sketch curve classes — line, arc,
/// circle, ellipse, elliptical arc, conic and the three spline kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CurveKind {
    Line,
    Arc,
    Circle,
    Ellipse,
    EllipticalArc,
    Conic,
    ControlPointSpline,
    FittedSpline,
    FixedSpline,
}

/// Which flavour of text an entity is. The three variants have different `is2D` tests.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TextKind {
    LegacyText,
    MultiLineText,
    PathText,
}

/// A sketch line: two endpoints in sketch space.
///
/// Sketch lines may be zero-length: the two-point creator has no coincident-point check, and
/// identical point inputs produce a valid zero-length line (measured). `cw_geom::Line3D`
/// rejects coincident endpoints, so it is the wrong storage type for sketch lines; this type
/// stores the endpoints directly and converts to `Line3D` only where a non-degenerate segment
/// is required.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchLine {
    start: Point3,
    end: Point3,
}

impl SketchLine {
    /// Creates a line from two endpoints; no validation (zero length is valid).
    #[must_use]
    pub fn new(start: Point3, end: Point3) -> Self {
        Self { start, end }
    }

    #[must_use]
    pub fn start(&self) -> Point3 {
        self.start
    }

    #[must_use]
    pub fn end(&self) -> Point3 {
        self.end
    }

    /// Length in cm (Euclidean distance between the endpoints).
    #[must_use]
    pub fn length(&self) -> f64 {
        self.start.distance_to(self.end)
    }

    /// True when both endpoints are equal within the global equal-point tolerance.
    #[must_use]
    pub fn is_zero_length(&self) -> bool {
        self.start.is_equal_to_with(self.end, Tolerance::GLOBAL)
    }

    /// The direction from start to end, unnormalised.
    #[must_use]
    pub fn direction(&self) -> Vector3 {
        self.end - self.start
    }

    /// The endpoints as a `cw_geom::Line3D`; `None` for a zero-length line (which has no
    /// direction).
    #[must_use]
    pub fn to_line3d(&self) -> Option<cw_geom::Line3D> {
        cw_geom::Line3D::create_proper(self.start, self.end).ok()
    }
}

/// A sketch point. `point` is stored in sketch space (the plane's local frame); the owning
/// sketch maps it to world space through its placement matrix. Creation inputs are already in
/// sketch space (§2.2) and are never transformed on the way in.
#[derive(Clone, Debug)]
pub struct SketchPoint {
    pub(crate) id: EntityId,
    pub(crate) name: Option<String>,
    pub(crate) point: Point3,
    pub(crate) is_fixed: bool,
    pub(crate) is_reference: bool,
    pub(crate) is_visible: bool,
    /// True when this point was created by projection/inclusion (link to source geometry).
    pub(crate) is_projected: bool,
}

impl SketchPoint {
    /// `is2D` for points: sketch-space z is zero within [`IS_2D_POINT_TOLERANCE`] (a point
    /// is 3D when `1e-6 < |z|`, boundary inclusive — matches the reference behaviour).
    #[must_use]
    pub fn is2d(&self) -> bool {
        z_ok(self.point.z, IS_2D_POINT_TOLERANCE)
    }

    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    #[must_use]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    #[must_use]
    pub fn geometry(&self) -> Point3 {
        self.point
    }

    #[must_use]
    pub fn is_fixed(&self) -> bool {
        self.is_fixed
    }

    #[must_use]
    pub fn is_reference(&self) -> bool {
        self.is_reference
    }

    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.is_visible
    }

    #[must_use]
    pub fn is_projected(&self) -> bool {
        self.is_projected
    }

    /// `isReference` setter semantics for this entity: only the true→false transition
    /// succeeds (it breaks the link); false→true fails.
    pub(crate) fn set_is_reference(
        &mut self,
        value: bool,
    ) -> Result<(), crate::error::SketchError> {
        if !self.is_reference && value {
            return Err(crate::error::SketchError::InvalidArgument("isReference"));
        }
        self.is_reference = value;
        Ok(())
    }

    pub(crate) fn set_is_fixed(&mut self, value: bool) {
        self.is_fixed = value;
    }
}

/// A sketch curve. The concrete geometry is one of the `curve` variants; splines keep their
/// control points for the `is2D` test (splines additionally test their control points).
#[derive(Clone, Debug)]
pub struct SketchCurve {
    pub(crate) id: EntityId,
    pub(crate) name: Option<String>,
    pub(crate) kind: CurveKind,
    pub(crate) curve: CurveGeometry,
    pub(crate) is_fixed: bool,
    pub(crate) is_reference: bool,
    pub(crate) is_construction: bool,
    /// §6.5 `setCenterlineState` state: the curve is a centerline line (the axis-like line
    /// a revolve consumes). The flag keeps the profile and the construction flag
    /// unchanged — it does not affect profile closure or `isConstruction`.
    pub(crate) is_centerline: bool,
    /// An ellipse or elliptical arc created with a minor radius larger than its major
    /// radius keeps the caller's labels (§22.4: the supplied major vector and radius stay
    /// the major ones). The stored kernel geometry always has major ≥ minor, so when this is
    /// set the sketch-level major axis and radius are the kernel's minor ones; see
    /// [`SketchCurve::ellipse_major_axis`].
    pub(crate) ellipse_axes_swapped: bool,
    /// A control-point spline whose control frame (its control vertices joined by lines) is
    /// shown; hidden by default.
    pub(crate) is_frame_displayed: bool,
    /// The construction lines that belong to the curve: an ellipse's major and minor axis
    /// lines, or a control-point spline's control frame lines from its start. Empty for every
    /// other curve, and for one whose lines are gone.
    pub(crate) helper_lines: Vec<EntityId>,
    pub(crate) is_visible: bool,
    pub(crate) is_projected: bool,
    /// The sketch points this curve uses as defining points (§2.3 point sharing: a
    /// point-like creator input that is a SketchPoint is shared by the new geometry; a
    /// Point3D input creates a fresh point). Used by `connectedEntities` (§7.3).
    pub(crate) point_refs: Vec<EntityId>,
}

impl SketchCurve {
    /// A curve with the default entity flags (fresh geometry: visible, not fixed, not a
    /// reference, not construction, not projected).
    pub(crate) fn fresh(
        id: EntityId,
        kind: CurveKind,
        curve: CurveGeometry,
        point_refs: Vec<EntityId>,
    ) -> Self {
        Self {
            id,
            name: None,
            kind,
            curve,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_centerline: false,
            ellipse_axes_swapped: false,
            is_frame_displayed: false,
            helper_lines: Vec::new(),
            is_visible: true,
            is_projected: false,
            point_refs,
        }
    }
}

/// A fitted spline's condition at one of its fit points: a tangent in handle space (a
/// tangent handle's half-length vector over the spline's handle scale, or a blend's
/// continuity vector) and, beside it, an optional curvature vector (towards the centre of
/// curvature, of length 1/radius).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FitCondition {
    /// The fit point's index.
    pub index: usize,
    /// The tangent in handle space.
    pub tangent: Vector3,
    /// The curvature vector, if any.
    pub curvature: Option<Vector3>,
}

impl FitCondition {
    /// The condition carried through the similarity `m`: the tangent turns with it, the
    /// curvature also shrinks by its scale.
    #[must_use]
    pub fn transformed(&self, m: &Matrix4) -> Self {
        let turn = |v: Vector3| m.transform_vector(v);
        let scale = turn(Vector3::X).length();
        Self {
            index: self.index,
            tangent: {
                let t = turn(self.tangent);
                if scale > 0.0 { t * (1.0 / scale) } else { t }
            },
            curvature: self.curvature.map(|k| {
                let k = turn(k);
                if scale > 0.0 {
                    k * (1.0 / (scale * scale))
                } else {
                    k
                }
            }),
        }
    }
}

/// The analytic backing of a sketch curve. Lines and arcs/circles are stored in sketch space;
/// ellipses, elliptical arcs and conics carry their defining geometry (a conic stores its
/// rational NURBS form plus rho and the three defining points); splines store their control
/// polygon (and, for fitted splines, the fit points).
#[derive(Clone, Debug)]
pub enum CurveGeometry {
    Line(SketchLine),
    Arc(Arc3D),
    Circle(Circle3D),
    Ellipse(Ellipse3D),
    EllipticalArc(EllipticalArc3D),
    /// A conic curve (§8.7): a rational quadratic NURBS whose controls are the start, apex and
    /// end points with weights 1, ρ/(1−ρ), 1 and clamped knots repeating each endpoint three
    /// times (§22.5). The three defining points are kept for the `is2D` test and reconstruction.
    Conic {
        /// `None` when the curve could not be built (an extreme ρ or collinear points).
        nurbs: Option<NurbsCurve3>,
        rho: f64,
        control_points: Vec<Point3>,
    },
    ControlPointSpline {
        degree: u32,
        control_points: Vec<Point3>,
        knots: Vec<f64>,
    },
    /// A fitted spline (§8.10): the minimum-energy quintic through its fit points under its
    /// fit conditions (closed when the last fit point lies on the first). `curve` holds the
    /// stored curve when it is not that fit — a piece of a split or trimmed spline keeps the
    /// exact part of the original until its fit points next change.
    FittedSpline {
        degree: u32,
        fit_points: Vec<Point3>,
        conditions: Vec<FitCondition>,
        curve: Option<NurbsCurve3>,
    },
    /// A fixed spline stores its NURBS definition unchanged so `replaceGeometry` semantics
    /// (swap in a new NURBS) and `geometry` can be reproduced exactly: a rational input keeps
    /// its weights, a non-rational one carries `None`. `fit_points` is empty for fixed splines
    /// (no fit-point editing — §8.10); it is kept for the shared spline-point accessors.
    FixedSpline {
        degree: u32,
        control_points: Vec<Point3>,
        knots: Vec<f64>,
        weights: Option<Vec<f64>>,
        fit_points: Vec<Point3>,
    },
}

impl CurveGeometry {
    /// The control/fit points a spline variant tests for `is2D`; `None` for analytic curves.
    /// A fixed spline's curve is its NURBS, so it tests its control points (its fit points
    /// are inert data, see [`SketchCurve::is2d`]).
    #[must_use]
    pub fn spline_points(&self) -> Option<Vec<Point3>> {
        match self {
            Self::ControlPointSpline { control_points, .. }
            | Self::FixedSpline { control_points, .. } => Some(control_points.clone()),
            Self::FittedSpline { fit_points, .. } => Some(fit_points.clone()),
            Self::Line(_)
            | Self::Arc(_)
            | Self::Circle(_)
            | Self::Ellipse(_)
            | Self::EllipticalArc(_)
            | Self::Conic { .. } => None,
        }
    }
}

impl SketchCurve {
    /// The sketch-level `majorAxis` of an ellipse or elliptical arc (unit vector): the
    /// caller's major direction, even when the stored geometry had to swap the axes because
    /// the minor radius is the larger one (§22.4). `None` for other curves.
    #[must_use]
    pub fn ellipse_major_axis(&self) -> Option<Vector3> {
        let (major, normal) = match &self.curve {
            CurveGeometry::Ellipse(e) => (e.major_axis(), e.normal()),
            CurveGeometry::EllipticalArc(e) => (e.major_axis(), e.normal()),
            _ => return None,
        };
        Some(if self.ellipse_axes_swapped {
            major.cross(normal).normalized()
        } else {
            major
        })
    }

    /// The sketch-level `majorAxisRadius` and `minorAxisRadius` of an ellipse or elliptical
    /// arc, in the caller's labelling (§22.4). `None` for other curves.
    #[must_use]
    pub fn ellipse_radii(&self) -> Option<(f64, f64)> {
        let (major, minor) = match &self.curve {
            CurveGeometry::Ellipse(e) => (e.major_radius(), e.minor_radius()),
            CurveGeometry::EllipticalArc(e) => (e.major_radius(), e.minor_radius()),
            _ => return None,
        };
        Some(if self.ellipse_axes_swapped {
            (minor, major)
        } else {
            (major, minor)
        })
    }

    /// `is2D` for curves, tested with [`IS_2D_CURVE_TOLERANCE`] for both the point and the
    /// vector part. A line follows the line rule (its start point on the plane and its unit
    /// direction's z within tolerance — the end point is not tested on its own). Arcs,
    /// circles, ellipses and elliptical arcs follow the plane rule on their own plane (the
    /// sketch origin within tolerance of it and the unit normal within tolerance of ±Z).
    /// Splines and conics are 3D only when their control polygon is not coplanar with the
    /// sketch plane AND some control point lies strictly off the plane; a fitted spline tests
    /// its fit points (the crate keeps them in place of the fitted control points), a fixed
    /// spline its NURBS control points.
    #[must_use]
    pub fn is2d(&self) -> bool {
        match &self.curve {
            CurveGeometry::Line(l) => line_is_in_sketch_plane(l.start(), l.end()),
            CurveGeometry::Arc(a) => plane_is_sketch_plane(a.center(), a.normal()),
            CurveGeometry::Circle(c) => plane_is_sketch_plane(c.center(), c.normal()),
            CurveGeometry::Ellipse(e) => plane_is_sketch_plane(e.center(), e.normal()),
            CurveGeometry::EllipticalArc(ea) => plane_is_sketch_plane(ea.center(), ea.normal()),
            CurveGeometry::Conic { control_points, .. }
            | CurveGeometry::ControlPointSpline { control_points, .. }
            | CurveGeometry::FixedSpline { control_points, .. } => spline_is_2d(control_points),
            // The fitted curve's control points, which overshoot the fit points.
            CurveGeometry::FittedSpline { fit_points, .. } => {
                match crate::spline_fit::fitted_spline_curve(&self.curve) {
                    Some(curve) => spline_is_2d(&curve.control_points()),
                    None => spline_is_2d(fit_points),
                }
            }
        }
    }
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    #[must_use]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    #[must_use]
    pub fn kind(&self) -> CurveKind {
        self.kind
    }

    #[must_use]
    pub fn geometry(&self) -> &CurveGeometry {
        &self.curve
    }

    #[must_use]
    pub fn is_fixed(&self) -> bool {
        self.is_fixed
    }

    /// True for a control-point spline whose control frame is shown.
    #[must_use]
    pub fn is_control_frame_displayed(&self) -> bool {
        self.is_frame_displayed
    }

    /// `SketchEllipse.majorAxisLine` and `minorAxisLine`: the ellipse's construction axis
    /// lines, `None` for another curve or once either line is gone.
    #[must_use]
    pub fn ellipse_axis_lines(&self) -> Option<(EntityId, EntityId)> {
        match (self.kind, self.helper_lines.as_slice()) {
            (CurveKind::Ellipse, [major, minor]) => Some((*major, *minor)),
            _ => None,
        }
    }

    /// `SketchControlPointSpline.controlFrameLines`: the frame lines from the start, empty
    /// for another curve or a spline without a control frame.
    #[must_use]
    pub fn control_frame_lines(&self) -> &[EntityId] {
        if self.kind == CurveKind::ControlPointSpline {
            &self.helper_lines
        } else {
            &[]
        }
    }

    #[must_use]
    pub fn is_reference(&self) -> bool {
        self.is_reference
    }

    #[must_use]
    pub fn is_construction(&self) -> bool {
        self.is_construction
    }

    /// §6.5 `isCenterLine`: true when the curve is a centerline line. The state is set by
    /// `Sketch::set_centerline_state`; it leaves the construction flag and the profile
    /// participation unchanged.
    #[must_use]
    pub fn is_centerline(&self) -> bool {
        self.is_centerline
    }

    /// The sketch points this curve uses as defining points (§7.3 `connectedEntities`).
    #[must_use]
    pub fn point_refs(&self) -> &[EntityId] {
        &self.point_refs
    }

    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.is_visible
    }

    #[must_use]
    pub fn is_projected(&self) -> bool {
        self.is_projected
    }

    /// `isConstruction` setter (curves only — points and text have no such member).
    pub fn set_is_construction(&mut self, value: bool) {
        self.is_construction = value;
    }

    /// §6.5 centerline setter: sets the centerline state directly (the bulk API is
    /// `Sketch::set_centerline_state`, which applies `Toggle`/`Set`/`Normal` over a
    /// collection).
    pub fn set_is_centerline(&mut self, value: bool) {
        self.is_centerline = value;
    }

    /// `isReference` setter: only the true→false transition succeeds.
    pub fn set_is_reference(&mut self, value: bool) -> Result<(), crate::error::SketchError> {
        if !self.is_reference && value {
            return Err(crate::error::SketchError::InvalidArgument("isReference"));
        }
        self.is_reference = value;
        Ok(())
    }

    pub fn set_is_fixed(&mut self, value: bool) {
        self.is_fixed = value;
    }
}

/// Text entities: legacy text carries a placement matrix; multi-line and path text carry a
/// placement plane. `is2D` differs per variant: legacy text tests the placement matrix against
/// the identity under the matrix tolerance; multi-line/path text test plane coplanarity with
/// the sketch X-Y plane (the plane rule of curves — a plane at z = 5 is not coplanar even
/// though its normal is parallel to Z).
#[derive(Clone, Debug)]
pub struct SketchText {
    pub(crate) id: EntityId,
    pub(crate) name: Option<String>,
    pub(crate) kind: TextKind,
    pub(crate) content: String,
    /// Legacy text placement matrix (identity means 2D).
    pub(crate) matrix: Option<Matrix4>,
    /// Multi-line / path text placement plane.
    pub(crate) plane: Option<TextPlane>,
    pub(crate) is_fixed: bool,
    pub(crate) is_reference: bool,
    pub(crate) is_visible: bool,
    /// The height, font, angle, flips and layout kept from the input (§9.2).
    pub(crate) format: crate::text::TextFormat,
}

/// A text placement plane: origin and normal, in sketch space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TextPlane {
    origin: Point3,
    normal: Vector3,
}

impl TextPlane {
    #[must_use]
    pub fn new(origin: Point3, normal: Vector3) -> Self {
        Self { origin, normal }
    }

    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// Coplanar with the sketch X-Y plane under the plane rule of curves: the sketch origin
    /// lies within [`IS_2D_CURVE_TOLERANCE`] of the text plane and the unit normal is within
    /// the same tolerance of ±Z. A zero normal is never coplanar.
    #[must_use]
    pub fn is_coplanar_with_sketch_plane(&self) -> bool {
        plane_is_sketch_plane(self.origin, self.normal)
    }
}

impl SketchText {
    #[must_use]
    pub fn is2d(&self) -> bool {
        match self.kind {
            TextKind::LegacyText => match &self.matrix {
                Some(m) => matrix_is_identity(m),
                None => false,
            },
            _ => match &self.plane {
                Some(p) => p.is_coplanar_with_sketch_plane(),
                None => false,
            },
        }
    }

    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    #[must_use]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    #[must_use]
    pub fn kind(&self) -> TextKind {
        self.kind
    }

    #[must_use]
    pub fn content(&self) -> &str {
        &self.content
    }

    /// The definition and style the text keeps from its input.
    #[must_use]
    pub fn format(&self) -> &crate::text::TextFormat {
        &self.format
    }

    #[must_use]
    pub fn is_fixed(&self) -> bool {
        self.is_fixed
    }

    #[must_use]
    pub fn is_reference(&self) -> bool {
        self.is_reference
    }

    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.is_visible
    }

    /// `isReference` setter: only the true→false transition succeeds.
    pub fn set_is_reference(&mut self, value: bool) -> Result<(), crate::error::SketchError> {
        if !self.is_reference && value {
            return Err(crate::error::SketchError::InvalidArgument("isReference"));
        }
        self.is_reference = value;
        Ok(())
    }

    pub fn set_is_fixed(&mut self, value: bool) {
        self.is_fixed = value;
    }
}

fn z_ok(z: f64, tol: f64) -> bool {
    z.abs() <= tol
}

/// The legacy-text identity test (matches the reference behaviour): the matrix counts as the
/// identity when, for each of the four columns of the upper 3×4 block (row-major flat cells),
/// the sum of that column's three squared cell differences is ≤ [`IS_2D_MATRIX_TOLERANCE`]
/// squared; the homogeneous last row (cells 12..16) is never compared. The addition order
/// `(d_row1² + d_row0²) + d_row2²` is kept so the rounding matches the reference.
fn matrix_is_identity(m: &Matrix4) -> bool {
    let a = m.as_array();
    let b = Matrix4::IDENTITY.as_array();
    let tol_sq = IS_2D_MATRIX_TOLERANCE * IS_2D_MATRIX_TOLERANCE;
    (0..4).all(|c| {
        let d0 = a[c] - b[c];
        let d1 = a[4 + c] - b[4 + c];
        let d2 = a[8 + c] - b[8 + c];
        (d1 * d1 + d0 * d0) + d2 * d2 <= tol_sq
    })
}

/// Any sketch entity. The three Rust types above are the three API families.
#[derive(Clone, Debug)]
pub enum SketchEntity {
    Point(SketchPoint),
    Curve(SketchCurve),
    Text(SketchText),
}

impl SketchEntity {
    #[must_use]
    pub fn id(&self) -> EntityId {
        match self {
            Self::Point(p) => p.id,
            Self::Curve(c) => c.id,
            Self::Text(t) => t.id,
        }
    }

    /// `isReference` setter semantics: only the true→false transition succeeds (it breaks the
    /// link); false→true fails.
    pub fn set_is_reference(&mut self, value: bool) -> Result<(), crate::error::SketchError> {
        match self {
            Self::Point(p) => p.set_is_reference(value),
            Self::Curve(c) => c.set_is_reference(value),
            Self::Text(t) => t.set_is_reference(value),
        }
    }

    /// `isFixed` setter: plain settable booleans, always succeed.
    pub fn set_is_fixed(&mut self, value: bool) {
        match self {
            Self::Point(p) => p.set_is_fixed(value),
            Self::Curve(c) => c.set_is_fixed(value),
            Self::Text(t) => t.set_is_fixed(value),
        }
    }

    #[must_use]
    pub fn is2d(&self) -> bool {
        match self {
            Self::Point(p) => p.is2d(),
            Self::Curve(c) => c.is2d(),
            Self::Text(t) => t.is2d(),
        }
    }

    /// `isFixed` of whichever entity this is.
    #[must_use]
    pub fn is_fixed(&self) -> bool {
        match self {
            Self::Point(p) => p.is_fixed(),
            Self::Curve(c) => c.is_fixed(),
            Self::Text(t) => t.is_fixed(),
        }
    }

    pub(crate) fn set_id(&mut self, id: EntityId) {
        match self {
            Self::Point(p) => p.id = id,
            Self::Curve(c) => c.id = id,
            Self::Text(t) => t.id = id,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(z: f64) -> SketchPoint {
        SketchPoint {
            id: 0,
            name: None,
            point: Point3::new(1.0, 2.0, z),
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            is_projected: false,
        }
    }

    #[test]
    fn point_is2d_tests_sketch_z_within_tolerance() {
        // A point is 3D when `1e-6 < |z|`: the boundary is inclusive at 1e-6.
        assert!(point(0.0).is2d());
        assert!(point(IS_2D_POINT_TOLERANCE).is2d());
        assert!(point(-IS_2D_POINT_TOLERANCE).is2d());
        assert!(!point(IS_2D_POINT_TOLERANCE * 2.0).is2d());
        assert!(!point(-1.0).is2d());
    }

    /// A curve with the given geometry, for the is2D boundary tests.
    fn curve_of_geometry(kind: CurveKind, curve: CurveGeometry) -> SketchCurve {
        SketchCurve::fresh(0, kind, curve, Vec::new())
    }

    fn line_curve(start: Point3, end: Point3) -> SketchCurve {
        curve_of_geometry(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(start, end)),
        )
    }

    #[test]
    fn line_is2d_tests_the_start_point_and_the_unit_direction() {
        // From (0,0,0) to (3,3,z): the unit direction's z is z / sqrt(18 + z²), so the line
        // stays 2D up to z ≈ 4.2426e-6 even though its end point is off the plane.
        let to = |z: f64| line_curve(Point3::ORIGIN, Point3::new(3.0, 3.0, z));
        let zs = [0.0, 1e-6, 1.01e-6, 2e-6, 4.2e-6, 4.3e-6, 1e-5];
        let got: Vec<bool> = zs.iter().map(|&z| to(z).is2d()).collect();
        assert_eq!(got, vec![true, true, true, true, true, false, false]);
        // The free end points follow the point rule: only z = 1e-6 is 2D.
        let ends: Vec<bool> = zs[1..].iter().map(|&z| point(z).is2d()).collect();
        assert_eq!(ends, vec![true, false, false, false, false, false]);
        // A line lifted parallel to the plane: the start decides.
        assert!(line_curve(Point3::new(0.0, 0.0, 0.9e-6), Point3::new(3.0, 3.0, 0.9e-6)).is2d());
        assert!(!line_curve(Point3::new(0.0, 0.0, 1.5e-6), Point3::new(3.0, 3.0, 1.5e-6)).is2d());
        // A short line tilts out sooner: its unit direction's z is 1e-5.
        assert!(!line_curve(Point3::ORIGIN, Point3::new(0.001, 0.0, 1e-8)).is2d());
    }

    #[test]
    fn circle_is2d_tests_its_plane_against_the_sketch_plane() {
        let circle = |center: Point3, normal: Vector3| {
            curve_of_geometry(
                CurveKind::Circle,
                CurveGeometry::Circle(
                    Circle3D::create_proper(center, normal, 1.0).expect("circle"),
                ),
            )
        };
        assert!(circle(Point3::new(5.0, 0.0, 1e-6), Vector3::Z).is2d());
        assert!(!circle(Point3::new(5.0, 0.0, 1.1e-6), Vector3::Z).is2d());
        assert!(circle(Point3::ORIGIN, Vector3::new(1e-7, 0.0, 1.0).normalized()).is2d());
        assert!(!circle(Point3::ORIGIN, Vector3::new(2e-6, 0.0, 1.0).normalized()).is2d());
        // A normal of −Z is turned to the +Z side first.
        assert!(circle(Point3::new(5.0, 0.0, 0.0), -Vector3::Z).is2d());
    }

    #[test]
    fn spline_is2d_accepts_a_control_polygon_in_the_sketch_plane() {
        let spline = |points: &[Point3]| {
            curve_of_geometry(
                CurveKind::ControlPointSpline,
                CurveGeometry::ControlPointSpline {
                    degree: 2,
                    control_points: points.to_vec(),
                    knots: Vec::new(),
                },
            )
        };
        // Every control point within 1e-6 of the plane.
        assert!(
            spline(&[
                Point3::ORIGIN,
                Point3::new(1.0, 1.0, 0.5e-6),
                Point3::new(2.0, 0.0, 0.0),
            ])
            .is2d()
        );
        // A middle point at 2e-6: the polygon's own plane tilts away from the sketch plane.
        assert!(
            !spline(&[
                Point3::ORIGIN,
                Point3::new(1.0, 1.0, 2e-6),
                Point3::new(2.0, 0.0, 0.0),
            ])
            .is2d()
        );
        // A polygon in a plane through the origin whose normal is within 5e-7 of Z is 2D,
        // although two control points lie 5e-6 off the plane.
        assert!(
            spline(&[
                Point3::ORIGIN,
                Point3::new(10.0, 0.0, 0.0),
                Point3::new(10.0, 10.0, 5e-6),
                Point3::new(0.0, 10.0, 5e-6),
            ])
            .is2d()
        );
    }

    #[test]
    fn fixed_spline_is2d_tests_control_points_only() {
        let in_plane = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ];
        let off_plane = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 2e-3),
            Point3::new(2.0, 0.0, 0.0),
        ];
        let fixed = |controls: [Point3; 3], fits: [Point3; 3]| {
            curve_of_geometry(
                CurveKind::FixedSpline,
                CurveGeometry::FixedSpline {
                    degree: 2,
                    control_points: controls.to_vec(),
                    knots: vec![0.0, 1.0, 2.0],
                    weights: None,
                    fit_points: fits.to_vec(),
                },
            )
        };
        // Consistent in-plane fixed spline: 2D.
        assert!(fixed(in_plane, in_plane).is2d());
        // The original's spline test inspects control points only, and a fixed spline's
        // curve is its NURBS: by the convex-hull property, in-plane control points put the
        // whole curve in the plane. Off-plane fit points are inert data (the reference's
        // fixed splines carry no fit points, §8.10), so they cannot make the curve 3D.
        assert!(fixed(in_plane, off_plane).is2d());
        // An off-plane control point fails the control-point test.
        assert!(!fixed(off_plane, in_plane).is2d());
    }

    #[test]
    fn sketch_line_allows_zero_length() {
        let z = SketchLine::new(Point3::ORIGIN, Point3::ORIGIN);
        assert!(z.is_zero_length());
        assert!(z.to_line3d().is_none());
        let l = SketchLine::new(Point3::new(0.0, 0.0, 0.0), Point3::new(3.0, 4.0, 0.0));
        assert!((l.length() - 5.0).abs() < 1e-12);
        assert!(l.to_line3d().is_some());
    }

    #[test]
    fn reference_setter_only_true_to_false() {
        let mut e = SketchEntity::Point(point(0.0));
        // false→true fails.
        assert!(e.set_is_reference(true).is_err());
        assert!(!matches!(&e, SketchEntity::Point(p) if p.is_reference));
        // Set true through the projected-geometry path, then break the link.
        if let SketchEntity::Point(p) = &mut e {
            p.is_reference = true;
        }
        assert!(e.set_is_reference(false).is_ok());
        assert!(!matches!(&e, SketchEntity::Point(p) if p.is_reference));
    }

    #[test]
    fn legacy_text_is2d_is_identity_matrix() {
        let mut t = SketchText {
            id: 0,
            name: None,
            kind: TextKind::LegacyText,
            content: "hi".into(),
            matrix: Some(Matrix4::IDENTITY),
            plane: None,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        };
        assert!(t.is2d());
        // A pure translation is not identity: legacy text off the plane is 3D.
        let mut translated = Matrix4::IDENTITY;
        translated.set_cell(0, 3, 1.0).expect("valid cell index");
        t.matrix = Some(translated);
        assert!(!t.is2d());
    }

    #[test]
    fn multiline_text_is2d_tests_plane_coplanarity() {
        let t = SketchText {
            id: 0,
            name: None,
            kind: TextKind::MultiLineText,
            content: "hi".into(),
            matrix: None,
            plane: Some(TextPlane::new(Point3::ORIGIN, Vector3::Z)),
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        };
        assert!(t.is2d());
    }

    #[test]
    fn multiline_text_plane_at_z5_is_not_coplanar() {
        // A plane whose normal is parallel to Z but which sits at z = 5 is not coplanar with
        // the sketch X-Y plane.
        let p = TextPlane::new(Point3::new(0.0, 0.0, 5.0), Vector3::Z);
        assert!(!p.is_coplanar_with_sketch_plane());
        let t = SketchText {
            id: 0,
            name: None,
            kind: TextKind::PathText,
            content: "hi".into(),
            matrix: None,
            plane: Some(p),
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        };
        assert!(!t.is2d());
    }

    #[test]
    fn tilted_arc_about_centre_z0_is_not_2d() {
        // An arc whose centre lies at z = 0 but whose normal is tilted out of ±Z is not 2D.
        let normal = Vector3::new(1.0, 1.0, 0.0).normalized();
        let reference = Vector3::new(-1.0, 1.0, 0.0).normalized();
        let arc = Arc3D::create_proper(Point3::ORIGIN, normal, reference, 1.0, 0.0, 1.0)
            .expect("valid arc");
        let curve = SketchCurve {
            id: 0,
            name: None,
            kind: CurveKind::Arc,
            curve: CurveGeometry::Arc(arc),
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_centerline: false,
            ellipse_axes_swapped: false,
            is_frame_displayed: false,
            helper_lines: Vec::new(),
            is_visible: true,
            is_projected: false,
            point_refs: Vec::new(),
        };
        assert!(!curve.is2d());
        let _ = arc;
    }

    /// Legacy text `is2D` compares the placement matrix against the identity under the
    /// matrix tolerance: each
    /// column of the upper 3×4 block must have its sum of squared cell differences ≤ `1e-12`
    /// squared, so a perturbation exactly at the tolerance still counts as the identity while
    /// a larger one does not. Multi-line text tests plane coplanarity instead.
    ///
    /// STEP 5 made text constructible through the public API (`Sketch::add_text`); the
    /// constructible identity case is pinned in `text::add_text_legacy_is_2d_at_origin`.
    /// The perturbed-matrix arms below stay struct-literal: the public creators compose only
    /// exact translation/rotation/mirror matrices, so a perturbed placement matrix is a
    /// floating-point case the public API cannot express.
    #[test]
    fn legacy_text_is2d_matrix_tolerance() {
        let mut at_tolerance = Matrix4::IDENTITY;
        at_tolerance
            .set_cell(1, 2, IS_2D_MATRIX_TOLERANCE)
            .expect("valid cell index");
        let mut outside = Matrix4::IDENTITY;
        outside.set_cell(1, 2, 1e-6).expect("valid cell index");
        let mut rounded_over = Matrix4::IDENTITY;
        rounded_over
            .set_cell(0, 0, 1.0 + 1e-12)
            .expect("valid cell index");
        let legacy = |matrix: Matrix4| {
            SketchEntity::Text(SketchText {
                id: 0,
                name: None,
                kind: TextKind::LegacyText,
                content: String::new(),
                matrix: Some(matrix),
                plane: None,
                is_fixed: false,
                is_reference: false,
                is_visible: true,
                format: Default::default(),
            })
        };
        assert!(legacy(Matrix4::IDENTITY).is2d());
        // Exactly at the tolerance: the squared difference equals tol² and the
        // comparison is boundary inclusive.
        assert!(legacy(at_tolerance).is2d());
        // Well outside the tolerance.
        assert!(!legacy(outside).is2d());
        // `1.0 + 1e-12` rounds up in f64 (4504 ulps above 1.0), so the actual cell difference
        // is slightly larger than the tolerance and its square exceeds tol² — the reference does
        // the same f64 arithmetic and reports the same result.
        assert!(!legacy(rounded_over).is2d());
        // Multi-line text tests plane coplanarity instead: a plane at z = 5 with a Z-parallel
        // normal is not coplanar with the sketch X-Y plane.
        let multiline = SketchEntity::Text(SketchText {
            id: 0,
            name: None,
            kind: TextKind::MultiLineText,
            content: String::new(),
            matrix: None,
            plane: Some(TextPlane::new(Point3::new(0.0, 0.0, 5.0), Vector3::Z)),
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format: Default::default(),
        });
        assert!(!multiline.is2d());
    }

    fn curve(kind: CurveKind, geometry: CurveGeometry) -> SketchCurve {
        SketchCurve {
            id: 0,
            name: None,
            kind,
            curve: geometry,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_centerline: false,
            ellipse_axes_swapped: false,
            is_frame_displayed: false,
            helper_lines: Vec::new(),
            is_visible: true,
            is_projected: false,
            point_refs: Vec::new(),
        }
    }

    fn ellipse_at(center: Point3, normal: Vector3, major_axis: Vector3) -> CurveGeometry {
        CurveGeometry::Ellipse(
            Ellipse3D::create_proper(center, normal, major_axis, 3.0, 2.0).expect("valid ellipse"),
        )
    }

    fn elliptical_arc_at(center: Point3, normal: Vector3, major_axis: Vector3) -> CurveGeometry {
        CurveGeometry::EllipticalArc(
            EllipticalArc3D::create_proper(
                center,
                normal,
                major_axis,
                3.0,
                2.0,
                0.0,
                std::f64::consts::FRAC_PI_2,
            )
            .expect("valid elliptical arc"),
        )
    }

    fn conic_at(points: [Point3; 3]) -> CurveGeometry {
        // The §22.5 rational quadratic form: weights 1, ρ/(1−ρ), 1 with ρ = 0.5 and clamped
        // knots repeating each endpoint three times.
        let rho = 0.5;
        CurveGeometry::Conic {
            nurbs: Some(
                NurbsCurve3::create_rational(
                    &points,
                    2,
                    &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                    &[1.0, rho / (1.0 - rho), 1.0],
                    false,
                )
                .expect("valid rational quadratic"),
            ),
            rho,
            control_points: points.to_vec(),
        }
    }

    #[test]
    fn ellipse_is2d_requires_planar_centre_and_z_normal() {
        // In-plane ellipse about a centre at z = 0: 2D.
        assert!(
            curve(
                CurveKind::Ellipse,
                ellipse_at(Point3::ORIGIN, Vector3::Z, Vector3::X)
            )
            .is2d()
        );
        // A centre above the plane is not 2D even with a +Z normal.
        assert!(
            !curve(
                CurveKind::Ellipse,
                ellipse_at(Point3::new(0.0, 0.0, 1.0), Vector3::Z, Vector3::X)
            )
            .is2d()
        );
        // A tilted normal about a centre at z = 0 is not 2D (the centre test alone is not
        // enough — same rule as circles and arcs).
        assert!(
            !curve(
                CurveKind::Ellipse,
                ellipse_at(
                    Point3::ORIGIN,
                    Vector3::new(1.0, 1.0, 0.0).normalized(),
                    Vector3::new(-1.0, 1.0, 0.0).normalized(),
                )
            )
            .is2d()
        );
    }

    #[test]
    fn elliptical_arc_is2d_requires_planar_centre_and_z_normal() {
        assert!(
            curve(
                CurveKind::EllipticalArc,
                elliptical_arc_at(Point3::ORIGIN, Vector3::Z, Vector3::X)
            )
            .is2d()
        );
        assert!(
            !curve(
                CurveKind::EllipticalArc,
                elliptical_arc_at(Point3::new(0.0, 0.0, 1.0), Vector3::Z, Vector3::X)
            )
            .is2d()
        );
        assert!(
            !curve(
                CurveKind::EllipticalArc,
                elliptical_arc_at(
                    Point3::ORIGIN,
                    Vector3::new(1.0, 1.0, 0.0).normalized(),
                    Vector3::new(-1.0, 1.0, 0.0).normalized(),
                )
            )
            .is2d()
        );
    }

    #[test]
    fn conic_is2d_tests_its_defining_points() {
        // A conic follows the spline rule on its three defining points: all at z = 0 is 2D;
        // a defining point lifted far off the plane tilts the polygon out of it.
        let planar = [
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 3.0, 0.0),
            Point3::new(5.0, 1.0, 0.0),
        ];
        assert!(curve(CurveKind::Conic, conic_at(planar)).is2d());
        let lifted = [planar[0], planar[1], Point3::new(5.0, 1.0, 1.0)];
        assert!(!curve(CurveKind::Conic, conic_at(lifted)).is2d());
        let lifted_start = [Point3::new(1.0, 1.0, 1.0), planar[1], planar[2]];
        assert!(!curve(CurveKind::Conic, conic_at(lifted_start)).is2d());
    }
}

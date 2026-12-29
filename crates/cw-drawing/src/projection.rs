//! View geometry from design bodies: orthographic and perspective projection with hidden-line
//! removal and silhouette extraction (the local counterpart of the view compute of drawing
//! spec §12; the algorithm is ours, only the results are compared).
//!
//! The pipeline per view:
//!
//! 1. Every body is placed in design space (its transform), and every face is prepared: its
//!    surface, its boundary loops sampled in 3D and in surface parameters, and its extent.
//! 2. Every drawable edge (not a seam; a tangent edge only when tangent edges are shown) is
//!    split into visible and hidden pieces: points along the edge are tested by casting a ray
//!    toward the viewer against every face; a change of state is located by bisection.
//! 3. Every curved face contributes its silhouette: the locus where the surface normal is at
//!    right angles to the line of sight, traced on a parameter grid (marching squares with
//!    bisection on the grid edges), clipped to the face and split the same way.
//! 4. Each piece is projected to the view plane as the simplest exact shape: a line, arc,
//!    circle or ellipse for analytic edges, a polyline for polyline edges and a spline
//!    otherwise; silhouette chains are fitted (line, arc, circle, spline).
//!
//! Lengths are model centimetres; view coordinates are the projection onto the frame's x/y.

use std::f64::consts::TAU;

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Line3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};
use cw_topology::{EdgeId, FaceId};

use crate::enums::{PerspectiveLensLengthTypes, TangentEdgeDisplayTypes, ViewOrientationTypes};
use crate::geometry2d::{ViewGeometry, fit_chain};

/// An orthonormal view frame: `x` to the right, `y` up, `z` toward the viewer.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ViewFrame {
    /// Screen right.
    #[serde(with = "crate::serde_util::v3")]
    pub x: Vector3,
    /// Screen up.
    #[serde(with = "crate::serde_util::v3")]
    pub y: Vector3,
    /// Toward the viewer (the line of sight is `-z`).
    #[serde(with = "crate::serde_util::v3")]
    pub z: Vector3,
}

impl ViewFrame {
    /// A frame from a right and an up direction (orthonormalised; `None` when degenerate).
    #[must_use]
    pub fn new(right: Vector3, up: Vector3) -> Option<Self> {
        let x = right.try_normalized()?;
        let y = (up - x * up.dot(x)).try_normalized()?;
        let z = x.cross(y);
        Some(Self { x, y, z })
    }

    /// A frame looking from `eye_direction` (pointing from the model to the viewer) with
    /// `up` kept vertical where possible.
    #[must_use]
    pub fn from_eye(eye_direction: Vector3, up: Vector3) -> Option<Self> {
        let z = eye_direction.try_normalized()?;
        let mut y = up - z * up.dot(z);
        if y.length() <= 1e-9 {
            // Looking along the up direction: keep the screen x as the design X.
            let fallback = if z.dot(Vector3::X).abs() < 0.9 {
                Vector3::X
            } else {
                Vector3::Y
            };
            let x = (fallback - z * fallback.dot(z)).try_normalized()?;
            y = z.cross(x);
        }
        let y = y.try_normalized()?;
        let x = y.cross(z);
        Some(Self { x, y, z })
    }

    /// The standard frames of the view orientations. The design's +Y is up and the front
    /// view looks along -Z. `None` for `Unknown`.
    #[must_use]
    pub fn for_orientation(orientation: ViewOrientationTypes) -> Option<Self> {
        let v = Vector3::new;
        let (eye, up) = match orientation {
            ViewOrientationTypes::Front => (v(0.0, 0.0, 1.0), Vector3::Y),
            ViewOrientationTypes::Back => (v(0.0, 0.0, -1.0), Vector3::Y),
            ViewOrientationTypes::Top => (v(0.0, 1.0, 0.0), v(0.0, 0.0, -1.0)),
            // Top and bottom both keep the design front (-Z) up on the sheet.
            ViewOrientationTypes::Bottom => (v(0.0, -1.0, 0.0), v(0.0, 0.0, -1.0)),
            ViewOrientationTypes::Right => (v(1.0, 0.0, 0.0), Vector3::Y),
            ViewOrientationTypes::Left => (v(-1.0, 0.0, 0.0), Vector3::Y),
            ViewOrientationTypes::IsoTopRight => (v(1.0, 1.0, 1.0), Vector3::Y),
            ViewOrientationTypes::IsoTopLeft => (v(-1.0, 1.0, 1.0), Vector3::Y),
            ViewOrientationTypes::IsoBottomRight => (v(1.0, -1.0, 1.0), Vector3::Y),
            ViewOrientationTypes::IsoBottomLeft => (v(-1.0, -1.0, 1.0), Vector3::Y),
            ViewOrientationTypes::Unknown => return None,
        };
        Self::from_eye(eye, up)
    }

    /// The frame of a view projected from this one toward the sheet side `(sx, sy)`
    /// (each -1, 0 or 1, not both 0). Orthogonal sides turn the camera a quarter turn; a
    /// diagonal gives the isometric view toward that corner. First-angle projection shows
    /// the opposite side.
    #[must_use]
    pub fn projected(&self, sx: i32, sy: i32, third_angle: bool) -> Option<Self> {
        let s = if third_angle { 1.0 } else { -1.0 };
        let (fx, fy) = (f64::from(sx) * s, f64::from(sy) * s);
        if sx != 0 && sy != 0 {
            // The camera orbits 45 degrees about the parent's up axis and then by
            // DIAGONAL_VIEW_ELEVATION about its own right axis; the up vector follows.
            let h = std::f64::consts::FRAC_PI_4 * fx;
            let v = -DIAGONAL_VIEW_ELEVATION * fy;
            let (sh, ch, sv, cv) = (h.sin(), h.cos(), v.sin(), v.cos());
            let z = self.x * (sh * cv) + self.y * (-sv) + self.z * (ch * cv);
            let y = self.x * (sh * sv) + self.y * cv + self.z * (ch * sv);
            let x = y.cross(z);
            return Some(Self { x, y, z });
        }
        if sx != 0 {
            // Quarter turn about the screen up axis.
            let z = self.x * fx;
            let x = self.z * (-fx);
            return Some(Self { x, y: self.y, z });
        }
        if sy != 0 {
            // Quarter turn about the screen right axis.
            let z = self.y * fy;
            let y = self.z * (-fy);
            return Some(Self { x: self.x, y, z });
        }
        None
    }

    /// The frame of an auxiliary view: looking along the in-plane direction at right angles
    /// to the 2D line direction `line_dir`, from the side `toward` (a 2D vector pointing
    /// from the line toward the placement), with the line running horizontally.
    #[must_use]
    pub fn auxiliary(&self, line_dir: Vector2, toward: Vector2, third_angle: bool) -> Option<Self> {
        let d = line_dir.try_normalized()?;
        let mut n = d.perp();
        if n.dot(toward) < 0.0 {
            n *= -1.0;
        }
        // The view is the parent folded about the edge: the edge keeps its direction on the
        // sheet, and the parent's depth runs along the fold normal `n`, toward the parent in
        // third-angle projection (the view looks from the placement side) and away from it in
        // first-angle projection.
        let along = self.x * d.x + self.y * d.y;
        let depth = if third_angle { self.z * -1.0 } else { self.z };
        let x = along * d.x + depth * n.x;
        let y = along * d.y + depth * n.y;
        let z = x.cross(y);
        Some(Self { x, y, z })
    }

    /// The 2D view coordinates of a point.
    #[must_use]
    pub fn project(&self, p: Point3) -> Point2 {
        let v = p.as_vector();
        Point2::new(v.dot(self.x), v.dot(self.y))
    }

    /// The depth of a point (larger is nearer the viewer).
    #[must_use]
    pub fn depth(&self, p: Point3) -> f64 {
        p.as_vector().dot(self.z)
    }
}

/// How model points reach the view plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Projector {
    /// Parallel projection along `-z`.
    Orthographic(ViewFrame),
    /// Central projection from an eye point; points at `focus_depth` keep scale 1.
    Perspective {
        /// The frame (its `z` points from the model toward the eye).
        frame: ViewFrame,
        /// The eye point.
        eye: Point3,
        /// Distance from the eye to the plane of unit scale.
        focus: f64,
    },
}

impl Projector {
    /// A perspective projector framing a model extent `(min, max)` with a lens length.
    #[must_use]
    pub fn perspective(
        frame: ViewFrame,
        extent: (Point3, Point3),
        lens: PerspectiveLensLengthTypes,
    ) -> Self {
        // The camera frames the model box grown by 2.5 % of its diagonal on every side with
        // the lens's field of view, 2·atan(18 mm / focal length) (a 36 mm frame), and looks
        // at the box centre from d = depth/2 + max(width, height) / (2·tan(fov/2)). Image
        // sizes are kept at the target distance.
        let (a, b) = extent;
        let center = a.midpoint(b);
        let grow = 0.025 * a.distance_to(b);
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for i in 0..8 {
            let c = Point3::new(
                if i & 1 == 0 { a.x } else { b.x },
                if i & 2 == 0 { a.y } else { b.y },
                if i & 4 == 0 { a.z } else { b.z },
            ) - center;
            for (k, axis) in [frame.x, frame.y, frame.z].iter().enumerate() {
                let v = c.dot(*axis);
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
        let w = hi[0] - lo[0] + 2.0 * grow;
        let h = hi[1] - lo[1] + 2.0 * grow;
        let dz = hi[2] - lo[2] + 2.0 * grow;
        let half_fov = (18.0 / lens.millimeters()).atan();
        let distance = (0.5 * dz + w.max(h) / (2.0 * half_fov.tan())).max(1e-9);
        let eye = center + frame.z * distance;
        Projector::Perspective {
            frame,
            eye,
            focus: distance,
        }
    }

    /// The frame.
    #[must_use]
    pub fn frame(&self) -> &ViewFrame {
        match self {
            Projector::Orthographic(f) | Projector::Perspective { frame: f, .. } => f,
        }
    }

    /// The 2D view coordinates of a point.
    #[must_use]
    pub fn project(&self, p: Point3) -> Point2 {
        match self {
            Projector::Orthographic(f) => f.project(p),
            Projector::Perspective { frame, eye, focus } => {
                let r = p - *eye;
                let depth = (-r.dot(frame.z)).max(1e-9);
                let k = focus / depth;
                Point2::new(r.dot(frame.x) * k, r.dot(frame.y) * k)
            }
        }
    }

    /// The depth of a point (larger is nearer the viewer).
    #[must_use]
    pub fn depth(&self, p: Point3) -> f64 {
        self.frame().depth(p)
    }

    /// The ray from a point toward the viewer: unit direction and the largest useful
    /// parameter (`None`: unbounded).
    #[must_use]
    pub fn ray(&self, p: Point3) -> (Vector3, Option<f64>) {
        match self {
            Projector::Orthographic(f) => (f.z, None),
            Projector::Perspective { eye, .. } => {
                let d = *eye - p;
                let len = d.length();
                if len <= 1e-12 {
                    (self.frame().z, Some(0.0))
                } else {
                    (d * (1.0 / len), Some(len))
                }
            }
        }
    }
}

/// Hidden-line options of one view.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HlrOptions {
    /// Whether hidden pieces are kept (as hidden curves).
    pub hidden: bool,
    /// Tangent-edge display.
    pub tangent: TangentEdgeDisplayTypes,
}

impl Default for HlrOptions {
    fn default() -> Self {
        Self {
            hidden: false,
            tangent: TangentEdgeDisplayTypes::Off,
        }
    }
}

/// What a projected curve comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CurveOrigin {
    /// An edge of a body (body index into the input, edge id).
    Edge {
        /// Body index.
        body: usize,
        /// Edge id.
        #[serde(with = "crate::serde_util::edge_id")]
        edge: EdgeId,
    },
    /// The silhouette of a face.
    Silhouette {
        /// Body index.
        body: usize,
        /// Face id.
        #[serde(with = "crate::serde_util::face_id")]
        face: FaceId,
    },
}

/// One projected curve piece.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ProjectedCurve {
    /// The shape in view coordinates (model centimetres).
    pub geometry: ViewGeometry,
    /// False for a hidden piece.
    pub visible: bool,
    /// True for a tangent edge.
    pub tangent: bool,
    /// The source.
    pub origin: CurveOrigin,
}

/// The shape of a whole model edge in view coordinates: `x` and `y` as on the screen, `z`
/// toward the viewer (model centimetres).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum EdgeCurve3 {
    /// A straight edge.
    Line {
        /// The point at the low end of the parameter range.
        start: [f64; 3],
        /// The point at the high end.
        end: [f64; 3],
    },
    /// A circular edge.
    Arc {
        /// Centre.
        center: [f64; 3],
        /// Radius.
        radius: f64,
        /// The point at the low end of the parameter range.
        start: [f64; 3],
        /// The point at the high end.
        end: [f64; 3],
        /// A full circle.
        closed: bool,
    },
    /// Any other edge.
    Other {
        /// The point at the low end of the parameter range.
        start: [f64; 3],
        /// The point at the high end.
        end: [f64; 3],
    },
}

/// One model edge shown by a view, whole: what a drawing view keeps of an edge besides its
/// visible and hidden pieces.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ProjectedEdge {
    /// The source: a model edge or the silhouette of a face.
    pub origin: CurveOrigin,
    /// Raw index of the model vertex at the low end of the parameter range (none for a
    /// silhouette).
    pub start_vertex: Option<u32>,
    /// Raw index of the model vertex at the high end.
    pub end_vertex: Option<u32>,
    /// A tangent (smooth) edge.
    pub tangent: bool,
    /// At least one piece of the edge is visible.
    pub visible: bool,
    /// The whole edge projected (view coordinates, model centimetres).
    pub geometry: ViewGeometry,
    /// The whole edge in view coordinates.
    pub curve: EdgeCurve3,
    /// Its handle in the view, given when the view is regenerated: dimensions attach to the
    /// whole edge through it when no drawn piece ends where they measure.
    #[serde(default)]
    pub handle: u64,
}

impl EdgeCurve3 {
    fn of(curve: &Curve3D, t0: f64, t1: f64, frame: &ViewFrame, closed: bool) -> Option<Self> {
        let v = |p: Point3| [frame.project(p).x, frame.project(p).y, frame.depth(p)];
        let (s, e) = (v(curve.point_at(t0).ok()?), v(curve.point_at(t1).ok()?));
        Some(match curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => Self::Line { start: s, end: e },
            Curve3D::Circle(c) => Self::Arc {
                center: v(c.center()),
                radius: c.radius(),
                start: s,
                end: e,
                closed,
            },
            Curve3D::Arc(a) => Self::Arc {
                center: v(a.center()),
                radius: a.radius(),
                start: s,
                end: e,
                closed,
            },
            _ => Self::Other { start: s, end: e },
        })
    }

    /// Whether every number describing the curve is finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        let p = |q: &[f64; 3]| q.iter().all(|v| v.is_finite());
        match self {
            Self::Line { start, end } | Self::Other { start, end } => p(start) && p(end),
            Self::Arc {
                center,
                radius,
                start,
                end,
                ..
            } => p(center) && radius.is_finite() && p(start) && p(end),
        }
    }

    /// The curve placed on the sheet: `x` and `y` through the placement, `z` scaled alike.
    #[must_use]
    pub fn placed(&self, p: &crate::geometry2d::Placement) -> Self {
        let m = |q: [f64; 3]| {
            let xy = p.map(Point2::new(q[0], q[1]));
            [xy.x, xy.y, q[2] * p.k]
        };
        match self {
            Self::Line { start, end } => Self::Line {
                start: m(*start),
                end: m(*end),
            },
            Self::Arc {
                center,
                radius,
                start,
                end,
                closed,
            } => Self::Arc {
                center: m(*center),
                radius: radius * p.k,
                start: m(*start),
                end: m(*end),
                closed: *closed,
            },
            Self::Other { start, end } => Self::Other {
                start: m(*start),
                end: m(*end),
            },
        }
    }
}

/// The elevation (radians) of a projected view placed on a diagonal of its parent: close to,
/// but not exactly, the true isometric angle.
pub const DIAGONAL_VIEW_ELEVATION: f64 = 0.613_657_765_001_090_4;

/// Fraction of its parameter length trimmed from each end of every visible piece of an open
/// tangent edge shown shortened: half of one tenth, where the tenth is the double nearest
/// `1 - 0.9` (so the value sits one unit in the last place below 0.05).
pub const SHORTENED_TANGENT_FRACTION: f64 = 0.5 * 0.099_999_999_999_999_98;

/// The parameter range left of a visible tangent-edge piece `[a, b]` shown shortened.
#[must_use]
pub fn shortened_piece(a: f64, b: f64) -> (f64, f64) {
    let cut = SHORTENED_TANGENT_FRACTION * (b - a);
    (a + cut, b - cut)
}

// ---------------------------------------------------------------------------------------
// Scene preparation
// ---------------------------------------------------------------------------------------

#[derive(Debug)]
struct PreparedFace {
    surface: Surface,
    plane: Option<(Point3, Vector3)>,
    loops3d: Vec<Vec<Point3>>,
    loops_uv: Vec<Vec<Point2>>,
    boundary: Vec<Curve3D>,
    period_u: Option<f64>,
    period_v: Option<f64>,
    proj_lo: Point2,
    proj_hi: Point2,
    depth_max: f64,
    body: usize,
    id: FaceId,
}

#[derive(Debug)]
struct Scene {
    faces: Vec<PreparedFace>,
    diag: f64,
    eps: f64,
    boundary_tol: f64,
    strict_tol: f64,
}

fn curve_range(curve: &Curve3D) -> Option<(f64, f64)> {
    let r = curve.parameter_range();
    (r.start.is_finite() && r.end.is_finite() && r.end > r.start).then_some((r.start, r.end))
}

fn curve_segments(curve: &Curve3D) -> usize {
    match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => 1,
        Curve3D::Arc(a) => ((a.sweep().abs() / (TAU / 64.0)).ceil() as usize).clamp(4, 64),
        Curve3D::Circle(_) | Curve3D::Ellipse(_) => 64,
        Curve3D::EllipticalArc(a) => {
            ((a.sweep().abs() / (TAU / 64.0)).ceil() as usize).clamp(4, 64)
        }
        Curve3D::Polyline(_) | Curve3D::Nurbs(_) => 48,
        _ => 48,
    }
}

fn sample_curve(curve: &Curve3D, forward: bool) -> Vec<Point3> {
    let Some((t0, t1)) = curve_range(curve) else {
        return Vec::new();
    };
    let n = curve_segments(curve);
    let mut pts: Vec<Point3> = (0..=n)
        .filter_map(|i| curve.point_at(t0 + (t1 - t0) * (i as f64 / n as f64)).ok())
        .collect();
    if !forward {
        pts.reverse();
    }
    pts
}

fn unwrap(value: f64, previous: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) if p > 0.0 => {
            let mut v = value;
            while v - previous > 0.5 * p {
                v -= p;
            }
            while previous - v > 0.5 * p {
                v += p;
            }
            v
        }
        _ => value,
    }
}

/// Faces and edges of a body placed in design space.
type PlacedGeometry = (Vec<(FaceId, Surface)>, Vec<(EdgeId, Curve3D)>);

fn transform_body_geometry(body: &BRepBody, m: &Matrix4) -> PlacedGeometry {
    let topo = body.topology();
    let identity = *m == Matrix4::IDENTITY;
    let mut faces = Vec::new();
    for fid in body.faces() {
        if let Some(f) = topo.face(fid) {
            let mut s = f.surface.clone();
            if identity || s.transform_proper(m).is_ok() {
                faces.push((fid, s));
            }
        }
    }
    let mut edges = Vec::new();
    for eid in body.edges() {
        if let Some(e) = topo.edge(eid)
            && let Some(mut c) = e.curve.clone()
            && (identity || c.transform_proper(m).is_ok())
        {
            edges.push((eid, c));
        }
    }
    (faces, edges)
}

fn build_scene(
    bodies: &[(BRepBody, Matrix4)],
    projector: &Projector,
) -> (Scene, Vec<BodyGeometry>) {
    let mut faces = Vec::new();
    let mut geoms = Vec::new();
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut grow = |p: Point3| {
        lo = Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    };
    for (bi, (body, m)) in bodies.iter().enumerate() {
        let (fs, es) = transform_body_geometry(body, m);
        let topo = body.topology();
        let edge_curve = |id: EdgeId| es.iter().find(|(e, _)| *e == id).map(|(_, c)| c);
        for (fid, surface) in &fs {
            let Some(face) = topo.face(*fid) else {
                continue;
            };
            let period_u = surface.period_u();
            let period_v = surface.period_v();
            let mut loops3d = Vec::new();
            let mut loops_uv = Vec::new();
            let mut boundary = Vec::new();
            for lid in &face.loops {
                let Some(lp) = topo.loop_(*lid) else { continue };
                let mut pts: Vec<Point3> = Vec::new();
                for cid in &lp.coedges {
                    let Some(ce) = topo.coedge(*cid) else {
                        continue;
                    };
                    let Some(curve) = edge_curve(ce.edge) else {
                        continue;
                    };
                    if !boundary.contains(curve) {
                        boundary.push(curve.clone());
                    }
                    let s = sample_curve(curve, ce.forward);
                    for p in s {
                        if pts.last().is_none_or(|q| q.distance_to(p) > 1e-12) {
                            pts.push(p);
                        }
                    }
                }
                if pts.len() < 2 {
                    continue;
                }
                let mut uv: Vec<Point2> = Vec::with_capacity(pts.len());
                for p in &pts {
                    let Ok(q) = surface.parameter_at_point(*p) else {
                        continue;
                    };
                    let q = match uv.last() {
                        Some(prev) => Point2::new(
                            unwrap(q.x, prev.x, period_u),
                            unwrap(q.y, prev.y, period_v),
                        ),
                        None => q,
                    };
                    uv.push(q);
                }
                for p in &pts {
                    grow(*p);
                }
                loops3d.push(pts);
                loops_uv.push(uv);
            }
            let plane = match surface {
                Surface::Plane(p) => Some((p.origin(), p.unit_normal())),
                _ => None,
            };
            // Extent: loop samples, plus surface samples for faces without loops or curved
            // faces (a cylinder band's bulge lies between its loops' samples only in depth).
            let mut extent_pts: Vec<Point3> = loops3d.iter().flatten().copied().collect();
            if plane.is_none() {
                for p in surface_grid_points(surface, &loops_uv, 12) {
                    extent_pts.push(p);
                }
            }
            for p in &extent_pts {
                grow(*p);
            }
            let mut plo = Point2::new(f64::INFINITY, f64::INFINITY);
            let mut phi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
            let mut dmax = f64::NEG_INFINITY;
            for p in &extent_pts {
                let q = projector.project(*p);
                plo = Point2::new(plo.x.min(q.x), plo.y.min(q.y));
                phi = Point2::new(phi.x.max(q.x), phi.y.max(q.y));
                dmax = dmax.max(projector.depth(*p));
            }
            faces.push(PreparedFace {
                surface: surface.clone(),
                plane,
                loops3d,
                loops_uv,
                boundary,
                period_u,
                period_v,
                proj_lo: plo,
                proj_hi: phi,
                depth_max: dmax,
                body: bi,
                id: *fid,
            });
        }
        for (_, c) in &es {
            for p in sample_curve(c, true) {
                grow(p);
            }
        }
        geoms.push(BodyGeometry { edges: es });
    }
    let diag = if lo.x.is_finite() {
        lo.distance_to(hi).max(1e-9)
    } else {
        1.0
    };
    // Enlarge the projected extents by a margin so boundary rays are not culled.
    let margin = 1e-6 * diag;
    for f in &mut faces {
        f.proj_lo = Point2::new(f.proj_lo.x - margin, f.proj_lo.y - margin);
        f.proj_hi = Point2::new(f.proj_hi.x + margin, f.proj_hi.y + margin);
        f.depth_max += margin;
    }
    (
        Scene {
            faces,
            diag,
            eps: 1e-6 * diag,
            boundary_tol: 1e-6 * diag,
            strict_tol: 1e-12 * diag,
        },
        geoms,
    )
}

#[derive(Debug)]
struct BodyGeometry {
    edges: Vec<(EdgeId, Curve3D)>,
}

/// The parameter box of a face: the extent of its unwrapped loops, or the surface's natural
/// range for a face without loops.
fn face_uv_box(surface: &Surface, loops_uv: &[Vec<Point2>]) -> Option<(Point2, Point2)> {
    let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for q in loops_uv.iter().flatten() {
        lo = Point2::new(lo.x.min(q.x), lo.y.min(q.y));
        hi = Point2::new(hi.x.max(q.x), hi.y.max(q.y));
    }
    if !lo.x.is_finite() {
        let u = surface.u_range();
        let v = surface.v_range();
        if !(u.start.is_finite() && u.end.is_finite() && v.start.is_finite() && v.end.is_finite()) {
            return None;
        }
        return Some((Point2::new(u.start, v.start), Point2::new(u.end, v.end)));
    }
    // A loop that wraps a periodic direction spans the whole period.
    if let Some(p) = surface.period_u()
        && hi.x - lo.x > p * (1.0 - 1e-9)
    {
        hi.x = lo.x + p;
    }
    if let Some(p) = surface.period_v()
        && hi.y - lo.y > p * (1.0 - 1e-9)
    {
        hi.y = lo.y + p;
    }
    Some((lo, hi))
}

fn surface_grid_points(surface: &Surface, loops_uv: &[Vec<Point2>], n: usize) -> Vec<Point3> {
    let Some((lo, hi)) = face_uv_box(surface, loops_uv) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity((n + 1) * (n + 1));
    for i in 0..=n {
        for j in 0..=n {
            let u = lo.x + (hi.x - lo.x) * (i as f64 / n as f64);
            let v = lo.y + (hi.y - lo.y) * (j as f64 / n as f64);
            if let Ok(p) = surface.point_at(Point2::new(u, v)) {
                out.push(p);
            }
        }
    }
    out
}

fn segment_distance3(q: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    if len2 <= 0.0 {
        return q.distance_to(a);
    }
    let t = ((q - a).dot(ab) / len2).clamp(0.0, 1.0);
    q.distance_to(a + ab * t)
}

/// Distance from a point to a bounded curve: exact for lines, arcs and circles, through
/// dense samples otherwise.
fn curve_distance(curve: &Curve3D, q: Point3) -> f64 {
    let circular = |c: Point3, n: Vector3, r: f64, sweep: Option<(Vector3, f64)>| -> Option<f64> {
        let n = n.try_normalized()?;
        let rel = q - c;
        let h = rel.dot(n);
        let inplane = rel - n * h;
        let d = inplane.length();
        if let Some((reference, sweep)) = sweep {
            let x = reference.try_normalized()?;
            let y = n.cross(x);
            let ang = inplane.dot(y).atan2(inplane.dot(x)).rem_euclid(TAU);
            if ang > sweep + 1e-12 {
                return None; // outside the sweep: the end points decide
            }
        }
        Some(((d - r) * (d - r) + h * h).sqrt())
    };
    match curve {
        Curve3D::Line(_) => match (
            curve.point_at(curve.parameter_range().start),
            curve.point_at(curve.parameter_range().end),
        ) {
            (Ok(a), Ok(b)) => segment_distance3(q, a, b),
            _ => f64::INFINITY,
        },
        Curve3D::Circle(c) => {
            circular(c.center(), c.normal(), c.radius(), None).unwrap_or(f64::INFINITY)
        }
        Curve3D::Arc(a) => {
            // The arc's sweep measured from its start point.
            let start = a.start_point();
            let reference = start - a.center();
            match circular(
                a.center(),
                a.normal(),
                a.radius(),
                Some((reference, a.sweep().abs())),
            ) {
                Some(d) => d,
                None => {
                    let r = curve.parameter_range();
                    let e1 = curve
                        .point_at(r.start)
                        .map_or(f64::INFINITY, |p| p.distance_to(q));
                    let e2 = curve
                        .point_at(r.end)
                        .map_or(f64::INFINITY, |p| p.distance_to(q));
                    e1.min(e2)
                }
            }
        }
        _ => {
            let Some((t0, t1)) = curve_range(curve) else {
                return f64::INFINITY;
            };
            let n = 512;
            let pts: Vec<Point3> = (0..=n)
                .filter_map(|i| curve.point_at(t0 + (t1 - t0) * (i as f64 / n as f64)).ok())
                .collect();
            pts.windows(2)
                .map(|w| segment_distance3(q, w[0], w[1]))
                .fold(f64::INFINITY, f64::min)
        }
    }
}

impl PreparedFace {
    fn boundary_distance(&self, q: Point3) -> f64 {
        self.boundary
            .iter()
            .map(|c| curve_distance(c, q))
            .fold(f64::INFINITY, f64::min)
    }

    /// Whether a point of the surface lies on the face (boundary included within `tol`).
    fn contains(&self, q: Point3, tol: f64) -> bool {
        if self.loops3d.is_empty() {
            return true;
        }
        if self.boundary_distance(q) <= tol {
            return true;
        }
        let Ok(uv) = self.surface.parameter_at_point(q) else {
            return false;
        };
        match (self.period_u, self.period_v) {
            (Some(_), Some(_)) => self.contains_by_orientation(q),
            (Some(_), None) | (None, None) => parity(&self.loops_uv, uv, self.period_u, false),
            (None, Some(_)) => parity(&self.loops_uv, uv, self.period_v, true),
        }
    }

    /// Doubly periodic surfaces: the face lies on the left of its oriented boundary seen from
    /// the surface normal side; the nearest boundary segment decides.
    fn contains_by_orientation(&self, q: Point3) -> bool {
        let mut best = (f64::INFINITY, Vector3::ZERO, Point3::ORIGIN);
        for lp in &self.loops3d {
            for w in lp.windows(2) {
                let d = segment_distance3(q, w[0], w[1]);
                if d < best.0 {
                    best = (d, w[1] - w[0], w[0].midpoint(w[1]));
                }
            }
        }
        let Ok(n) = self.surface.normal_at_point(best.2) else {
            return true;
        };
        n.cross(best.1).dot(q - best.2) >= 0.0
    }
}

/// Crossing-parity point-in-region test in parameter space, casting the ray along the
/// non-periodic parameter (`along_u`: the ray runs in +u at fixed v).
fn parity(loops: &[Vec<Point2>], uv: Point2, period: Option<f64>, along_u: bool) -> bool {
    let (fixed, ray) = if along_u { (uv.y, uv.x) } else { (uv.x, uv.y) };
    let mut crossings = 0usize;
    for lp in loops {
        for w in lp.windows(2) {
            let (a, b) = if along_u {
                ((w[0].y, w[0].x), (w[1].y, w[1].x))
            } else {
                ((w[0].x, w[0].y), (w[1].x, w[1].y))
            };
            let shifts: &[f64] = if period.is_some() {
                &[-2.0, -1.0, 0.0, 1.0, 2.0]
            } else {
                &[0.0]
            };
            for k in shifts {
                let f = fixed + k * period.unwrap_or(0.0);
                let straddles = (a.0 <= f && f < b.0) || (b.0 <= f && f < a.0);
                if !straddles {
                    continue;
                }
                let s = (f - a.0) / (b.0 - a.0);
                let r = a.1 + s * (b.1 - a.1);
                if r > ray {
                    crossings += 1;
                }
            }
        }
        // Close an unclosed loop image (a seam-wrapping loop is closed by the period).
        if let (Some(first), Some(last)) = (lp.first(), lp.last()) {
            let wraps = period.is_some_and(|p| {
                let d = if along_u {
                    last.y - first.y
                } else {
                    last.x - first.x
                };
                (d.abs() - p).abs() < 1e-6 * p
            });
            if !wraps && first.distance_to(*last) > 1e-12 {
                let (a, b) = if along_u {
                    ((last.y, last.x), (first.y, first.x))
                } else {
                    ((last.x, last.y), (first.x, first.y))
                };
                let straddles = (a.0 <= fixed && fixed < b.0) || (b.0 <= fixed && fixed < a.0);
                if straddles {
                    let s = (fixed - a.0) / (b.0 - a.0);
                    if a.1 + s * (b.1 - a.1) > ray {
                        crossings += 1;
                    }
                }
            }
        }
    }
    crossings % 2 == 1
}

impl Scene {
    /// Whether a point is hidden from the viewer. `own_face` hits nearer than `self_tol` are
    /// ignored (silhouette points lie on their own face).
    fn occluded(
        &self,
        p: Point3,
        projector: &Projector,
        own: Option<(usize, FaceId)>,
        self_tol: f64,
        boundary_tol: f64,
    ) -> bool {
        let (dir, max_t) = projector.ray(p);
        let q2 = projector.project(p);
        let depth = projector.depth(p);
        let far = max_t.unwrap_or(4.0 * self.diag + (depth.abs()));
        for f in &self.faces {
            if q2.x < f.proj_lo.x || q2.x > f.proj_hi.x || q2.y < f.proj_lo.y || q2.y > f.proj_hi.y
            {
                continue;
            }
            if f.depth_max <= depth + self.eps && matches!(projector, Projector::Orthographic(_)) {
                continue;
            }
            let min_t = if own == Some((f.body, f.id)) {
                self_tol.max(self.eps)
            } else {
                self.eps
            };
            if let Some((o, n)) = f.plane {
                let denom = n.dot(dir);
                if denom.abs() <= 1e-12 {
                    continue;
                }
                let t = n.dot(o - p) / denom;
                if t <= min_t || t > far {
                    continue;
                }
                let h = p + dir * t;
                if f.contains(h, boundary_tol) {
                    return true;
                }
                continue;
            }
            let Ok(line) = Line3D::create_proper(p, p + dir * far) else {
                continue;
            };
            for h in line
                .intersect_with_surface(&f.surface)
                .unwrap_or_default()
                .as_slice()
            {
                let t = (*h - p).dot(dir);
                if t > min_t && t <= far && f.contains(*h, boundary_tol) {
                    return true;
                }
            }
        }
        false
    }
}

impl Scene {
    /// Number of face crossings of the ray from `p` toward the viewer.
    fn crossings(&self, p: Point3, projector: &Projector) -> usize {
        let (dir, _) = projector.ray(p);
        let q2 = projector.project(p);
        let depth = projector.depth(p);
        let far = 4.0 * self.diag + depth.abs();
        let mut hits: Vec<f64> = Vec::new();
        for f in &self.faces {
            if q2.x < f.proj_lo.x || q2.x > f.proj_hi.x || q2.y < f.proj_lo.y || q2.y > f.proj_hi.y
            {
                continue;
            }
            if f.depth_max <= depth + self.eps {
                continue;
            }
            if let Some((o, n)) = f.plane {
                let denom = n.dot(dir);
                if denom.abs() <= 1e-12 {
                    continue;
                }
                let t = n.dot(o - p) / denom;
                if t > self.eps && t <= far && f.contains(p + dir * t, self.strict_tol) {
                    hits.push(t);
                }
                continue;
            }
            let Ok(line) = Line3D::create_proper(p, p + dir * far) else {
                continue;
            };
            for h in line
                .intersect_with_surface(&f.surface)
                .unwrap_or_default()
                .as_slice()
            {
                let t = (*h - p).dot(dir);
                if t > self.eps && t <= far && f.contains(*h, self.strict_tol) {
                    hits.push(t);
                }
            }
        }
        // A crossing exactly on a shared edge is found once per face: merge equal hits.
        hits.sort_by(f64::total_cmp);
        hits.dedup_by(|a, b| (*a - *b).abs() <= self.eps);
        hits.len()
    }
}

/// Splits `[t0, t1]` into maximal pieces of equal visibility. `eval` gives the point of a
/// parameter; `n` is the number of probing intervals. `hidden` is the boundary-tolerant
/// test (stable where a ray grazes an occluder's boundary, as for coincident edges);
/// `strict` relocates each change of state found by it to the exact occluder boundary
/// within a window of `window` model units.
fn visibility_pieces(
    t0: f64,
    t1: f64,
    n: usize,
    eval: &dyn Fn(f64) -> Option<Point3>,
    hidden: &dyn Fn(Point3) -> bool,
    strict: &dyn Fn(Point3) -> bool,
    window: f64,
) -> Vec<(f64, f64, bool)> {
    let n = n.max(1);
    let state = |t: f64| eval(t).map(|p| !hidden(p));
    let strict_state = |t: f64| eval(t).map(|p| !strict(p));
    // Probe at the interval ends; the curve's own ends sit on vertices where faces meet, so
    // they are probed a little inside.
    let params: Vec<f64> = (0..=n)
        .map(|i| t0 + (t1 - t0) * (i as f64 / n as f64))
        .collect();
    let inset = 1e-4 * (t1 - t0);
    let mut states: Vec<bool> = Vec::with_capacity(params.len());
    for (i, &t) in params.iter().enumerate() {
        let probe = if i == 0 {
            t + inset
        } else if i == n {
            t - inset
        } else {
            t
        };
        states.push(state(probe).unwrap_or(true));
    }
    let bisect = |mut a: f64, mut b: f64, from: bool, f: &dyn Fn(f64) -> Option<bool>| {
        for _ in 0..40 {
            let m = 0.5 * (a + b);
            if f(m).unwrap_or(true) == from {
                a = m;
            } else {
                b = m;
            }
        }
        0.5 * (a + b)
    };
    let mut pieces: Vec<(f64, f64, bool)> = Vec::new();
    let mut start = t0;
    let mut current = states[0];
    for i in 1..=n {
        if states[i] != current {
            let mut cut = bisect(params[i - 1], params[i], current, &state);
            // Parameter span of the tolerance window around the cut.
            if let (Some(p), Some(q)) = (eval(cut), eval(cut + 1e-6 * (t1 - t0))) {
                let speed = p.distance_to(q) / (1e-6 * (t1 - t0));
                if speed > 0.0 {
                    let dt = (4.0 * window / speed).min(0.5 * (params[i] - params[i - 1]));
                    let (a, b) = ((cut - dt).max(params[i - 1]), (cut + dt).min(params[i]));
                    let (sa, sb) = (strict_state(a), strict_state(b));
                    if let (Some(sa), Some(sb)) = (sa, sb)
                        && sa == current
                        && sb != current
                    {
                        cut = bisect(a, b, current, &strict_state);
                    }
                }
            }
            pieces.push((start, cut, current));
            start = cut;
            current = states[i];
        }
    }
    pieces.push((start, t1, current));
    pieces.retain(|(a, b, _)| b - a > 1e-9 * (t1 - t0).abs());
    pieces
}

// ---------------------------------------------------------------------------------------
// Edge projection
// ---------------------------------------------------------------------------------------

/// The conjugate form `center + a·cos θ + b·sin θ` of a circular or elliptical 3D curve.
fn conic_of(curve: &Curve3D) -> Option<(Point3, Vector3, Vector3)> {
    match curve {
        Curve3D::Circle(c) => {
            let r = c.radius();
            let a = c.reference_vector().try_normalized()? * r;
            let b = c.normal().try_normalized()?.cross(a);
            Some((c.center(), a, b))
        }
        Curve3D::Arc(c) => {
            let r = c.radius();
            let a = c.reference_vector().try_normalized()? * r;
            let b = c.normal().try_normalized()?.cross(a);
            Some((c.center(), a, b))
        }
        Curve3D::Ellipse(e) => {
            let a = e.major_axis().try_normalized()? * e.major_radius();
            let b = e.normal().try_normalized()?.cross(a).try_normalized()? * e.minor_radius();
            Some((e.center(), a, b))
        }
        Curve3D::EllipticalArc(e) => {
            let a = e.major_axis().try_normalized()? * e.major_radius();
            let b = e.normal().try_normalized()?.cross(a).try_normalized()? * e.minor_radius();
            Some((e.center(), a, b))
        }
        _ => None,
    }
}

/// The angle of a 3D point on a conic in its conjugate form (the 3D semi-axes are at
/// right angles, so the angle is exact).
fn conic_angle(conic: (Point3, Vector3, Vector3), p: Point3) -> f64 {
    let (c, a, b) = conic;
    let r = p - c;
    (r.dot(b) / b.dot(b)).atan2(r.dot(a) / a.dot(a))
}

/// The projected 2D shape of a conic piece given by 3D points of its start, middle and end.
fn project_conic_piece(
    frame: &ViewFrame,
    conic: (Point3, Vector3, Vector3),
    pts: (Point3, Point3, Point3),
    full: bool,
    tol: f64,
) -> Option<ViewGeometry> {
    let (c3, a3, b3) = conic;
    let (ta, tb) = if full {
        (0.0, TAU)
    } else {
        oriented_sweep(
            conic_angle(conic, pts.0),
            conic_angle(conic, pts.1),
            conic_angle(conic, pts.2),
        )
    };
    let c = frame.project(c3);
    let a = Vector2::new(a3.dot(frame.x), a3.dot(frame.y));
    let b = Vector2::new(b3.dot(frame.x), b3.dot(frame.y));
    let at = |t: f64| c + a * t.cos() + b * t.sin();
    let area = a.cross(b);
    let scale = a.length().max(b.length());
    if area.abs() <= 1e-9 * scale * scale {
        // Seen edge-on: a segment between the extreme points of the piece.
        let d = if a.length() >= b.length() { a } else { b }.try_normalized()?;
        let (alpha, beta) = (a.dot(d), b.dot(d));
        let f = |t: f64| alpha * t.cos() + beta * t.sin();
        let phi = beta.atan2(alpha);
        let mut values = vec![f(ta), f(tb)];
        for k in -2..=3 {
            let t = phi + f64::from(k) * std::f64::consts::PI;
            if t >= ta && t <= tb {
                values.push(f(t));
            }
        }
        let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if hi - lo <= tol {
            return None;
        }
        return Some(ViewGeometry::Line {
            start: c + d * lo,
            end: c + d * hi,
        });
    }
    // Principal axes of the conjugate pair.
    let t0 = 0.5 * (2.0 * a.dot(b)).atan2(a.dot(a) - b.dot(b));
    let mut major = a * t0.cos() + b * t0.sin();
    let mut minor = a * (-t0.sin()) + b * t0.cos();
    if minor.length() > major.length() {
        std::mem::swap(&mut major, &mut minor);
    }
    let ra = major.length();
    let rb = minor.length();
    let ratio = (rb / ra).min(1.0);
    let (s, m, e) = (at(ta), at(0.5 * (ta + tb)), at(tb));
    if (ra - rb).abs() <= tol {
        if full {
            return Some(ViewGeometry::Circle {
                center: c,
                radius: ra,
            });
        }
        let ang = |p: Point2| (p.y - c.y).atan2(p.x - c.x);
        let (a0, a1) = oriented_sweep(ang(s), ang(m), ang(e));
        return Some(ViewGeometry::Arc {
            center: c,
            radius: ra,
            start_angle: a0,
            end_angle: a1,
        });
    }
    let mdir = major * (1.0 / ra);
    let ndir = mdir.perp();
    let param = |p: Point2| {
        let r = p - c;
        (r.dot(ndir) / (ra * ratio)).atan2(r.dot(mdir) / ra)
    };
    let (p0, p1) = if full {
        (0.0, TAU)
    } else {
        oriented_sweep(param(s), param(m), param(e))
    };
    Some(ViewGeometry::Ellipse {
        center: c,
        major,
        ratio,
        start: p0,
        end: p1,
    })
}

/// The counter-clockwise sweep from one of two angles to the other that contains the
/// middle angle.
fn oriented_sweep(a: f64, mid: f64, b: f64) -> (f64, f64) {
    let ccw = |from: f64, to: f64| {
        let mut t = to;
        while t <= from {
            t += TAU;
        }
        while t - from > TAU {
            t -= TAU;
        }
        t
    };
    let end = ccw(a, b);
    let m = ccw(a, mid);
    if m <= end { (a, end) } else { (b, ccw(b, a)) }
}

fn simplify_collinear(points: Vec<Point2>, tol: f64) -> Vec<Point2> {
    if points.len() <= 2 {
        return points;
    }
    let mut out: Vec<Point2> = vec![points[0]];
    for i in 1..points.len() - 1 {
        let a = *out.last().unwrap_or(&points[0]);
        let b = points[i];
        let c = points[i + 1];
        let ac = c - a;
        let len = ac.length();
        let off = if len > 0.0 {
            ((b - a).cross(ac) / len).abs()
        } else {
            b.distance_to(a)
        };
        if off > tol {
            out.push(b);
        }
    }
    if let Some(l) = points.last() {
        out.push(*l);
    }
    out
}

/// The orthographic projection of the piece `t0..t1` of a NURBS edge: the piece as a curve
/// of its own, its control points projected into the view plane. A periodic edge projected
/// over its whole range keeps its definition: the reference's projection copies and
/// transforms the periodic curve, its definition getter hands back the stored knots and
/// control points, and its plane conversion builds the plane curve from them, so the
/// plane curve is the edge's compact periodic definition with its points projected (see
/// [`PlaneNurbs::periodic`](crate::geometry2d::PlaneNurbs::periodic)).
fn projected_nurbs(
    curve: &cw_geom::NurbsCurve3,
    t0: f64,
    t1: f64,
    frame: &ViewFrame,
) -> Option<crate::geometry2d::PlaneNurbs> {
    if curve.is_periodic() && curve.parameter_extents() == Some((t0, t1)) {
        let n = crate::geometry2d::PlaneNurbs::periodic_from(
            curve.degree(),
            curve.knots(),
            curve.homogeneous_points(),
            curve.is_rational(),
            |q| frame.project(Point3::new(q[0], q[1], q[2])),
        );
        return n.is_finite().then_some(n);
    }
    let piece = crate::spline_fit::piece(curve, t0, t1).to_clamped();
    let n = crate::geometry2d::PlaneNurbs {
        degree: piece.degree(),
        knots: piece.knots().to_vec(),
        control_points: piece
            .control_points()
            .into_iter()
            .map(|p| frame.project(p))
            .collect(),
        weights: if piece.is_rational() {
            piece.weights().unwrap_or_default()
        } else {
            Vec::new()
        },
        periodic: false,
        entity: None,
    };
    n.is_finite().then_some(n)
}

fn project_edge_piece(
    curve: &Curve3D,
    t0: f64,
    t1: f64,
    projector: &Projector,
    full: bool,
    tol: f64,
) -> Option<ViewGeometry> {
    let at = |t: f64| curve.point_at(t).ok();
    let (s3, m3, e3) = (at(t0)?, at(0.5 * (t0 + t1))?, at(t1)?);
    if let Projector::Orthographic(frame) = projector {
        match curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
                let (s, e) = (frame.project(s3), frame.project(e3));
                return (s.distance_to(e) > tol).then_some(ViewGeometry::Line { start: s, end: e });
            }
            Curve3D::Circle(_)
            | Curve3D::Arc(_)
            | Curve3D::Ellipse(_)
            | Curve3D::EllipticalArc(_) => {
                if let Some(conic) = conic_of(curve)
                    && let Some(g) = project_conic_piece(frame, conic, (s3, m3, e3), full, tol)
                {
                    return Some(g);
                }
            }
            _ => {}
        }
    }
    // Sampled shapes.
    let n = match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => 1,
        _ => 64,
    };
    let pts: Vec<Point2> = (0..=n)
        .filter_map(|i| at(t0 + (t1 - t0) * (i as f64 / n as f64)))
        .map(|p| projector.project(p))
        .collect();
    if pts.len() < 2 {
        return None;
    }
    let span = pts
        .iter()
        .map(|p| p.distance_to(pts[0]))
        .fold(0.0, f64::max);
    if span <= tol {
        return None; // seen end-on
    }
    match curve {
        Curve3D::Polyline(_) => Some(ViewGeometry::Polyline {
            points: simplify_collinear(pts, tol),
        }),
        Curve3D::Nurbs(n) => {
            let center = crate::geometry2d::fit_circle(&pts, tol).map(|(c, _)| c);
            // what a flattening export writes in its place: only an orthographic view's
            // spline edges are tried as circles, arcs and lines
            // and the curve itself: an orthographic projection keeps a NURBS curve's degree,
            // knots and weights, its control points projected
            let (fit, nurbs) = match projector {
                Projector::Orthographic(frame) => (
                    crate::spline_fit::flattened(n, t0, t1, frame).map(Box::new),
                    projected_nurbs(n, t0, t1, frame).map(Box::new),
                ),
                Projector::Perspective { .. } => (None, None),
            };
            Some(ViewGeometry::Spline {
                points: pts,
                center,
                fit,
                nurbs,
            })
        }
        _ => fit_chain(&pts, tol),
    }
}

// ---------------------------------------------------------------------------------------
// Edge classification
// ---------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum EdgeKind {
    Sharp,
    Tangent,
    Seam,
}

fn classify_edge(body: &BRepBody, m: &Matrix4, edge: EdgeId, curve: &Curve3D) -> EdgeKind {
    let topo = body.topology();
    let coedges = topo.edge_coedges(edge);
    let faces: Vec<FaceId> = coedges
        .iter()
        .filter_map(|c| topo.coedge(*c))
        .filter_map(|c| topo.loop_(c.in_loop()?))
        .map(|l| l.face)
        .collect();
    if faces.len() == 2 && faces[0] == faces[1] {
        return EdgeKind::Seam;
    }
    if faces.len() != 2 {
        return EdgeKind::Sharp;
    }
    let Some((t0, t1)) = curve_range(curve) else {
        return EdgeKind::Sharp;
    };
    let Ok(p) = curve.point_at(0.5 * (t0 + t1)) else {
        return EdgeKind::Sharp;
    };
    let normal = |fid: FaceId| -> Option<Vector3> {
        let mut s = topo.face(fid)?.surface.clone();
        if *m != Matrix4::IDENTITY {
            s.transform_proper(m).ok()?;
        }
        s.normal_at_point(p).ok()?.try_normalized()
    };
    match (normal(faces[0]), normal(faces[1])) {
        (Some(a), Some(b)) if a.dot(b).abs() >= 1.0 - 1e-9 => EdgeKind::Tangent,
        _ => EdgeKind::Sharp,
    }
}

// ---------------------------------------------------------------------------------------
// Silhouettes
// ---------------------------------------------------------------------------------------

const SIL_GRID: usize = 48;

fn sight(projector: &Projector, p: Point3) -> Vector3 {
    projector.ray(p).0
}

fn silhouette_value(surface: &Surface, projector: &Projector, uv: Point2) -> Option<f64> {
    let p = surface.point_at(uv).ok()?;
    let n = surface.normal_at_parameter(uv).ok()?.try_normalized()?;
    Some(n.dot(sight(projector, p)))
}

/// Silhouette chains of a face in 3D (unclipped to the face).
fn silhouette_chains(
    surface: &Surface,
    loops_uv: &[Vec<Point2>],
    projector: &Projector,
) -> Vec<Vec<Point3>> {
    let Some((mut lo, mut hi)) = face_uv_box(surface, loops_uv) else {
        return Vec::new();
    };
    let n = SIL_GRID;
    // A box spanning a whole period has its seam on the grid border, where a silhouette
    // would fall between two identical columns: shift the grid off the seam (the chains are
    // joined across it afterwards).
    if let Some(p) = surface.period_u()
        && hi.x - lo.x >= p * (1.0 - 1e-9)
    {
        lo.x -= 0.37 * p / n as f64;
        hi.x = lo.x + p;
    }
    if let Some(p) = surface.period_v()
        && hi.y - lo.y >= p * (1.0 - 1e-9)
    {
        lo.y -= 0.37 * p / n as f64;
        hi.y = lo.y + p;
    }
    let uv = |i: usize, j: usize| {
        Point2::new(
            lo.x + (hi.x - lo.x) * (i as f64 / n as f64),
            lo.y + (hi.y - lo.y) * (j as f64 / n as f64),
        )
    };
    let mut g = vec![vec![f64::NAN; n + 1]; n + 1];
    let mut any_pos = false;
    let mut any_neg = false;
    for (i, row) in g.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            if let Some(v) = silhouette_value(surface, projector, uv(i, j)) {
                *cell = v;
                any_pos |= v > 0.0;
                any_neg |= v < 0.0;
            }
        }
    }
    if !(any_pos && any_neg) {
        return Vec::new();
    }
    // Crossing on a grid edge, refined by bisection on the exact function.
    let refine = |a: Point2, ga: f64, b: Point2, _gb: f64| -> Point2 {
        let (mut x, mut y) = (a, b);
        let pos = ga > 0.0;
        for _ in 0..40 {
            let m = x.midpoint(y);
            match silhouette_value(surface, projector, m) {
                Some(v) if (v > 0.0) == pos => x = m,
                Some(_) => y = m,
                None => break,
            }
        }
        x.midpoint(y)
    };
    // Edge keys: (horizontal?, i, j) for the grid edge from (i,j) to (i+1,j) or (i,j+1).
    type Key = (bool, usize, usize);
    let mut crossings: std::collections::HashMap<Key, Point2> = std::collections::HashMap::new();
    let mut crossing = |k: Key| -> Option<Point2> {
        if let Some(p) = crossings.get(&k) {
            return Some(*p);
        }
        let (horizontal, i, j) = k;
        let (i2, j2) = if horizontal { (i + 1, j) } else { (i, j + 1) };
        let (ga, gb) = (g[i][j], g[i2][j2]);
        if !(ga.is_finite() && gb.is_finite()) || (ga > 0.0) == (gb > 0.0) {
            return None;
        }
        let p = refine(uv(i, j), ga, uv(i2, j2), gb);
        crossings.insert(k, p);
        Some(p)
    };
    let mut segments: Vec<(Key, Key)> = Vec::new();
    // Grid cells are addressed by both indices.
    #[allow(clippy::needless_range_loop)]
    for i in 0..n {
        for j in 0..n {
            let edges: [Key; 4] = [
                (true, i, j),
                (false, i + 1, j),
                (true, i, j + 1),
                (false, i, j),
            ];
            let hits: Vec<Key> = edges
                .iter()
                .copied()
                .filter(|k| crossing(*k).is_some())
                .collect();
            match hits.len() {
                2 => segments.push((hits[0], hits[1])),
                4 => {
                    let centre =
                        silhouette_value(surface, projector, uv(i, j).midpoint(uv(i + 1, j + 1)))
                            .unwrap_or(0.0);
                    let corner_pos = g[i][j] > 0.0;
                    if (centre > 0.0) == corner_pos {
                        segments.push((hits[0], hits[1]));
                        segments.push((hits[2], hits[3]));
                    } else {
                        segments.push((hits[0], hits[3]));
                        segments.push((hits[1], hits[2]));
                    }
                }
                _ => {}
            }
        }
    }
    // Chain the segments through shared grid edges.
    let mut used = vec![false; segments.len()];
    let mut chains_uv: Vec<Vec<Key>> = Vec::new();
    for s in 0..segments.len() {
        if used[s] {
            continue;
        }
        used[s] = true;
        let mut chain: std::collections::VecDeque<Key> = std::collections::VecDeque::new();
        chain.push_back(segments[s].0);
        chain.push_back(segments[s].1);
        let mut grew = true;
        while grew {
            grew = false;
            for (t, seg) in segments.iter().enumerate() {
                if used[t] {
                    continue;
                }
                let back = *chain.back().unwrap_or(&seg.0);
                let front = *chain.front().unwrap_or(&seg.0);
                if seg.0 == back {
                    chain.push_back(seg.1);
                } else if seg.1 == back {
                    chain.push_back(seg.0);
                } else if seg.0 == front {
                    chain.push_front(seg.1);
                } else if seg.1 == front {
                    chain.push_front(seg.0);
                } else {
                    continue;
                }
                used[t] = true;
                grew = true;
            }
        }
        chains_uv.push(chain.into_iter().collect());
    }
    chains_uv
        .into_iter()
        .map(|c| {
            c.into_iter()
                .filter_map(|k| crossings.get(&k).copied())
                .filter_map(|q| surface.point_at(q).ok())
                .collect::<Vec<Point3>>()
        })
        .filter(|c| c.len() >= 2)
        .collect()
}

/// Joins 3D chains whose ends meet (a silhouette crossing a periodic seam).
fn join_chains(mut chains: Vec<Vec<Point3>>, tol: f64) -> Vec<Vec<Point3>> {
    let mut merged = true;
    while merged {
        merged = false;
        'outer: for i in 0..chains.len() {
            for j in 0..chains.len() {
                if i == j {
                    continue;
                }
                let (ie, js) = (chains[i].last().copied(), chains[j].first().copied());
                let (ie2, je) = (chains[i].last().copied(), chains[j].last().copied());
                if let (Some(a), Some(b)) = (ie, js)
                    && a.distance_to(b) <= tol
                {
                    let tail = chains.remove(j);
                    let i = if j < i { i - 1 } else { i };
                    chains[i].extend(tail.into_iter().skip(1));
                    merged = true;
                    break 'outer;
                }
                if let (Some(a), Some(b)) = (ie2, je)
                    && a.distance_to(b) <= tol
                {
                    let mut tail = chains.remove(j);
                    tail.reverse();
                    let i = if j < i { i - 1 } else { i };
                    chains[i].extend(tail.into_iter().skip(1));
                    merged = true;
                    break 'outer;
                }
            }
        }
    }
    chains
}

/// Clips a chain to the face: drops the segments whose middle is off the face or runs along
/// its boundary (a silhouette that coincides with an edge is drawn by the edge).
fn clip_chain(face: &PreparedFace, chain: &[Point3], tol: f64) -> Vec<Vec<Point3>> {
    let mut out: Vec<Vec<Point3>> = Vec::new();
    let mut current: Vec<Point3> = Vec::new();
    for w in chain.windows(2) {
        let m = w[0].midpoint(w[1]);
        let m = face
            .surface
            .parameter_at_point(m)
            .ok()
            .and_then(|q| face.surface.point_at(q).ok())
            .unwrap_or(m);
        let keep = face.contains(m, 0.0) && face.boundary_distance(m) > 10.0 * tol;
        if keep {
            if current.is_empty() {
                current.push(w[0]);
            }
            current.push(w[1]);
        } else if current.len() >= 2 {
            out.push(std::mem::take(&mut current));
        } else {
            current.clear();
        }
    }
    if current.len() >= 2 {
        out.push(current);
    }
    out
}

// ---------------------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------------------

/// Projects bodies (each with its body-to-design transform) and removes hidden lines.
#[must_use]
pub fn project_bodies(
    bodies: &[(BRepBody, Matrix4)],
    projector: &Projector,
    options: &HlrOptions,
) -> Vec<ProjectedCurve> {
    project_bodies_with_edges(bodies, projector, options).0
}

/// Projects bodies like [`project_bodies`] and also returns every model edge shown, whole
/// (none for a perspective projection).
#[must_use]
pub fn project_bodies_with_edges(
    bodies: &[(BRepBody, Matrix4)],
    projector: &Projector,
    options: &HlrOptions,
) -> (Vec<ProjectedCurve>, Vec<ProjectedEdge>) {
    let (scene, geoms) = build_scene(bodies, projector);
    let tol = 1e-7 * scene.diag;
    let mut out = Vec::new();
    let mut edges = Vec::new();
    for (bi, ((body, m), geom)) in bodies.iter().zip(&geoms).enumerate() {
        for (eid, curve) in &geom.edges {
            if body.edge(*eid).is_some_and(|e| e.is_degenerate()) {
                continue;
            }
            let kind = classify_edge(body, m, *eid, curve);
            let tangent = kind == EdgeKind::Tangent;
            if kind == EdgeKind::Seam
                || (tangent && options.tangent == TangentEdgeDisplayTypes::Off)
            {
                continue;
            }
            let Some((t0, t1)) = curve_range(curve) else {
                continue;
            };
            let closed = body.edge(*eid).is_some_and(|e| e.is_closed());
            let full = closed && matches!(curve, Curve3D::Circle(_) | Curve3D::Ellipse(_));
            // Visible pieces of open tangent edges are shortened after hidden-line removal.
            let shorten =
                tangent && options.tangent == TangentEdgeDisplayTypes::Shortened && !closed;
            let n = (curve_segments(curve) * 2).max(16);
            let eval = |t: f64| curve.point_at(t).ok();
            let hidden = |p: Point3| scene.occluded(p, projector, None, 0.0, scene.boundary_tol);
            let strict = |p: Point3| scene.occluded(p, projector, None, 0.0, scene.strict_tol);
            let pieces = visibility_pieces(t0, t1, n, &eval, &hidden, &strict, scene.boundary_tol);
            let whole = pieces.len() == 1;
            // Without hidden lines, an edge that is hidden everywhere is dropped; the hidden
            // pieces of a partly visible edge stay in the list as invisible curves.
            let any_visible = pieces.iter().any(|p| p.2);
            if !options.hidden && !any_visible {
                continue;
            }
            if let (Projector::Orthographic(frame), Some(e)) = (projector, body.edge(*eid)) {
                let geometry = project_edge_piece(curve, t0, t1, projector, full, tol);
                if let (Some(geometry), Some(c)) =
                    (geometry, EdgeCurve3::of(curve, t0, t1, frame, closed))
                {
                    edges.push(ProjectedEdge {
                        origin: CurveOrigin::Edge {
                            body: bi,
                            edge: *eid,
                        },
                        start_vertex: Some(e.start.index()),
                        end_vertex: Some(e.end.index()),
                        tangent,
                        visible: any_visible,
                        geometry,
                        curve: c,
                        handle: 0,
                    });
                }
            }
            for (mut a, mut b, visible) in pieces {
                if shorten && visible {
                    (a, b) = shortened_piece(a, b);
                }
                if let Some(g) = project_edge_piece(curve, a, b, projector, full && whole, tol) {
                    out.push(ProjectedCurve {
                        geometry: g,
                        visible,
                        tangent,
                        origin: CurveOrigin::Edge {
                            body: bi,
                            edge: *eid,
                        },
                    });
                }
            }
        }
    }
    // Silhouettes.
    for face in &scene.faces {
        if face.plane.is_some() {
            continue;
        }
        let chains = join_chains(
            silhouette_chains(&face.surface, &face.loops_uv, projector),
            1e-6 * scene.diag,
        );
        for chain in chains {
            for piece in clip_chain(face, &chain, scene.boundary_tol) {
                let own = Some((face.body, face.id));
                let self_tol = 1e-3 * scene.diag;
                let last = (piece.len() - 1) as f64;
                let eval = |t: f64| -> Option<Point3> {
                    let t = t.clamp(0.0, last);
                    let i = (t.floor() as usize).min(piece.len() - 2);
                    let f = t - i as f64;
                    let p = piece[i] + (piece[i + 1] - piece[i]) * f;
                    face.surface
                        .parameter_at_point(p)
                        .ok()
                        .and_then(|q| face.surface.point_at(q).ok())
                        .or(Some(p))
                };
                let hidden =
                    |p: Point3| scene.occluded(p, projector, own, self_tol, scene.boundary_tol);
                let strict =
                    |p: Point3| scene.occluded(p, projector, own, self_tol, scene.strict_tol);
                let probes = piece.len() - 1;
                let pieces = visibility_pieces(
                    0.0,
                    last,
                    probes,
                    &eval,
                    &hidden,
                    &strict,
                    scene.boundary_tol,
                );
                if !options.hidden && !pieces.iter().any(|p| p.2) {
                    continue;
                }
                if let Projector::Orthographic(frame) = projector {
                    let mut pts: Vec<Point2> = piece.iter().map(|q| frame.project(*q)).collect();
                    pts.dedup_by(|x, y| x.distance_to(*y) <= tol);
                    if let (true, Some(geometry), Some(s), Some(e)) = (
                        pts.len() >= 2,
                        fit_chain(&pts, 1e-6 * scene.diag),
                        eval(0.0),
                        eval(last),
                    ) {
                        let v =
                            |p: Point3| [frame.project(p).x, frame.project(p).y, frame.depth(p)];
                        let curve = if matches!(geometry, ViewGeometry::Line { .. }) {
                            EdgeCurve3::Line {
                                start: v(s),
                                end: v(e),
                            }
                        } else {
                            EdgeCurve3::Other {
                                start: v(s),
                                end: v(e),
                            }
                        };
                        edges.push(ProjectedEdge {
                            origin: CurveOrigin::Silhouette {
                                body: face.body,
                                face: face.id,
                            },
                            start_vertex: None,
                            end_vertex: None,
                            tangent: false,
                            visible: pieces.iter().any(|p| p.2),
                            geometry,
                            curve,
                            handle: 0,
                        });
                    }
                }
                for (a, b, visible) in pieces {
                    let mut pts: Vec<Point2> = Vec::new();
                    if let Some(p) = eval(a) {
                        pts.push(projector.project(p));
                    }
                    let first = a.floor() as usize + 1;
                    let last_i = b.ceil() as usize;
                    for (k, q) in piece.iter().enumerate().take(last_i).skip(first) {
                        let _ = k;
                        pts.push(projector.project(*q));
                    }
                    if let Some(p) = eval(b) {
                        pts.push(projector.project(p));
                    }
                    pts.dedup_by(|x, y| x.distance_to(*y) <= tol);
                    if pts.len() < 2 {
                        continue;
                    }
                    if let Some(g) = fit_chain(&pts, 1e-6 * scene.diag) {
                        out.push(ProjectedCurve {
                            geometry: g,
                            visible,
                            tangent: false,
                            origin: CurveOrigin::Silhouette {
                                body: face.body,
                                face: face.id,
                            },
                        });
                    }
                }
            }
        }
    }
    drop_covered_hidden(&mut out, 1e-6 * scene.diag);
    (out, edges)
}

/// Removes hidden curves lying entirely on visible curves (an edge behind a coincident
/// visible edge is not drawn twice).
fn drop_covered_hidden(curves: &mut Vec<ProjectedCurve>, tol: f64) {
    let visible: Vec<&ViewGeometry> = curves
        .iter()
        .filter(|c| c.visible)
        .map(|c| &c.geometry)
        .collect();
    let covered: Vec<bool> = curves
        .iter()
        .map(|c| {
            !c.visible
                && probe_points(&c.geometry)
                    .iter()
                    .all(|p| visible.iter().any(|v| v.distance_to(*p) <= tol))
        })
        .collect();
    let mut i = 0;
    curves.retain(|_| {
        i += 1;
        !covered[i - 1]
    });
}

/// Whether a point lies inside the material of placed bodies: the parity of the crossings
/// of a ray from the point with the bodies' faces.
#[must_use]
pub fn point_in_solids(bodies: &[(BRepBody, Matrix4)], p: Point3) -> bool {
    // A direction unlikely to graze edges of axis-aligned models.
    let dir = Vector3::new(0.5212, 0.6371, 0.5679);
    let Some(frame) = ViewFrame::from_eye(dir, Vector3::Z) else {
        return false;
    };
    let projector = Projector::Orthographic(frame);
    let (scene, _) = build_scene(bodies, &projector);
    scene.crossings(p, &projector) % 2 == 1
}

/// Points spread along a curve, including the interior of straight segments.
fn probe_points(g: &ViewGeometry) -> Vec<Point2> {
    let pts = g.samples(24);
    let mut out = Vec::new();
    for w in pts.windows(2) {
        for k in 0..8 {
            out.push(w[0] + (w[1] - w[0]) * (f64::from(k) / 8.0));
        }
    }
    out.extend(pts.last().copied());
    out
}

/// The extent `(min, max)` of bodies placed in design space, from their edge samples.
#[must_use]
pub fn bodies_extent(bodies: &[(BRepBody, Matrix4)]) -> Option<(Point3, Point3)> {
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (body, m) in bodies {
        let (faces, edges) = transform_body_geometry(body, m);
        let mut pts: Vec<Point3> = edges
            .iter()
            .flat_map(|(_, c)| sample_curve(c, true))
            .collect();
        for (_, s) in &faces {
            if !matches!(s, Surface::Plane(_)) {
                pts.extend(surface_grid_points(s, &[], 8));
            }
        }
        for p in pts {
            lo = Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    lo.x.is_finite().then_some((lo, hi))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};

    fn unit_box(l: f64, w: f64, h: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(l / 2.0, w / 2.0, h / 2.0),
            Vector3::X,
            Vector3::Y,
            l,
            w,
            h,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn front() -> Projector {
        Projector::Orthographic(ViewFrame::for_orientation(ViewOrientationTypes::Front).unwrap())
    }

    #[test]
    fn only_an_orthographic_spline_edge_carries_its_flattened_fit() {
        // a half circle of radius 2 in the XY plane as an exact rational spline
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let cps = [
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(3.0, 3.0, 0.0),
            Point3::new(1.0, 3.0, 0.0),
            Point3::new(-1.0, 3.0, 0.0),
            Point3::new(-1.0, 1.0, 0.0),
        ];
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0];
        let nurbs =
            cw_geom::NurbsCurve3::create_rational(&cps, 2, &knots, &[1.0, w, 1.0, w, 1.0], false)
                .unwrap();
        let curve = Curve3D::Nurbs(nurbs);
        let frame =
            ViewFrame::new(Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let ortho = project_edge_piece(
            &curve,
            0.0,
            2.0,
            &Projector::Orthographic(frame),
            false,
            1e-6,
        );
        let Some(ViewGeometry::Spline { fit: Some(fit), .. }) = ortho.clone() else {
            panic!("{ortho:?}");
        };
        assert!(matches!(*fit, ViewGeometry::Arc { .. }), "{fit:?}");
        // the curve itself: the same knots and weights, the control points seen from above
        let Some(ViewGeometry::Spline { nurbs: Some(n), .. }) = &ortho else {
            panic!("{ortho:?}");
        };
        assert_eq!(n.degree, 2);
        assert_eq!(n.knots, knots);
        assert_eq!(n.weights, [1.0, w, 1.0, w, 1.0]);
        let seen: Vec<Point2> = cps.iter().map(|p| Point2::new(p.x, p.y)).collect();
        assert_eq!(n.control_points, seen);
        let persp = Projector::Perspective {
            frame,
            eye: Point3::new(0.0, 0.0, 100.0),
            focus: 100.0,
        };
        let seen = project_edge_piece(&curve, 0.0, 2.0, &persp, false, 1e-6);
        assert!(
            matches!(
                seen,
                Some(ViewGeometry::Spline {
                    fit: None,
                    nurbs: None,
                    ..
                })
            ),
            "{seen:?}"
        );
    }

    /// A periodic edge projected over its whole range keeps its definition, as the CAD
    /// geometry library stores it: the same five knots, the control points projected
    /// without the repeated last one (four), flagged periodic, tracing the same curve. A
    /// piece of it is not periodic.
    #[test]
    fn a_periodic_edge_projects_periodic() {
        let cps: Vec<Point3> = (0..5)
            .map(|i| Point3::new(f64::from(i), f64::from(i * i), 0.0))
            .collect();
        let knots = [0.0, 1.0, 2.0, 3.0, 4.0];
        let nurbs = cw_geom::NurbsCurve3::create_non_rational(&cps, 2, &knots, true).unwrap();
        let (t0, t1) = nurbs.parameter_extents().unwrap();
        let frame =
            ViewFrame::new(Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let n = super::projected_nurbs(&nurbs, t0, t1, &frame).unwrap();
        assert!(n.periodic);
        assert_eq!(n.knots, knots);
        assert_eq!(n.control_points.len(), 4);
        let stored = nurbs.homogeneous_points();
        for (q, h) in n.control_points.iter().zip(stored) {
            assert_eq!(*q, frame.project(Point3::new(h[0], h[1], h[2])));
        }
        let c = n.curve().unwrap();
        assert_eq!(c.parameter_extents(), Some((t0, t1)));
        for i in 0..=40 {
            let t = t0 + (t1 - t0) * f64::from(i) / 40.0;
            let (a, b) = (nurbs.point_at(t).unwrap(), c.point_at(t).unwrap());
            assert!((a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9, "{t}");
        }
        let part = super::projected_nurbs(&nurbs, t0 + 0.5, t1 - 0.5, &frame).unwrap();
        assert!(!part.periodic);
    }

    #[test]
    fn shortened_tangent_pieces_lose_a_twentieth_at_each_end() {
        assert_eq!(SHORTENED_TANGENT_FRACTION, 0.5 * (1.0 - 0.9));
        const { assert!(SHORTENED_TANGENT_FRACTION < 0.05) };
        let close = |x: (f64, f64), y: (f64, f64)| {
            assert!(
                (x.0 - y.0).abs() < 1e-12 && (x.1 - y.1).abs() < 1e-12,
                "{x:?}"
            );
        };
        close(shortened_piece(0.0, 10.0), (0.5, 9.5));
        // Each visible piece is trimmed by its own length.
        close(shortened_piece(0.0, 4.0), (0.2, 3.8));
        close(shortened_piece(4.0, 10.0), (4.3, 9.7));
    }

    #[test]
    fn standard_frames_are_right_handed() {
        for o in ViewOrientationTypes::ALL {
            match ViewFrame::for_orientation(*o) {
                Some(f) => {
                    assert!((f.x.cross(f.y).dot(f.z) - 1.0).abs() < 1e-12, "{o:?}");
                }
                None => assert_eq!(*o, ViewOrientationTypes::Unknown),
            }
        }
        let top = ViewFrame::for_orientation(ViewOrientationTypes::Top).unwrap();
        assert!((top.z.y - 1.0).abs() < 1e-12);
        assert!((top.x.x - 1.0).abs() < 1e-12);
        let right = ViewFrame::for_orientation(ViewOrientationTypes::Right).unwrap();
        assert!((right.x.z + 1.0).abs() < 1e-12);
    }

    #[test]
    fn projected_frames_follow_the_projection_angle() {
        let f = ViewFrame::for_orientation(ViewOrientationTypes::Front).unwrap();
        let third_right = f.projected(1, 0, true).unwrap();
        let right = ViewFrame::for_orientation(ViewOrientationTypes::Right).unwrap();
        assert!((third_right.z - right.z).length() < 1e-12);
        assert!((third_right.x - right.x).length() < 1e-12);
        let first_right = f.projected(1, 0, false).unwrap();
        let left = ViewFrame::for_orientation(ViewOrientationTypes::Left).unwrap();
        assert!((first_right.z - left.z).length() < 1e-12);
        let third_top = f.projected(0, 1, true).unwrap();
        let top = ViewFrame::for_orientation(ViewOrientationTypes::Top).unwrap();
        assert!((third_top.z - top.z).length() < 1e-12);
        assert!((third_top.y - top.y).length() < 1e-12);
        // Diagonals: 45 degrees round, DIAGONAL_VIEW_ELEVATION up or down; first angle looks
        // from the opposite corner.
        let close = |a: Vector3, b: (f64, f64, f64)| {
            assert!((a - Vector3::new(b.0, b.1, b.2)).length() < 1e-6, "{a:?}");
        };
        let ur = f.projected(1, 1, true).unwrap();
        close(ur.z, (0.578_093, 0.575_862, 0.578_093));
        close(ur.y, (-0.407_196, 0.817_547, -0.407_196));
        assert!((ur.x.cross(ur.y).dot(ur.z) - 1.0).abs() < 1e-12);
        close(
            f.projected(-1, 1, true).unwrap().z,
            (-0.578_093, 0.575_862, 0.578_093),
        );
        let ll = f.projected(-1, -1, true).unwrap();
        close(ll.z, (-0.578_093, -0.575_862, 0.578_093));
        close(ll.y, (-0.407_196, 0.817_547, 0.407_196));
        close(
            f.projected(1, -1, true).unwrap().z,
            (0.578_093, -0.575_862, 0.578_093),
        );
        let first_ur = f.projected(1, 1, false).unwrap();
        assert!((first_ur.z - ll.z).length() < 1e-12 && (first_ur.y - ll.y).length() < 1e-12);
        // Not quite the isometric orientation.
        let iso = ViewFrame::for_orientation(ViewOrientationTypes::IsoTopRight).unwrap();
        assert!((ur.z - iso.z).length() > 1e-3);
        assert!(f.projected(0, 0, true).is_none());
    }

    #[test]
    fn box_front_view_has_four_visible_lines() {
        let b = unit_box(4.0, 2.0, 1.0);
        let curves = project_bodies(&[(b, Matrix4::IDENTITY)], &front(), &HlrOptions::default());
        // Front view of an axis box: the four edges of the front face; the back face's edges
        // coincide with them and are hidden; the depth edges are seen end-on.
        let visible: Vec<_> = curves.iter().filter(|c| c.visible).collect();
        assert_eq!(visible.len(), 4, "{curves:#?}");
        let total: f64 = visible.iter().map(|c| c.geometry.length()).sum();
        assert!((total - 12.0).abs() < 1e-9);
    }

    #[test]
    fn box_iso_view_shows_nine_visible_and_three_hidden_edges() {
        let b = unit_box(2.0, 2.0, 2.0);
        let iso = Projector::Orthographic(
            ViewFrame::for_orientation(ViewOrientationTypes::IsoTopRight).unwrap(),
        );
        let opts = HlrOptions {
            hidden: true,
            tangent: TangentEdgeDisplayTypes::Off,
        };
        let curves = project_bodies(&[(b, Matrix4::IDENTITY)], &iso, &opts);
        let visible = curves.iter().filter(|c| c.visible).count();
        let hidden = curves.iter().filter(|c| !c.visible).count();
        assert_eq!((visible, hidden), (9, 3), "{curves:#?}");
    }

    #[test]
    fn occluded_box_behind_another_is_split() {
        // A long box behind a tall one, partly covered.
        let front_box = unit_box(2.0, 4.0, 1.0);
        let mut back = unit_box(4.0, 1.0, 1.0);
        let shift = Matrix4::from_translation(Vector3::new(-1.0, 1.0, -3.0));
        back.set_assembly_transform(Matrix4::IDENTITY);
        let bodies = vec![(front_box, Matrix4::IDENTITY), (back, shift)];
        let opts = HlrOptions {
            hidden: true,
            tangent: TangentEdgeDisplayTypes::Off,
        };
        let curves = project_bodies(&bodies, &front(), &opts);
        // The back box's top edge runs x from -1 to 3 at y = 2; the front box covers x 0..2.
        let pieces: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.origin, CurveOrigin::Edge { body: 1, .. }))
            .filter(|c| match &c.geometry {
                ViewGeometry::Line { start, end } => {
                    (start.y - 2.0).abs() < 1e-9 && (end.y - 2.0).abs() < 1e-9
                }
                _ => false,
            })
            .collect();
        let hidden_len: f64 = pieces
            .iter()
            .filter(|c| !c.visible)
            .map(|c| c.geometry.length())
            .sum();
        let visible_len: f64 = pieces
            .iter()
            .filter(|c| c.visible)
            .map(|c| c.geometry.length())
            .sum();
        // Two coincident top edges (front and back face of the back box), each 4 long,
        // 2 of each hidden.
        // The front top edge (z = -2) is covered over x 0..2; the back top edge (z = -3)
        // lies behind the box's own front face boundary and is hidden over its length.
        assert!((hidden_len - 6.0).abs() < 1e-6, "{pieces:#?}");
        assert!((visible_len - 2.0).abs() < 1e-6, "{pieces:#?}");
        for c in pieces.iter().filter(|c| c.visible) {
            if let ViewGeometry::Line { start, end } = c.geometry {
                let (lo, hi) = (start.x.min(end.x), start.x.max(end.x));
                assert!(
                    (lo + 1.0).abs() < 1e-9 && hi.abs() < 1e-9
                        || (lo - 2.0).abs() < 1e-9 && (hi - 3.0).abs() < 1e-9,
                    "{c:?}"
                );
            }
        }
    }

    #[test]
    fn cylinder_side_view_has_silhouettes() {
        let cyl = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 5.0, 0.0),
                1.0,
            )
            .unwrap();
        let curves = project_bodies(
            &[(cyl.clone(), Matrix4::IDENTITY)],
            &front(),
            &HlrOptions::default(),
        );
        let sil: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.origin, CurveOrigin::Silhouette { .. }))
            .collect();
        assert_eq!(sil.len(), 2, "{curves:#?}");
        for s in &sil {
            match &s.geometry {
                ViewGeometry::Line { start, end } => {
                    assert!((start.x.abs() - 1.0).abs() < 1e-6);
                    assert!((start.distance_to(*end) - 5.0).abs() < 1e-6);
                }
                g => panic!("expected a silhouette line, got {g:?}"),
            }
        }
        // The end circles are seen edge-on: two lines of length 2.
        let caps: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.origin, CurveOrigin::Edge { .. }))
            .collect();
        assert_eq!(caps.len(), 2, "{caps:#?}");
        for c in caps {
            assert!((c.geometry.length() - 2.0).abs() < 1e-6, "{c:?}");
        }
        // Looking down the axis: one circle, no silhouettes.
        let top =
            Projector::Orthographic(ViewFrame::for_orientation(ViewOrientationTypes::Top).unwrap());
        let curves = project_bodies(
            &[(cyl, Matrix4::IDENTITY)],
            &top,
            &HlrOptions {
                hidden: true,
                tangent: TangentEdgeDisplayTypes::Off,
            },
        );
        let circles: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.geometry, ViewGeometry::Circle { .. }))
            .collect();
        assert_eq!(
            circles.iter().filter(|c| c.visible).count(),
            1,
            "{curves:#?}"
        );
        assert_eq!(
            circles.iter().filter(|c| !c.visible).count(),
            1,
            "{curves:#?}"
        );
    }

    #[test]
    fn tilted_circle_projects_to_an_ellipse() {
        let cyl = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 2.0, 0.0),
                1.0,
            )
            .unwrap();
        let iso = Projector::Orthographic(
            ViewFrame::for_orientation(ViewOrientationTypes::IsoTopRight).unwrap(),
        );
        let curves = project_bodies(&[(cyl, Matrix4::IDENTITY)], &iso, &HlrOptions::default());
        let ellipses = curves
            .iter()
            .filter(|c| matches!(c.geometry, ViewGeometry::Ellipse { .. }))
            .count();
        assert!(ellipses >= 2, "{curves:#?}");
        for c in &curves {
            if let ViewGeometry::Ellipse { major, ratio, .. } = c.geometry {
                assert!((major.length() - 1.0).abs() < 1e-9);
                assert!(ratio > 0.0 && ratio < 1.0);
            }
        }
    }

    #[test]
    fn sphere_outline_is_a_circle() {
        let s = TemporaryBRepManager::get()
            .create_sphere(Point3::new(1.0, 2.0, 3.0), 2.0)
            .unwrap();
        let curves = project_bodies(&[(s, Matrix4::IDENTITY)], &front(), &HlrOptions::default());
        assert_eq!(curves.len(), 1, "{curves:#?}");
        match &curves[0].geometry {
            ViewGeometry::Circle { center, radius } => {
                assert!((radius - 2.0).abs() < 1e-6);
                assert!((center.x - 1.0).abs() < 1e-6 && (center.y - 2.0).abs() < 1e-6);
            }
            g => panic!("expected a circle, got {g:?}"),
        }
    }

    #[test]
    fn perspective_keeps_lines_straight() {
        let b = unit_box(2.0, 2.0, 2.0);
        let frame = ViewFrame::for_orientation(ViewOrientationTypes::IsoTopRight).unwrap();
        let ext = bodies_extent(&[(b.clone(), Matrix4::IDENTITY)]).unwrap();
        let p = Projector::perspective(frame, ext, PerspectiveLensLengthTypes::Lens90mm);
        let curves = project_bodies(&[(b, Matrix4::IDENTITY)], &p, &HlrOptions::default());
        assert_eq!(
            curves.iter().filter(|c| c.visible).count(),
            9,
            "{curves:#?}"
        );
        assert!(
            curves
                .iter()
                .all(|c| matches!(c.geometry, ViewGeometry::Line { .. }))
        );
    }

    #[test]
    fn oriented_sweep_contains_the_middle() {
        let (a, b) = oriented_sweep(0.0, 0.5, 1.0);
        assert!((a - 0.0).abs() < 1e-12 && (b - 1.0).abs() < 1e-12);
        let (a, b) = oriented_sweep(1.0, 0.5, 0.0);
        assert!((a - 0.0).abs() < 1e-12 && (b - 1.0).abs() < 1e-12);
        let (a, b) = oriented_sweep(0.0, 3.0, 1.0);
        assert!((a - 1.0).abs() < 1e-12 && (b - TAU).abs() < 1e-12);
    }

    #[test]
    fn orientation_view_directions_and_up_vectors() {
        let f = |o| ViewFrame::for_orientation(o).unwrap();
        let close = |a: Vector3, b: Vector3| (a - b).length() < 1e-12;
        assert!(close(f(ViewOrientationTypes::Front).z, Vector3::Z));
        assert!(close(f(ViewOrientationTypes::Top).y, -Vector3::Z));
        assert!(close(f(ViewOrientationTypes::Bottom).y, -Vector3::Z));
        assert!(close(f(ViewOrientationTypes::Bottom).z, -Vector3::Y));
        assert!(close(f(ViewOrientationTypes::Left).z, -Vector3::X));
        let iso = f(ViewOrientationTypes::IsoTopRight);
        let k = 1.0 / 3f64.sqrt();
        assert!(close(iso.z, Vector3::new(k, k, k)));
        let up = Vector3::new(-1.0, 2.0, -1.0) * (1.0 / 6f64.sqrt());
        assert!(close(iso.y, up));
    }

    #[test]
    fn containment_by_ray_parity() {
        let b = vec![(unit_box(2.0, 2.0, 2.0), Matrix4::IDENTITY)];
        assert!(point_in_solids(&b, Point3::new(1.0, 1.0, 1.0)));
        assert!(point_in_solids(&b, Point3::new(0.1, 1.9, 0.5)));
        assert!(!point_in_solids(&b, Point3::new(3.0, 1.0, 1.0)));
        assert!(!point_in_solids(&b, Point3::new(1.0, 1.0, -0.1)));
    }

    #[test]
    fn visible_only_keeps_hidden_pieces_of_partly_visible_edges() {
        let front_box = unit_box(2.0, 4.0, 1.0);
        let back = unit_box(4.0, 1.0, 1.0);
        let shift = Matrix4::from_translation(Vector3::new(-1.0, 1.0, -3.0));
        let bodies = vec![(front_box, Matrix4::IDENTITY), (back, shift)];
        let opts = HlrOptions {
            hidden: false,
            tangent: TangentEdgeDisplayTypes::Off,
        };
        let curves = project_bodies(&bodies, &front(), &opts);
        // The back box's near top edge is partly covered: its hidden piece stays listed.
        let top: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.origin, CurveOrigin::Edge { body: 1, .. }))
            .filter(|c| match &c.geometry {
                ViewGeometry::Line { start, end } => {
                    (start.y - 2.0).abs() < 1e-9 && (end.y - 2.0).abs() < 1e-9
                }
                _ => false,
            })
            .collect();
        assert!(top.iter().any(|c| c.visible));
        assert!(top.iter().any(|c| !c.visible));
        // Edges hidden everywhere (the back box's far face) are dropped.
        let with_hidden = project_bodies(
            &bodies,
            &front(),
            &HlrOptions {
                hidden: true,
                tangent: TangentEdgeDisplayTypes::Off,
            },
        );
        assert!(with_hidden.len() > curves.len());
    }

    #[test]
    fn perspective_camera_follows_the_lens_field_of_view() {
        let frame = ViewFrame::for_orientation(ViewOrientationTypes::Front).unwrap();
        let ext = (Point3::new(-1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0));
        let Projector::Perspective { eye, focus, .. } =
            Projector::perspective(frame, ext, PerspectiveLensLengthTypes::Lens50mm)
        else {
            panic!()
        };
        let grow = 0.025 * 12f64.sqrt();
        let size = 2.0 + 2.0 * grow;
        let expected = size / 2.0 + size / (2.0 * (18.0f64 / 50.0).atan().tan());
        assert!((focus - expected).abs() < 1e-9);
        assert!((eye.z - expected).abs() < 1e-9);
    }

    #[test]
    fn auxiliary_view_is_the_parent_folded_about_the_edge() {
        let front = ViewFrame::for_orientation(ViewOrientationTypes::Front).unwrap();
        let close = |a: Vector3, b: Vector3| (a - b).length() < 1e-12;
        // A vertical edge with the view placed to the right: exactly the right view in
        // third-angle projection, the left side in first-angle projection.
        let aux = front
            .auxiliary(Vector2::new(0.0, 1.0), Vector2::new(1.0, 0.0), true)
            .unwrap();
        let right = front.projected(1, 0, true).unwrap();
        assert!(close(aux.x, right.x) && close(aux.y, right.y) && close(aux.z, right.z));
        let first = front
            .auxiliary(Vector2::new(0.0, 1.0), Vector2::new(1.0, 0.0), false)
            .unwrap();
        assert!(close(first.z, -Vector3::X));
        // A slanted edge keeps its direction on the sheet.
        let d = Vector2::new(1.0, 1.0).normalized();
        let aux = front.auxiliary(d, Vector2::new(-1.0, 1.0), true).unwrap();
        let edge3 = front.x * d.x + front.y * d.y;
        let on_sheet = Vector2::new(edge3.dot(aux.x), edge3.dot(aux.y));
        assert!((on_sheet - d).length() < 1e-12);
        assert!((aux.x.cross(aux.y).dot(aux.z) - 1.0).abs() < 1e-12);
    }
}

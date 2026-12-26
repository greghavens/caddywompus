//! The §8 curve creators and the §8.2 polygon/rectangle helpers. Every factory validates in
//! the order that matches the reference behaviour, and every rejection returns the error code
//! the original reports for it (see `error.rs` for the mapping).
//!
//! Point inputs follow §2.3/§2.4: a `Point3D` input creates a fresh point (the raw path), and a
//! `SketchPoint` input shares the existing point and checks it belongs to this sketch (the
//! handle path). Vector inputs carry the axis *vector*: its length is the radius, not a point
//! location (§8.5/§8.6).
//!
//! Curve inputs are `Option<EntityId>`: `None` is the null-curve input of the chamfer, blend and
//! fillet families (error code 3), because the entity id itself is never nullable.

use cw_geom::{Arc3D, Ellipse3D, EllipticalArc3D};
use cw_math::{Point3, Tolerance, Vector3};

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchLine, plane_is_sketch_plane};
use crate::error::SketchError;
use crate::lists::SketchLineList;
use crate::sketch::{ForeignStyle, PointArg, Sketch, SketchPointHandle};

/// The degenerate-input tolerances, chosen to match the reference behaviour (all lengths in
/// centimetres, the API unit).
const GEOMETRY_TOL: f64 = Tolerance::GLOBAL.equal_point;

/// The centre of the circle through `p`, `q` and `r`, with `a = q − p` and `b = r − q`:
/// `p + a·s + b·t` for `s = (2(a·b)² + (a·b)(b·b) − (b·b)(a·a)) / D` and
/// `t = −((a·b)(a·a) + (b·b)(a·a)) / D`, where `D = 2((a·b)² − (b·b)(a·a))`. `None` when
/// `|D| < 1e-18` (collinear or coincident points, or NaN input). Also returns `a` and `b`.
fn three_point_centre(p: Point3, q: Point3, r: Point3) -> Option<(Point3, Vector3, Vector3)> {
    let a = q - p;
    let b = r - q;
    let aa = a.x * a.x + a.y * a.y + a.z * a.z;
    let bb = b.x * b.x + b.y * b.y + b.z * b.z;
    let ab = b.x * a.x + b.y * a.y + b.z * a.z;
    let ba = bb * aa;
    let mut d = ab * ab - ba;
    d += d;
    if d.is_nan() || d.abs() < 1e-18 {
        return None;
    }
    let s = ((ab + ab) * ab + ab * bb - ba) / d;
    let t = -(ab * aa + ba) / d;
    let first = Point3::new(p.x + a.x * s, p.y + a.y * s, p.z + a.z * s);
    Some((
        Point3::new(first.x + b.x * t, first.y + b.y * t, first.z + b.z * t),
        a,
        b,
    ))
}
const ANGLE_TOL: f64 = 1e-5;

/// A chamfer input line: its id and its current geometry.
type ChamferLine = (EntityId, SketchLine);

/// The spline-degree input set (§8.9): `ControlPointsDegreeSet` accepts three or five.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SplineDegrees {
    Three,
    Five,
}

impl TryFrom<u32> for SplineDegrees {
    type Error = ();

    fn try_from(value: u32) -> Result<Self, Self::Error> {
        match value {
            3 => Ok(SplineDegrees::Three),
            5 => Ok(SplineDegrees::Five),
            _ => Err(()),
        }
    }
}

/// The spline point collections (§8.9): a list of `Point3D` or `SketchPoint` inputs. A foreign
/// handle in a control-point collection is rejected with code 3; the same entry in a fitted
/// collection reaches the reference's internal sketch check and fails with code 2.
#[derive(Clone, Debug)]
pub enum SplinePointArg<'a> {
    /// A `Point3D` input: used as-is in sketch space.
    Raw(Point3),
    /// A `SketchPoint` handle: shares the existing point; its owning sketch is checked at use.
    Handle(&'a SketchPointHandle),
    /// Any other input type: the collection raises the generic parameter error.
    Other,
}

/// The `InternalValidation` key of the §8 creators' shared point check: a SketchPoint
/// handle that does not name a live point of this sketch.
const CONV_COND: &str = "point_unresolved";

/// The polygon helper input set (§8.2.5): the scribed polygon takes a centre point, the edge
/// polygon two edge points.
#[derive(Clone, Debug)]
pub enum PolygonInput<'a> {
    /// Scribed polygon: `centerPoint` is the `SketchPoint` or `Point3D` input.
    Scribed {
        center_point: PointArg,
        edge_count: u32,
        angle: f64,
        radius: f64,
        is_inscribed: bool,
    },
    /// Edge polygon: the two input points are snapped exactly.
    Edge {
        point_one: PointArg,
        point_two: PointArg,
        is_right: bool,
        edge_count: u32,
    },
    /// The unused arm keeps the enum exhaustive against future shapes.
    #[allow(dead_code)]
    Other(&'a ()),
}

impl<'a> PolygonInput<'a> {
    /// The scribed-polygon shape.
    pub fn scribed(
        center_point: PointArg,
        edge_count: u32,
        angle: f64,
        radius: f64,
        is_inscribed: bool,
    ) -> Self {
        PolygonInput::Scribed {
            center_point,
            edge_count,
            angle,
            radius,
            is_inscribed,
        }
    }

    /// The edge-polygon shape.
    pub fn edge(point_one: PointArg, point_two: PointArg, is_right: bool, edge_count: u32) -> Self {
        PolygonInput::Edge {
            point_one,
            point_two,
            is_right,
            edge_count,
        }
    }
}

/// Adds one curve entity for the given kind and geometry; the kind and the geometry variant are
/// kept in sync by the callers below.
fn push(
    sketch: &mut Sketch,
    kind: CurveKind,
    geometry: CurveGeometry,
    refs: Vec<EntityId>,
) -> EntityId {
    sketch.push_curve(kind, geometry, refs)
}

/// The unit vector perpendicular to `dir` inside the sketch plane (sketch-space convention:
/// `normal × dir`).
/// A vector's length summed in the reference's order, `(y² + x²) + z²`.
fn ref_length(v: Vector3) -> f64 {
    ((v.y * v.y + v.x * v.x) + v.z * v.z).sqrt()
}

/// `v` scaled to unit length as the reference does it: multiplied by `1 / |v|` (with
/// [`ref_length`]) when longer than `1e-12`, otherwise unchanged.
fn ref_unit(v: Vector3) -> Vector3 {
    let len = ref_length(v);
    if len > 1e-12 {
        let s = 1.0 / len;
        Vector3::new(v.x * s, v.y * s, v.z * s)
    } else {
        v
    }
}

fn in_plane_perp(dir: Vector3, normal: Vector3) -> Vector3 {
    normal.cross(dir).normalized()
}

fn is_finite(x: f64) -> bool {
    x.is_finite()
}

/// The ellipse parameter angle θ of the sketch-space point `p` for the canonical ellipse with
/// major direction `major_dir` and semi-axes a, b. Returns None for a degenerate axis.
fn ellipse_parameter_angle(major_dir: Vector3, a: f64, b: f64, p: Point3) -> Option<f64> {
    let m_unit = major_dir.normalized();
    let perp = in_plane_perp(m_unit, Vector3::Z);
    let x = (p - Point3::ORIGIN).dot(m_unit);
    let y = (p - Point3::ORIGIN).dot(perp);
    if !is_finite(x) || !is_finite(y) {
        return None;
    }
    let x = if x.abs() > a { a * x.signum() } else { x };
    let y = if y.abs() > b { b * y.signum() } else { y };
    let cos_t = (x / a).clamp(-1.0, 1.0);
    let sin_t = (y / b).clamp(-1.0, 1.0);
    Some(sin_t.atan2(cos_t))
}

/// Reduces the angle into [0, 2π).
fn reduce_angle(a: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let r = a.rem_euclid(two_pi);
    if r >= two_pi { 0.0 } else { r }
}

/// The distance from the sketch-space point `p` to the ellipse with centre `c`, major direction
/// `major_dir` and semi-axes a, b: the parameter angle is found by projecting p onto the
/// canonical ellipse (a Newton-free projection), then the distance to the
/// resulting point.
fn point_to_ellipse_distance(c: Point3, major_dir: Vector3, a: f64, b: f64, p: Point3) -> f64 {
    let theta = ellipse_parameter_angle(major_dir, a, b, p).unwrap_or(0.0);
    let m_unit = major_dir.normalized();
    let perp = in_plane_perp(m_unit, Vector3::Z);
    let q = c + m_unit * (a * theta.cos()) + perp * (b * theta.sin());
    p.distance_to(q)
}

/// The radial point at `angle` from `centre` at `radius` from the reference direction `dir`.
fn radial_point(centre: Point3, dir: Vector3, radius: f64, angle: f64) -> Point3 {
    let dir_unit = dir.normalized();
    let perp = in_plane_perp(dir_unit, Vector3::Z);
    centre + dir_unit * (radius * angle.cos()) + perp * (radius * angle.sin())
}

/// The angle of the sketch-space vector at `p`, measured from `dir` towards the in-plane
/// perpendicular of `dir`.
fn angle_of(centre: Point3, dir: Vector3, p: Point3) -> f64 {
    let dir_unit = dir.normalized();
    let perp = in_plane_perp(dir_unit, Vector3::Z);
    let v = p - centre;
    (v.dot(perp)).atan2(v.dot(dir_unit))
}

impl Sketch {
    /// §7.3 `SketchPoints.add(Point3D point)`: a visible, standalone sketch point at `point`
    /// (sketch space), the same as the Point command. A null point fails with code 3.
    pub fn add_point(&mut self, point: Option<Point3>) -> Result<EntityId, SketchError> {
        let point = point.ok_or(SketchError::InvalidParameter("point"))?;
        Ok(self.add_raw_point(point))
    }

    // ------------------------------------------------------------------
    // §8.2 rectangles, chamfers, fillets, polygons
    // ------------------------------------------------------------------

    /// §8.2.1 `addTwoPointRectangle(Base pointOne, Base pointTwo)`: the rectangle on the
    /// X/Y-projected corners: pointOne, its x neighbour, pointTwo, its y neighbour. A corner
    /// level with pointOne in x or y (within the point tolerance) fails with code 3
    /// (`InvalidArgument("")`).
    pub fn add_two_point_rectangle(
        &mut self,
        point_one: PointArg,
        point_two: PointArg,
    ) -> Result<SketchLineList, SketchError> {
        let (p1, _) =
            self.resolve_owned("pointOne", CONV_COND, point_one, ForeignStyle::Internal)?;
        let (p2, _) =
            self.resolve_owned("pointTwo", CONV_COND, point_two, ForeignStyle::Internal)?;
        if !is_finite(p1.x) || !is_finite(p1.y) || !is_finite(p2.x) || !is_finite(p2.y) {
            return Err(SketchError::InvalidArgument("pointOne"));
        }
        if (p1.x - p2.x).abs() <= GEOMETRY_TOL || (p1.y - p2.y).abs() <= GEOMETRY_TOL {
            return Err(SketchError::InvalidArgument(""));
        }
        let corners = [
            p1,
            Point3::new(p2.x, p1.y, p1.z),
            p2,
            Point3::new(p1.x, p2.y, p2.z),
        ];
        let lines = self.push_rectangle(&corners);
        Ok(self.line_list(&lines))
    }

    /// §8.2.2 `addThreePointRectangle(Base pointOne, Base pointTwo, Point3D pointThree)`:
    /// pointOne and pointTwo are the base edge (shared), pointThree is a raw Point3D that sets
    /// the height (the perpendicular distance from the edge line, on pointThree's side). The
    /// lines run pointOne → pointTwo → the corner across from pointTwo → the corner across
    /// from pointOne → pointOne, counter-clockwise when pointThree is left of the base and
    /// clockwise when it is right. A pointThree on the base line fails with code 3.
    pub fn add_three_point_rectangle(
        &mut self,
        point_one: PointArg,
        point_two: PointArg,
        point_three: Point3,
    ) -> Result<SketchLineList, SketchError> {
        let (p1, _) =
            self.resolve_owned("pointOne", CONV_COND, point_one, ForeignStyle::Internal)?;
        let (p2, _) =
            self.resolve_owned("pointTwo", CONV_COND, point_two, ForeignStyle::Internal)?;
        if !is_finite(point_three.x) || !is_finite(point_three.y) || !is_finite(point_three.z) {
            return Err(SketchError::InvalidArgument("pointThree"));
        }
        let base = p2 - p1;
        let base_len = base.length();
        if !is_finite(base_len) || base_len <= GEOMETRY_TOL {
            return Err(SketchError::InvalidArgument("pointTwo"));
        }
        let base_unit = base.normalized();
        let normal = Vector3::Z;
        let side = in_plane_perp(base_unit, normal);
        let height_vec = point_three - p1;
        let height = height_vec.dot(side);
        if !is_finite(height) || height.abs() <= GEOMETRY_TOL {
            return Err(SketchError::InvalidArgument("pointThree"));
        }
        // The four corners are p1, p2, p2+side*h, p1+side*h — build them directly.
        let side_vec = side * height;
        let corners = [p1, p2, p2 + side_vec, p1 + side_vec];
        let lines = self.push_rectangle(&corners);
        Ok(self.line_list(&lines))
    }

    /// §8.2.3 `addCenterPointRectangle(Point3D centerPoint, Base cornerPoint)`: the centre is a
    /// raw Point3D, the corner point-like (the foreign style is Rectangle — code 2). The lines
    /// run from the given corner to its x neighbour, the opposite corner and its y neighbour;
    /// a corner level with the centre in x or y fails with code 3.
    pub fn add_center_point_rectangle(
        &mut self,
        center_point: Point3,
        corner_point: PointArg,
    ) -> Result<SketchLineList, SketchError> {
        if !is_finite(center_point.x) || !is_finite(center_point.y) || !is_finite(center_point.z) {
            return Err(SketchError::InvalidArgument("centerPoint"));
        }
        let (corner, _) = self.resolve_owned(
            "cornerPoint",
            CONV_COND,
            corner_point,
            ForeignStyle::Internal,
        )?;
        // The opposite corner mirrors the given one through the centre; the other two sit
        // along x and along y from the given corner. A neighbour on the given corner (the
        // corner level with the centre in x or y) is refused.
        let opposite = Point3::new(
            2.0 * center_point.x - corner.x,
            2.0 * center_point.y - corner.y,
            2.0 * center_point.z - corner.z,
        );
        let dx = opposite.x - corner.x;
        let dy = opposite.y - corner.y;
        if !is_finite(dx) || !is_finite(dy) || dx.abs() <= GEOMETRY_TOL || dy.abs() <= GEOMETRY_TOL
        {
            return Err(SketchError::InvalidArgument("cornerPoint"));
        }
        let corners = [
            corner,
            Point3::new(corner.x + dx, corner.y, corner.z),
            opposite,
            Point3::new(corner.x, corner.y + dy, corner.z),
        ];
        let lines = self.push_rectangle(&corners);
        Ok(self.line_list(&lines))
    }

    /// Pushes the four shared-corner lines of a rectangle: exactly four shared corners, zero
    /// constraints (§22.1). Returns the four line ids in order.
    fn push_rectangle(&mut self, corners: &[Point3; 4]) -> Vec<EntityId> {
        let mut points = Vec::with_capacity(4);
        for corner in corners {
            let id = self.add_raw_point(*corner);
            points.push(id);
        }
        let mut lines = Vec::with_capacity(4);
        for i in 0..4 {
            let j = (i + 1) % 4;
            let line = SketchLine::new(corners[i], corners[j]);
            let id = self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(line),
                vec![points[i], points[j]],
            );
            lines.push(id);
        }
        lines
    }

    /// §8.2.4 `addDistanceChamfer` / `addAngleChamfer`: the chamfer line between the two input
    /// lines, cut at the given distances (or at the given distance and angle).
    ///
    /// `firstLinePoint` / `secondLinePoint` name the side of each line the chamfer sits on
    /// (the public API's parameter names).
    pub fn add_distance_chamfer(
        &mut self,
        first_line: Option<EntityId>,
        first_line_point: PointArg,
        second_line: Option<EntityId>,
        second_line_point: PointArg,
        distance_one: f64,
        distance_two: f64,
    ) -> Result<EntityId, SketchError> {
        let (side_one, _) = self.resolve_owned(
            "firstLinePoint",
            CONV_COND,
            first_line_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (side_two, _) = self.resolve_owned(
            "secondLinePoint",
            CONV_COND,
            second_line_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (l1, l2) = self.chamfer_inputs(first_line, second_line)?;
        if !is_finite(distance_one)
            || !is_finite(distance_two)
            || distance_one <= 0.0
            || distance_two <= 0.0
        {
            return Err(SketchError::InvalidGeometry("chamfer_distance_range"));
        }
        let chamfer =
            self.chamfer_lines_distance(l1, side_one, l2, side_two, distance_one, distance_two)?;
        Ok(chamfer)
    }

    /// §8.2.4 `addAngleChamfer`: same shape, with a distance and an angle in radians.
    pub fn add_angle_chamfer(
        &mut self,
        first_line: Option<EntityId>,
        first_line_point: PointArg,
        second_line: Option<EntityId>,
        second_line_point: PointArg,
        distance: f64,
        angle: f64,
    ) -> Result<EntityId, SketchError> {
        let (side_one, _) = self.resolve_owned(
            "firstLinePoint",
            CONV_COND,
            first_line_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (side_two, _) = self.resolve_owned(
            "secondLinePoint",
            CONV_COND,
            second_line_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (l1, l2) = self.chamfer_inputs(first_line, second_line)?;
        if !is_finite(distance) || !is_finite(angle) || distance <= 0.0 {
            return Err(SketchError::InvalidGeometry("chamfer_distance_range"));
        }
        let pi = std::f64::consts::PI;
        if angle <= 0.0 || angle >= pi {
            return Err(SketchError::InvalidGeometry("chamfer_angle_range"));
        }
        let chamfer = self.chamfer_lines_angle(l1, side_one, l2, side_two, distance, angle)?;
        Ok(chamfer)
    }

    /// Resolves and validates the two chamfer input lines (both must be lines of this
    /// sketch, looked up by id).
    fn chamfer_inputs(
        &self,
        line_one: Option<EntityId>,
        line_two: Option<EntityId>,
    ) -> Result<(ChamferLine, ChamferLine), SketchError> {
        let get = |s: &Sketch,
                   id: Option<EntityId>,
                   name: &'static str|
         -> Result<(EntityId, SketchLine), SketchError> {
            let id = id.ok_or(SketchError::InvalidParameter(name))?;
            match s.entity_by_id(id) {
                Some(crate::entity::SketchEntity::Curve(c)) if c.kind == CurveKind::Line => {
                    match &c.curve {
                        CurveGeometry::Line(l) => Ok((id, *l)),
                        _ => Err(SketchError::InvalidParameter(name)),
                    }
                }
                _ => Err(SketchError::InvalidParameter(name)),
            }
        };
        let l1 = get(self, line_one, "firstLine")?;
        let l2 = get(self, line_two, "secondLine")?;
        Ok((l1, l2))
    }

    /// The distance chamfer (§8.2.4): the distances are measured from the lines'
    /// intersection along each line, towards the side its hint point selects; both inputs
    /// are trimmed to the chamfer's ends and the chamfer line shares the two end points.
    /// Everything is planned before the sketch changes.
    fn chamfer_lines_distance(
        &mut self,
        (id1, l1): (EntityId, SketchLine),
        side_one: Point3,
        (id2, l2): (EntityId, SketchLine),
        side_two: Point3,
        distance_one: f64,
        distance_two: f64,
    ) -> Result<EntityId, SketchError> {
        let corner = chamfer_corner(&l1, &l2)?;
        let dir1 = kept_direction(&l1, corner, side_one);
        let dir2 = kept_direction(&l2, corner, side_two);
        let p1 = corner + dir1 * distance_one;
        let p2 = corner + dir2 * distance_two;
        self.commit_chamfer((id1, l1, dir1, p1), (id2, l2, dir2, p2), corner)
    }

    /// The angle chamfer (§8.2.4): `distance` is measured along the first line from the
    /// intersection, towards its hint side, and the chamfer leaves that point at `angle` to
    /// the first line, turning towards the second line's kept side. Trimming and point
    /// sharing are as for the distance chamfer.
    fn chamfer_lines_angle(
        &mut self,
        (id1, l1): (EntityId, SketchLine),
        side_one: Point3,
        (id2, l2): (EntityId, SketchLine),
        side_two: Point3,
        distance: f64,
        angle: f64,
    ) -> Result<EntityId, SketchError> {
        let corner = chamfer_corner(&l1, &l2)?;
        let dir1 = kept_direction(&l1, corner, side_one);
        let dir2 = kept_direction(&l2, corner, side_two);
        let p1 = corner + dir1 * distance;
        // From p1 the chamfer turns away from the corner by `angle`, towards line two.
        let back = -dir1;
        let turn = if back.cross(dir2).z >= 0.0 { 1.0 } else { -1.0 };
        let perp = in_plane_perp(back, Vector3::Z) * turn;
        let dir = back * angle.cos() + perp * angle.sin();
        // p1 + t·dir = corner + s·dir2.
        let n2 = in_plane_perp(dir2, Vector3::Z);
        let denom = dir.dot(n2);
        if denom.abs() < 1e-15 {
            return Err(SketchError::InvalidGeometry("chamfer_angle_range"));
        }
        let t = (corner - p1).dot(n2) / denom;
        let p2 = p1 + dir * t;
        if t <= GEOMETRY_TOL || (p2 - corner).dot(dir2) <= GEOMETRY_TOL {
            return Err(SketchError::InvalidGeometry("chamfer_angle_range"));
        }
        self.commit_chamfer((id1, l1, dir1, p1), (id2, l2, dir2, p2), corner)
    }

    /// Trim both inputs to the chamfer ends and add the chamfer line sharing those points.
    /// A chamfer end beyond the kept part of its line fails (`chamfer_distance_range`).
    fn commit_chamfer(
        &mut self,
        (id1, l1, dir1, p1): (EntityId, SketchLine, Vector3, Point3),
        (id2, l2, dir2, p2): (EntityId, SketchLine, Vector3, Point3),
        corner: Point3,
    ) -> Result<EntityId, SketchError> {
        for (line, dir, p) in [(&l1, dir1, p1), (&l2, dir2, p2)] {
            let reach = (line.start() - corner)
                .dot(dir)
                .max((line.end() - corner).dot(dir));
            if (p - corner).dot(dir) >= reach - GEOMETRY_TOL {
                return Err(SketchError::InvalidGeometry("chamfer_distance_range"));
            }
        }
        let trim1 = self.plan_line_trim(id1, &l1, trimmed_end(&l1, corner, dir1), p1)?;
        let trim2 = self.plan_line_trim(id2, &l2, trimmed_end(&l2, corner, dir2), p2)?;
        let a = self.commit_line_trim(trim1);
        let b = self.commit_line_trim(trim2);
        Ok(push(
            self,
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p1, p2)),
            vec![a, b],
        ))
    }

    /// Plan moving end `end` (0 = start, 1 = end) of the line `id` to `to`. The sketch point
    /// at that end moves with it when no other curve uses it; otherwise the trimmed line gets
    /// a fresh point there and the shared point stays with the other curves.
    fn plan_line_trim(
        &self,
        id: EntityId,
        line: &SketchLine,
        end: usize,
        to: Point3,
    ) -> Result<LineTrim, SketchError> {
        let Some(crate::entity::SketchEntity::Curve(curve)) = self.entity_by_id(id) else {
            return Err(SketchError::InvalidParameter("firstLine"));
        };
        let old = if end == 0 { line.start() } else { line.end() };
        let point = curve.point_refs.iter().copied().find(|r| {
            matches!(self.entity_by_id(*r),
                Some(crate::entity::SketchEntity::Point(p)) if p.point.distance_to(old) <= GEOMETRY_TOL)
        });
        let reuse = point.is_some_and(|r| {
            let shared = self.iter().any(|e| {
                matches!(e, crate::entity::SketchEntity::Curve(c)
                    if c.id != id && c.point_refs.contains(&r))
            });
            let fixed = matches!(self.entity_by_id(r),
                Some(crate::entity::SketchEntity::Point(p)) if p.is_fixed);
            !shared && !fixed
        });
        let new_line = if end == 0 {
            SketchLine::new(to, line.end())
        } else {
            SketchLine::new(line.start(), to)
        };
        Ok(LineTrim {
            id,
            new_line,
            to,
            point,
            reuse,
        })
    }

    /// Apply a planned trim; returns the sketch point now at the trimmed end.
    fn commit_line_trim(&mut self, trim: LineTrim) -> EntityId {
        let point = match (trim.point, trim.reuse) {
            (Some(p), true) => {
                if let Some(index) = self.entity_index(p)
                    && let crate::entity::SketchEntity::Point(sp) = &mut self.entities[index]
                {
                    sp.point = trim.to;
                }
                p
            }
            _ => self.add_raw_point(trim.to),
        };
        if let Some(index) = self.entity_index(trim.id)
            && let crate::entity::SketchEntity::Curve(c) = &mut self.entities[index]
        {
            c.curve = CurveGeometry::Line(trim.new_line);
            match trim.point {
                Some(old) if old != point => {
                    for r in &mut c.point_refs {
                        if *r == old {
                            *r = point;
                        }
                    }
                }
                Some(_) => {}
                None => c.point_refs.push(point),
            }
        }
        point
    }

    /// §8.2.5 polygons. The scribed polygon takes a centre, an edge count, a starting angle, a
    /// radius and the inscribed flag; the edge polygon snaps the two edge points exactly and
    /// walks the rest around the computed centre. An edge count below 3 is refused (code 3);
    /// there is no upper limit, but a count whose points and lines cannot be stored fails
    /// as an internal failure (code 2) before anything is created.
    pub fn add_polygon(&mut self, input: PolygonInput<'_>) -> Result<SketchLineList, SketchError> {
        let lines = self.polygon_lines(input)?;
        Ok(self.line_list(&lines))
    }

    /// The §18 line list of the created lines `ids`, in order.
    fn line_list(&self, ids: &[EntityId]) -> SketchLineList {
        SketchLineList::new(
            ids.iter()
                .filter_map(|id| match self.entity_by_id(*id) {
                    Some(crate::entity::SketchEntity::Curve(c)) => Some(c.clone()),
                    _ => None,
                })
                .collect(),
        )
    }

    /// The polygon creator behind [`Self::add_polygon`]: the created line ids in order.
    fn polygon_lines(&mut self, input: PolygonInput<'_>) -> Result<Vec<EntityId>, SketchError> {
        match input {
            PolygonInput::Scribed {
                center_point,
                edge_count,
                angle,
                radius,
                is_inscribed,
            } => {
                if !is_finite(angle) || !is_finite(radius) {
                    return Err(SketchError::InvalidParameter("centerPoint"));
                }
                if edge_count < 3 {
                    return Err(SketchError::InvalidParameter("edgeCount"));
                }
                self.reserve_polygon(edge_count)?;
                if radius <= 0.0 {
                    return Err(SketchError::InvalidParameter("radius"));
                }
                let (center, _) = self.resolve_owned(
                    "centerPoint",
                    CONV_COND,
                    center_point,
                    ForeignStyle::NotOnSketch,
                )?;
                if center.z.abs() > GEOMETRY_TOL {
                    return Err(SketchError::InvalidGeometry("center_point_not_on_plane"));
                }
                let vertices =
                    scribed_polygon_vertices(center, edge_count, angle, radius, is_inscribed);
                // §8.2.5: a SketchPoint centre stays the polygon's centre.
                let centre_arg = match center_point {
                    PointArg::Handle(h) => PointArg::Handle(h),
                    PointArg::Raw(_) => PointArg::Raw(center),
                };
                self.push_polygon(&vertices, centre_arg)
            }
            PolygonInput::Edge {
                point_one,
                point_two,
                is_right,
                edge_count,
            } => {
                if edge_count < 3 {
                    return Err(SketchError::InvalidParameter("edgeCount"));
                }
                self.reserve_polygon(edge_count)?;
                let (p1, _) = self.resolve_owned(
                    "pointOne",
                    CONV_COND,
                    point_one,
                    ForeignStyle::NotOnSketch,
                )?;
                let (p2, _) = self.resolve_owned(
                    "pointTwo",
                    CONV_COND,
                    point_two,
                    ForeignStyle::NotOnSketch,
                )?;
                if !is_finite(p1.x) || !is_finite(p1.y) || !is_finite(p2.x) || !is_finite(p2.y) {
                    return Err(SketchError::InvalidParameter("centerPoint"));
                }
                let side = Vector3::new(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
                let side_len = side.length();
                if !is_finite(side_len) || side_len <= GEOMETRY_TOL {
                    return Err(SketchError::InvalidParameter("centerPoint"));
                }
                let (vertices, centre) = edge_polygon_vertices(p1, p2, is_right, edge_count);
                self.push_polygon(&vertices, PointArg::Raw(centre))
            }
            PolygonInput::Other(_) => Err(SketchError::InvalidParameter("centerPoint")),
        }
    }

    /// Reserve room for a polygon of `edge_count` edges — its corner points, its lines and
    /// their vertex list — failing with code 2 when the memory is not available.
    fn reserve_polygon(&mut self, edge_count: u32) -> Result<(), SketchError> {
        let n = edge_count as usize;
        let mut vertices: Vec<Point3> = Vec::new();
        n.checked_mul(2)
            .and_then(|m| m.checked_add(1))
            .ok_or(())
            .and_then(|m| self.entities.try_reserve(m).map_err(|_| ()))
            .and_then(|()| vertices.try_reserve_exact(n).map_err(|_| ()))
            .map_err(|()| SketchError::InternalValidation("polygon_out_of_memory"))
    }

    /// Pushes the polygon's `n` shared-corner lines and its Polygon constraint around
    /// `centre` (a handle keeps the caller's SketchPoint; a raw centre gets a fresh point).
    /// Returns the line ids; an identical Polygon constraint is already present → the
    /// code-3 duplicate error.
    fn push_polygon(
        &mut self,
        vertices: &[Point3],
        centre: PointArg,
    ) -> Result<Vec<EntityId>, SketchError> {
        // The original refuses a second polygon constraint on the
        // same polygon points with code 3 and leaves nothing behind. It matches the existing
        // constraint by object identity of the polygon's points; the crate's fresh entities
        // per call can never match by identity, so the equivalent check is the geometric
        // identity of the line chain. The centre is not compared: the match covers the
        // polygon's points only.
        if self.has_polygon_constraint(vertices) {
            return Err(SketchError::InvalidGeometry("polygon_duplicate_constraint"));
        }
        let mut points = Vec::with_capacity(vertices.len());
        for v in vertices {
            let id = self.add_raw_point(*v);
            points.push(id);
        }
        let mut lines = Vec::with_capacity(vertices.len());
        for i in 0..vertices.len() {
            let j = (i + 1) % vertices.len();
            let line = SketchLine::new(vertices[i], vertices[j]);
            let id = self.push_curve(
                CurveKind::Line,
                CurveGeometry::Line(line),
                vec![points[i], points[j]],
            );
            lines.push(id);
        }
        let centre = centre_id(self, centre);
        let constraint = crate::constraints::GeometricConstraint::Polygon {
            vertices: lines.clone(),
            center: centre,
        };
        self.constraints.push(constraint);
        Ok(lines)
    }

    /// The polygon duplicate check: true when an existing Polygon constraint already
    /// covers `vertices` — the same line chain with exactly equal endpoints. The original
    /// decides by object identity; the crate's per-call entity ids are always fresh, so
    /// exact geometric identity is the faithful equivalent.
    fn has_polygon_constraint(&self, vertices: &[Point3]) -> bool {
        let n = vertices.len();
        self.constraints.iter().any(|constraint| {
            let crate::constraints::GeometricConstraint::Polygon {
                vertices: lines, ..
            } = constraint
            else {
                return false;
            };
            lines.len() == n
                && lines.iter().enumerate().all(|(i, line_id)| {
                    let Some(crate::entity::SketchEntity::Curve(line)) =
                        self.entity_by_id(*line_id)
                    else {
                        return false;
                    };
                    let CurveGeometry::Line(l) = &line.curve else {
                        return false;
                    };
                    l.start() == vertices[i] && l.end() == vertices[(i + 1) % n]
                })
        })
    }

    /// The curve geometry at `id` on this sketch, looked up by id.
    fn curve_at(&self, id: EntityId) -> Result<crate::entity::SketchCurve, SketchError> {
        match self.entity_by_id(id) {
            Some(crate::entity::SketchEntity::Curve(c)) => Ok(c.clone()),
            _ => Err(SketchError::InvalidParameter("firstEntity")),
        }
    }

    // ------------------------------------------------------------------
    // §8.4 circles
    // ------------------------------------------------------------------

    /// §8.4.1 `SketchCircles.addByThreePoints(pointOne, pointTwo, pointThree)`: the circle
    /// through three raw points, which may lie off the sketch plane. The centre is
    /// [`three_point_centre`] of `pointOne`, `pointThree`, `pointTwo` (the points taken in
    /// that order); the normal is `(p3 − p1) × (p2 − p3)` normalised, so the points run
    /// clockwise about it, except that a normal along −Z with the centre on the sketch plane
    /// becomes +Z. The radius is the distance from `pointOne` to the centre. Collinear or
    /// coincident points have no centre and fail with
    /// `InternalValidation("circle")` (code 2). The circle gets a new centre point.
    pub fn add_three_point_circle(
        &mut self,
        point_one: Point3,
        point_two: Point3,
        point_three: Point3,
    ) -> Result<EntityId, SketchError> {
        let Some((centre, a, b)) = three_point_centre(point_one, point_three, point_two) else {
            return Err(SketchError::InternalValidation("circle"));
        };
        let mut normal = a.cross(b).normalized();
        if (normal + Vector3::Z).length() <= Tolerance::GLOBAL.equal_vector
            && centre.z.abs() <= GEOMETRY_TOL
        {
            normal = Vector3::Z;
        }
        let radius = (point_one - centre).length();
        let circle = cw_geom::Circle3D::create_by_center(centre, normal, radius)
            .map_err(|_| SketchError::InternalValidation("circle"))?;
        let centre_id = self.add_raw_point(centre);
        Ok(push(
            self,
            CurveKind::Circle,
            CurveGeometry::Circle(circle),
            vec![centre_id],
        ))
    }

    /// §8.4 `SketchCircles.addByTwoPoints(pointOne, pointTwo)`: the circle whose diameter
    /// runs between two raw points. The centre is `p1 + (p2 − p1)·0.5`, the radius half the
    /// distance between the points and the normal the sketch normal (+Z), whatever the
    /// points' heights, so a pair off the sketch plane gives a circle parallel to it that
    /// need not pass through them. Coincident points give a circle of radius 0. The circle
    /// gets a new centre point.
    pub fn add_two_point_circle(
        &mut self,
        point_one: Point3,
        point_two: Point3,
    ) -> Result<EntityId, SketchError> {
        let distance = point_one.distance_to(point_two);
        let centre = point_one + (point_two - point_one) * 0.5;
        let circle = cw_geom::Circle3D::create_by_center(centre, Vector3::Z, distance * 0.5)
            .map_err(|_| SketchError::InternalValidation("circle"))?;
        let centre_id = self.add_raw_point(centre);
        Ok(push(
            self,
            CurveKind::Circle,
            CurveGeometry::Circle(circle),
            vec![centre_id],
        ))
    }

    /// §8.3 `SketchArcs.addByThreePoints(startPoint, point, endPoint)`: the arc from
    /// `startPoint` through `point` to `endPoint`, in any plane. Input with no circle
    /// through it, or one of radius 1e6 or more, fails with `InvalidArgument("")` (code 3).
    ///
    /// The arc is the three-point arc of the given points when `(point − start) × (end −
    /// point)`, normalised, equals the sketch normal (+Z); otherwise the three-point arc
    /// from `endPoint` through `point` to `startPoint`. Either way its normal follows the
    /// points' turn, so an arc off the sketch plane keeps the normal of its own plane. The
    /// SketchPoints are created in order: the given start (a SketchPoint start is shared),
    /// the given end, then the centre at [`three_point_centre`] of the points.
    pub fn add_three_point_arc(
        &mut self,
        start_point: PointArg,
        point: Point3,
        end_point: PointArg,
    ) -> Result<EntityId, SketchError> {
        let (start, start_shared) = self.resolve_owned(
            "startPoint",
            "start_point_unresolved",
            start_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (end, end_shared) = self.resolve_owned(
            "endPoint",
            "end_point_unresolved",
            end_point,
            ForeignStyle::NotOnSketch,
        )?;
        let Some((centre, a, b)) = three_point_centre(start, point, end) else {
            return Err(SketchError::InvalidArgument(""));
        };
        let reach = centre.distance_to(start);
        if reach.is_nan() || reach >= 1_000_000.0 {
            return Err(SketchError::InvalidArgument(""));
        }
        let forward = a.cross(b).normalized().is_equal_to(Vector3::Z);
        let (first, last) = if forward { (start, end) } else { (end, start) };
        let arc = Arc3D::create_by_three_points(first, point, last)
            .map_err(|_| SketchError::InvalidArgument(""))?;
        let start_id = self.point_for(start_shared, start);
        let end_id = self.point_for(end_shared, end);
        let centre_id = self.add_raw_point(centre);
        let refs = if forward {
            vec![centre_id, start_id, end_id]
        } else {
            vec![centre_id, end_id, start_id]
        };
        Ok(push(self, CurveKind::Arc, CurveGeometry::Arc(arc), refs))
    }

    /// §8.4 `SketchCircles.addByTwoTangents(tangentOne, tangentTwo, radius, hintPoint)`: the
    /// circle of `radius` tangent to the two lines (taken as infinite) in the quadrant that
    /// holds the hint. With d1, d2 the lines' unit directions (d2 reversed when d1 × d2
    /// points below the sketch plane), P their crossing and w = hint − P, the hint's sides
    /// are σa = sign of w·(+Z × d1) and σb = sign of w·(d2 × +Z), zero counting as positive;
    /// the centre is P + u·r / sin θ with u = unit(σb·d1 + σa·d2) and θ the angle between u
    /// and the lines. A radius below 1e-10 (or NaN) takes the circle from the hint instead:
    /// the centre is the hint's foot on that bisector, the radius its distance from P times
    /// sin θ. Parallel lines ignore the radius: the circle sits midway between them at the
    /// hint's foot on line one, with half the gap as its radius, and its normal is
    /// (Q2 − Q1) × d2 (−Z when line one is to the right of line two). The circle gets a new
    /// centre point; the lines are not changed and no constraint is added.
    ///
    /// Checks, in order: a missing line or hint (`InvalidArgument("tangentOne")`,
    /// `"tangentTwo"`, `"radius"` for a radius ≤ 0, `"hintPoint"`; code 3); an argument
    /// that is not a line of this sketch (`InternalValidation("tangent_not_line")`, code 2);
    /// no circle — the same or collinear lines, a zero-length line, a hint at the crossing,
    /// a resulting radius of 1e-6 cm or less (`InternalValidation("circle_not_computed")`,
    /// code 2).
    pub fn add_circle_by_two_tangents(
        &mut self,
        tangent_one: Option<EntityId>,
        tangent_two: Option<EntityId>,
        radius: f64,
        hint_point: Option<Point3>,
    ) -> Result<EntityId, SketchError> {
        let one = tangent_one.ok_or(SketchError::InvalidArgument("tangentOne"))?;
        let two = tangent_two.ok_or(SketchError::InvalidArgument("tangentTwo"))?;
        if radius <= 0.0 {
            return Err(SketchError::InvalidArgument("radius"));
        }
        let hint = hint_point.ok_or(SketchError::InvalidArgument("hintPoint"))?;
        let l1 = self.tangent_line(one)?;
        let l2 = self.tangent_line(two)?;
        let (centre, normal, r) =
            two_tangent_circle(&l1, &l2, radius, hint).ok_or(not_computed())?;
        self.push_tangent_circle(centre, normal, r)
    }

    /// §8.4 `SketchCircles.addByThreeTangents(tangentOne, tangentTwo, tangentThree,
    /// hintPoint)`: the circle tangent to the three lines (taken as infinite). With b12 the
    /// bisector direction unit(d1 + d2) through the crossing of lines one and two, b23 that
    /// of lines two and three, and p12, p23 their in-plane perpendiculars, the candidate
    /// centres are, in order, b12 ∩ b23, b12 ∩ p23, p12 ∩ b23 and p12 ∩ p23; the hint's foot
    /// on line three picks the nearest, an earlier candidate winning a tie. The radius is the
    /// centre's distance from line one. When exactly one pair of lines is parallel the
    /// circle lies on their midline with half their gap as radius, the two candidates being
    /// the midline points at that distance from the other line. The circle gets a new centre
    /// point; the lines are not changed and no constraint is added.
    ///
    /// Checks, in order: a missing line or hint (`InvalidArgument("tangentOne")`,
    /// `"tangentTwo"`, `"tangentThree"`, `"hintPoint"`; code 3); an argument that is not a
    /// line of this sketch (`InternalValidation("tangent_not_line")`, code 2); no circle —
    /// three lines through one point, three parallel lines, a zero-length line, a degenerate
    /// (zero) radius (`InternalValidation("circle_not_computed")`, code 2).
    pub fn add_circle_by_three_tangents(
        &mut self,
        tangent_one: Option<EntityId>,
        tangent_two: Option<EntityId>,
        tangent_three: Option<EntityId>,
        hint_point: Option<Point3>,
    ) -> Result<EntityId, SketchError> {
        let one = tangent_one.ok_or(SketchError::InvalidArgument("tangentOne"))?;
        let two = tangent_two.ok_or(SketchError::InvalidArgument("tangentTwo"))?;
        let three = tangent_three.ok_or(SketchError::InvalidArgument("tangentThree"))?;
        let hint = hint_point.ok_or(SketchError::InvalidArgument("hintPoint"))?;
        let lines = [
            self.tangent_line(one)?,
            self.tangent_line(two)?,
            self.tangent_line(three)?,
        ];
        let (centre, r) = three_tangent_circle(&lines, hint).ok_or(not_computed())?;
        self.push_tangent_circle(centre, Vector3::Z, r)
    }

    /// The line `id` of this sketch, for the tangent-circle creators (code 2 otherwise).
    fn tangent_line(&self, id: EntityId) -> Result<SketchLine, SketchError> {
        match self.entity_by_id(id) {
            Some(crate::entity::SketchEntity::Curve(c)) => match &c.curve {
                CurveGeometry::Line(l) => Ok(*l),
                _ => Err(SketchError::InternalValidation("tangent_not_line")),
            },
            _ => Err(SketchError::InternalValidation("tangent_not_line")),
        }
    }

    /// The tangent circle with a new centre point.
    fn push_tangent_circle(
        &mut self,
        centre: Point3,
        normal: Vector3,
        radius: f64,
    ) -> Result<EntityId, SketchError> {
        let circle =
            cw_geom::Circle3D::create_proper(centre, normal, radius).map_err(|_| not_computed())?;
        let centre_id = self.add_raw_point(centre);
        Ok(push(
            self,
            CurveKind::Circle,
            CurveGeometry::Circle(circle),
            vec![centre_id],
        ))
    }

    // ------------------------------------------------------------------
    // §8.5 ellipse
    // ------------------------------------------------------------------

    /// §8.5 `SketchEllipse::add(Base centerPoint, Point3D majorAxisPoint, Point3D point)`: the
    /// axis point and the perimeter point are raw Point3D. `majorAxisPoint` gives the major
    /// direction and radius `a`; the ellipse passes through `point`, which sets the minor
    /// radius.
    ///
    /// Created in order: a new centre point (a SketchPoint centre gives only its position and
    /// is not shared), the ellipse, the major axis's end points (centre ∓ a along the major
    /// direction) and its construction line, the minor axis's end points and line; then one
    /// point-on-curve coincident constraint holds each axis end on the ellipse (major start,
    /// major end, minor start, minor end). The axis lines are the ellipse's
    /// [`SketchCurve::ellipse_axis_lines`](crate::entity::SketchCurve::ellipse_axis_lines).
    ///
    /// Every failure arm is the generic `InvalidArgument("")` (code 3): a non-finite input,
    /// `majorAxisPoint` or `point` at the centre, `point` on the major-axis line, and `point`
    /// whose coordinate along the major axis is not strictly inside it (|x| ≥ a − 1e-10).
    /// The minor radius is b = |y| / √(1 − x²/a²) with (x, y) the coordinates of `point`
    /// along and across the major axis. The ellipse lies in the plane of the three points,
    /// which need not be the sketch plane; its axes are rounded as the reference rounds them
    /// (scaled to unit length twice, or once for an ellipse on the sketch plane), and the
    /// axis lines run between the centre ∓ each axis vector. A minor radius larger than the
    /// major keeps the caller's labels (§22.4): the sketch reports the supplied major axis
    /// and radius.
    pub fn add_ellipse(
        &mut self,
        center_point: PointArg,
        major_axis_point: Point3,
        point: Point3,
    ) -> Result<EntityId, SketchError> {
        let (centre, _) = self.resolve_owned(
            "centerPoint",
            CONV_COND,
            center_point,
            ForeignStyle::NotOnSketch,
        )?;
        if !is_finite(major_axis_point.x)
            || !is_finite(major_axis_point.y)
            || !is_finite(major_axis_point.z)
            || !is_finite(point.x)
            || !is_finite(point.y)
            || !is_finite(point.z)
        {
            return Err(SketchError::InvalidArgument(""));
        }
        if centre.distance_to(major_axis_point) <= GEOMETRY_TOL
            || centre.distance_to(point) <= GEOMETRY_TOL
        {
            return Err(SketchError::InvalidArgument(""));
        }
        // The construction follows the reference's arithmetic step by step, with its order
        // of summation and its C runtime's `cos`/`sin`/`acos`.
        let u = major_axis_point - centre;
        let v = point - centre;
        let a = ref_length(u);
        if !is_finite(a) || a <= GEOMETRY_TOL {
            return Err(SketchError::InvalidArgument(""));
        }
        // The angle at the centre between the major axis and `point`, and `point`'s
        // coordinates along (`x`) and across (`y`) the major axis.
        let q = ((u.y * v.y + u.x * v.x) + u.z * v.z) / (ref_length(u) * ref_length(v));
        let angle = if q > 1.0 {
            0.0
        } else if q < -1.0 {
            std::f64::consts::PI
        } else {
            cw_math::libm::acos(q)
        };
        let x = cw_math::libm::cos(angle) * ref_length(v);
        let y = (cw_math::libm::sin(angle) * ref_length(v)).abs();
        // `point` on the major-axis line through the centre.
        if y <= GEOMETRY_TOL {
            return Err(SketchError::InvalidArgument(""));
        }
        // `point` not strictly inside the major radius along the axis.
        if x.abs() >= a - 1e-10 {
            return Err(SketchError::InvalidArgument(""));
        }
        let b = y / (1.0 - (x * x) / (a * a)).sqrt();
        if !is_finite(b) || b <= 0.0 {
            return Err(SketchError::InvalidArgument(""));
        }
        // The minor direction is perpendicular to the major axis in the plane of the three
        // points; each axis vector is scaled to unit length twice and then to its radius.
        let across = ref_unit(v.cross(u).cross(u));
        let minor_vector = Vector3::new(b * across.x, across.y * b, across.z * b);
        let major_vector = ref_unit(ref_unit(u)) * a;
        let minor_vector = ref_unit(ref_unit(minor_vector)) * b;
        let major_radius = ref_length(major_vector);
        let minor_radius = ref_length(minor_vector);
        // The ellipse is stored once more with its axes scaled to unit length twice; one that
        // lies on the sketch plane is kept as plane geometry, whose axes are scaled once.
        let axis3 = ref_unit(ref_unit(major_vector));
        let minor3 = ref_unit(ref_unit(minor_vector));
        let (axis, minor_axis, normal) = if plane_is_sketch_plane(centre, axis3.cross(minor3)) {
            // Plane geometry: the axes have no z part and the normal is the plane's.
            let axis = ref_unit(major_vector);
            let minor = ref_unit(minor_vector);
            (
                Vector3::new(axis.x, axis.y, 0.0),
                Vector3::new(minor.x, minor.y, 0.0),
                Vector3::new(0.0, 0.0, axis.x * minor.y - axis.y * minor.x),
            )
        } else {
            (axis3, minor3, axis3.cross(minor3))
        };
        // The kernel stores major ≥ minor; a larger minor radius is stored with the axes
        // exchanged and the sketch keeps the caller's labels.
        let swapped = minor_radius > major_radius;
        let ellipse = if swapped {
            Ellipse3D::from_frame(
                centre,
                normal,
                minor_axis,
                -axis,
                minor_radius,
                major_radius,
            )
        } else {
            Ellipse3D::from_frame(centre, normal, axis, minor_axis, major_radius, minor_radius)
        };
        // A new centre point (a SketchPoint centre gives only its position), the ellipse,
        // then each axis — its two end points on the ellipse and the construction line —
        // and one point-on-curve coincident per axis end.
        let centre_point = self.add_raw_point(centre);
        let id = push(
            self,
            CurveKind::Ellipse,
            CurveGeometry::Ellipse(ellipse),
            vec![centre_point],
        );
        let mut ends = Vec::with_capacity(4);
        let mut lines = Vec::with_capacity(2);
        for vector in [major_vector, minor_vector] {
            let from = centre - vector;
            let to = centre + vector;
            let p0 = self.add_raw_point(from);
            let p1 = self.add_raw_point(to);
            let line = push(
                self,
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(from, to)),
                vec![p0, p1],
            );
            if let Some(index) = self.entity_index(line)
                && let crate::entity::SketchEntity::Curve(c) = &mut self.entities[index]
            {
                c.is_construction = true;
            }
            ends.extend([p0, p1]);
            lines.push(line);
        }
        if let Some(index) = self.entity_index(id)
            && let crate::entity::SketchEntity::Curve(c) = &mut self.entities[index]
        {
            c.ellipse_axes_swapped = swapped;
            c.helper_lines = lines;
        }
        for point in ends {
            self.constraints
                .push(crate::constraints::GeometricConstraint::Coincident {
                    first: point,
                    second: id,
                });
        }
        Ok(id)
    }

    // ------------------------------------------------------------------
    // §8.6 elliptical arcs
    // ------------------------------------------------------------------

    /// §8.6.1 `SketchEllipticalArc::addByAngle(Base centerPoint, Vector3D majorAxis,
    /// Vector3D minorAxis, double startAngle, double sweepAngle)`: the axis *vectors* carry the
    /// radii (their lengths); the angles are measured from the major axis, positive sweep
    /// counter-clockwise.
    ///
    /// Non-perpendicular axes, a near-zero or full sweep and non-finite angles are code 3. A
    /// negative sweep swaps the stored start/end pair (the arc invariant). The arc gets new
    /// centre, start and end points, created in that order; a SketchPoint centre gives only
    /// its position.
    pub fn add_elliptical_arc_by_angle(
        &mut self,
        center_point: PointArg,
        major_axis: Vector3,
        minor_axis: Vector3,
        start_angle: f64,
        sweep_angle: f64,
    ) -> Result<EntityId, SketchError> {
        let (centre, _) = self.resolve_owned(
            "centerPoint",
            CONV_COND,
            center_point,
            ForeignStyle::NotOnSketch,
        )?;
        if !is_finite(major_axis.x)
            || !is_finite(major_axis.y)
            || !is_finite(major_axis.z)
            || !is_finite(minor_axis.x)
            || !is_finite(minor_axis.y)
            || !is_finite(minor_axis.z)
        {
            return Err(SketchError::InvalidArgument("majorAxis"));
        }
        if !is_finite(start_angle) || !is_finite(sweep_angle) {
            return Err(SketchError::InvalidArgument("sweepAngle"));
        }
        let a = major_axis.length();
        let b = minor_axis.length();
        if !is_finite(a) || a <= 0.0 {
            return Err(SketchError::InvalidArgument("majorAxis"));
        }
        if !is_finite(b) || b <= 0.0 {
            return Err(SketchError::InvalidArgument("minorAxis"));
        }
        if !major_axis.is_perpendicular_to_with(minor_axis, Tolerance::GLOBAL) {
            return Err(SketchError::InvalidArgument("minorAxis"));
        }
        if sweep_angle.abs() <= ANGLE_TOL || sweep_angle.abs() >= std::f64::consts::TAU - ANGLE_TOL
        {
            return Err(SketchError::InvalidArgument("sweepAngle"));
        }
        let major_dir = major_axis.normalized();
        // A negative sweep runs counter-clockwise from start + sweep back to the start.
        let start = reduce_angle(start_angle + sweep_angle.min(0.0));
        let (swap, sweep_stored) = if sweep_angle < 0.0 {
            (true, -sweep_angle)
        } else {
            (false, sweep_angle)
        };
        // When the minor radius exceeds the major the canonical ellipse frame swaps the
        // axes: the stored start/end angles shift by −π/2 (the stored major axis is the
        // caller's minor one, a quarter turn on).
        let (major_dir_stored, a_stored, b_stored, shift) = if b > a {
            (
                in_plane_perp(major_dir, Vector3::Z),
                b,
                a,
                -std::f64::consts::FRAC_PI_2,
            )
        } else {
            (major_dir, a, b, 0.0)
        };
        let start_stored = reduce_angle(start + shift);
        let end_stored = reduce_angle(start_stored + sweep_stored);
        match EllipticalArc3D::create_proper(
            centre,
            Vector3::Z,
            major_dir_stored,
            a_stored,
            b_stored,
            start_stored,
            end_stored,
        ) {
            Ok(arc) => {
                // New centre, start and end points (a negative sweep's stored start is the
                // point at start + sweep), then the arc.
                let _ = swap;
                let refs: Vec<EntityId> =
                    crate::solve::features(&CurveGeometry::EllipticalArc(arc))
                        .into_iter()
                        .map(|p| self.add_raw_point(p))
                        .collect();
                let id = push(
                    self,
                    CurveKind::EllipticalArc,
                    CurveGeometry::EllipticalArc(arc),
                    refs,
                );
                Ok(id)
            }
            Err(_) => Err(SketchError::InvalidArgument("sweepAngle")),
        }
    }

    /// §8.6.2 `SketchEllipticalArc::addByEndPoints(Base centerPoint, Vector3D majorAxis,
    /// Vector3D minorAxis, Base startPoint, Base endPoint)`: the same axes, with the arc's
    /// ends given as points (counter-clockwise from start to end).
    ///
    /// Points that are not (nearly) on the ellipse are code 3 — the reference does not project
    /// them onto the curve. The arc gets a new centre point (a SketchPoint centre gives only
    /// its position); a SketchPoint start or end is shared by the arc, otherwise a new point
    /// is made there.
    pub fn add_elliptical_arc_by_end_points(
        &mut self,
        center_point: PointArg,
        major_axis: Vector3,
        minor_axis: Vector3,
        start_point: PointArg,
        end_point: PointArg,
    ) -> Result<EntityId, SketchError> {
        let (centre, _) = self.resolve_owned(
            "centerPoint",
            CONV_COND,
            center_point,
            ForeignStyle::NotOnSketch,
        )?;
        if !is_finite(major_axis.x)
            || !is_finite(major_axis.y)
            || !is_finite(major_axis.z)
            || !is_finite(minor_axis.x)
            || !is_finite(minor_axis.y)
            || !is_finite(minor_axis.z)
        {
            return Err(SketchError::InvalidArgument("majorAxis"));
        }
        let a = major_axis.length();
        let b = minor_axis.length();
        if !is_finite(a) || a <= 0.0 {
            return Err(SketchError::InvalidArgument("majorAxis"));
        }
        if !is_finite(b) || b <= 0.0 {
            return Err(SketchError::InvalidArgument("minorAxis"));
        }
        if !major_axis.is_perpendicular_to_with(minor_axis, Tolerance::GLOBAL) {
            return Err(SketchError::InvalidArgument("minorAxis"));
        }
        let (start, start_shared) = self.resolve_owned(
            "startPoint",
            CONV_COND,
            start_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (end, end_shared) =
            self.resolve_owned("endPoint", CONV_COND, end_point, ForeignStyle::NotOnSketch)?;
        let major_dir = major_axis.normalized();
        let (major_dir_stored, a_stored, b_stored, shift) = if b > a {
            (
                in_plane_perp(major_dir, Vector3::Z),
                b,
                a,
                -std::f64::consts::FRAC_PI_2,
            )
        } else {
            (major_dir, a, b, 0.0)
        };
        if point_to_ellipse_distance(centre, major_dir_stored, a_stored, b_stored, start)
            > ANGLE_TOL
            || point_to_ellipse_distance(centre, major_dir_stored, a_stored, b_stored, end)
                > ANGLE_TOL
        {
            return Err(SketchError::InvalidArgument("startPoint"));
        }
        let start_angle = angle_of(centre, major_dir_stored, start);
        let end_angle = angle_of(centre, major_dir_stored, end);
        let mut sweep = end_angle - start_angle;
        if sweep <= ANGLE_TOL {
            // The ends are (nearly) coincident: code 3.
            return Err(SketchError::InvalidArgument("startPoint"));
        }
        if sweep >= std::f64::consts::TAU - ANGLE_TOL {
            sweep = std::f64::consts::TAU;
        }
        match EllipticalArc3D::create_proper(
            centre,
            Vector3::Z,
            major_dir_stored,
            a_stored,
            b_stored,
            reduce_angle(start_angle + shift),
            reduce_angle(start_angle + shift + sweep),
        ) {
            Ok(arc) => {
                // A new centre (a SketchPoint centre gives only its position); a SketchPoint
                // start or end is shared by the arc.
                let centre_point = self.add_raw_point(centre);
                let start_id = self.point_for(start_shared, start);
                let end_id = self.point_for(end_shared, end);
                let refs = vec![centre_point, start_id, end_id];
                let id = push(
                    self,
                    CurveKind::EllipticalArc,
                    CurveGeometry::EllipticalArc(arc),
                    refs,
                );
                Ok(id)
            }
            Err(_) => Err(SketchError::InvalidArgument("startPoint")),
        }
    }

    // ------------------------------------------------------------------
    // §8.7 conic
    // ------------------------------------------------------------------

    /// §8.7 `SketchConicCurve::add(Point3D startPoint, Point3D endPoint, Point3D apexPoint,
    /// double rhoValue)`: the conic through the start/end points with the apex and the rho
    /// (the focus ratio). rho outside (0, 1) is code 3; the stored curve is the rational
    /// quadratic NURBS on the start, apex and end points, its knots running over the length
    /// of the polyline through the shoulder point (`conic_nurbs`; §22.5: for A(1,1), B(5,1)
    /// and apex T(3,3) the knots end at √17, √20 and 5 for ρ = .25, .5 and .75).
    pub fn add_conic(
        &mut self,
        start_point: Point3,
        end_point: Point3,
        apex_point: Point3,
        rho_value: f64,
    ) -> Result<EntityId, SketchError> {
        for (p, name) in [
            (start_point, "startPoint"),
            (end_point, "endPoint"),
            (apex_point, "apexPoint"),
        ] {
            if !is_finite(p.x) || !is_finite(p.y) || !is_finite(p.z) {
                return Err(SketchError::InvalidArgument(name));
            }
        }
        if !is_finite(rho_value) || rho_value <= 0.0 || rho_value >= 1.0 {
            return Err(SketchError::InvalidArgument("rhoValue"));
        }
        // A rho inside (0, 1) the kernel refuses (beyond 1e-11 of either end) and collinear
        // points still create the conic: its curve is simply not built.
        let nurbs = crate::sketch::conic_nurbs(start_point, apex_point, end_point, rho_value);
        let geometry = CurveGeometry::Conic {
            nurbs,
            rho: rho_value,
            control_points: vec![start_point, apex_point, end_point],
        };
        let refs = vec![
            self.add_raw_point(start_point),
            self.add_raw_point(apex_point),
            self.add_raw_point(end_point),
        ];
        let id = push(self, CurveKind::Conic, geometry, refs);
        Ok(id)
    }

    // ------------------------------------------------------------------
    // §8.8 blend curve
    // ------------------------------------------------------------------

    /// §8.8 `addBlendCurve(SketchCurve firstCurve, SketchCurvePoint firstCurvePoint,
    /// SketchCurve secondCurve, SketchCurvePoint secondCurvePoint, bool
    /// isCurvatureContinuity)`: a fitted spline between the ends of two open curves, each end
    /// chosen as the curve's endpoint nearer its point. One continuity constraint is added
    /// per end — Tangent under G1, Smooth (curvature) under G2 (§22.4: blending AB,DT at B,T
    /// with curvature enabled creates two SmoothConstraints; the default adds two
    /// tangencies) — and the inputs are not trimmed.
    ///
    /// The spline's fit points are the two ends; its shape comes from a tangent condition at
    /// each end along the joined curve (see `blend_conditions`), with the joined curve's
    /// curvature at each end too under G2. The blend shares the inputs' end points when they
    /// have sketch points there.
    ///
    /// Every failure is code 3 and adds nothing: a null curve or point, the same curve twice,
    /// a curve that is not of this sketch, a closed curve (circles, ellipses, and any curve
    /// whose ends coincide — an elliptical arc is open), and an uncomputable blend (the
    /// chosen ends coincide or an end has no tangent).
    pub fn add_blend_curve(
        &mut self,
        first_curve: Option<EntityId>,
        first_curve_point: PointArg,
        second_curve: Option<EntityId>,
        second_curve_point: PointArg,
        is_curvature_continuity: bool,
    ) -> Result<EntityId, SketchError> {
        let (side_one, _) = self.resolve_owned(
            "firstCurvePoint",
            CONV_COND,
            first_curve_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (side_two, _) = self.resolve_owned(
            "secondCurvePoint",
            CONV_COND,
            second_curve_point,
            ForeignStyle::NotOnSketch,
        )?;
        let (id1, id2) = match (first_curve, second_curve) {
            (Some(a), Some(b)) => (a, b),
            _ => return Err(SketchError::InvalidParameter("firstCurve")),
        };
        let (c1, c2) = (self.curve_at(id1)?, self.curve_at(id2)?);
        if id1 == id2 {
            return Err(SketchError::InvalidGeometry("blend_curves_must_differ"));
        }
        let j1 = blend_joint(&c1, side_one)?;
        let j2 = blend_joint(&c2, side_two)?;
        let span = j1.point.distance_to(j2.point);
        if !is_finite(span) || span <= GEOMETRY_TOL {
            return Err(SketchError::InvalidGeometry("blend_failed"));
        }
        let conditions = blend_conditions(&j1, &j2, is_curvature_continuity)
            .ok_or(SketchError::InvalidGeometry("blend_failed"))?;
        let geometry = CurveGeometry::FittedSpline {
            degree: crate::spline_fit::FIT_DEGREE as u32,
            fit_points: vec![j1.point, j2.point],
            conditions,
            curve: None,
        };
        if crate::spline_fit::fitted_spline_curve(&geometry).is_none() {
            return Err(SketchError::InvalidGeometry("blend_failed"));
        }
        // Plan done: create the points and the spline.
        let r1 = self.end_point_ref(&c1, j1.point);
        let r2 = self.end_point_ref(&c2, j2.point);
        let blend = push(self, CurveKind::FittedSpline, geometry, vec![r1, r2]);
        for input in [id1, id2] {
            self.constraints.push(if is_curvature_continuity {
                crate::constraints::GeometricConstraint::Smooth {
                    first: blend,
                    second: input,
                }
            } else {
                crate::constraints::GeometricConstraint::Tangent {
                    first: blend,
                    second: input,
                }
            });
        }
        Ok(blend)
    }

    /// The sketch point of `curve` at `end`, or a fresh point there when it has none.
    fn end_point_ref(&mut self, curve: &crate::entity::SketchCurve, end: Point3) -> EntityId {
        let existing = curve.point_refs.iter().copied().find(|r| {
            matches!(self.entity_by_id(*r),
                Some(crate::entity::SketchEntity::Point(p)) if p.point.distance_to(end) <= GEOMETRY_TOL)
        });
        existing.unwrap_or_else(|| self.add_raw_point(end))
    }

    // ------------------------------------------------------------------
    // §8.9 control-point spline
    // ------------------------------------------------------------------

    /// §8.9 `SketchControlPointSpline::add(ObjectCollection points, int splineDegree)`: the
    /// spline on the control points, of the given degree (three or five, §8.9.2).
    ///
    /// The checks run in the reference's order, all code 3: an empty collection
    /// (`InvalidParameter("controlPoints")`), a degree other than 3 or 5
    /// (`InvalidArgument("degree")`), then each entry (a non-point entry or a SketchPoint that
    /// is not a point of this sketch → `InvalidParameter("control_points_entry")`). The count
    /// is not checked against the degree up front: with too few points to build any curve
    /// (one point) the computation produces nothing and the call fails with the internal
    /// code 2 (`InternalValidation("spline_not_computed")`). Both degrees work from two
    /// points (§22.1); with fewer than degree + 1 points the stored curve uses the highest
    /// degree the points support (n − 1), so the knot vector is always a valid clamped
    /// one of n + p + 1 entries.
    ///
    /// A SketchPoint entry is shared by the spline (its id is the control point); a Point3D
    /// entry gets a fresh point.
    pub fn add_control_point_spline(
        &mut self,
        points: &[SplinePointArg<'_>],
        spline_degree: u32,
    ) -> Result<EntityId, SketchError> {
        if points.is_empty() {
            return Err(SketchError::InvalidParameter("controlPoints"));
        }
        SplineDegrees::try_from(spline_degree)
            .map_err(|_| SketchError::InvalidArgument("degree"))?;
        let resolved = self.resolve_spline_points(
            points,
            || SketchError::InvalidParameter("control_points_entry"),
            || SketchError::InvalidParameter("control_points_entry"),
        )?;
        if resolved.len() < 2 {
            return Err(SketchError::InternalValidation("spline_not_computed"));
        }
        let control_points: Vec<Point3> = resolved.iter().map(|(p, _)| *p).collect();
        let degree = (spline_degree as usize).min(control_points.len() - 1);
        let knots = uniform_clamped_knots(control_points.len(), degree);
        let geometry = CurveGeometry::ControlPointSpline {
            degree: degree as u32,
            control_points,
            knots,
        };
        let refs = self.spline_point_refs(&resolved);
        Ok(push(self, CurveKind::ControlPointSpline, geometry, refs))
    }

    /// Resolve spline point inputs to positions, keeping the id of each SketchPoint entry.
    /// `bad_entry` is the error of a non-point or non-finite entry, `foreign` that of a
    /// SketchPoint that is not a live point of this sketch.
    fn resolve_spline_points(
        &self,
        points: &[SplinePointArg<'_>],
        bad_entry: impl Fn() -> SketchError,
        foreign: impl Fn() -> SketchError,
    ) -> Result<Vec<(Point3, Option<EntityId>)>, SketchError> {
        let mut out = Vec::with_capacity(points.len());
        for p in points {
            match p {
                SplinePointArg::Raw(raw) => {
                    if !is_finite(raw.x) || !is_finite(raw.y) || !is_finite(raw.z) {
                        return Err(bad_entry());
                    }
                    out.push((*raw, None));
                }
                SplinePointArg::Handle(handle) => match self.entity_by_id(handle.id()) {
                    Some(crate::entity::SketchEntity::Point(point))
                        if handle.sketch() == self.id() =>
                    {
                        out.push((point.geometry(), Some(handle.id())));
                    }
                    _ => return Err(foreign()),
                },
                SplinePointArg::Other => return Err(bad_entry()),
            }
        }
        Ok(out)
    }

    /// The spline's point references: a SketchPoint entry keeps its id, a Point3D entry gets
    /// a fresh point.
    fn spline_point_refs(&mut self, resolved: &[(Point3, Option<EntityId>)]) -> Vec<EntityId> {
        resolved
            .iter()
            .map(|(p, id)| match id {
                Some(id) => *id,
                None => self.add_raw_point(*p),
            })
            .collect()
    }

    // ------------------------------------------------------------------
    // §8.10 fitted spline
    // ------------------------------------------------------------------

    /// §8.10 `SketchFitSpline::add(ObjectCollection fitPoints)`: the fitted spline through the
    /// fit points. The public API takes **no degree**; the curve is the minimum-energy
    /// degree-5 B-spline through the fit points (`spline_fit`), so the stored degree is 5.
    ///
    /// The collection count is checked before the entries are examined:
    /// a collection with fewer than two items fails code 3 with
    /// `InvalidGeometry("fit_points_length")` without inspecting them — the crate matches. A
    /// null collection fails code 3 `InvalidParameter("fitPoints")`, which a slice cannot
    /// express; an empty slice takes the same length-error path an empty collection does. A
    /// null/invalid entry in a collection of two or more fails code 3
    /// `InvalidParameter("fit_points_entry")`.
    ///
    /// A foreign handle fails the internal sketch check with code 2
    /// (`InternalValidation("fit_point_foreign")`). A SketchPoint entry is shared by the
    /// spline (its id is the fit point); a Point3D entry gets a fresh point.
    pub fn add_fitted_spline(
        &mut self,
        fit_points: &[SplinePointArg<'_>],
    ) -> Result<EntityId, SketchError> {
        // The count check runs before the entries are examined: any
        // collection with fewer than two items raises the length error regardless of their
        // validity.
        if fit_points.len() < 2 {
            return Err(SketchError::InvalidGeometry("fit_points_length"));
        }
        let resolved = self.resolve_spline_points(
            fit_points,
            || SketchError::InvalidParameter("fit_points_entry"),
            || SketchError::InternalValidation("fit_point_foreign"),
        )?;
        let geometry = CurveGeometry::FittedSpline {
            degree: crate::spline_fit::FIT_DEGREE as u32,
            fit_points: resolved.iter().map(|(p, _)| *p).collect(),
            conditions: Vec::new(),
            curve: None,
        };
        let refs = self.spline_point_refs(&resolved);
        Ok(push(self, CurveKind::FittedSpline, geometry, refs))
    }

    // ------------------------------------------------------------------
    // §8.11 fixed spline
    // ------------------------------------------------------------------

    /// §8.11 `SketchFixedSpline::add(SketchNurbsCurve nurbsCurve)`: the fixed spline from a
    /// NURBS curve. A null or invalid curve is code 3 `InvalidArgument("nurbsCurve")`; the fit
    /// points are empty (the control points are copied as they are); the degree is the curve's
    /// own.
    pub fn add_fixed_spline(
        &mut self,
        nurbs_curve: Option<&cw_geom::NurbsCurve3>,
    ) -> Result<EntityId, SketchError> {
        let nurbs = match nurbs_curve {
            Some(n)
                if n.knot_count() == n.control_point_count() + n.degree() + 1
                    && n.knots().iter().all(|k| k.is_finite())
                    && n.weights().is_none_or(|w| w.iter().all(|&x| x > 0.0)) =>
            {
                n
            }
            _ => return Err(SketchError::InvalidArgument("nurbsCurve")),
        };
        let degree = nurbs.degree() as u32;
        let control_points = nurbs.control_points().to_vec();
        let knots = nurbs.knots().to_vec();
        let weights = nurbs.weights();
        let refs: Vec<EntityId> = control_points
            .iter()
            .map(|p| self.add_raw_point(*p))
            .collect();
        let geometry = CurveGeometry::FixedSpline {
            degree,
            control_points,
            knots,
            weights,
            fit_points: Vec::new(),
        };
        let id = push(self, CurveKind::FixedSpline, geometry, refs);
        Ok(id)
    }

    // ------------------------------------------------------------------
    // §6.5 helpers (read-only lists)
    // ------------------------------------------------------------------

    /// `findConnectedCurves(curve)`: the chain of curves connected to `curve` through shared
    /// sketch points, in connection order from one free end to the other. A closed curve
    /// (circle, ellipse, closed spline) returns only itself. From an open curve the walk runs
    /// separately from its end point and from its start point: at a point used by more than
    /// two curves (a junction) it stops; otherwise each curve using the point that is not yet
    /// collected is appended and the walk continues from that curve's start point, then its
    /// end point. The result is the start-side walk reversed, the input, then the end-side
    /// walk. When the end-side walk comes round to the input's start (a closed chain) the
    /// result is that loop, beginning after the input and ending with it.
    pub fn find_connected_curves(&self, curve: EntityId) -> Vec<EntityId> {
        let Some((start, end)) = self.curve_end_points(curve) else {
            return vec![curve];
        };
        let mut collected = vec![curve];
        let mut end_side = Vec::new();
        if let Some(p) = end {
            self.walk_connected(p, &mut collected, &mut end_side);
        }
        let closed = start.is_some_and(|s| {
            end_side.iter().any(|id| {
                self.curve_end_points(*id)
                    .is_some_and(|(a, b)| a == Some(s) || b == Some(s))
            })
        });
        if closed {
            end_side.push(curve);
            return end_side;
        }
        let mut start_side = Vec::new();
        if let Some(p) = start {
            self.walk_connected(p, &mut collected, &mut start_side);
        }
        start_side.reverse();
        start_side.push(curve);
        start_side.extend(end_side);
        start_side
    }

    /// The sketch points at an open curve's start and end (`None` for an end with no point);
    /// `None` for a closed curve or an id that names no curve.
    pub(crate) fn curve_end_points(
        &self,
        id: EntityId,
    ) -> Option<(Option<EntityId>, Option<EntityId>)> {
        let Some(crate::entity::SketchEntity::Curve(c)) = self.entity_by_id(id) else {
            return None;
        };
        let shape = crate::trim::Shape::of(&c.curve)?;
        if shape.closed() {
            return None;
        }
        let (lo, hi) = shape.domain();
        let point_at = |p: Point3| {
            c.point_refs.iter().copied().find(|r| {
                matches!(self.entity_by_id(*r),
                    Some(crate::entity::SketchEntity::Point(q)) if q.point.distance_to(p) <= GEOMETRY_TOL)
            })
        };
        Some((point_at(shape.point(lo)), point_at(shape.point(hi))))
    }

    /// One step of the connection walk from the sketch point `point`.
    fn walk_connected(
        &self,
        point: EntityId,
        collected: &mut Vec<EntityId>,
        out: &mut Vec<EntityId>,
    ) {
        let users: Vec<(EntityId, Option<EntityId>, Option<EntityId>)> = self
            .entities
            .iter()
            .filter_map(|e| {
                let (s, t) = self.curve_end_points(e.id())?;
                (s == Some(point) || t == Some(point)).then_some((e.id(), s, t))
            })
            .collect();
        if users.len() > 2 {
            return;
        }
        for (id, s, t) in users {
            if collected.contains(&id) {
                continue;
            }
            collected.push(id);
            out.push(id);
            for p in [s, t].into_iter().flatten() {
                self.walk_connected(p, collected, out);
            }
        }
    }
}

/// A planned line trim: the line's new geometry, the trimmed end's new position, the sketch
/// point at that end (if the line references one) and whether that point can move with it.
struct LineTrim {
    id: EntityId,
    new_line: SketchLine,
    to: Point3,
    point: Option<EntityId>,
    reuse: bool,
}

/// The corner two chamfer lines cut: their intersection. Parallel or zero-length lines have
/// none (`chamfer_distance_range`, the crate's key for an unusable chamfer corner).
fn chamfer_corner(l1: &SketchLine, l2: &SketchLine) -> Result<Point3, SketchError> {
    if l1.is_zero_length() || l2.is_zero_length() {
        return Err(SketchError::InvalidGeometry("chamfer_distance_range"));
    }
    line_intersection(l1.start(), l1.direction(), l2.start(), l2.direction())
        .ok_or(SketchError::InvalidGeometry("chamfer_distance_range"))
}

/// The unit direction from the corner along `line` towards the part that is kept: the side
/// of the hint point, or — when the hint lies at the corner — the side of the endpoint
/// farther from the corner.
fn kept_direction(line: &SketchLine, corner: Point3, hint: Point3) -> Vector3 {
    let d = line.direction().normalized();
    let along = (hint - corner).dot(d);
    let along = if along.abs() > GEOMETRY_TOL {
        along
    } else {
        let s = (line.start() - corner).dot(d);
        let e = (line.end() - corner).dot(d);
        if s.abs() >= e.abs() { s } else { e }
    };
    if along >= 0.0 { d } else { -d }
}

/// Which end of `line` the trim replaces: the one lying least far along the kept direction
/// from the corner (0 = start, 1 = end).
fn trimmed_end(line: &SketchLine, corner: Point3, kept: Vector3) -> usize {
    if (line.start() - corner).dot(kept) <= (line.end() - corner).dot(kept) {
        0
    } else {
        1
    }
}

/// The scribed polygon's vertices, walked counter-clockwise (§22.1: the returned lines
/// advance counter-clockwise). Inscribed: the vertices lie on the circle of `radius` and
/// `angle` places the first vertex. Circumscribed: the edges touch that circle, so the
/// vertices lie at `radius / cos(π/n)` and `angle` places the first edge's midpoint (§8.2.5).
fn scribed_polygon_vertices(
    center: Point3,
    edge_count: u32,
    angle: f64,
    radius: f64,
    is_inscribed: bool,
) -> Vec<Point3> {
    let n = f64::from(edge_count);
    let step = std::f64::consts::TAU / n;
    let (vertex_radius, first) = if is_inscribed {
        (radius, angle)
    } else {
        (
            radius / (std::f64::consts::PI / n).cos(),
            angle - step / 2.0,
        )
    };
    (0..edge_count)
        .map(|i| {
            radial_point(
                center,
                Vector3::X,
                vertex_radius,
                first + f64::from(i) * step,
            )
        })
        .collect()
}

/// The edge polygon's vertices and centre: the two edge points snapped exactly, the rest
/// walked around the centre of the regular polygon on that edge.
fn edge_polygon_vertices(
    p1: Point3,
    p2: Point3,
    is_right: bool,
    edge_count: u32,
) -> (Vec<Point3>, Point3) {
    let n = f64::from(edge_count);
    let side = p2 - p1;
    let side_len = side.length();
    let mid = Point3::new(
        (p1.x + p2.x) * 0.5,
        (p1.y + p2.y) * 0.5,
        (p1.z + p2.z) * 0.5,
    );
    let side_dir = side.normalized();
    let perp = in_plane_perp(side_dir, Vector3::Z);
    // The circumradius r = side / (2 sin(π/n)); the centre sits at the apothem r·cos(π/n).
    let r = side_len / (2.0 * (std::f64::consts::PI / n).sin());
    let toward = if is_right { -perp } else { perp };
    let centre = mid + toward * (r * (std::f64::consts::PI / n).cos());
    let dir = Vector3::X;
    let first_angle = angle_of(centre, dir, p1);
    let second_angle = angle_of(centre, dir, p2);
    let step = if is_right {
        // Walking clockwise: the angle decreases.
        -((first_angle - second_angle).rem_euclid(std::f64::consts::TAU))
    } else {
        (second_angle - first_angle).rem_euclid(std::f64::consts::TAU)
    };
    let mut vertices = Vec::with_capacity(edge_count as usize);
    vertices.push(p1);
    vertices.push(p2);
    for i in 2..edge_count as usize {
        let a = first_angle + step * i as f64;
        vertices.push(radial_point(centre, dir, r, a));
    }
    (vertices, centre)
}

/// The blend end of an open curve: its endpoint nearer `hint` and the unit tangent there,
/// pointing out of the curve. Closed curves and ends without a tangent fail
/// (`blend_failed`). A fitted spline's end tangent is taken along its end fit-point chord
/// Where a blend meets one of its curves.
struct BlendJoint {
    /// The joint: the curve's end nearer the blend point.
    point: Point3,
    /// The curve's own unit direction at the joint.
    direction: Vector3,
    /// True when the joint is the curve's start.
    at_start: bool,
    /// The curve's curvature vector at the joint.
    curvature: Vector3,
}

/// The joint of an open curve nearer `hint`. Closed curves, curves whose ends meet and ends
/// without a tangent fail (code 3, `blend_failed`).
fn blend_joint(
    curve: &crate::entity::SketchCurve,
    hint: Point3,
) -> Result<BlendJoint, SketchError> {
    let failed = SketchError::InvalidGeometry("blend_failed");
    if matches!(
        curve.curve,
        CurveGeometry::Circle(_) | CurveGeometry::Ellipse(_)
    ) {
        return Err(failed);
    }
    let shape = crate::trim::Shape::of(&curve.curve).ok_or(failed.clone())?;
    let (lo, hi) = shape.domain();
    let (start, end) = (shape.point(lo), shape.point(hi));
    if start.distance_to(end) <= GEOMETRY_TOL {
        return Err(failed);
    }
    let at_start = hint.distance_to(start) <= hint.distance_to(end);
    let t = if at_start { lo } else { hi };
    let (point, d1) = shape.eval(t);
    if d1.length() <= GEOMETRY_TOL {
        return Err(failed);
    }
    Ok(BlendJoint {
        point,
        direction: d1.normalized(),
        at_start,
        curvature: shape.curvature(t),
    })
}

/// The tangent (and, under G2, curvature) conditions of a blend from `first` to `second`.
///
/// G1: from the straight two-point fit, the start's handle-space tangent length sets the
/// start condition along the first curve; the curve fitted with it gives the end's tangent
/// length, which sets the end condition along the second curve (its own direction, turned
/// round at its end); both then take the mean of the two lengths. G2: both tangents are
/// unit vectors and each end also takes its curve's curvature vector — the start's before
/// the first fit, the end's before the last.
fn blend_conditions(
    first: &BlendJoint,
    second: &BlendJoint,
    curvature: bool,
) -> Option<Vec<crate::entity::FitCondition>> {
    use crate::entity::FitCondition;
    use crate::spline_fit::{fitted_curve, fitted_curve_with, handle_tangent};
    let points = [first.point, second.point];
    // The first curve's direction, turned round when the joint is its start; the second
    // curve's, turned round when the joint is its end.
    let out_of_first = if first.at_start {
        -first.direction
    } else {
        first.direction
    };
    let into_second = if second.at_start {
        second.direction
    } else {
        -second.direction
    };
    let straight = fitted_curve(&points)?;
    let t0 = handle_tangent(&points, &straight, 0)?.length();
    let start = |length: f64| FitCondition {
        index: 0,
        tangent: out_of_first * length,
        curvature: curvature.then_some(first.curvature),
    };
    let end = |length: f64| FitCondition {
        index: 1,
        tangent: into_second * length,
        curvature: curvature.then_some(second.curvature),
    };
    let start_length = if curvature { 1.0 } else { t0 };
    let partial = fitted_curve_with(&points, &[start(start_length)])?;
    let t1 = handle_tangent(&points, &partial, 1)?.length();
    if curvature {
        Some(vec![start(1.0), end(1.0)])
    } else {
        let mean = (t0 + t1) / 2.0;
        Some(vec![start(mean), end(mean)])
    }
}

/// The tangent-circle creators' failure when no circle results (code 2).
fn not_computed() -> SketchError {
    SketchError::InternalValidation("circle_not_computed")
}

/// The smallest radius the tangent-circle creators produce (cm).
const TANGENT_MIN_RADIUS: f64 = 1e-6;
/// Below this radius the two-tangent circle is taken from the hint (cm).
const TANGENT_HINT_RADIUS: f64 = 1e-10;
/// The point tolerance of the tangent-circle constructions (cm).
const TANGENT_POINT_TOL: f64 = 1e-10;

/// The unit direction of a line, `None` for a zero-length line.
fn unit_direction(line: &SketchLine) -> Option<Vector3> {
    let d = line.direction();
    let len = d.length();
    (len > 0.0).then(|| d * (1.0 / len))
}

/// The foot of `p` on the infinite line through `a` along the unit `d`.
fn foot_on(a: Point3, d: Vector3, p: Point3) -> Point3 {
    a + d * (p - a).dot(d)
}

/// The two-tangent circle (module docs of [`Sketch::add_circle_by_two_tangents`]): its
/// centre, normal and radius.
fn two_tangent_circle(
    l1: &SketchLine,
    l2: &SketchLine,
    radius: f64,
    hint: Point3,
) -> Option<(Point3, Vector3, f64)> {
    let d1 = unit_direction(l1)?;
    let mut d2 = unit_direction(l2)?;
    let n = Vector3::Z;
    let crossing = line_intersection(l1.start(), d1, l2.start(), d2);
    let Some(p) = crossing else {
        // Parallel lines: midway between them at the hint's foot on line one.
        let q1 = foot_on(l1.start(), d1, hint);
        let q2 = foot_on(l2.start(), d2, q1);
        let r = q1.distance_to(q2) / 2.0;
        if r.is_nan() || r <= TANGENT_MIN_RADIUS {
            return None;
        }
        let normal = (q2 - q1).cross(d2).normalized();
        return Some((q1 + (q2 - q1) * 0.5, normal, r));
    };
    if d1.cross(d2).dot(n) < 0.0 {
        d2 = -d2;
    }
    let w = hint - p;
    if w.length() <= TANGENT_POINT_TOL {
        return None;
    }
    let sign = |x: f64| if x >= 0.0 { 1.0 } else { -1.0 };
    let side_a = sign(w.dot(n.cross(d1)));
    let side_b = sign(w.dot(d2.cross(n)));
    let edge = d1 * side_b;
    let bisector = edge + d2 * side_a;
    let len = bisector.length();
    if len.is_nan() || len <= 0.0 {
        return None;
    }
    let u = bisector * (1.0 / len);
    let sin = u.cross(edge).length();
    if sin.is_nan() || sin < TANGENT_POINT_TOL {
        return None;
    }
    let (centre, r) = if radius >= TANGENT_HINT_RADIUS {
        (p + u * (radius / sin), radius)
    } else {
        let f = foot_on(p, u, hint);
        (f, f.distance_to(p) * sin)
    };
    (r > TANGENT_MIN_RADIUS).then_some((centre, n, r))
}

/// The three-tangent circle (docs of [`Sketch::add_circle_by_three_tangents`]): its centre
/// and radius.
fn three_tangent_circle(lines: &[SketchLine; 3], hint: Point3) -> Option<(Point3, f64)> {
    let d = [
        unit_direction(&lines[0])?,
        unit_direction(&lines[1])?,
        unit_direction(&lines[2])?,
    ];
    let a = [lines[0].start(), lines[1].start(), lines[2].start()];
    let reference = foot_on(a[2], d[2], hint);
    let distance_to = |i: usize, p: Point3| p.distance_to(foot_on(a[i], d[i], p));
    let parallel = |i: usize, j: usize| d[i].cross(d[j]).length() < 1e-15;
    let pairs = [(0, 1), (1, 2), (0, 2)];
    let parallel_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .copied()
        .filter(|&(i, j)| parallel(i, j))
        .collect();
    let nearest = |candidates: &[Point3]| {
        let mut best: Option<Point3> = None;
        for c in candidates {
            if best.is_none_or(|b| c.distance_to(reference) < b.distance_to(reference)) {
                best = Some(*c);
            }
        }
        best
    };
    let centre = match parallel_pairs.as_slice() {
        [] => {
            let p12 = line_intersection(a[0], d[0], a[1], d[1])?;
            let p23 = line_intersection(a[1], d[1], a[2], d[2])?;
            if p12.distance_to(p23) <= TANGENT_POINT_TOL {
                return None;
            }
            let bisect = |x: Vector3, y: Vector3| {
                let b = (x + y).normalized();
                (b, Vector3::Z.cross(b))
            };
            let (b12, q12) = bisect(d[0], d[1]);
            let (b23, q23) = bisect(d[1], d[2]);
            let candidates: Vec<Point3> = [(b12, b23), (b12, q23), (q12, b23), (q12, q23)]
                .iter()
                .filter_map(|&(u, v)| line_intersection(p12, u, p23, v))
                .collect();
            nearest(&candidates)?
        }
        [(i, j)] => {
            let (i, j) = (*i, *j);
            let k = 3 - i - j;
            let mid = a[i] + (foot_on(a[j], d[j], a[i]) - a[i]) * 0.5;
            let half_gap = distance_to(j, a[i]) / 2.0;
            let on_other = line_intersection(mid, d[i], a[k], d[k])?;
            let sin = d[i].cross(d[k]).length();
            let step = d[i] * (half_gap / sin);
            nearest(&[on_other + step, on_other - step])?
        }
        _ => return None,
    };
    let r = distance_to(0, centre);
    (r > 0.0 && r.is_finite()).then_some((centre, r))
}

/// The intersection of the two 3D lines (in-plane), or None when they are parallel.
fn line_intersection(a: Point3, dir_a: Vector3, b: Point3, dir_b: Vector3) -> Option<Point3> {
    let da = dir_a.normalized();
    let db = dir_b.normalized();
    let denom = da.dot(in_plane_perp(db, Vector3::Z));
    if denom.abs() < 1e-15 {
        return None;
    }
    let t = (b - a).dot(in_plane_perp(db, Vector3::Z)) / denom;
    Some(a + da * t)
}

/// The entity id of the shared centre point (the handle's id when the centre came in as a
/// handle; a fresh point when it came in raw — the raw path creates it, per §2.3).
fn centre_id(sketch: &mut Sketch, arg: PointArg) -> EntityId {
    match arg {
        PointArg::Handle(handle) => handle.id(),
        PointArg::Raw(p) => sketch.add_raw_point(p),
    }
}

/// The clamped uniform knot vector of `n` control points at degree `p` (requires
/// `n ≥ p + 1`): `p + 1` zeros, the `n − p − 1` interior knots `i / (n − p)`, and `p + 1`
/// ones — `n + p + 1` knots in all.
fn uniform_clamped_knots(n: usize, p: usize) -> Vec<f64> {
    let spans = n - p;
    let mut knots = Vec::with_capacity(n + p + 1);
    knots.extend(std::iter::repeat_n(0.0, p + 1));
    for i in 1..spans {
        knots.push(i as f64 / spans as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    knots
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ids(lines: crate::lists::SketchLineList) -> Vec<EntityId> {
        lines.iter().map(crate::entity::SketchCurve::id).collect()
    }
    use crate::entity::SketchEntity;
    use crate::error::SketchErrorCode;
    use cw_math::Matrix4;

    #[test]
    fn a_point_is_added_standalone_and_visible_and_null_fails() {
        let mut s = Sketch::new("Points", Matrix4::IDENTITY);
        let before = s.points().count();
        let id = s
            .add_point(Some(Point3::new(2.0, 3.0, 1.0)))
            .expect("point");
        assert_eq!(s.points().count(), before + 1);
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => {
                assert_eq!(p.geometry(), Point3::new(2.0, 3.0, 1.0));
                assert!(p.is_visible());
                assert!(!p.is_fixed());
                assert!(!p.is_reference());
            }
            _ => panic!("not a point"),
        }
        let err = s.add_point(None).expect_err("null");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.points().count(), before + 1);
    }

    fn sketch() -> Sketch {
        Sketch::new("Creators", Matrix4::IDENTITY)
    }

    fn raw(x: f64, y: f64) -> PointArg {
        PointArg::Raw(Point3::new(x, y, 0.0))
    }

    fn near(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-9
    }

    fn line_of(s: &Sketch, id: EntityId) -> SketchLine {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match &c.curve {
                CurveGeometry::Line(l) => *l,
                _ => panic!("not a line"),
            },
            _ => panic!("not a curve"),
        }
    }

    fn refs_of(s: &Sketch, id: EntityId) -> Vec<EntityId> {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.point_refs.clone(),
            _ => panic!("not a curve"),
        }
    }

    fn point_of(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.point,
            _ => panic!("not a point"),
        }
    }

    /// The two lines of the corner fixture: (1,1)→(5,1) and (5,1)→(5,4).
    fn corner(s: &mut Sketch) -> (EntityId, EntityId) {
        let ab = s
            .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
            .unwrap();
        let bd = s
            .add_line_by_two_points(Some(raw(5.0, 1.0)), Some(raw(5.0, 4.0)))
            .unwrap();
        (ab, bd)
    }

    /// The chamfer ends are measured from the corner along each line towards its hint, and
    /// both inputs are trimmed to them; the chamfer shares the trimmed end points.
    fn assert_corner_chamfer(s: &Sketch, ab: EntityId, bd: EntityId, chamfer: EntityId) {
        let c = line_of(s, chamfer);
        assert!(near(c.start(), Point3::new(4.8, 1.0, 0.0)), "{c:?}");
        assert!(near(c.end(), Point3::new(5.0, 1.2, 0.0)), "{c:?}");
        let ab_line = line_of(s, ab);
        assert!(near(ab_line.start(), Point3::new(1.0, 1.0, 0.0)));
        assert!(near(ab_line.end(), Point3::new(4.8, 1.0, 0.0)));
        let bd_line = line_of(s, bd);
        assert!(near(bd_line.start(), Point3::new(5.0, 1.2, 0.0)));
        assert!(near(bd_line.end(), Point3::new(5.0, 4.0, 0.0)));
        let chamfer_refs = refs_of(s, chamfer);
        assert_eq!(chamfer_refs.len(), 2);
        assert!(refs_of(s, ab).contains(&chamfer_refs[0]));
        assert!(refs_of(s, bd).contains(&chamfer_refs[1]));
        assert!(near(point_of(s, chamfer_refs[0]), c.start()));
        assert!(near(point_of(s, chamfer_refs[1]), c.end()));
    }

    #[test]
    fn distance_chamfer_measures_from_the_corner_and_trims() {
        let mut s = sketch();
        let (ab, bd) = corner(&mut s);
        let chamfer = s
            .add_distance_chamfer(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2, 0.2)
            .expect("chamfer");
        assert_corner_chamfer(&s, ab, bd, chamfer);
    }

    #[test]
    fn angle_chamfer_measures_from_the_corner_and_trims() {
        let mut s = sketch();
        let (ab, bd) = corner(&mut s);
        let chamfer = s
            .add_angle_chamfer(
                Some(ab),
                raw(1.0, 1.0),
                Some(bd),
                raw(5.0, 4.0),
                0.2,
                std::f64::consts::FRAC_PI_4,
            )
            .expect("chamfer");
        assert_corner_chamfer(&s, ab, bd, chamfer);
    }

    #[test]
    fn a_chamfer_longer_than_its_line_changes_nothing() {
        let mut s = sketch();
        let (ab, bd) = corner(&mut s);
        let before = s.entity_count();
        let err = s
            .add_distance_chamfer(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 5.0, 0.2)
            .expect_err("too long");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(near(line_of(&s, ab).end(), Point3::new(5.0, 1.0, 0.0)));
    }

    /// Lookups go by entity id, not by position: after an earlier entity is deleted the
    /// creators still find the right lines.
    #[test]
    fn creators_resolve_curves_by_id_after_a_deletion() {
        let mut s = sketch();
        let spare = s.add_raw_point(Point3::new(9.0, 9.0, 0.0));
        let (ab, bd) = corner(&mut s);
        assert!(s.delete_entity(spare));
        let arc = s
            .add_fillet(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2)
            .expect("fillet by id");
        assert!(near(line_of(&s, ab).end(), Point3::new(4.8, 1.0, 0.0)));
        // The fillet arc shares the trimmed ends and has its own centre point.
        let arc_refs = refs_of(&s, arc);
        assert_eq!(arc_refs.len(), 3);
        assert!(near(point_of(&s, arc_refs[0]), Point3::new(4.8, 1.2, 0.0)));
        assert!(refs_of(&s, ab).contains(&arc_refs[1]));
        assert!(refs_of(&s, bd).contains(&arc_refs[2]));
        let mut s = sketch();
        let spare = s.add_raw_point(Point3::new(9.0, 9.0, 0.0));
        let (ab, bd) = corner(&mut s);
        assert!(s.delete_entity(spare));
        s.add_distance_chamfer(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2, 0.2)
            .expect("chamfer by id");
        let mut s = sketch();
        let spare = s.add_raw_point(Point3::new(9.0, 9.0, 0.0));
        let p = s.add_raw_point(Point3::new(1.0, 1.0, 0.0));
        assert!(s.delete_entity(spare));
        let handle = SketchPointHandle::new(s.id(), p, Point3::new(1.0, 1.0, 0.0));
        let spline = s
            .add_control_point_spline(
                &[
                    SplinePointArg::Handle(&handle),
                    SplinePointArg::Raw(Point3::new(3.0, 0.0, 0.0)),
                ],
                3,
            )
            .expect("spline by id");
        assert_eq!(refs_of(&s, spline)[0], p);
    }

    #[test]
    fn inscribed_polygon_walks_counter_clockwise_from_the_angle() {
        let mut s = sketch();
        let lines = s
            .add_polygon(PolygonInput::scribed(raw(0.0, 0.0), 4, 0.0, 1.0, true))
            .map(ids)
            .expect("polygon");
        let starts: Vec<Point3> = lines.iter().map(|l| line_of(&s, *l).start()).collect();
        assert!(near(starts[0], Point3::new(1.0, 0.0, 0.0)));
        assert!(near(starts[1], Point3::new(0.0, 1.0, 0.0)));
        assert!(near(starts[2], Point3::new(-1.0, 0.0, 0.0)));
        assert!(near(starts[3], Point3::new(0.0, -1.0, 0.0)));
    }

    #[test]
    fn circumscribed_polygon_touches_the_circle_at_the_angle() {
        let mut s = sketch();
        let lines = s
            .add_polygon(PolygonInput::scribed(raw(0.0, 0.0), 4, 0.0, 1.0, false))
            .map(ids)
            .expect("polygon");
        // The first edge's midpoint sits at the angle on the circle; the vertices sit at
        // r / cos(π/4) from the centre.
        let first = line_of(&s, lines[0]);
        let mid = Point3::new(
            (first.start().x + first.end().x) / 2.0,
            (first.start().y + first.end().y) / 2.0,
            0.0,
        );
        assert!(near(mid, Point3::new(1.0, 0.0, 0.0)), "{mid:?}");
        assert!(near(first.start(), Point3::new(1.0, -1.0, 0.0)));
        assert!(near(first.end(), Point3::new(1.0, 1.0, 0.0)));
    }

    #[test]
    fn polygon_keeps_a_sketch_point_centre() {
        let mut s = sketch();
        let c = s.add_raw_point(Point3::new(2.0, 2.0, 0.0));
        let handle = SketchPointHandle::new(s.id(), c, Point3::new(2.0, 2.0, 0.0));
        let lines = s
            .add_polygon(PolygonInput::scribed(
                PointArg::Handle(handle),
                6,
                0.0,
                1.0,
                true,
            ))
            .map(ids)
            .expect("polygon");
        let polygon = s.constraints().iter().find_map(|k| match k {
            crate::constraints::GeometricConstraint::Polygon { vertices, center } => {
                Some((vertices.clone(), *center))
            }
            _ => None,
        });
        assert_eq!(polygon, Some((lines, c)));
    }

    #[test]
    fn a_g1_blend_joins_two_lines_with_equal_handle_lengths() {
        // Lines A(1,1) → B(5,1) and D(5,4) → T(3,3), blended from B to T.
        let mut s = sketch();
        let ab = s
            .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
            .expect("AB");
        let dt = s
            .add_line_by_two_points(Some(raw(5.0, 4.0)), Some(raw(3.0, 3.0)))
            .expect("DT");
        let blend = s
            .add_blend_curve(Some(ab), raw(5.0, 1.0), Some(dt), raw(3.0, 3.0), false)
            .expect("blend");
        let Some(SketchEntity::Curve(c)) = s.entity_by_id(blend) else {
            panic!("blend")
        };
        let CurveGeometry::FittedSpline { conditions, .. } = c.geometry() else {
            panic!("fitted spline")
        };
        let close = |v: Vector3, x: f64, y: f64| (v.x - x).abs() < 1e-5 && (v.y - y).abs() < 1e-5;
        assert!(
            close(conditions[0].tangent, 1.669_637, 0.0),
            "{:?}",
            conditions[0]
        );
        assert!(
            close(conditions[1].tangent, 1.493_369, 0.746_684),
            "{:?}",
            conditions[1]
        );
        let curve = crate::spline_fit::fitted_spline_curve(c.geometry()).expect("curve");
        let at = |t: f64| {
            let d = curve.eval_at(t, 1);
            (
                Point3::new(d[0][0], d[0][1], d[0][2]),
                Vector3::new(d[1][0], d[1][1], d[1][2]),
            )
        };
        assert!(close(at(0.0).1, 8.753_308, 0.0));
        assert!(close(at(1.0).1, 7.003_683, 3.501_841));
        for (t, x, y) in [
            (0.25, 5.654_870, 1.158_832),
            (0.5, 4.206_873, 1.585_948),
            (0.75, 2.660_926, 2.209_108),
        ] {
            assert!(
                at(t).0.distance_to(Point3::new(x, y, 0.0)) < 1e-5,
                "t {t}: {:?}",
                at(t).0
            );
        }
    }

    #[test]
    fn a_g2_blend_adds_unit_tangents_and_the_joined_curvatures() {
        // A line and an arc of radius 2 about (3,1): the blend's arc end takes the arc's
        // curvature vector (towards the centre, length ½); the line end takes zero.
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 5.0)), Some(raw(1.0, 5.0)))
            .expect("line");
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(raw(3.0, 1.0)),
                Some(raw(5.0, 1.0)),
                std::f64::consts::FRAC_PI_2,
            )
            .expect("arc");
        let blend = s
            .add_blend_curve(Some(line), raw(1.0, 5.0), Some(arc), raw(5.0, 1.0), true)
            .expect("blend");
        let Some(SketchEntity::Curve(c)) = s.entity_by_id(blend) else {
            panic!("blend")
        };
        let CurveGeometry::FittedSpline { conditions, .. } = c.geometry() else {
            panic!("fitted spline")
        };
        assert!((conditions[0].tangent - Vector3::X).length() < 1e-12);
        assert_eq!(conditions[0].curvature, Some(Vector3::ZERO));
        // The arc starts at (5,1) running +Y; the blend arrives there running on into it.
        assert!((conditions[1].tangent - Vector3::Y).length() < 1e-12);
        let k = conditions[1].curvature.expect("arc curvature");
        assert!((k - Vector3::new(-0.5, 0.0, 0.0)).length() < 1e-12, "{k:?}");
        assert!(crate::spline_fit::fitted_spline_curve(c.geometry()).is_some());
    }

    fn rectangle_corners(s: &Sketch, lines: &[EntityId]) -> Vec<Point3> {
        lines
            .iter()
            .map(|id| match s.entity_by_id(*id) {
                Some(SketchEntity::Curve(c)) => match c.geometry() {
                    CurveGeometry::Line(l) => l.start(),
                    _ => panic!("line"),
                },
                _ => panic!("curve"),
            })
            .collect()
    }

    #[test]
    fn rectangles_run_from_their_first_corner_and_refuse_flat_input() {
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let mut s = sketch();
        let lines = s
            .add_two_point_rectangle(raw(1.0, 1.0), raw(5.0, 4.0))
            .map(ids)
            .expect("two-point");
        assert_eq!(
            rectangle_corners(&s, &lines),
            vec![p(1.0, 1.0), p(5.0, 1.0), p(5.0, 4.0), p(1.0, 4.0)]
        );
        // The centre-point rectangle starts at the given corner.
        let lines = s
            .add_center_point_rectangle(p(3.0, 2.0), raw(5.0, 4.0))
            .map(ids)
            .expect("centre-point");
        assert_eq!(
            rectangle_corners(&s, &lines),
            vec![p(5.0, 4.0), p(1.0, 4.0), p(1.0, 0.0), p(5.0, 0.0)]
        );
        // The three-point rectangle keeps its order on either side of the base.
        for (third, far) in [(p(3.0, 2.0), 2.0), (p(3.0, -2.0), -2.0)] {
            let lines = s
                .add_three_point_rectangle(raw(0.0, 0.0), raw(4.0, 0.0), third)
                .map(ids)
                .expect("three-point");
            assert_eq!(
                rectangle_corners(&s, &lines),
                vec![p(0.0, 0.0), p(4.0, 0.0), p(4.0, far), p(0.0, far)]
            );
        }
        // Flat input: code 3 and nothing added.
        let before = s.entity_count();
        for err in [
            s.add_two_point_rectangle(raw(1.0, 1.0), raw(1.0, 4.0))
                .unwrap_err(),
            s.add_two_point_rectangle(raw(1.0, 1.0), raw(5.0, 1.0))
                .unwrap_err(),
            s.add_center_point_rectangle(p(3.0, 2.0), raw(3.0, 4.0))
                .unwrap_err(),
            s.add_center_point_rectangle(p(3.0, 2.0), raw(5.0, 2.0))
                .unwrap_err(),
            s.add_three_point_rectangle(raw(0.0, 0.0), raw(4.0, 0.0), p(7.0, 0.0))
                .unwrap_err(),
        ] {
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn conic_knots_run_over_the_shoulder_polyline_length() {
        // §22.5: conic A(1,1) → B(5,1) with apex T(3,3).
        for (rho, length) in [(0.25, 17.0_f64.sqrt()), (0.5, 20.0_f64.sqrt()), (0.75, 5.0)] {
            let mut s = sketch();
            let id = s
                .add_conic(
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(5.0, 1.0, 0.0),
                    Point3::new(3.0, 3.0, 0.0),
                    rho,
                )
                .expect("conic");
            let Some(SketchEntity::Curve(c)) = s.entity_by_id(id) else {
                panic!("conic")
            };
            let CurveGeometry::Conic {
                nurbs: Some(nurbs), ..
            } = c.geometry()
            else {
                panic!("built conic")
            };
            assert_eq!(nurbs.degree(), 2);
            let w = rho / (1.0 - rho);
            assert_eq!(nurbs.weights(), Some(vec![1.0, w, 1.0]));
            let knots = nurbs.knots();
            assert_eq!(knots.len(), 6);
            assert_eq!(&knots[..3], &[0.0, 0.0, 0.0]);
            for k in &knots[3..] {
                assert!(
                    (k - length).abs() < 1e-12,
                    "rho {rho}: knot {k}, want {length}"
                );
            }
        }
    }

    #[test]
    fn polygon_edge_counts_have_a_lower_limit_only() {
        let mut s = sketch();
        for n in [0, 2] {
            for input in [
                PolygonInput::scribed(raw(0.0, 0.0), n, 0.0, 1.0, true),
                PolygonInput::edge(raw(0.0, 0.0), raw(1.0, 0.0), false, n),
            ] {
                let err = s.add_polygon(input).expect_err("too few edges");
                assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
            }
        }
        assert!(s.constraints().is_empty());
        // Large counts are built: every edge a line, one polygon constraint each.
        for (n, x) in [(1000_u32, 0.0), (100_000, 10.0)] {
            let lines = s
                .add_polygon(PolygonInput::scribed(raw(x, 0.0), n, 0.0, 1.0, true))
                .map(ids)
                .expect("large polygon");
            assert_eq!(lines.len(), n as usize);
        }
        let polygons = s
            .constraints()
            .iter()
            .filter(|k| matches!(k, crate::constraints::GeometricConstraint::Polygon { .. }))
            .count();
        assert_eq!(polygons, 2);
    }

    fn ellipse_report(s: &Sketch, id: EntityId) -> (Vector3, f64, f64) {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => {
                let (a, b) = c.ellipse_radii().expect("ellipse");
                (c.ellipse_major_axis().expect("ellipse"), a, b)
            }
            _ => panic!("not a curve"),
        }
    }

    #[test]
    fn ellipse_minor_radius_comes_from_the_point() {
        let mut s = sketch();
        let e = s
            .add_ellipse(
                raw(0.0, 0.0),
                Point3::new(3.0, 0.0, 0.0),
                Point3::new(0.0, 2.0, 0.0),
            )
            .expect("ellipse 3,2");
        let (axis, a, b) = ellipse_report(&s, e);
        assert!((axis - Vector3::X).length() < 1e-12);
        assert!((a - 3.0).abs() < 1e-12);
        assert!((b - 2.0).abs() < 1e-12);
        // A point off the minor axis: x = 1.5, y = √3 gives b = √3 / √(1 − 0.25) = 2.
        let e = s
            .add_ellipse(
                raw(0.0, 0.0),
                Point3::new(3.0, 0.0, 0.0),
                Point3::new(1.5, 3f64.sqrt(), 0.0),
            )
            .expect("ellipse through an off-axis point");
        let (_, _, b) = ellipse_report(&s, e);
        assert!((b - 2.0).abs() < 1e-12);
    }

    #[test]
    fn ellipse_with_the_larger_minor_radius_keeps_its_labels() {
        // §22.4: a major vector (1,0) keeps that axis and radius for minor radii 1.1, 2.1
        // and 3.1.
        let mut s = sketch();
        for minor in [1.1, 2.1, 3.1] {
            let e = s
                .add_ellipse(
                    raw(0.0, 0.0),
                    Point3::new(1.0, 0.0, 0.0),
                    Point3::new(0.0, minor, 0.0),
                )
                .expect("minor > major");
            let (axis, a, b) = ellipse_report(&s, e);
            assert!((axis - Vector3::X).length() < 1e-12, "{axis:?}");
            assert!((a - 1.0).abs() < 1e-12);
            assert!((b - minor).abs() < 1e-12);
            let d = s
                .add_ellipse_major_radius_dimension(e, Point3::ORIGIN, false)
                .expect("major radius dimension");
            assert!((d.value() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn ellipse_point_on_the_axis_or_past_its_end_is_refused() {
        let mut s = sketch();
        let before = s.entity_count();
        for point in [
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(4.0, 1.0, 0.0),
        ] {
            let err = s
                .add_ellipse(raw(0.0, 0.0), Point3::new(3.0, 0.0, 0.0), point)
                .expect_err("refused");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn control_point_spline_checks_and_knots() {
        let mut s = sketch();
        let before = s.entity_count();
        // Empty: code 3 before the degree is looked at.
        let err = s.add_control_point_spline(&[], 4).expect_err("empty");
        assert!(matches!(
            err,
            SketchError::InvalidParameter("controlPoints")
        ));
        // One point: nothing can be computed, the internal code 2.
        let err = s
            .add_control_point_spline(&[SplinePointArg::Raw(Point3::ORIGIN)], 3)
            .expect_err("one point");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(s.entity_count(), before);
        // Four points at degree 3: a single Bézier span, 4 + 3 + 1 = 8 knots.
        let pts: Vec<SplinePointArg<'_>> = (0..4)
            .map(|i| SplinePointArg::Raw(Point3::new(f64::from(i), (f64::from(i)).sin(), 0.0)))
            .collect();
        let id = s.add_control_point_spline(&pts, 3).expect("cubic");
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match &c.curve {
                CurveGeometry::ControlPointSpline { degree, knots, .. } => {
                    assert_eq!(*degree, 3);
                    assert_eq!(knots, &vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
                }
                _ => panic!("not a control-point spline"),
            },
            _ => panic!("not a curve"),
        }
        // Six points at degree 3: n + p + 1 = 10 knots with interior knots 1/3, 2/3.
        let pts: Vec<SplinePointArg<'_>> = (0..6)
            .map(|i| SplinePointArg::Raw(Point3::new(f64::from(i), 0.0, 0.0)))
            .collect();
        let id = s.add_control_point_spline(&pts, 3).expect("cubic");
        if let Some(SketchEntity::Curve(c)) = s.entity_by_id(id)
            && let CurveGeometry::ControlPointSpline { knots, .. } = &c.curve
        {
            assert_eq!(knots.len(), 10);
            assert!((knots[4] - 1.0 / 3.0).abs() < 1e-15);
            assert!((knots[5] - 2.0 / 3.0).abs() < 1e-15);
        } else {
            panic!("spline");
        }
        // Two points at degree 5: both degrees work from two points (§22.1).
        let id = s
            .add_control_point_spline(
                &[
                    SplinePointArg::Raw(Point3::ORIGIN),
                    SplinePointArg::Raw(Point3::new(1.0, 0.0, 0.0)),
                ],
                5,
            )
            .expect("two points");
        if let Some(SketchEntity::Curve(c)) = s.entity_by_id(id)
            && let CurveGeometry::ControlPointSpline {
                knots,
                control_points,
                degree,
            } = &c.curve
        {
            assert_eq!(knots.len(), control_points.len() + *degree as usize + 1);
        } else {
            panic!("spline");
        }
    }

    #[test]
    fn spline_sketch_point_inputs_are_shared_not_copied() {
        let mut s = sketch();
        let p = s.add_raw_point(Point3::new(1.0, 1.0, 0.0));
        let handle = SketchPointHandle::new(s.id(), p, Point3::new(1.0, 1.0, 0.0));
        let points_before = s.points().count();
        let fitted = s
            .add_fitted_spline(&[
                SplinePointArg::Handle(&handle),
                SplinePointArg::Raw(Point3::new(2.0, 0.0, 0.0)),
                SplinePointArg::Raw(Point3::new(3.0, 1.0, 0.0)),
            ])
            .expect("fitted");
        assert_eq!(refs_of(&s, fitted)[0], p);
        // Only the two raw inputs got fresh points.
        assert_eq!(s.points().count(), points_before + 2);
    }

    fn circle_of(s: &Sketch, id: EntityId) -> cw_geom::Circle3D {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match &c.curve {
                CurveGeometry::Circle(c) => *c,
                _ => panic!("not a circle"),
            },
            _ => panic!("not a curve"),
        }
    }

    fn p3(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    #[test]
    fn two_tangent_circle_sits_in_the_quadrant_of_the_hint() {
        // AB and BD with radius 0.2: hint T = (2,3) and hint A (on line one, counting as
        // positive) both give the circle about (4.8,1.2), with no constraint added.
        for hint in [p3(2.0, 3.0), p3(1.0, 1.0)] {
            let mut s = sketch();
            let (ab, bd) = corner(&mut s);
            let before_points = s.points().count();
            let id = s
                .add_circle_by_two_tangents(Some(ab), Some(bd), 0.2, Some(hint))
                .expect("circle");
            let c = circle_of(&s, id);
            assert!(near(c.center(), p3(4.8, 1.2)));
            assert!((c.radius() - 0.2).abs() < 1e-12);
            assert_eq!(c.normal(), Vector3::Z);
            assert!(s.constraints().is_empty());
            assert_eq!(s.points().count(), before_points + 1);
            assert!(near(point_of(&s, refs_of(&s, id)[0]), c.center()));
            assert!(near(line_of(&s, ab).end(), p3(5.0, 1.0)));
        }
        // The other quadrants.
        let mut s = sketch();
        let (ab, bd) = corner(&mut s);
        let id = s
            .add_circle_by_two_tangents(Some(ab), Some(bd), 0.2, Some(p3(6.0, 0.0)))
            .expect("circle");
        assert!(near(circle_of(&s, id).center(), p3(5.2, 0.8)));
        // A tiny radius takes the circle from the hint on the bisector.
        let id = s
            .add_circle_by_two_tangents(Some(ab), Some(bd), 1e-11, Some(p3(4.0, 2.0)))
            .expect("hint circle");
        let c = circle_of(&s, id);
        assert!(near(c.center(), p3(4.0, 2.0)));
        assert!((c.radius() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn two_tangent_circle_between_parallel_lines_ignores_the_radius() {
        let mut s = sketch();
        let one = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let two = s
            .add_line_by_two_points(Some(raw(0.0, 2.0)), Some(raw(5.0, 2.0)))
            .unwrap();
        let id = s
            .add_circle_by_two_tangents(Some(one), Some(two), 0.3, Some(p3(1.0, 5.0)))
            .expect("circle");
        let c = circle_of(&s, id);
        assert!(near(c.center(), p3(1.0, 1.0)));
        assert!((c.radius() - 1.0).abs() < 1e-12);
        // Line one lies right of line two's direction: the normal is −Z.
        assert_eq!(c.normal(), -Vector3::Z);
    }

    #[test]
    fn two_tangent_circle_checks() {
        let mut s = sketch();
        let (ab, bd) = corner(&mut s);
        let hint = Some(p3(2.0, 3.0));
        let code3 = crate::error::SketchErrorCode::BadApiCallError;
        let code2 = crate::error::SketchErrorCode::InternalValidationError;
        let err = s
            .add_circle_by_two_tangents(None, Some(bd), 0.2, hint)
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("tangentOne"));
        assert_eq!(err.code(), code3);
        assert_eq!(
            s.add_circle_by_two_tangents(Some(ab), None, 0.2, hint)
                .unwrap_err(),
            SketchError::InvalidArgument("tangentTwo")
        );
        assert_eq!(
            s.add_circle_by_two_tangents(Some(ab), Some(bd), 0.0, None)
                .unwrap_err(),
            SketchError::InvalidArgument("radius")
        );
        assert_eq!(
            s.add_circle_by_two_tangents(Some(ab), Some(bd), 0.2, None)
                .unwrap_err(),
            SketchError::InvalidArgument("hintPoint")
        );
        let circle = s
            .add_circle_by_center_radius(Some(raw(9.0, 9.0)), 1.0)
            .unwrap();
        let err = s
            .add_circle_by_two_tangents(Some(ab), Some(circle), 0.2, hint)
            .unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("tangent_not_line"));
        assert_eq!(err.code(), code2);
        let before = s.entity_count();
        // The same line twice, and a hint at the crossing.
        for (l2, h) in [(ab, p3(2.0, 3.0)), (bd, p3(5.0, 1.0))] {
            let err = s
                .add_circle_by_two_tangents(Some(ab), Some(l2), 0.2, Some(h))
                .unwrap_err();
            assert_eq!(err, SketchError::InternalValidation("circle_not_computed"));
            assert_eq!(err.code(), code2);
        }
        assert_eq!(s.entity_count(), before);
    }

    /// AB, BD and DA of the fixture triangle A=(1,1), B=(5,1), D=(5,4).
    fn triangle(s: &mut Sketch) -> [EntityId; 3] {
        let (ab, bd) = corner(s);
        let da = s
            .add_line_by_two_points(Some(raw(5.0, 4.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        [ab, bd, da]
    }

    #[test]
    fn three_tangent_circle_takes_the_candidate_nearest_the_hint_foot_on_line_three() {
        let cases = [
            // Hint A ties the second and fourth candidates: the earlier wins.
            (p3(1.0, 1.0), p3(2.0, -2.0), 3.0),
            (p3(5.0, 1.0), p3(4.0, 2.0), 1.0),
            // Outside the triangle, yet the incircle: only the foot on line three counts.
            (p3(3.0, 3.0), p3(4.0, 2.0), 1.0),
            (p3(2.0, 3.0), p3(4.0, 2.0), 1.0),
            (p3(4.0, 1.5), p3(4.0, 2.0), 1.0),
            // Hint D ties the first and fourth: the excircle on BD.
            (p3(5.0, 4.0), p3(7.0, 3.0), 2.0),
        ];
        for (hint, centre, radius) in cases {
            let mut s = sketch();
            let [ab, bd, da] = triangle(&mut s);
            let id = s
                .add_circle_by_three_tangents(Some(ab), Some(bd), Some(da), Some(hint))
                .expect("circle");
            let c = circle_of(&s, id);
            assert!(near(c.center(), centre), "{hint:?}: {:?}", c.center());
            assert!((c.radius() - radius).abs() < 1e-9);
            assert!(s.constraints().is_empty());
        }
    }

    #[test]
    fn three_tangent_circle_with_one_parallel_pair_and_failures() {
        let mut s = sketch();
        let bottom = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let top = s
            .add_line_by_two_points(Some(raw(0.0, 2.0)), Some(raw(4.0, 2.0)))
            .unwrap();
        let side = s
            .add_line_by_two_points(Some(raw(5.0, -1.0)), Some(raw(5.0, 3.0)))
            .unwrap();
        // The midline y = 1 with radius 1, one unit either side of x = 5; the hint's foot
        // on the third line (the top) picks the left one.
        let id = s
            .add_circle_by_three_tangents(Some(bottom), Some(side), Some(top), Some(p3(3.0, 5.0)))
            .expect("circle");
        let c = circle_of(&s, id);
        assert!(near(c.center(), p3(4.0, 1.0)));
        assert!((c.radius() - 1.0).abs() < 1e-12);
        let id = s
            .add_circle_by_three_tangents(Some(bottom), Some(side), Some(top), Some(p3(7.0, 5.0)))
            .expect("circle");
        assert!(near(circle_of(&s, id).center(), p3(6.0, 1.0)));
        // Three parallel lines, three lines through one point, missing arguments.
        let third = s
            .add_line_by_two_points(Some(raw(0.0, 7.0)), Some(raw(4.0, 7.0)))
            .unwrap();
        let before = s.entity_count();
        assert_eq!(
            s.add_circle_by_three_tangents(
                Some(bottom),
                Some(top),
                Some(third),
                Some(p3(1.0, 1.0))
            )
            .unwrap_err(),
            SketchError::InternalValidation("circle_not_computed")
        );
        let diagonal = s
            .add_line_by_two_points(Some(raw(-1.0, -1.0)), Some(raw(1.0, 1.0)))
            .unwrap();
        let vertical = s
            .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
            .unwrap();
        let before_concurrent = s.entity_count();
        assert_eq!(
            s.add_circle_by_three_tangents(
                Some(bottom),
                Some(diagonal),
                Some(vertical),
                Some(p3(3.0, 1.0))
            )
            .unwrap_err(),
            SketchError::InternalValidation("circle_not_computed")
        );
        assert_eq!(s.entity_count(), before_concurrent);
        assert!(before < before_concurrent);
        assert_eq!(
            s.add_circle_by_three_tangents(Some(bottom), Some(side), None, Some(p3(1.0, 1.0)))
                .unwrap_err(),
            SketchError::InvalidArgument("tangentThree")
        );
        assert_eq!(
            s.add_circle_by_three_tangents(Some(bottom), Some(side), Some(top), None)
                .unwrap_err(),
            SketchError::InvalidArgument("hintPoint")
        );
    }

    fn handle_at(s: &mut Sketch, x: f64, y: f64) -> (EntityId, PointArg) {
        let id = s.add_raw_point(p3(x, y));
        (
            id,
            PointArg::Handle(SketchPointHandle::new(s.id(), id, p3(x, y))),
        )
    }

    #[test]
    fn an_ellipse_gets_its_centre_axis_lines_and_four_point_on_curve_constraints() {
        let mut s = sketch();
        let (c, centre) = handle_at(&mut s, 0.0, 0.0);
        let before = s.entity_count();
        let id = s
            .add_ellipse(centre, p3(3.0, 0.0), p3(0.0, 2.0))
            .expect("ellipse");
        let made: Vec<(EntityId, Option<Point3>)> = s
            .iter()
            .skip(before)
            .map(|e| match e {
                SketchEntity::Point(p) => (p.id, Some(p.point)),
                other => (other.id(), None),
            })
            .collect();
        // Centre, ellipse, major ends and line, minor ends and line. The minor axis runs
        // from the side of the perimeter point to the other, as recorded.
        let points: Vec<Point3> = made.iter().filter_map(|(_, p)| *p).collect();
        assert_eq!(
            points,
            vec![
                p3(0.0, 0.0),
                p3(-3.0, 0.0),
                p3(3.0, 0.0),
                p3(0.0, 2.0),
                p3(0.0, -2.0)
            ]
        );
        assert_eq!(made[1].0, id);
        let ellipse = match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.clone(),
            _ => panic!("ellipse"),
        };
        assert_ne!(ellipse.point_refs[0], c);
        let (major, minor) = ellipse.ellipse_axis_lines().expect("axis lines");
        assert_eq!(made[4].0, major);
        assert_eq!(made[7].0, minor);
        for (line, from, to) in [
            (major, p3(-3.0, 0.0), p3(3.0, 0.0)),
            (minor, p3(0.0, 2.0), p3(0.0, -2.0)),
        ] {
            let l = line_of(&s, line);
            assert!(near(l.start(), from) && near(l.end(), to));
            assert!(
                matches!(s.entity_by_id(line), Some(SketchEntity::Curve(c)) if c.is_construction())
            );
        }
        let ends = [made[2].0, made[3].0, made[5].0, made[6].0];
        let expected: Vec<crate::constraints::GeometricConstraint> = ends
            .iter()
            .map(|p| crate::constraints::GeometricConstraint::Coincident {
                first: *p,
                second: id,
            })
            .collect();
        assert_eq!(s.constraints(), expected.as_slice());
        // Deleting an axis line leaves the ellipse without axis lines.
        assert!(s.delete_entity(minor));
        assert!(
            matches!(s.entity_by_id(id), Some(SketchEntity::Curve(c)) if c.ellipse_axis_lines().is_none())
        );
    }

    #[test]
    fn elliptical_arcs_make_their_centre_start_and_end_points() {
        let mut s = sketch();
        let (c, centre) = handle_at(&mut s, 0.0, 0.0);
        let before = s.points().count();
        let id = s
            .add_elliptical_arc_by_angle(
                centre,
                Vector3::new(3.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                0.0,
                std::f64::consts::FRAC_PI_2,
            )
            .expect("arc");
        assert_eq!(s.points().count(), before + 3);
        let refs = refs_of(&s, id);
        assert_ne!(refs[0], c);
        assert!(near(point_of(&s, refs[0]), p3(0.0, 0.0)));
        assert!(near(point_of(&s, refs[1]), p3(3.0, 0.0)));
        assert!(near(point_of(&s, refs[2]), p3(0.0, 1.0)));
        assert!(s.constraints().is_empty());
        // A negative sweep: the stored start is the point at start + sweep.
        let id = s
            .add_elliptical_arc_by_angle(
                raw(0.0, 0.0),
                Vector3::new(3.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                0.0,
                -std::f64::consts::FRAC_PI_2,
            )
            .expect("arc");
        let refs = refs_of(&s, id);
        assert!(near(point_of(&s, refs[1]), p3(0.0, -1.0)));
        assert!(near(point_of(&s, refs[2]), p3(3.0, 0.0)));
        // By end points: SketchPoint ends are shared, the centre is always new.
        let mut s = sketch();
        let (start, start_arg) = handle_at(&mut s, 3.0, 0.0);
        let (end, end_arg) = handle_at(&mut s, 0.0, 1.0);
        let (c, centre) = handle_at(&mut s, 0.0, 0.0);
        let before = s.points().count();
        let id = s
            .add_elliptical_arc_by_end_points(
                centre,
                Vector3::new(3.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                start_arg,
                end_arg,
            )
            .expect("arc");
        assert_eq!(s.points().count(), before + 1);
        let refs = refs_of(&s, id);
        assert_ne!(refs[0], c);
        assert_eq!(&refs[1..], &[start, end]);
    }
    /// The ellipse by centre, major-axis point and perimeter point against the reference's
    /// recorded results, on and off the sketch plane, bit for bit: the major axis, radii and
    /// normal the sketch reports, and both axis lines.
    #[test]
    fn ellipse_creator_matches_the_recorded_results() {
        let cases = [
            (
                "flat +y",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 1.0, 0.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3ff0000000000000),
                b3(0x0000000000000000, 0x0000000000000000, 0xbff0000000000000),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                ],
            ),
            (
                "flat -y",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, -1.0, 0.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3ff0000000000000),
                b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                ],
            ),
            (
                "flat 1,-1",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(1.0, -1.0, 0.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3ff279a74590331e),
                b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0xbff279a74590331e, 0x0000000000000000),
                    b3(0x0000000000000000, 0x3ff279a74590331e, 0x0000000000000000),
                ],
            ),
            (
                "flat diag",
                [p(0.0, 0.0, 0.0), p(2.0, 2.0, 0.0), p(-1.0, 1.0, 0.0)],
                b3(0x3fe6a09e667f3bcc, 0x3fe6a09e667f3bcc, 0x0000000000000000),
                (0x4006a09e667f3bce, 0x3ff6a09e667f3bce),
                b3(0x0000000000000000, 0x0000000000000000, 0xbfeffffffffffffe),
                [
                    b3(0xc000000000000001, 0xc000000000000001, 0x0000000000000000),
                    b3(0x4000000000000001, 0x4000000000000001, 0x0000000000000000),
                    b3(0xbff0000000000001, 0x3ff0000000000001, 0x0000000000000000),
                    b3(0x3ff0000000000001, 0xbff0000000000001, 0x0000000000000000),
                ],
            ),
            (
                "tilt",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 0.0, 1.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3ff0000000000000),
                b3(0x8000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0xbff0000000000000),
                ],
            ),
            (
                "tilt -z",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 0.0, -1.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3ff0000000000000),
                b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0xbff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                ],
            ),
            (
                "tilt gen",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(1.0, 0.5, 0.5)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x4000000000000000, 0x3fea20bd700c2c3c),
                b3(0x0000000000000000, 0x3fe6a09e667f3bcd, 0xbfe6a09e667f3bcd),
                [
                    b3(0xc000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x3fe279a74590331b, 0x3fe279a74590331b),
                    b3(0x0000000000000000, 0xbfe279a74590331b, 0xbfe279a74590331b),
                ],
            ),
            (
                "major up",
                [p(0.0, 0.0, 0.0), p(0.0, 0.0, 2.0), p(1.0, 0.0, 0.0)],
                b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                (0x4000000000000000, 0x3ff0000000000000),
                b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                [
                    b3(0x0000000000000000, 0x0000000000000000, 0xc000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x4000000000000000),
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0xbff0000000000000, 0x0000000000000000, 0x0000000000000000),
                ],
            ),
            (
                "major slant",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 2.0), p(0.0, 1.0, 0.0)],
                b3(0x3fe6a09e667f3bcd, 0x0000000000000000, 0x3fe6a09e667f3bcd),
                (0x4006a09e667f3bce, 0x3ff0000000000000),
                b3(0x3fe6a09e667f3bcd, 0x0000000000000000, 0xbfe6a09e667f3bcd),
                [
                    b3(0xc000000000000001, 0x0000000000000000, 0xc000000000000001),
                    b3(0x4000000000000001, 0x0000000000000000, 0x4000000000000001),
                    b3(0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                ],
            ),
            (
                "minor>major tilt",
                [p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 0.0, 3.0)],
                b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                (0x3ff0000000000000, 0x4008000000000000),
                b3(0x8000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                [
                    b3(0xbff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x4008000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0xc008000000000000),
                ],
            ),
        ];
        for (name, [c, m, q], axis, (major, minor), normal, lines) in cases {
            let mut s = sketch();
            let id = s.add_ellipse(PointArg::Raw(c), m, q).expect(name);
            let Some(SketchEntity::Curve(curve)) = s.entity_by_id(id) else {
                panic!("{name}: not a curve");
            };
            let curve = curve.clone();
            assert_eq!(
                vbits(curve.ellipse_major_axis().expect(name)),
                axis,
                "{name} axis"
            );
            let (r1, r2) = curve.ellipse_radii().expect(name);
            assert_eq!((r1.to_bits(), r2.to_bits()), (major, minor), "{name} radii");
            let CurveGeometry::Ellipse(e) = curve.geometry() else {
                panic!("{name}: not an ellipse");
            };
            assert_eq!(vbits(e.normal()), normal, "{name} normal");
            let mut ends = Vec::new();
            for line in &curve.helper_lines {
                let Some(SketchEntity::Curve(l)) = s.entity_by_id(*line) else {
                    panic!("{name}: no axis line");
                };
                let CurveGeometry::Line(l) = l.geometry() else {
                    panic!("{name}: axis line is not a line");
                };
                ends.extend([pbits(l.start()), pbits(l.end())]);
            }
            assert_eq!(ends, lines, "{name} axis lines");
        }
    }

    /// Bit patterns of a recorded point or vector.
    fn b3(x: u64, y: u64, z: u64) -> [u64; 3] {
        [x, y, z]
    }

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn pbits(q: Point3) -> [u64; 3] {
        [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()]
    }

    fn vbits(v: Vector3) -> [u64; 3] {
        [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
    }

    /// The three-point circle, two-point circle and three-point arc against the reference's
    /// recorded results for points on and off the sketch plane, bit for bit.
    #[test]
    fn three_point_and_two_point_creators_match_the_recorded_results() {
        let circle3 = [
            (
                "par",
                [p(0.0, 0.0, 1.0), p(2.0, 0.0, 1.0), p(1.0, 1.0, 1.0)],
                Some((
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0xbff0000000000000),
                    0x3ff0000000000000,
                )),
            ),
            (
                "tilt",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(1.0, 0.0, 1.0)],
                Some((
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x8000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                    0x3ff0000000000000,
                )),
            ),
            (
                "tilt-rev",
                [p(1.0, 0.0, 1.0), p(2.0, 0.0, 0.0), p(0.0, 0.0, 0.0)],
                Some((
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0xbff0000000000000, 0x8000000000000000),
                    0x3ff0000000000000,
                )),
            ),
            (
                "gen",
                [p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(2.0, 0.0, 0.0)],
                Some((
                    b3(0x3ff0000000000000, 0x3fd0000000000000, 0x3fd0000000000000),
                    b3(0x0000000000000000, 0xbfe6a09e667f3bcd, 0x3fe6a09e667f3bcd),
                    0x3ff0f876ccdf6cd9,
                )),
            ),
            (
                "flat-cw",
                [p(0.0, 0.0, 0.0), p(0.0, 1.0, 0.0), p(1.0, 0.0, 0.0)],
                Some((
                    b3(0x3fe0000000000000, 0x3fe0000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x8000000000000000, 0x3ff0000000000000),
                    0x3fe6a09e667f3bcd,
                )),
            ),
            (
                "flat-ccw",
                [p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 1.0, 0.0)],
                Some((
                    b3(0x3fe0000000000000, 0x3fe0000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3fe6a09e667f3bcd,
                )),
            ),
            (
                "collinear",
                [p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(2.0, 2.0, 2.0)],
                None,
            ),
        ];
        let circle2 = [
            (
                "par",
                [p(0.0, 0.0, 1.0), p(2.0, 0.0, 1.0)],
                (
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3ff0000000000000,
                ),
            ),
            (
                "slant",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 2.0)],
                (
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3ff6a09e667f3bcd,
                ),
            ),
            (
                "vert",
                [p(0.0, 0.0, 0.0), p(0.0, 0.0, 2.0)],
                (
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3ff0000000000000,
                ),
            ),
            (
                "slant-y",
                [p(0.0, 0.0, 0.0), p(0.0, 2.0, 2.0)],
                (
                    b3(0x0000000000000000, 0x3ff0000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3ff6a09e667f3bcd,
                ),
            ),
            (
                "same",
                [p(1.0, 1.0, 1.0), p(1.0, 1.0, 1.0)],
                (
                    b3(0x3ff0000000000000, 0x3ff0000000000000, 0x3ff0000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x0000000000000000,
                ),
            ),
            (
                "flat",
                [p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0)],
                (
                    b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                    b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    0x3ff0000000000000,
                ),
            ),
        ];
        let arc3 = [
            (
                "gen",
                [p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(2.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x3fd0000000000000, 0x3fd0000000000000),
                        b3(0x0000000000000000, 0xbfe6a09e667f3bcd, 0x3fe6a09e667f3bcd),
                        b3(0x3fee2b7dddfefa67, 0xbfce2b7dddfefa67, 0xbfce2b7dddfefa67),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0f876ccdf6cd9, 0x0000000000000000, 0x400e91f42805715c],
                )),
            ),
            (
                "gen-rev",
                [p(2.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(0.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x3fd0000000000000, 0x3fd0000000000000),
                        b3(0x0000000000000000, 0x3fe6a09e667f3bcd, 0xbfe6a09e667f3bcd),
                        b3(0xbfee2b7dddfefa67, 0xbfce2b7dddfefa67, 0xbfce2b7dddfefa67),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0f876ccdf6cd9, 0x0000000000000000, 0x400e91f42805715c],
                )),
            ),
            (
                "tilt",
                [p(0.0, 0.0, 0.0), p(1.0, 0.0, 1.0), p(2.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0xbff0000000000000, 0x0000000000000000),
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0000000000000, 0x0000000000000000, 0x400921fb54442d18],
                )),
            ),
            (
                "tilt-rev",
                [p(2.0, 0.0, 0.0), p(1.0, 0.0, 1.0), p(0.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000),
                        b3(0xbff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0000000000000, 0x0000000000000000, 0x400921fb54442d18],
                )),
            ),
            (
                "par",
                [p(0.0, 0.0, 1.0), p(1.0, 1.0, 1.0), p(2.0, 0.0, 1.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x3ff0000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                    ],
                    [0x3ff0000000000000, 0x0000000000000000, 0x400921fb54442d18],
                )),
            ),
            (
                "flat-cw",
                [p(0.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(2.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0000000000000, 0x0000000000000000, 0x400921fb54442d18],
                )),
            ),
            (
                "flat-ccw",
                [p(2.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(0.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
                        b3(0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ff0000000000000, 0x0000000000000000, 0x400921fb54442d18],
                )),
            ),
            (
                "collinear",
                [p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(2.0, 2.0, 2.0)],
                None,
            ),
            (
                "big",
                [p(0.0, 0.0, 0.0), p(1.0, -3.0, 1.0), p(2.0, 0.0, 0.0)],
                Some((
                    [
                        b3(0x3ff0000000000000, 0xbff599999999999a, 0x3fdccccccccccccd),
                        b3(0x0000000000000000, 0xbfd43d136248490f, 0xbfee5b9d136c6d97),
                        b3(0x3fe266119f2a70f6, 0x3fe8d697ca12e54d, 0xbfd08f0fdc0c98de),
                        b3(0x4000000000000000, 0x0000000000000000, 0x0000000000000000),
                        b3(0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
                    ],
                    [0x3ffbd3faa7236475, 0x0000000000000000, 0x40143b783b02c1fd],
                )),
            ),
        ];

        for (name, [a, b, c], expected) in circle3 {
            let mut s = Sketch::new("C3", Matrix4::IDENTITY);
            let got = s.add_three_point_circle(a, b, c);
            let Some((centre, normal, radius)) = expected else {
                let err = got.expect_err(name);
                assert_eq!(err, SketchError::InternalValidation("circle"), "{name}");
                continue;
            };
            let id = got.expect(name);
            let Some(SketchEntity::Curve(curve)) = s.entity_by_id(id) else {
                panic!("{name}: no curve");
            };
            let CurveGeometry::Circle(circle) = &curve.curve else {
                panic!("{name}: not a circle");
            };
            assert_eq!(pbits(circle.center()), centre, "circle3 {name} centre");
            assert_eq!(vbits(circle.normal()), normal, "circle3 {name} normal");
            assert_eq!(circle.radius().to_bits(), radius, "circle3 {name} radius");
        }
        for (name, [a, b], (centre, normal, radius)) in circle2 {
            let mut s = Sketch::new("C2", Matrix4::IDENTITY);
            let id = s.add_two_point_circle(a, b).expect(name);
            let Some(SketchEntity::Curve(curve)) = s.entity_by_id(id) else {
                panic!("{name}: no curve");
            };
            let CurveGeometry::Circle(circle) = &curve.curve else {
                panic!("{name}: not a circle");
            };
            assert_eq!(pbits(circle.center()), centre, "circle2 {name} centre");
            assert_eq!(vbits(circle.normal()), normal, "circle2 {name} normal");
            assert_eq!(circle.radius().to_bits(), radius, "circle2 {name} radius");
        }
        for (name, [a, b, c], expected) in arc3 {
            let mut s = Sketch::new("A3", Matrix4::IDENTITY);
            let got = s.add_three_point_arc(PointArg::Raw(a), b, PointArg::Raw(c));
            let Some(([centre, normal, reference, start, end], [radius, start_angle, end_angle])) =
                expected
            else {
                let err = got.expect_err(name);
                assert_eq!(err, SketchError::InvalidArgument(""), "{name}");
                continue;
            };
            let id = got.expect(name);
            let Some(SketchEntity::Curve(curve)) = s.entity_by_id(id) else {
                panic!("{name}: no curve");
            };
            let CurveGeometry::Arc(arc) = &curve.curve else {
                panic!("{name}: not an arc");
            };
            assert_eq!(pbits(arc.center()), centre, "arc3 {name} centre");
            assert_eq!(vbits(arc.normal()), normal, "arc3 {name} normal");
            assert_eq!(
                vbits(arc.reference_vector()),
                reference,
                "arc3 {name} reference"
            );
            // The start and end are the arc's sketch points, as recorded.
            let point_at = |k: usize| match s.entity_by_id(curve.point_refs[k]) {
                Some(SketchEntity::Point(point)) => point.point,
                _ => panic!("{name}: point {k} missing"),
            };
            assert_eq!(pbits(point_at(1)), start, "arc3 {name} start");
            assert_eq!(pbits(point_at(2)), end, "arc3 {name} end");
            assert_eq!(arc.radius().to_bits(), radius, "arc3 {name} radius");
            assert_eq!(
                arc.start_angle().to_bits(),
                start_angle,
                "arc3 {name} start angle"
            );
            assert_eq!(
                arc.end_angle().to_bits(),
                end_angle,
                "arc3 {name} end angle"
            );
        }
    }
}

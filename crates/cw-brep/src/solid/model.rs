//! An operand of the engine: its edges by increasing parameter, its faces as sheets with
//! the sense each edge bounds them in, and where points lie against it.

use cw_geom::intersect::{CurveMeets, curve_meets_surface};
use cw_geom::{Curve3D, Line3D, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{BoundingBox3, Interval, Point2, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, Topology};

use super::sheet::{Edge, Place, Sheet, TOL, grown};
use crate::body::BRepBody;
use crate::error::BRepError;

/// One use of an edge by a face: the material lies on its left, run by increasing
/// parameter when `along`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Use {
    pub(super) edge: usize,
    pub(super) along: bool,
}

/// A trimmed face.
#[derive(Clone, Debug)]
pub(super) struct Face {
    pub(super) sheet: Sheet,
    /// The uses, in the order of the sheet's edges.
    pub(super) uses: Vec<Use>,
    /// Points where the face closes without an edge: a cone's apex.
    pub(super) poles: Vec<Point3>,
    pub(super) bounds: BoundingBox3,
    /// Whether the sheet's edge is used in both senses: a seam, no boundary.
    seams: Vec<bool>,
}

impl Face {
    pub(super) fn new(
        surface: Surface,
        flip: bool,
        uses: Vec<Use>,
        edges: &[Edge],
        poles: Vec<Point3>,
        bounds: BoundingBox3,
    ) -> Self {
        let seams = uses
            .iter()
            .map(|u| uses.iter().any(|o| o.edge == u.edge && o.along != u.along))
            .collect();
        let own = uses.iter().map(|u| edges[u.edge].clone()).collect();
        Self {
            sheet: Sheet::new(surface, flip, own),
            uses,
            poles,
            bounds,
            seams,
        }
    }

    /// Where a point of the face's surface lies; on an edge when within `band` of it.
    pub(super) fn locate(&self, p: Point3, band: f64) -> Result<Place, BRepError> {
        if let Some((k, t, _)) = self.sheet.on_edge(p, band)
            && !self.seams[k]
        {
            return Ok(Place::Boundary(k, t));
        }
        if self.seams.iter().all(|s| *s) {
            return Ok(Place::Inside);
        }
        let path = self
            .sheet
            .reach(p, None, &|k| !self.seams[k])
            .ok_or_else(|| {
                BRepError::internal("solid engine: a point could not be placed on a face")
            })?;
        let first = path
            .iter()
            .find(|c| !self.seams[c.edge])
            .ok_or_else(|| BRepError::internal("solid engine: a face without a boundary"))?;
        Ok(if first.from_left == self.uses[first.edge].along {
            Place::Inside
        } else {
            Place::Outside
        })
    }

    /// Where a line piece meets the face's untrimmed surface.
    pub(super) fn meets(&self, line: &Curve3D, tolerance: f64) -> CurveMeets {
        if let (Surface::Plane(plane), Curve3D::Line(l)) = (&self.sheet.surface, line) {
            let (a, b) = (l.start_point(), l.end_point());
            let n = plane.unit_normal();
            let (h, k) = ((a - plane.origin()).dot(n), (b - plane.origin()).dot(n));
            return if h.abs() <= tolerance && k.abs() <= tolerance {
                CurveMeets::Along
            } else if (h < 0.0) == (k < 0.0) {
                CurveMeets::At(Vec::new())
            } else {
                CurveMeets::At(vec![h / (h - k)])
            };
        }
        // Along a cylinder's axis the line keeps its distance from it.
        let axis = match &self.sheet.surface {
            Surface::Cylinder(c) => Some(c.axis()),
            Surface::EllipticalCylinder(c) => Some(c.axis()),
            _ => None,
        };
        if let (Some(axis), Curve3D::Line(l)) = (axis, line)
            && let Some(off) = self.sheet.surface.offset_of(l.start_point())
        {
            // No more than this far does it drift sideways.
            let drift = (l.end_point() - l.start_point())
                .cross(axis.normalized())
                .length();
            if off.distance.abs() > tolerance + 1e3 * drift {
                return CurveMeets::At(Vec::new());
            }
        }
        curve_meets_surface(
            line,
            Interval::new(0.0, 1.0),
            &self.sheet.surface,
            tolerance,
        )
    }

    /// The box the face lies in: its edges, and the points of a round surface farthest along
    /// each axis that lie on the face. A straight-ruled face reaches no farther than its
    /// edges, a spline no farther than its control points.
    pub(super) fn extent(&self) -> Result<BoundingBox3, BRepError> {
        let mut out = BoundingBox3::EMPTY;
        for e in &self.sheet.edges {
            out.combine(&e.bounds);
        }
        for &p in &self.poles {
            out.expand(p);
        }
        if let Surface::Nurbs(n) = &self.sheet.surface {
            for &p in n.control_points() {
                out.expand(p);
            }
        }
        for d in [Vector3::X, Vector3::Y, Vector3::Z] {
            for d in [d, -d] {
                let p = match &self.sheet.surface {
                    Surface::Sphere(s) => Some(s.origin() + d * s.radius()),
                    Surface::Torus(t) => crate::extent::torus_extreme(t, d),
                    _ => None,
                };
                if let Some(p) = p
                    && !out.contains(p)
                    && self.locate(p, TOL)? != Place::Outside
                {
                    out.expand(p);
                }
            }
        }
        if out.is_empty() {
            return Err(BRepError::internal("solid engine: a face has no extent"));
        }
        Ok(grown(&out, TOL))
    }

    /// Whether `p` is within the tolerance of the face's surface.
    pub(super) fn on_surface(&self, p: Point3) -> bool {
        on(&self.sheet.surface, p)
    }
}

/// Whether `p` is within the tolerance of a surface (and of its patch).
pub(super) fn on(s: &Surface, p: Point3) -> bool {
    match s.offset_of(p) {
        Some(o) => o.distance.abs() <= TOL && o.beyond <= TOL,
        None => s.distance_to(p) <= TOL,
    }
}

/// An operand.
#[derive(Clone, Debug)]
pub(super) struct Solid {
    pub(super) edges: Vec<Edge>,
    /// The topology slot of each edge.
    pub(super) slots: Vec<EdgeId>,
    pub(super) faces: Vec<Face>,
    /// Whether it bounds a volume.
    pub(super) closed: bool,
}

impl Solid {
    pub(super) fn of(body: &BRepBody) -> Result<Self, BRepError> {
        let bad = |what: &str| BRepError::internal(format!("solid engine: {what}"));
        let topo = body.topology();
        let mut edges = Vec::new();
        let mut slots = Vec::new();
        let mut index = vec![usize::MAX; topo.parts().edges.len()];
        for (slot, e) in topo.parts().edges.iter().enumerate() {
            let (Some(curve), Some(range)) = (&e.curve, e.parameter_range()) else {
                continue;
            };
            index[slot] = edges.len();
            edges.push(
                Edge::new(curve.clone(), range).ok_or_else(|| bad("an edge does not evaluate"))?,
            );
            slots.push(EdgeId::new(slot as u32));
        }
        let mut faces = Vec::new();
        for slot in 0..topo.parts().faces.len() {
            let id = FaceId::new(slot as u32);
            let mut face = face_of(topo, id, body.slot_is_param_reversed(id), &edges, &|e| {
                index[e.index() as usize]
            })?;
            face.bounds = face.extent()?;
            faces.push(face);
        }
        let closed = !faces.is_empty() && topo.parts().shells.iter().all(|s| s.closed);
        Ok(Self {
            edges,
            slots,
            faces,
            closed,
        })
    }

    /// Whether a point off the faces lies in the volume bounded by `faces`: the nearest of
    /// them along a ray faces the ray from inside and against it from outside.
    pub(super) fn holds(&self, p: Point3, faces: &[usize]) -> Result<bool, BRepError> {
        let Some(bounds) = faces
            .iter()
            .map(|&f| self.faces[f].bounds)
            .reduce(|mut a, b| {
                a.combine(&b);
                a
            })
        else {
            return Ok(false);
        };
        if !bounds.contains(p) {
            return Ok(false);
        }
        let reach = 2.0 * bounds.size().length() + 1.0;
        for d in RAYS {
            match self.look(p, d.normalized(), reach, faces)? {
                Look::Unclear => {}
                Look::Leaves => return Ok(true),
                Look::Enters | Look::Misses => return Ok(false),
            }
        }
        Err(BRepError::internal(
            "solid engine: a point could not be placed against a solid",
        ))
    }

    /// How a ray first meets `faces`.
    pub(super) fn look(
        &self,
        p: Point3,
        d: Vector3,
        reach: f64,
        faces: &[usize],
    ) -> Result<Look, BRepError> {
        let ray = Curve3D::Line(Line3D::create(p, p + d * reach)?);
        let along = BoundingBox3::new(p, p + d * reach);
        let mut hits: Vec<(f64, usize)> = Vec::new();
        for &f in faces {
            let face = &self.faces[f];
            if !face.bounds.intersects(&along) {
                continue;
            }
            match face.meets(&ray, 1e-9) {
                CurveMeets::Along => return Ok(Look::Unclear),
                CurveMeets::At(ts) => hits.extend(ts.into_iter().map(|t| (t, f))),
            }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (t, f) in hits {
            let face = &self.faces[f];
            let q = p + d * (reach * t);
            if !face.bounds.contains(q) {
                continue;
            }
            if face
                .sheet
                .apex()
                .is_some_and(|tip| tip.distance_to(q) <= 10.0 * TOL)
            {
                return Ok(Look::Unclear);
            }
            match face.locate(q, 10.0 * TOL)? {
                Place::Outside => {}
                Place::Boundary(..) => return Ok(Look::Unclear),
                Place::Inside => {
                    let s = face.sheet.normal(q).dot(d);
                    return Ok(if s.abs() <= 1e-4 {
                        Look::Unclear
                    } else if s > 0.0 {
                        Look::Leaves
                    } else {
                        Look::Enters
                    });
                }
            }
        }
        Ok(Look::Misses)
    }
}

/// A face of a topology, its box left empty. `index` gives each edge's place in `edges`.
fn face_of(
    topo: &Topology,
    id: FaceId,
    flip: bool,
    edges: &[Edge],
    index: &dyn Fn(EdgeId) -> usize,
) -> Result<Face, BRepError> {
    let bad = |what: &str| BRepError::internal(format!("solid engine: {what}"));
    let mut uses = Vec::new();
    let mut poles = Vec::new();
    for &l in topo.face_loops(id) {
        for &c in topo.loop_coedges(l) {
            let c = topo.coedge(c).ok_or_else(|| bad("a co-edge is missing"))?;
            let e = topo.edge(c.edge).ok_or_else(|| bad("an edge is missing"))?;
            if e.curve.is_none() {
                let v = topo
                    .vertex(e.start)
                    .ok_or_else(|| bad("a vertex is missing"))?;
                poles.push(v.point);
                continue;
            }
            uses.push(Use {
                edge: index(c.edge),
                along: c.forward != e.reversed,
            });
        }
    }
    let surface = topo
        .face(id)
        .ok_or_else(|| bad("a face is missing"))?
        .surface
        .clone();
    Ok(Face::new(
        surface,
        flip,
        uses,
        edges,
        poles,
        BoundingBox3::EMPTY,
    ))
}

/// Those of `points` of a face's surface that lie on the face, its boundary included;
/// `None` when one cannot be placed.
pub(crate) fn points_on_face(
    topo: &Topology,
    id: FaceId,
    flip: bool,
    points: &[Point3],
) -> Option<Vec<Point3>> {
    let slots = topo.face_edges(id);
    let mut edges = Vec::new();
    let mut index = vec![usize::MAX; slots.len()];
    for (k, &slot) in slots.iter().enumerate() {
        let e = topo.edge(slot)?;
        if let Some(curve) = &e.curve {
            index[k] = edges.len();
            edges.push(Edge::new(curve.clone(), e.parameter_range()?)?);
        }
    }
    let place = |e: EdgeId| {
        slots
            .iter()
            .position(|&s| s == e)
            .map_or(usize::MAX, |k| index[k])
    };
    let face = face_of(topo, id, flip, &edges, &place).ok()?;
    let mut out = Vec::new();
    for &p in points {
        if face.locate(p, TOL).ok()? != Place::Outside {
            out.push(p);
        }
    }
    Some(out)
}

/// How a ray first meets a set of faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Look {
    /// At an edge or a grazing touch: another direction decides.
    Unclear,
    Misses,
    /// Through a face from its inner side.
    Leaves,
    /// Through a face from its outer side.
    Enters,
}

/// Ray directions, none along an axis or a common slope.
pub(super) const RAYS: [Vector3; 10] = [
    Vector3::new(0.317, 0.211, 0.925),
    Vector3::new(-0.741, 0.392, -0.545),
    Vector3::new(0.158, -0.927, 0.340),
    Vector3::new(0.873, 0.461, -0.163),
    Vector3::new(-0.287, -0.359, -0.888),
    Vector3::new(-0.561, 0.813, 0.157),
    Vector3::new(0.643, -0.577, 0.504),
    Vector3::new(-0.931, -0.173, 0.321),
    Vector3::new(0.419, 0.739, 0.528),
    Vector3::new(0.071, -0.443, -0.894),
];

/// Whether two surfaces are one within the tolerance over `region`, and whether their
/// normals agree there.
pub(super) fn same_surface(a: &Surface, b: &Surface, region: &BoundingBox3) -> Option<bool> {
    let size = region.size().length().max(TOL);
    let agree = |p: Point3| -> Option<bool> {
        let (m, n) = (a.normal_at_point(p).ok()?, b.normal_at_point(p).ok()?);
        Some(m.dot(n) > 0.0)
    };
    // Two axes that stay together over the region.
    let axes = |o1: Point3, d1: Vector3, o2: Point3, d2: Vector3| {
        let (d1, d2) = (d1.normalized(), d2.normalized());
        let c = region.center();
        let foot = |o: Point3, d: Vector3| o + d * (c - o).dot(d);
        d1.cross(d2).length() * size <= TOL && foot(o1, d1).distance_to(foot(o2, d2)) <= TOL
    };
    match (a, b) {
        (Surface::Plane(p), Surface::Plane(q)) => {
            let (m, n) = (p.unit_normal(), q.unit_normal());
            let c = region.center();
            let foot = c - m * (c - p.origin()).dot(m);
            (m.cross(n).length() * size <= TOL && q.distance_to(foot) <= TOL)
                .then_some(m.dot(n) > 0.0)
        }
        (Surface::Sphere(p), Surface::Sphere(q)) => (p.origin().distance_to(q.origin()) <= TOL
            && (p.radius() - q.radius()).abs() <= TOL)
            .then_some(true),
        (Surface::Cylinder(p), Surface::Cylinder(q)) => ((p.radius() - q.radius()).abs() <= TOL
            && axes(p.origin(), p.axis(), q.origin(), q.axis()))
        .then(|| p.is_inward() == q.is_inward()),
        (Surface::Torus(p), Surface::Torus(q)) => (p.origin().distance_to(q.origin()) <= TOL
            && p.axis().normalized().cross(q.axis().normalized()).length() * p.major_radius()
                <= TOL
            && (p.major_radius() - q.major_radius()).abs() <= TOL
            && (p.minor_radius() - q.minor_radius()).abs() <= TOL)
            .then_some(true),
        _ if std::mem::discriminant(a) != std::mem::discriminant(b) => None,
        _ => {
            // Cones, elliptical surfaces and splines: points of one over the region, on the
            // other with the same tangent plane.
            let (u, v) = (a.u_range(), a.v_range());
            let u = if u.is_bounded() {
                u
            } else {
                let (o, h) = (a.parameter_at_point(region.center()).ok()?.x, 0.5 * size);
                let step = a.evaluate(Point2::new(o, 0.0), 1).ok()?.du.length();
                Interval::new((o - h / step).max(u.start), (o + h / step).min(u.end))
            };
            let mut seen = 0;
            let mut sense = None;
            for i in 0..=16 {
                for j in 0..=16 {
                    let uv = Point2::new(
                        u.start + u.length() * f64::from(i) / 16.0,
                        v.start + v.length() * f64::from(j) / 16.0,
                    );
                    let p = a.point_at(uv).ok()?;
                    if !region.contains(p) {
                        continue;
                    }
                    let Some(o) = b.offset_of(p) else { continue };
                    let n = a.normal_at_parameter(uv).ok()?;
                    if o.beyond > TOL {
                        continue;
                    }
                    if o.distance.abs() > TOL || n.cross(o.normal).length() > 1e-5 {
                        return None;
                    }
                    seen += 1;
                    sense = sense.or_else(|| agree(p));
                }
            }
            if seen < 3 { None } else { sense }
        }
    }
}

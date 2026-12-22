//! The IGES writer: solids as manifold solid B-Rep objects (186 over shells 514, faces
//! 510, loops 508, edge lists 504 and vertex lists 502, one edge and vertex list per
//! body) or as grouped surfaces or wireframe, sheets as one bounded (143) or trimmed
//! (144) surface per face, free curves and points, geometric sets as groups (402 form
//! 7), assemblies as subfigure definitions (308) placed by instances (408), names as
//! name properties (406 form 15) and colours as colour definitions (314).

use std::collections::{HashMap, HashSet};

use cw_geom::{Curve3D, Surface};
use cw_math::{Matrix4, Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface};

use super::file::{Colour, Entity, Global, IgesFile, Param};
use crate::atf::model::{AtfData, NodeId, RenderStyle, Universe};
use crate::atf::processor::EventManager;
use crate::error::Result;
use crate::formats::exchange::{XBody, XEdge, XFace, from_body, surface_as_nurbs, trim_curve};
use crate::options::IgesConsumerOptions;
use crate::units::AtfUnit;

/// The IGES unit flag and unit name of a length unit (`None` for units IGES has no
/// flag for).
#[must_use]
pub fn unit_flag(unit: AtfUnit) -> Option<(i64, &'static str)> {
    Some(match unit {
        AtfUnit::Inch => (1, "IN"),
        AtfUnit::Millimeter => (2, "MM"),
        AtfUnit::Foot => (4, "FT"),
        AtfUnit::Mile => (5, "MI"),
        AtfUnit::Meter => (6, "M"),
        AtfUnit::Kilometer => (7, "KM"),
        AtfUnit::Mil => (8, "MIL"),
        AtfUnit::Micrometer => (9, "UM"),
        AtfUnit::Centimeter => (10, "CM"),
        AtfUnit::Microinch => (11, "UIN"),
        _ => return None,
    })
}

const PHYSICALLY_DEPENDENT: u8 = 1;
const LOGICALLY_DEPENDENT: u8 = 2;

struct W<'a> {
    f: IgesFile,
    /// Centimetres to the file unit.
    s: f64,
    names: HashMap<String, usize>,
    colours: HashMap<(String, [u8; 4]), usize>,
    options: &'a IgesConsumerOptions,
    events: &'a mut EventManager,
}

/// What one node wrote: the top entities it made (for groups and subfigures).
type Written = Vec<usize>;

fn reals(v: &[f64]) -> Vec<Param> {
    v.iter().map(|x| Param::Real(*x)).collect()
}

impl W<'_> {
    fn add(&mut self, e: Entity) -> usize {
        self.f.entities.push(e);
        self.f.entities.len() - 1
    }

    fn dependent(&mut self, e: Entity) -> usize {
        let i = self.add(e);
        self.f.entities[i].status.subordinate = PHYSICALLY_DEPENDENT;
        i
    }

    fn pt(&self, p: Point3) -> [f64; 3] {
        [p.x * self.s, p.y * self.s, p.z * self.s]
    }

    /// The name property of a name, made once per distinct name.
    fn name(&mut self, name: &str) -> Option<usize> {
        if name.is_empty() {
            return None;
        }
        if let Some(&n) = self.names.get(name) {
            return Some(n);
        }
        let n = self.add(Entity::new(
            406,
            15,
            vec![Param::Int(1), Param::Str(name.to_string())],
        ));
        self.names.insert(name.to_string(), n);
        Some(n)
    }

    fn named(&mut self, e: usize, name: &str) {
        if let Some(n) = self.name(name) {
            self.f.entities[e].properties.push(n);
        }
    }

    /// The colour definition of a style, made once per style.
    fn colour(&mut self, name: &str, s: &RenderStyle) -> usize {
        let c = s.color;
        let key = (name.to_string(), [c.r, c.g, c.b, c.a]);
        if let Some(&e) = self.colours.get(&key) {
            return e;
        }
        let pct = |v: u8| f64::from(v) / 255.0 * 100.0;
        let e = self.add(Entity::new(
            314,
            0,
            vec![
                Param::Real(pct(c.r)),
                Param::Real(pct(c.g)),
                Param::Real(pct(c.b)),
                Param::Str(name.to_string()),
            ],
        ));
        self.colours.insert(key, e);
        e
    }

    /// A transformation matrix (124) from a 4x4 matrix (translation in the file unit).
    fn matrix(&mut self, m: &Matrix4) -> usize {
        let mut p = Vec::new();
        for row in 0..3 {
            for col in 0..3 {
                p.push(Param::Real(m.m[row][col]));
            }
            p.push(Param::Real(m.m[row][3] * self.s));
        }
        self.add(Entity::new(124, 0, p))
    }

    /// A local frame (origin, x, y, z) as a 124 placing ZT-plane geometry.
    fn frame(&mut self, o: Point3, x: Vector3, z: Vector3) -> usize {
        let x = x.normalized();
        let z = z.normalized();
        let y = z.cross(x);
        let mut m = Matrix4::IDENTITY;
        for (col, v) in [x, y, z].iter().enumerate() {
            m.m[0][col] = v.x;
            m.m[1][col] = v.y;
            m.m[2][col] = v.z;
        }
        m.m[0][3] = o.x;
        m.m[1][3] = o.y;
        m.m[2][3] = o.z;
        self.matrix(&m)
    }

    fn line(&mut self, a: Point3, b: Point3) -> Entity {
        let mut p = self.pt(a).to_vec();
        p.extend(self.pt(b));
        Entity::new(110, 0, reals(&p))
    }

    /// A circular arc (100) from `a` to `b` counter-clockwise about `n` (a full circle
    /// when they coincide), in its own plane placed by a 124.
    fn arc(&mut self, c: Point3, n: Vector3, a: Point3, b: Point3, full: bool) -> Entity {
        let x = (a - c).normalized();
        let t = self.frame(c, x, n);
        let y = n.normalized().cross(x);
        let r = a.distance_to(c) * self.s;
        let (bx, by) = if full {
            (r, 0.0)
        } else {
            ((b - c).dot(x) * self.s, (b - c).dot(y) * self.s)
        };
        let mut e = Entity::new(100, 0, reals(&[0.0, 0.0, 0.0, r, 0.0, bx, by]));
        e.transform = Some(t);
        e
    }

    /// An elliptical arc (104 form 1) from `a` to `b` in the ellipse's plane.
    #[allow(clippy::too_many_arguments)]
    fn ellipse(
        &mut self,
        c: Point3,
        n: Vector3,
        major: Vector3,
        ra: f64,
        rb: f64,
        a: Point3,
        b: Point3,
    ) -> Entity {
        let t = self.frame(c, major, n);
        let x = major.normalized();
        let y = n.normalized().cross(x);
        let (ra, rb) = (ra * self.s, rb * self.s);
        let local = |p: Point3| ((p - c).dot(x) * self.s, (p - c).dot(y) * self.s);
        let (ax, ay) = local(a);
        let (bx, by) = local(b);
        let mut e = Entity::new(
            104,
            1,
            reals(&[
                rb * rb,
                0.0,
                ra * ra,
                0.0,
                0.0,
                -ra * ra * rb * rb,
                0.0,
                ax,
                ay,
                bx,
                by,
            ]),
        );
        e.transform = Some(t);
        e
    }

    /// A rational B-spline curve (126).
    fn nurbs_curve(&self, n: &NurbsCurve3) -> Entity {
        let periodic = n.is_periodic();
        let n = if periodic { n.to_clamped() } else { n.clone() };
        let cps = n.control_points();
        let k = cps.len() - 1;
        let rational = n.is_rational();
        let mut p = vec![
            Param::Int(k as i64),
            Param::Int(n.degree() as i64),
            Param::Int(0),
            Param::Int(i64::from(n.is_closed())),
            Param::Int(i64::from(!rational)),
            Param::Int(i64::from(periodic)),
        ];
        p.extend(reals(n.knots()));
        match n.weights() {
            Some(w) => p.extend(reals(w)),
            None => p.extend(reals(&vec![1.0; cps.len()])),
        }
        for c in cps {
            p.extend(reals(&self.pt(*c)));
        }
        let r = n.parameter_range();
        p.extend(reals(&[r.start, r.end, 0.0, 0.0, 0.0]));
        Entity::new(126, 0, p)
    }

    /// A rational B-spline surface (128).
    fn nurbs_surface(&self, n: &NurbsSurface) -> Entity {
        let (cu, cv) = (n.control_point_count_u(), n.control_point_count_v());
        let rational = n.is_rational();
        let mut p = vec![
            Param::Int(cu as i64 - 1),
            Param::Int(cv as i64 - 1),
            Param::Int(n.degree_u() as i64),
            Param::Int(n.degree_v() as i64),
            Param::Int(i64::from(n.is_closed_u())),
            Param::Int(i64::from(n.is_closed_v())),
            Param::Int(i64::from(!rational)),
            Param::Int(i64::from(n.is_periodic_u())),
            Param::Int(i64::from(n.is_periodic_v())),
        ];
        p.extend(reals(n.knots_u()));
        p.extend(reals(n.knots_v()));
        let w = n.weights();
        for j in 0..cv {
            for i in 0..cu {
                p.push(Param::Real(w.map_or(1.0, |w| w[i * cv + j])));
            }
        }
        for j in 0..cv {
            for i in 0..cu {
                p.extend(reals(&self.pt(n.control_point(i, j))));
            }
        }
        let (ur, vr) = (n.u_range(), n.v_range());
        p.extend(reals(&[ur.start, ur.end, vr.start, vr.end]));
        Entity::new(128, 0, p)
    }

    /// The model curve of an edge, trimmed to its vertices.
    fn edge_curve(&mut self, x: &XBody, e: &XEdge) -> Option<Entity> {
        let (a, b) = (x.vertices[e.start], x.vertices[e.end]);
        let closed = e.start == e.end;
        Some(match &e.curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => self.line(a, b),
            Curve3D::Circle(c) => self.arc(c.center(), c.normal(), a, b, closed),
            Curve3D::Arc(c) => self.arc(c.center(), c.normal(), a, b, closed),
            Curve3D::Ellipse(el) => self.ellipse(
                el.center(),
                el.normal(),
                el.major_axis(),
                el.major_radius(),
                el.minor_radius(),
                a,
                b,
            ),
            Curve3D::EllipticalArc(el) => self.ellipse(
                el.center(),
                el.normal(),
                el.major_axis(),
                el.major_radius(),
                el.minor_radius(),
                a,
                b,
            ),
            other => {
                let t = trim_curve(other, a, b, closed).ok()?;
                let n = t.as_nurbs_curve().ok()?;
                self.nurbs_curve(&n)
            }
        })
    }

    /// A free curve (a sketch or wireframe curve) as written alone.
    fn free_curve(&mut self, c: &Curve3D) -> Option<Entity> {
        Some(match c {
            Curve3D::Line(l) => self.line(l.start_point(), l.end_point()),
            Curve3D::InfiniteLine(_) => {
                self.events
                    .warning("an unbounded line has no IGES form and is not written");
                return None;
            }
            Curve3D::Circle(k) => {
                let a = k.center() + k.reference_vector() * k.radius();
                self.arc(k.center(), k.normal(), a, a, true)
            }
            Curve3D::Arc(k) => self.arc(
                k.center(),
                k.normal(),
                k.start_point(),
                k.end_point(),
                false,
            ),
            Curve3D::Ellipse(el) => {
                let a = el.center() + el.major_axis().normalized() * el.major_radius();
                self.ellipse(
                    el.center(),
                    el.normal(),
                    el.major_axis(),
                    el.major_radius(),
                    el.minor_radius(),
                    a,
                    a,
                )
            }
            Curve3D::EllipticalArc(el) => {
                let pt = |t: f64| {
                    let x = el.major_axis().normalized();
                    let y = el.normal().normalized().cross(x);
                    el.center()
                        + x * (el.major_radius() * t.cos())
                        + y * (el.minor_radius() * t.sin())
                };
                self.ellipse(
                    el.center(),
                    el.normal(),
                    el.major_axis(),
                    el.major_radius(),
                    el.minor_radius(),
                    pt(el.start_angle()),
                    pt(el.end_angle()),
                )
            }
            other => self.nurbs_curve(&other.as_nurbs_curve().ok()?),
        })
    }

    /// The surface entity of a face: a NURBS surface (128) covering the face.
    fn face_surface(&mut self, x: &XBody, f: &XFace) -> Option<usize> {
        let pts = x.face_points(f);
        let n = match &f.surface {
            Surface::Plane(pl) => {
                let (o, nrm) = pl.get_data();
                let u = nrm.arbitrary_perpendicular().normalized();
                let v = nrm.normalized().cross(u);
                let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
                for p in &pts {
                    let d = *p - o;
                    let (a, b) = (d.dot(u), d.dot(v));
                    lo = (lo.0.min(a), lo.1.min(b));
                    hi = (hi.0.max(a), hi.1.max(b));
                }
                if pts.is_empty() {
                    lo = (-1.0, -1.0);
                    hi = (1.0, 1.0);
                }
                let pad = ((hi.0 - lo.0).max(hi.1 - lo.1) * 0.01).max(1e-6);
                let (u0, u1, v0, v1) = (lo.0 - pad, hi.0 + pad, lo.1 - pad, hi.1 + pad);
                let corner = |a: f64, b: f64| o + u * a + v * b;
                let cps = [
                    corner(u0, v0),
                    corner(u0, v1),
                    corner(u1, v0),
                    corner(u1, v1),
                ];
                let props = cw_nurbs::NurbsSurfaceProperties::NONE;
                NurbsSurface::create(
                    1,
                    1,
                    2,
                    2,
                    &cps,
                    &[0.0, 0.0, 1.0, 1.0],
                    &[0.0, 0.0, 1.0, 1.0],
                    &[],
                    props,
                    props,
                )
                .ok()?
            }
            s => surface_as_nurbs(s, &pts, !f.same_sense).ok()?,
        };
        let e = self.nurbs_surface(&n);
        Some(self.dependent(e))
    }

    /// A manifold solid B-Rep object per lump, sharing one vertex and edge list.
    fn solid(&mut self, x: &XBody, colour: Colour, face_colours: &[Colour]) -> Written {
        let mut vl = vec![Param::Int(x.vertices.len() as i64)];
        for v in &x.vertices {
            vl.extend(reals(&self.pt(*v)));
        }
        let vlist = self.dependent(Entity::new(502, 1, vl));
        let mut edge_rows = Vec::new();
        let mut edge_index: HashMap<usize, usize> = HashMap::new();
        for (k, e) in x.edges.iter().enumerate() {
            if e.degenerate {
                continue;
            }
            let Some(c) = self.edge_curve(x, e) else {
                self.events.warning("an edge curve could not be written");
                continue;
            };
            let ci = self.dependent(c);
            edge_index.insert(k, edge_rows.len() + 1);
            edge_rows.push([
                Param::Ptr(ci),
                Param::Ptr(vlist),
                Param::Int(e.start as i64 + 1),
                Param::Ptr(vlist),
                Param::Int(e.end as i64 + 1),
            ]);
        }
        let mut el = vec![Param::Int(edge_rows.len() as i64)];
        for row in edge_rows {
            el.extend(row);
        }
        let elist = self.dependent(Entity::new(504, 1, el));
        let mut out = Vec::new();
        let mut face_no = 0;
        for lump in &x.lumps {
            let mut shells = Vec::new();
            for shell in lump {
                let mut faces = Vec::new();
                for f in &shell.faces {
                    let fc = face_colours.get(face_no).copied().unwrap_or(colour);
                    face_no += 1;
                    let Some(surf) = self.face_surface(x, f) else {
                        self.events.warning("a face surface could not be written");
                        continue;
                    };
                    let mut loops = Vec::new();
                    for lp in &f.loops {
                        let mut lpar = vec![Param::Int(lp.len() as i64)];
                        for c in lp {
                            let e = &x.edges[c.edge];
                            if e.degenerate {
                                // A pole: a vertex-type entry.
                                lpar.extend([
                                    Param::Int(1),
                                    Param::Ptr(vlist),
                                    Param::Int(e.start as i64 + 1),
                                    Param::Int(1),
                                    Param::Int(0),
                                ]);
                            } else if let Some(&ix) = edge_index.get(&c.edge) {
                                lpar.extend([
                                    Param::Int(0),
                                    Param::Ptr(elist),
                                    Param::Int(ix as i64),
                                    Param::Int(i64::from(c.forward)),
                                    Param::Int(0),
                                ]);
                            }
                        }
                        loops.push(self.dependent(Entity::new(508, 1, lpar)));
                    }
                    let mut fp = vec![
                        Param::Ptr(surf),
                        Param::Int(loops.len() as i64),
                        Param::Int(i64::from(!loops.is_empty())),
                    ];
                    fp.extend(loops.iter().map(|l| Param::Ptr(*l)));
                    let fe = self.dependent(Entity::new(510, 1, fp));
                    self.f.entities[fe].colour = fc;
                    faces.push(fe);
                }
                let mut sp = vec![Param::Int(faces.len() as i64)];
                for fe in &faces {
                    sp.extend([Param::Ptr(*fe), Param::Int(1)]);
                }
                let form = if shell.closed { 1 } else { 2 };
                shells.push(self.dependent(Entity::new(514, form, sp)));
            }
            let Some((&outer, voids)) = shells.split_first() else {
                continue;
            };
            let mut mp = vec![
                Param::Ptr(outer),
                Param::Int(1),
                Param::Int(voids.len() as i64),
            ];
            for v in voids {
                mp.extend([Param::Ptr(*v), Param::Int(1)]);
            }
            let m = self.add(Entity::new(186, 0, mp));
            self.f.entities[m].colour = colour;
            out.push(m);
        }
        out
    }

    /// One boundary curve of a loop: the edge curves of the loop in loop order.
    fn loop_curves(
        &mut self,
        x: &XBody,
        lp: &[crate::formats::exchange::XCoedge],
    ) -> Vec<(usize, bool)> {
        let mut out = Vec::new();
        for c in lp {
            let e = &x.edges[c.edge];
            if e.degenerate {
                continue;
            }
            if let Some(ent) = self.edge_curve(x, e) {
                out.push((self.dependent(ent), c.forward));
            }
        }
        out
    }

    /// Each face as its own bounded (143) or trimmed (144) surface.
    fn surfaces(&mut self, x: &XBody, colour: Colour, face_colours: &[Colour]) -> Written {
        let trimmed = self.options.surface_output_type == 1;
        let mut out = Vec::new();
        let faces: Vec<&XFace> = x.lumps.iter().flatten().flat_map(|s| &s.faces).collect();
        for (k, f) in faces.into_iter().enumerate() {
            let fc = face_colours.get(k).copied().unwrap_or(colour);
            let Some(surf) = self.face_surface(x, f) else {
                self.events.warning("a face surface could not be written");
                continue;
            };
            let e = if trimmed {
                let mut bounds = Vec::new();
                for lp in &f.loops {
                    let curves = self.loop_curves(x, lp);
                    if curves.is_empty() {
                        continue;
                    }
                    let model = if curves.len() == 1 && curves[0].1 {
                        curves[0].0
                    } else {
                        let mut cp = vec![Param::Int(curves.len() as i64)];
                        cp.extend(curves.iter().map(|(c, _)| Param::Ptr(*c)));
                        self.dependent(Entity::new(102, 0, cp))
                    };
                    bounds.push(self.dependent(Entity::new(
                        142,
                        0,
                        vec![
                            Param::Int(0),
                            Param::Ptr(surf),
                            Param::Int(0),
                            Param::Ptr(model),
                            Param::Int(2),
                        ],
                    )));
                }
                let mut tp = vec![Param::Ptr(surf)];
                match bounds.split_first() {
                    Some((outer, inner)) => {
                        tp.extend([
                            Param::Int(1),
                            Param::Int(inner.len() as i64),
                            Param::Ptr(*outer),
                        ]);
                        tp.extend(inner.iter().map(|b| Param::Ptr(*b)));
                    }
                    None => tp.extend([Param::Int(0), Param::Int(0), Param::Int(0)]),
                }
                Entity::new(144, 0, tp)
            } else {
                let mut bounds = Vec::new();
                for lp in &f.loops {
                    let curves = self.loop_curves(x, lp);
                    if curves.is_empty() {
                        continue;
                    }
                    let mut bp = vec![
                        Param::Int(0),
                        Param::Int(0),
                        Param::Ptr(surf),
                        Param::Int(curves.len() as i64),
                    ];
                    for (c, fwd) in curves {
                        bp.extend([
                            Param::Ptr(c),
                            Param::Int(if fwd { 1 } else { 2 }),
                            Param::Int(0),
                        ]);
                    }
                    bounds.push(self.dependent(Entity::new(141, 0, bp)));
                }
                let mut bp = vec![
                    Param::Int(0),
                    Param::Ptr(surf),
                    Param::Int(bounds.len() as i64),
                ];
                bp.extend(bounds.iter().map(|b| Param::Ptr(*b)));
                Entity::new(143, 0, bp)
            };
            let i = self.add(e);
            self.f.entities[i].colour = fc;
            out.push(i);
        }
        out
    }

    /// The edges of a body as free curves.
    fn wireframe(&mut self, x: &XBody, colour: Colour) -> Written {
        let mut out = Vec::new();
        for e in &x.edges {
            if e.degenerate {
                continue;
            }
            if let Some(c) = self.edge_curve(x, e) {
                let i = self.add(c);
                self.f.entities[i].colour = colour;
                out.push(i);
            }
        }
        out
    }
}

struct Ctx<'u> {
    u: &'u Universe,
    admitted: Option<&'u HashSet<NodeId>>,
    subfigures: HashMap<NodeId, usize>,
    depth: HashMap<NodeId, i64>,
}

impl Ctx<'_> {
    fn writes(&self, id: NodeId) -> bool {
        match self.admitted {
            Some(a) => a.contains(&id),
            None => self.u.node(id).visible,
        }
    }

    fn style(&self, id: Option<NodeId>) -> Option<(String, RenderStyle)> {
        let s = id?;
        match &self.u.node(s).data {
            AtfData::RenderStyle(rs) => Some((self.u.node(s).name.clone(), rs.clone())),
            _ => None,
        }
    }
}

/// Writes the content of a container; returns the entities made at its top.
fn content(w: &mut W<'_>, c: &mut Ctx<'_>, id: NodeId) -> Result<(Written, i64)> {
    let node = c.u.node(id);
    let mut top = Vec::new();
    let mut depth = 0;
    let mut stack: Vec<NodeId> = node.data.children().iter().rev().copied().collect();
    while let Some(ch) = stack.pop() {
        let child = c.u.node(ch);
        let hidden = !child.visible;
        let mut made: Written = Vec::new();
        match &child.data {
            AtfData::Instance { target, transform } => {
                let (sub, d) = subfigure(w, c, *target)?;
                depth = depth.max(d + 1);
                let t = w.matrix(transform);
                let mut e = Entity::new(
                    408,
                    0,
                    vec![
                        Param::Ptr(sub),
                        Param::Real(0.0),
                        Param::Real(0.0),
                        Param::Real(0.0),
                        Param::Real(1.0),
                    ],
                );
                e.transform = Some(t);
                let i = w.add(e);
                w.named(i, &child.name);
                made.push(i);
            }
            AtfData::Brep { body, solid } => {
                if !c.writes(ch) {
                    continue;
                }
                let x = from_body(body)?;
                let colour = match c.style(child.style) {
                    Some((n, s)) => Colour::Entity(w.colour(&n, &s)),
                    None => Colour::Unset,
                };
                // Face colours in face-walk order (a face style wins over the body's).
                let walk = crate::formats::exchange::face_walk(body);
                let face_colours: Vec<Colour> = walk
                    .iter()
                    .map(|f| {
                        child
                            .face_styles
                            .iter()
                            .find(|(fid, _)| fid == f)
                            .and_then(|(_, s)| c.style(Some(*s)))
                            .map_or(colour, |(n, s)| Colour::Entity(w.colour(&n, &s)))
                    })
                    .collect();
                let kind = if *solid && x.is_solid() {
                    w.options.solid_output_type
                } else {
                    // Sheets: 0 surfaces, 1 shell/face B-Rep, 2 wireframe.
                    match w.options.sheet_output_type {
                        1 => 1,
                        2 => 2,
                        _ => 0,
                    }
                };
                let wire = kind == 2 || w.options.surface_output_type == 2;
                made = if wire {
                    w.wireframe(&x, colour)
                } else if kind == 1 {
                    w.solid(&x, colour, &face_colours)
                } else {
                    let faces = w.surfaces(&x, colour, &face_colours);
                    if *solid && x.is_solid() {
                        // Solids as surfaces go in one unordered group.
                        for &f in &faces {
                            w.f.entities[f].status.subordinate = LOGICALLY_DEPENDENT;
                        }
                        let mut gp = vec![Param::Int(faces.len() as i64)];
                        gp.extend(faces.iter().map(|f| Param::Ptr(*f)));
                        vec![w.add(Entity::new(402, 7, gp))]
                    } else {
                        faces
                    }
                };
                for &m in &made {
                    w.named(m, &child.name);
                }
            }
            AtfData::Curve(cv) => {
                if !c.writes(ch) {
                    continue;
                }
                if let Some(e) = w.free_curve(cv) {
                    let i = w.add(e);
                    w.named(i, &child.name);
                    made.push(i);
                }
            }
            AtfData::Point(p) => {
                if !c.writes(ch) {
                    continue;
                }
                let mut pp = reals(&w.pt(*p)).to_vec();
                pp.push(Param::Int(0));
                let i = w.add(Entity::new(116, 0, pp));
                w.named(i, &child.name);
                made.push(i);
            }
            AtfData::Sketch { curves, points, .. } => {
                if !c.writes(ch) {
                    continue;
                }
                for cv in curves {
                    if let Some(e) = w.free_curve(cv) {
                        made.push(w.add(e));
                    }
                }
                for p in points {
                    let mut pp = reals(&w.pt(*p)).to_vec();
                    pp.push(Param::Int(0));
                    made.push(w.add(Entity::new(116, 0, pp)));
                }
            }
            AtfData::GeometricSet { children } => {
                if !c.writes(ch) {
                    continue;
                }
                let mut members = Vec::new();
                for &m in children {
                    if !c.writes(m) {
                        continue;
                    }
                    match &c.u.node(m).data {
                        AtfData::Curve(cv) => {
                            if let Some(e) = w.free_curve(cv) {
                                let i = w.add(e);
                                w.named(i, &c.u.node(m).name);
                                members.push(i);
                            }
                        }
                        AtfData::Point(p) => {
                            let mut pp = reals(&w.pt(*p)).to_vec();
                            pp.push(Param::Int(0));
                            let i = w.add(Entity::new(116, 0, pp));
                            w.named(i, &c.u.node(m).name);
                            members.push(i);
                        }
                        _ => {}
                    }
                }
                if !members.is_empty() {
                    for &m in &members {
                        w.f.entities[m].status.subordinate = LOGICALLY_DEPENDENT;
                    }
                    let mut gp = vec![Param::Int(members.len() as i64)];
                    gp.extend(members.iter().map(|m| Param::Ptr(*m)));
                    let g = w.add(Entity::new(402, 7, gp));
                    w.named(g, &child.name);
                    made.push(g);
                }
            }
            d if d.kind().is_container() => {
                stack.extend(d.children().iter().rev().copied());
                continue;
            }
            // Meshes, point clouds, work geometry and the rest are not written.
            _ => continue,
        }
        if hidden {
            for &m in &made {
                w.f.entities[m].status.blank = 1;
            }
        }
        top.extend(made);
    }
    Ok((top, depth))
}

/// The subfigure definition (308) of a part or assembly, made once.
fn subfigure(w: &mut W<'_>, c: &mut Ctx<'_>, id: NodeId) -> Result<(usize, i64)> {
    if let Some(&s) = c.subfigures.get(&id) {
        return Ok((s, c.depth[&id]));
    }
    let (members, depth) = content(w, c, id)?;
    for &m in &members {
        w.f.entities[m].status.subordinate = PHYSICALLY_DEPENDENT;
    }
    let mut p = vec![
        Param::Int(depth),
        Param::Str(c.u.node(id).name.clone()),
        Param::Int(members.len() as i64),
    ];
    p.extend(members.iter().map(|m| Param::Ptr(*m)));
    let mut e = Entity::new(308, 0, p);
    e.status.use_flag = 2;
    let s = w.add(e);
    c.subfigures.insert(id, s);
    c.depth.insert(id, depth);
    Ok((s, depth))
}

/// Writes a universe as IGES text: geometry is written in the file's length unit when
/// the unit-scale settings ask for a constant target unit IGES has a flag for, in
/// centimetres otherwise.
///
/// # Errors
/// A body the exchange form cannot take.
pub fn write(
    u: &Universe,
    admitted: Option<&HashSet<NodeId>>,
    file_name: &str,
    options: &IgesConsumerOptions,
    date: &str,
    events: &mut EventManager,
) -> Result<String> {
    let unit = options
        .unit_scale
        .and_then(|s| s.output_unit(Some(AtfUnit::Centimeter)))
        .filter(|u| unit_flag(*u).is_some())
        .unwrap_or(AtfUnit::Centimeter);
    let (flag, uname) = unit_flag(unit).unwrap_or((10, "CM"));
    let s = AtfUnit::Centimeter.factor_to(unit);
    let stem = std::path::Path::new(file_name)
        .file_stem()
        .map(|x| x.to_string_lossy().into_owned())
        .unwrap_or_default();
    let title = &u.file.properties.title;
    let global = Global {
        sender_id: if title.is_empty() {
            stem.clone()
        } else {
            title.clone()
        },
        file_name: stem,
        unit_flag: flag,
        unit_name: uname.into(),
        date: date.into(),
        resolution: 0.001 * s,
        ..Global::default()
    };
    let mut w = W {
        f: IgesFile {
            start: options.start_section.clone(),
            global,
            entities: Vec::new(),
        },
        s,
        names: HashMap::new(),
        colours: HashMap::new(),
        options,
        events,
    };
    let mut c = Ctx {
        u,
        admitted,
        subfigures: HashMap::new(),
        depth: HashMap::new(),
    };
    content(&mut w, &mut c, u.root())?;
    Ok(w.f.write())
}

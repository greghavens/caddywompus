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
use crate::atf::extension::ExtensionData;
use crate::atf::model::{AtfData, AtfNode, NodeId, RenderStyle, Universe};
use crate::atf::processor::EventManager;
use crate::error::{Result, TranslatorError};
use crate::ext::dwg_iges::{CopiousPair, Dimension, EntityFlags, Group, Leader, Planar};
use crate::formats::construct;
use crate::formats::exchange::{
    XBody, XCoedge, XEdge, XFace, edge_span, from_body, surface_as_nurbs, trim_curve,
};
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
        for line in m.m.iter().take(3) {
            p.extend(line.iter().take(3).map(|v| Param::Real(*v)));
            p.push(Param::Real(line[3] * self.s));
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

    /// A rational B-spline curve (126) in model space.
    fn nurbs_curve(&self, n: &NurbsCurve3) -> Entity {
        self.nurbs_entity(n, self.s, false)
    }

    /// A rational B-spline curve (126): coordinates scaled by `scale`; `planar` marks a
    /// parameter-space curve (in the plane z = 0, normal +z).
    fn nurbs_entity(&self, n: &NurbsCurve3, scale: f64, planar: bool) -> Entity {
        let periodic = n.is_periodic();
        let n = if periodic { n.to_clamped() } else { n.clone() };
        let cps = n.control_points();
        let k = cps.len() - 1;
        let rational = n.is_rational();
        let mut p = vec![
            Param::Int(k as i64),
            Param::Int(n.degree() as i64),
            Param::Int(i64::from(planar)),
            Param::Int(i64::from(n.is_closed())),
            Param::Int(i64::from(!rational)),
            Param::Int(i64::from(periodic)),
        ];
        p.extend(reals(n.knots()));
        match n.weights() {
            Some(w) => p.extend(reals(&w)),
            None => p.extend(reals(&vec![1.0; cps.len()])),
        }
        for c in cps {
            p.extend(reals(&[c.x * scale, c.y * scale, c.z * scale]));
        }
        let r = n.parameter_range();
        p.extend(reals(&[r.start, r.end]));
        p.extend(reals(if planar {
            &[0.0, 0.0, 1.0]
        } else {
            &[0.0, 0.0, 0.0]
        }));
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

    /// The model curve of an edge, trimmed to its vertices, running from its end vertex
    /// to its start vertex when `reversed`.
    fn edge_curve(&mut self, x: &XBody, e: &XEdge, reversed: bool) -> Option<Entity> {
        let (mut a, mut b) = (x.vertices[e.start], x.vertices[e.end]);
        if reversed {
            std::mem::swap(&mut a, &mut b);
        }
        let flip = |n: Vector3| if reversed { -n } else { n };
        let closed = e.start == e.end;
        Some(match &e.curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => self.line(a, b),
            Curve3D::Circle(c) => self.arc(c.center(), flip(c.normal()), a, b, closed),
            Curve3D::Arc(c) => self.arc(c.center(), flip(c.normal()), a, b, closed),
            Curve3D::Ellipse(el) => self.ellipse(
                el.center(),
                flip(el.normal()),
                el.major_axis(),
                el.major_radius(),
                el.minor_radius(),
                a,
                b,
            ),
            Curve3D::EllipticalArc(el) => self.ellipse(
                el.center(),
                flip(el.normal()),
                el.major_axis(),
                el.major_radius(),
                el.minor_radius(),
                a,
                b,
            ),
            other => {
                let (p0, p1) = (x.vertices[e.start], x.vertices[e.end]);
                let t = trim_curve(other, p0, p1, closed).ok()?;
                let mut n = t.as_nurbs_curve().ok()?;
                if reversed {
                    n.reverse();
                }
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

    /// The NURBS surface written for a face: a bilinear patch covering the face for a
    /// plane, the exact NURBS form otherwise.
    fn face_nurbs(x: &XBody, f: &XFace) -> Option<(NurbsSurface, Option<PlanePatch>)> {
        let pts = x.face_points(f);
        match &f.surface {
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
                let patch = PlanePatch {
                    o,
                    u,
                    v,
                    range: [lo.0 - pad, hi.0 + pad, lo.1 - pad, hi.1 + pad],
                };
                let [u0, u1, v0, v1] = patch.range;
                let corner = |a: f64, b: f64| o + u * a + v * b;
                let cps = [
                    corner(u0, v0),
                    corner(u0, v1),
                    corner(u1, v0),
                    corner(u1, v1),
                ];
                let props = cw_nurbs::NurbsSurfaceProperties::NONE;
                let n = NurbsSurface::create(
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
                .ok()?;
                Some((n, Some(patch)))
            }
            s => Some((surface_as_nurbs(s, &pts, !f.same_sense).ok()?, None)),
        }
    }

    /// The surface entity of a face: a NURBS surface (128), or with `analytic` the
    /// analytic entity (190-198) of a plane, cylinder, cone, sphere or torus. Returns the
    /// entity and whether its normal is the face's material normal.
    fn face_surface(&mut self, x: &XBody, f: &XFace, analytic: bool) -> Option<(usize, bool)> {
        if analytic && let Some(r) = self.analytic_surface(f) {
            return Some(r);
        }
        let (n, _) = Self::face_nurbs(x, f)?;
        let e = self.nurbs_surface(&n);
        Some((self.dependent(e), true))
    }

    /// A point (116) and the directions (123) of an analytic surface.
    fn point_entity(&mut self, p: Point3) -> usize {
        self.dependent(Entity::new(116, 0, reals(&self.pt(p))))
    }

    fn direction_entity(&mut self, d: Vector3) -> usize {
        let d = d.normalized();
        self.dependent(Entity::new(123, 0, reals(&[d.x, d.y, d.z])))
    }

    /// The analytic entity (form 1, parametrised) of a face's surface.
    fn analytic_surface(&mut self, f: &XFace) -> Option<(usize, bool)> {
        use super::geom::{ISurf, UvMap};
        let s = self.s;
        let (kind, o, z, x, r, k, params): (i64, Point3, Vector3, Vector3, f64, f64, Vec<f64>) =
            match &f.surface {
                Surface::Plane(p) => {
                    let o = p.origin();
                    let (n, x) = (p.normal().normalized(), p.u_direction().normalized());
                    let pe = self.point_entity(o);
                    let ne = self.direction_entity(n);
                    let xe = self.direction_entity(x);
                    let e = self.dependent(Entity::new(
                        190,
                        1,
                        vec![Param::Ptr(pe), Param::Ptr(ne), Param::Ptr(xe)],
                    ));
                    return Some((e, f.same_sense));
                }
                Surface::Cylinder(c) => (
                    192,
                    c.origin(),
                    c.axis(),
                    c.reference_direction(),
                    c.radius(),
                    0.0,
                    vec![c.radius() * s],
                ),
                Surface::Cone(c) => (
                    194,
                    c.origin(),
                    c.axis(),
                    c.reference_direction(),
                    c.radius(),
                    c.half_angle(),
                    vec![c.radius() * s, c.half_angle().to_degrees()],
                ),
                Surface::Sphere(sp) => (
                    196,
                    sp.origin(),
                    Vector3::new(0.0, 0.0, 1.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    sp.radius(),
                    0.0,
                    vec![sp.radius() * s],
                ),
                Surface::Torus(t) => (
                    198,
                    t.origin(),
                    t.axis(),
                    t.reference_direction(),
                    t.major_radius(),
                    t.minor_radius(),
                    vec![t.major_radius() * s, t.minor_radius() * s],
                ),
                _ => return None,
            };
        // A cone narrowing along its axis is written about the reversed axis (the
        // semi-angle is positive in IGES).
        let (z, k, params) = if kind == 194 && k < 0.0 {
            (-z, -k, vec![params[0], -params[1]])
        } else {
            (z, k, params)
        };
        if kind == 194 && k == 0.0 {
            return None;
        }
        let (z, x) = (z.normalized(), x.normalized());
        let pe = self.point_entity(o);
        let ze = self.direction_entity(z);
        let xe = self.direction_entity(x);
        let mut p = vec![Param::Ptr(pe)];
        if kind == 196 {
            p.extend(reals(&params));
            p.extend([Param::Ptr(ze), Param::Ptr(xe)]);
        } else {
            p.push(Param::Ptr(ze));
            p.extend(reals(&params));
            p.push(Param::Ptr(xe));
        }
        let e = self.dependent(Entity::new(kind, 1, p));
        // The IGES normal against the kernel's (the material normal when the face has
        // the same sense).
        let probe = ISurf {
            surface: f.surface.clone(),
            map: UvMap::Analytic {
                kind,
                o,
                x,
                y: z.cross(x),
                z,
                r,
                k,
            },
        };
        Some((e, probe.kernel_agrees() == f.same_sense))
    }

    /// A manifold solid B-Rep object per lump (with `solid_object`; otherwise the shells
    /// themselves are the top entities), sharing one vertex and edge list; `analytic`
    /// writes analytic surfaces as their own entities.
    fn solid(
        &mut self,
        x: &XBody,
        colour: Colour,
        face_colours: &[Colour],
        analytic: bool,
        solid_object: bool,
    ) -> Written {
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
            let Some(c) = self.edge_curve(x, e, false) else {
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
                    let Some((surf, agrees)) = self.face_surface(x, f, analytic) else {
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
                    faces.push((fe, agrees));
                }
                let mut sp = vec![Param::Int(faces.len() as i64)];
                for (fe, agrees) in &faces {
                    sp.extend([Param::Ptr(*fe), Param::Int(i64::from(*agrees))]);
                }
                let form = if shell.closed { 1 } else { 2 };
                shells.push(self.dependent(Entity::new(514, form, sp)));
            }
            if !solid_object {
                for sh in shells {
                    self.f.entities[sh].status.subordinate = 0;
                    self.f.entities[sh].colour = colour;
                    out.push(sh);
                }
                continue;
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

    /// The edge curves of a loop in loop order, each running along the loop.
    fn loop_curves(&mut self, x: &XBody, lp: &[XCoedge]) -> Vec<usize> {
        let mut out = Vec::new();
        for c in lp {
            let e = &x.edges[c.edge];
            if e.degenerate {
                continue;
            }
            if let Some(ent) = self.edge_curve(x, e, !c.forward) {
                out.push(self.dependent(ent));
            }
        }
        out
    }

    /// The edge curves of a loop as written in a boundary (141): forward curves with a
    /// sense flag.
    fn boundary_curves(&mut self, x: &XBody, lp: &[XCoedge]) -> Vec<(usize, bool)> {
        let mut out = Vec::new();
        for c in lp {
            let e = &x.edges[c.edge];
            if e.degenerate {
                continue;
            }
            if let Some(ent) = self.edge_curve(x, e, false) {
                out.push((self.dependent(ent), c.forward));
            }
        }
        out
    }

    /// The parameter-space curves (126, in the surface's parameter plane) of a loop on
    /// a face's NURBS surface, one per edge use plus a segment across each pole, in loop
    /// order; `None` when an edge cannot be mapped.
    fn loop_pcurves(
        &mut self,
        x: &XBody,
        lp: &[XCoedge],
        n: &NurbsSurface,
        patch: Option<&PlanePatch>,
    ) -> Option<Vec<usize>> {
        let tol = self.options.tolerance.max(1e-7);
        let mut pieces: Vec<NurbsCurve3> = Vec::new();
        if let Some(pp) = patch {
            for c in lp {
                let e = &x.edges[c.edge];
                if e.degenerate {
                    continue;
                }
                let (a, b) = (x.vertices[e.start], x.vertices[e.end]);
                let t = trim_curve(&e.curve, a, b, e.start == e.end).ok()?;
                let mut nc = t.as_nurbs_curve().ok()?;
                if !c.forward {
                    nc.reverse();
                }
                let (pts, w) = construct::parts(&nc);
                let uv: Vec<Point3> = pts.iter().map(|p| pp.uv(*p)).collect();
                pieces.push(construct::curve(&uv, &w, nc.degree(), nc.knots()).ok()?);
            }
        } else {
            let mut polylines: Vec<Vec<(f64, f64)>> = Vec::new();
            let mut prev: Option<(f64, f64)> = None;
            let pu = n.is_closed_u().then(|| n.u_range().end - n.u_range().start);
            let pv = n.is_closed_v().then(|| n.v_range().end - n.v_range().start);
            for c in lp {
                let e = &x.edges[c.edge];
                if e.degenerate {
                    continue;
                }
                let (t0, t1) = edge_span(e, &x.vertices)?;
                let (t0, t1) = if c.forward { (t0, t1) } else { (t1, t0) };
                let poly = sample_uv(&e.curve, n, t0, t1, tol, pu, pv, &mut prev)?;
                polylines.push(poly);
            }
            // Bring the loop into the surface's domain.
            let all: Vec<(f64, f64)> = polylines.iter().flatten().copied().collect();
            if all.is_empty() {
                return Some(Vec::new());
            }
            let shift = |vals: &mut dyn Iterator<Item = f64>, start: f64, period: Option<f64>| {
                period.map_or(0.0, |p| {
                    let v: Vec<f64> = vals.collect();
                    let mean = v.iter().sum::<f64>() / v.len() as f64;
                    ((mean - start) / p).floor() * p
                })
            };
            let su = shift(&mut all.iter().map(|q| q.0), n.u_range().start, pu);
            let sv = shift(&mut all.iter().map(|q| q.1), n.v_range().start, pv);
            for poly in polylines {
                let pts: Vec<Point3> = poly
                    .iter()
                    .map(|(u, v)| Point3::new(u - su, v - sv, 0.0))
                    .collect();
                let params = construct::chord_params(&pts);
                let mut knots = vec![0.0, 0.0];
                knots.extend_from_slice(&params[1..params.len() - 1]);
                knots.extend([1.0, 1.0]);
                pieces.push(construct::curve(&pts, &vec![1.0; pts.len()], 1, &knots).ok()?);
            }
        }
        // Close the gaps at poles with straight segments.
        let mut out = Vec::new();
        let count = pieces.len();
        for k in 0..count {
            let piece = &pieces[k];
            let e = self.nurbs_entity(piece, 1.0, true);
            out.push(self.parameter_curve(e));
            let end = piece.end_points().1;
            let next = pieces[(k + 1) % count].end_points().0;
            if end.distance_to(next) > 1e-9 {
                let l = construct::line(end, next).ok()?;
                let e = self.nurbs_entity(&l, 1.0, true);
                out.push(self.parameter_curve(e));
            }
        }
        Some(out)
    }

    /// A parameter-space entity: physically dependent, use flag 2D parametric.
    fn parameter_curve(&mut self, e: Entity) -> usize {
        let i = self.dependent(e);
        self.f.entities[i].status.use_flag = 5;
        i
    }

    /// Each face as its own bounded (143) or trimmed (144) surface.
    fn surfaces(&mut self, x: &XBody, colour: Colour, face_colours: &[Colour]) -> Written {
        let trimmed = self.options.surface_output_type == 1;
        let mut out = Vec::new();
        // Bounded surfaces need a boundary on whole spheres and tori too.
        let seamed;
        let x = if trimmed {
            x
        } else {
            seamed = with_seam_loops(x);
            &seamed
        };
        let faces: Vec<&XFace> = x.lumps.iter().flatten().flat_map(|s| &s.faces).collect();
        for (k, f) in faces.into_iter().enumerate() {
            let fc = face_colours.get(k).copied().unwrap_or(colour);
            let Some((n, patch)) = Self::face_nurbs(x, f) else {
                self.events.warning("a face surface could not be written");
                continue;
            };
            let se = self.nurbs_surface(&n);
            let surf = self.dependent(se);
            let e = if trimmed {
                let mut bounds = Vec::new();
                for lp in &f.loops {
                    let curves = self.loop_curves(x, lp);
                    if curves.is_empty() {
                        continue;
                    }
                    let model = if curves.len() == 1 {
                        curves[0]
                    } else {
                        let mut cp = vec![Param::Int(curves.len() as i64)];
                        cp.extend(curves.iter().map(|c| Param::Ptr(*c)));
                        self.dependent(Entity::new(102, 0, cp))
                    };
                    let pcurves = self.loop_pcurves(x, lp, &n, patch.as_ref());
                    let (pspace, pref) = match pcurves {
                        Some(pc) if !pc.is_empty() => {
                            let p = if pc.len() == 1 {
                                pc[0]
                            } else {
                                let mut cp = vec![Param::Int(pc.len() as i64)];
                                cp.extend(pc.iter().map(|c| Param::Ptr(*c)));
                                self.parameter_curve(Entity::new(102, 0, cp))
                            };
                            (Param::Ptr(p), 3)
                        }
                        _ => (Param::Int(0), 2),
                    };
                    bounds.push(self.dependent(Entity::new(
                        142,
                        0,
                        vec![
                            Param::Int(0),
                            Param::Ptr(surf),
                            pspace,
                            Param::Ptr(model),
                            Param::Int(pref),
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
                    let curves = self.boundary_curves(x, lp);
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
            if let Some(c) = self.edge_curve(x, e, false) {
                let i = self.add(c);
                self.f.entities[i].colour = colour;
                out.push(i);
            }
        }
        out
    }
}

/// The rectangle a planar face is written on: the plane's frame and the covered range.
#[derive(Clone, Copy, Debug)]
struct PlanePatch {
    o: Point3,
    u: Vector3,
    v: Vector3,
    range: [f64; 4],
}

impl PlanePatch {
    /// The patch parameters of a point (exact: the patch is affine).
    fn uv(&self, p: Point3) -> Point3 {
        let d = p - self.o;
        let [u0, u1, v0, v1] = self.range;
        Point3::new(
            (d.dot(self.u) - u0) / (u1 - u0),
            (d.dot(self.v) - v0) / (v1 - v0),
            0.0,
        )
    }
}

/// Samples the parameters of a curve on a surface from `t0` to `t1`, adding points
/// until the straight parameter-space segments stay within `tol` of the curve; periodic
/// directions are unwrapped against the previous point (carried in `prev`), and a point
/// at a pole takes the degenerate parameter of its neighbour.
#[allow(clippy::too_many_arguments)]
fn sample_uv(
    c: &Curve3D,
    n: &NurbsSurface,
    t0: f64,
    t1: f64,
    tol: f64,
    pu: Option<f64>,
    pv: Option<f64>,
    prev: &mut Option<(f64, f64)>,
) -> Option<Vec<(f64, f64)>> {
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    let at = |t: f64| c.evaluate(t, 0).ok().map(|d| d.point);
    let raw = |p: Point3| {
        let q = n.closest_parameters(p);
        (q.x, q.y)
    };
    let unwrap = |q: (f64, f64), r: (f64, f64)| {
        let fix =
            |a: f64, b: f64, per: Option<f64>| per.map_or(a, |p| a + p * ((b - a) / p).round());
        (fix(q.0, r.0, pu), fix(q.1, r.1, pv))
    };
    let degenerate = |q: (f64, f64)| -> (bool, bool) {
        match n.evaluate(cw_math::Point2::new(q.0, q.1), 1) {
            Ok(d) => (d.du.length() < 1e-9, d.dv.length() < 1e-9),
            Err(_) => (false, false),
        }
    };
    let mut ts: Vec<f64> = (0..=8)
        .map(|k| t0 + (t1 - t0) * f64::from(k) / 8.0)
        .collect();
    let mut uv: Vec<(f64, f64)> = Vec::new();
    for t in &ts {
        uv.push(raw(at(*t)?));
    }
    // Refine: split a segment whose middle leaves the curve.
    let mut k = 0;
    let mut budget = 4096;
    while k + 1 < ts.len() && budget > 0 {
        budget -= 1;
        let (a, b) = (uv[k], unwrap(uv[k + 1], uv[k]));
        let mid_t = 0.5 * (ts[k] + ts[k + 1]);
        let lin = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let on = n
            .evaluate(cw_math::Point2::new(lin.0, lin.1), 0)
            .ok()
            .map(|d| d.point);
        let want = at(mid_t)?;
        let off = on.map_or(f64::INFINITY, |p| p.distance_to(want));
        if off > tol && (ts[k + 1] - ts[k]).abs() > 1e-9 * (t1 - t0).abs().max(1e-300) {
            ts.insert(k + 1, mid_t);
            uv.insert(k + 1, raw(want));
        } else {
            k += 1;
        }
    }
    // Unwrap along the loop and settle poles.
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(uv.len());
    for q in uv {
        let q = match out.last().copied().or(*prev) {
            Some(r) => unwrap(q, r),
            None => q,
        };
        out.push(q);
    }
    let len = out.len();
    for i in 0..len {
        let (du0, dv0) = degenerate(out[i]);
        let nb = if i + 1 < len {
            i + 1
        } else {
            i.saturating_sub(1)
        };
        if du0 {
            out[i].0 = out[nb].0;
        }
        if dv0 {
            out[i].1 = out[nb].1;
        }
    }
    *prev = out.last().copied();
    Some(out)
}

/// The body with a seam loop on each whole sphere or torus face (no loops): a meridian
/// half-circle between the poles of a sphere, used both ways; the outer equator and a
/// tube circle of a torus, each used both ways.
fn with_seam_loops(x: &XBody) -> XBody {
    use cw_geom::Arc3D;
    let mut out = x.clone();
    let add_edge = |out: &mut XBody, curve: Curve3D, start: usize, end: usize| {
        out.edges.push(XEdge {
            curve,
            start,
            end,
            degenerate: false,
        });
        out.edges.len() - 1
    };
    let use_ = |edge: usize, forward: bool| XCoedge { edge, forward };
    for li in 0..out.lumps.len() {
        for si in 0..out.lumps[li].len() {
            for fi in 0..out.lumps[li][si].faces.len() {
                let f = out.lumps[li][si].faces[fi].clone();
                if !f.loops.is_empty() {
                    continue;
                }
                let lp = match &f.surface {
                    Surface::Sphere(sp) => {
                        let (o, r) = (sp.origin(), sp.radius());
                        let z = Vector3::new(0.0, 0.0, 1.0);
                        let xd = Vector3::new(1.0, 0.0, 0.0);
                        out.vertices.push(o - z * r);
                        out.vertices.push(o + z * r);
                        let (s, n) = (out.vertices.len() - 2, out.vertices.len() - 1);
                        let Ok(arc) = Arc3D::create_by_center(
                            o,
                            xd.cross(z),
                            -z,
                            r,
                            0.0,
                            std::f64::consts::PI,
                        ) else {
                            continue;
                        };
                        let e = add_edge(&mut out, Curve3D::Arc(arc), s, n);
                        vec![use_(e, true), use_(e, false)]
                    }
                    Surface::Torus(t) => {
                        let (o, z, xd) = (
                            t.origin(),
                            t.axis().normalized(),
                            t.reference_direction().normalized(),
                        );
                        let (rr, r) = (t.major_radius(), t.minor_radius());
                        out.vertices.push(o + xd * (rr + r));
                        let p = out.vertices.len() - 1;
                        let full = 2.0 * std::f64::consts::PI;
                        let (Ok(a), Ok(b)) = (
                            Arc3D::create_by_center(o, z, xd, rr + r, 0.0, full),
                            Arc3D::create_by_center(o + xd * rr, xd.cross(z), xd, r, 0.0, full),
                        ) else {
                            continue;
                        };
                        let ea = add_edge(&mut out, Curve3D::Arc(a), p, p);
                        let eb = add_edge(&mut out, Curve3D::Arc(b), p, p);
                        vec![
                            use_(ea, true),
                            use_(eb, true),
                            use_(ea, false),
                            use_(eb, false),
                        ]
                    }
                    _ => continue,
                };
                out.lumps[li][si].faces[fi].loops.push(lp);
            }
        }
    }
    out
}

struct Ctx<'u> {
    u: &'u Universe,
    admitted: Option<&'u HashSet<NodeId>>,
    subfigures: HashMap<NodeId, usize>,
    depth: HashMap<NodeId, i64>,
}

impl Ctx<'_> {
    /// True for an object the run admitted (every object without a run); hidden
    /// objects that are written get the blanked status.
    fn writes(&self, id: NodeId) -> bool {
        self.admitted.is_none_or(|a| a.contains(&id))
    }

    fn style(&self, id: Option<NodeId>) -> Option<(String, RenderStyle)> {
        let s = id?;
        match &self.u.node(s).data {
            AtfData::RenderStyle(rs) => Some((self.u.node(s).name.clone(), rs.clone())),
            _ => None,
        }
    }
}

fn apply_flags(node: &crate::atf::model::AtfNode, entity: &mut Entity) -> Result<()> {
    entity.status.blank = u8::from(!node.visible);
    if let Some(flags) = node.extension(EntityFlags::TYPE_ID) {
        let flags = EntityFlags::from_content(flags)?;
        entity.status.hierarchy = flags.hierarchy;
        entity.status.use_flag = flags.usage;
    }
    Ok(())
}

fn group_form(node: &crate::atf::model::AtfNode) -> Result<i64> {
    node.extension(Group::TYPE_ID)
        .map_or(Ok(7), |e| Ok(Group::from_content(e)?.0))
}

fn placed(w: &mut W<'_>, kind: i64, p: &Planar, params: Vec<Param>) -> Entity {
    let mut e = Entity::new(kind, p.form, params);
    e.status.use_flag = 1;
    if p.plane != Matrix4::IDENTITY {
        e.transform = Some(w.matrix(&p.plane));
    }
    e
}

fn arrow(w: &mut W<'_>, l: &Leader) -> Result<Entity> {
    let path = &l.path;
    if path.points.is_empty() {
        return Err(TranslatorError::invalid("empty leader path"));
    }
    let mut params = vec![Param::Int(path.points.len() as i64)];
    params.extend([l.height, l.width, path.z, l.tip[0], l.tip[1]].map(|v| Param::Real(v * w.s)));
    params.extend(path.points.iter().flatten().map(|&v| Param::Real(v * w.s)));
    Ok(placed(w, 214, &path.planar, params))
}

fn dimension(w: &mut W<'_>, node: &AtfNode, note: usize, d: Dimension) -> Result<usize> {
    let mut leaders = Vec::new();
    let mut witness = Vec::new();
    for ext in &node.extensions {
        if ext.is(Leader::TYPE_ID) {
            let e = arrow(w, &Leader::from_content(ext)?)?;
            leaders.push(Param::Ptr(w.dependent(e)));
        } else if ext.is(CopiousPair::TYPE_ID) {
            let path = CopiousPair::from_content(ext)?;
            if path.points.is_empty() {
                witness.push(Param::Int(0));
                continue;
            }
            let mut p = vec![
                Param::Int(1),
                Param::Int(path.points.len() as i64),
                Param::Real(path.z * w.s),
            ];
            p.extend(path.points.iter().flatten().map(|&v| Param::Real(v * w.s)));
            let e = placed(w, 106, &path.planar, p);
            witness.push(Param::Ptr(w.dependent(e)));
        }
    }
    if witness.len() > 2 {
        return Err(TranslatorError::invalid("excess dimension witness lines"));
    }
    witness.resize(2, Param::Int(0));
    w.f.entities[note].status.subordinate = PHYSICALLY_DEPENDENT;
    let mut p = vec![Param::Ptr(note)];
    let point = d.point.map(|x| Param::Real(x * w.s));
    match d.kind {
        202 if leaders.len() == 2 => {
            p.extend(witness);
            p.extend(point);
            p.push(Param::Real(d.radius * w.s));
            p.extend(leaders);
        }
        206 if leaders.len() == 2 => {
            p.extend(leaders);
            p.extend(point);
        }
        210 if !leaders.is_empty() => {
            p.push(Param::Int(leaders.len() as i64));
            p.extend(leaders);
        }
        216 if leaders.len() == 2 => {
            p.extend(leaders);
            p.extend(witness);
        }
        222 if leaders.len() == 1 + usize::from(d.planar.form == 1) => {
            p.push(leaders.remove(0));
            p.extend(point);
            p.extend(leaders);
        }
        _ => {
            return Err(TranslatorError::invalid(
                "invalid dimension or leader count",
            ));
        }
    }
    let e = placed(w, d.kind, &d.planar, p);
    Ok(w.add(e))
}

/// Writes the content of a container; returns the entities made at its top.
fn content(w: &mut W<'_>, c: &mut Ctx<'_>, id: NodeId) -> Result<(Written, i64)> {
    let node = c.u.node(id);
    let mut top = Vec::new();
    let drawing = w.options.want_dwg_drawing.as_ref();
    let mut emitted = HashMap::new();
    let mut groups = Vec::new();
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
                    let solid_body = *solid && x.is_solid();
                    let analytic = if solid_body {
                        w.options.solid_face_type != 0
                    } else {
                        w.options.sheet_face_type != 0
                    };
                    w.solid(&x, colour, &face_colours, analytic, solid_body)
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
            AtfData::AnnotationCallout { text, .. } if text.is_empty() => {
                if drawing.is_none() || !c.writes(ch) {
                    continue;
                }
                for ext in child.extensions.iter().filter(|e| e.is(Leader::TYPE_ID)) {
                    let e = arrow(w, &Leader::from_content(ext)?)?;
                    let i = w.add(e);
                    w.named(i, &child.name);
                    made.push(i);
                }
            }
            AtfData::AnnotationCallout { text, position } => {
                let Some(opts) = w.options.want_dwg_drawing.as_ref() else {
                    continue;
                };
                if !c.writes(ch) {
                    continue;
                }
                // Neutral callouts carry an anchor and plain text only.
                // Use a 2.5 mm cap height and one note string per line.
                let height = 0.25 * w.s;
                let [x, y, z] = w.pt(*position);
                let mut params = vec![Param::Int(0)];
                let mut count = 0;
                for line in text.split('\n') {
                    let line = line.strip_suffix('\r').unwrap_or(line);
                    let n = line.chars().count();
                    params.extend([
                        Param::Int(n as i64),
                        Param::Real(height * 0.6 * n.max(1) as f64),
                        Param::Real(height),
                        Param::Int(i64::from(opts.default_text_font)),
                        Param::Real(std::f64::consts::FRAC_PI_2),
                        Param::Real(0.),
                        Param::Int(0),
                        Param::Int(0),
                        Param::Real(x),
                        Param::Real(y - count as f64 * height * 1.2),
                        Param::Real(z),
                        Param::Str(line.to_owned()),
                    ]);
                    count += 1;
                }
                params[0] = Param::Int(count);
                let mut e = Entity::new(212, 0, params);
                e.status.use_flag = 1;
                let note = w.add(e);
                let i = if let Some(ext) = child.extension(Dimension::TYPE_ID) {
                    let d = Dimension::from_content(ext)?;
                    if d.kind == 222 && !opts.radius_dimension_mapping {
                        note
                    } else {
                        dimension(w, child, note, d)?
                    }
                } else {
                    note
                };
                w.named(i, &child.name);
                made.push(i);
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
            AtfData::Group { members }
                if drawing.is_some_and(|opts| opts.group_mapping != 0) && c.writes(ch) =>
            {
                groups.push((child, members));
                continue;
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
                    let first = members.len();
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
                    if drawing.is_some() {
                        for &index in &members[first..] {
                            apply_flags(c.u.node(m), &mut w.f.entities[index])?;
                        }
                    }
                }
                if !members.is_empty() {
                    for &m in &members {
                        w.f.entities[m].status.subordinate = LOGICALLY_DEPENDENT;
                    }
                    if drawing.is_some_and(|o| o.group_mapping == 0)
                        && child.extension(Group::TYPE_ID).is_some()
                    {
                        for &i in &members {
                            w.f.entities[i].status.subordinate = 0;
                        }
                        top.extend(members);
                        continue;
                    }
                    let mut gp = vec![Param::Int(members.len() as i64)];
                    gp.extend(members.iter().map(|m| Param::Ptr(*m)));
                    let form = if drawing.is_some() {
                        group_form(child)?
                    } else {
                        7
                    };
                    let g = w.add(Entity::new(402, form, gp));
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
        if drawing.is_some() {
            for &i in &made {
                apply_flags(child, &mut w.f.entities[i])?;
            }
            emitted.insert(ch, made.clone());
        }
        top.extend(made);
    }
    // Groups refer to siblings by id and may precede those siblings.
    for (node, ids) in groups {
        let members: Vec<_> = ids
            .iter()
            .filter_map(|id| emitted.get(id))
            .flatten()
            .copied()
            .collect();
        if members.is_empty() {
            continue;
        }
        let mut params = vec![Param::Int(members.len() as i64)];
        for m in members {
            w.f.entities[m].status.subordinate |= LOGICALLY_DEPENDENT;
            params.push(Param::Ptr(m));
        }
        let mut group = Entity::new(402, group_form(node)?, params);
        apply_flags(node, &mut group)?;
        let i = w.add(group);
        w.named(i, &node.name);
        top.push(i);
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
    let s = w.add(Entity::new(308, 0, p));
    c.subfigures.insert(id, s);
    c.depth.insert(id, depth);
    Ok((s, depth))
}

/// Writes a universe as IGES text, in the document's length unit (or the constant target
/// unit the unit-scale settings ask for) when IGES has a flag for it, in centimetres
/// otherwise.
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
        .map_or(u.file.length_unit, |s| s.output_unit(u.file.length_unit))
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

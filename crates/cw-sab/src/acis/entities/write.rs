//! Bodies to records: the exchange form of each body as body, lump, shell, face, loop,
//! coedge, edge, vertex and point records with their surfaces and curves, numbered in
//! the order the kernel's save gives them.

use std::collections::HashMap;
use std::f64::consts::TAU;

use cw_geom::{Curve3D, NurbsCurve3, NurbsSurface, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point3, Vector3};

use super::form::{XBody, XCoedge, XEdge, XFace, edge_span};
use crate::acis::layout::{self, KERNEL_VERSION, SUBTYPE_TAG, Target};
use crate::acis::model::{Field, Record};
use crate::acis::{AcisError, Result};

/// A field of a record being built: a value, or a reference to another record.
#[derive(Clone, Debug)]
enum F {
    Lit(Field),
    Ref(Option<usize>),
}

#[derive(Clone, Debug)]
struct Node {
    name: &'static str,
    /// Whether the record has a pattern pointer (every entity but the transform and
    /// the ASM header).
    pattern: bool,
    fields: Vec<F>,
}

/// The records of a list of bodies at a target, in save order.
#[derive(Debug)]
pub struct Records {
    nodes: Vec<Node>,
    top: Vec<usize>,
    target: Target,
}

fn lit(f: Field) -> F {
    F::Lit(f)
}

fn interval_unbounded(out: &mut Vec<F>, n: usize) {
    for _ in 0..n {
        out.push(lit(Field::Bool(false, "I", "F")));
    }
}

fn pos(p: Point3) -> Field {
    Field::Pos([p.x, p.y, p.z])
}

fn dir(v: Vector3) -> Field {
    Field::Dir([v.x, v.y, v.z])
}

fn unsupported(what: &str) -> AcisError {
    AcisError::Unsupported(format!("ACIS output: {what}"))
}

impl Records {
    /// The records of `bodies` at `target`.
    ///
    /// # Errors
    /// Geometry the format cannot carry (a polyline edge).
    pub fn build(bodies: &[XBody], target: Target) -> Result<Self> {
        let mut r = Self {
            nodes: Vec::new(),
            top: Vec::new(),
            target,
        };
        if target.is_asm() {
            let h = r.add(
                "asmheader",
                false,
                vec![lit(Field::Str(KERNEL_VERSION.into()))],
            );
            r.top.push(h);
        }
        for x in bodies {
            let b = r.body(x)?;
            r.top.push(b);
        }
        Ok(r)
    }

    /// The number of top-level entities (the header's entity count).
    #[must_use]
    pub fn top_level(&self) -> usize {
        self.top.len()
    }

    fn add(&mut self, name: &'static str, pattern: bool, fields: Vec<F>) -> usize {
        self.nodes.push(Node {
            name,
            pattern,
            fields,
        });
        self.nodes.len() - 1
    }

    fn set(&mut self, node: usize, field: usize, to: Option<usize>) {
        self.nodes[node].fields[field] = F::Ref(to);
    }

    /// The records in save order: the top-level list, then every record appended on its
    /// first reference while the records are written in list order.
    #[must_use]
    pub fn records(&self) -> Vec<Record> {
        let mut order: Vec<usize> = self.top.clone();
        let mut index: HashMap<usize, usize> = HashMap::new();
        for (i, &n) in order.iter().enumerate() {
            index.insert(n, i);
        }
        let mut i = 0;
        while i < order.len() {
            for f in &self.nodes[order[i]].fields {
                if let F::Ref(Some(t)) = f
                    && !index.contains_key(t)
                {
                    index.insert(*t, order.len());
                    order.push(*t);
                }
            }
            i += 1;
        }
        let ptr = |f: &F| match f {
            F::Lit(v) => v.clone(),
            F::Ref(None) => Field::Ptr(-1),
            F::Ref(Some(t)) => Field::Ptr(index[t] as i64),
        };
        order
            .iter()
            .map(|&n| {
                let node = &self.nodes[n];
                let mut fields = vec![Field::Ptr(-1), Field::Int(-1)];
                if node.pattern {
                    fields.push(Field::Ptr(-1));
                }
                fields.extend(node.fields.iter().map(ptr));
                Record {
                    name: node.name.to_string(),
                    fields,
                }
            })
            .collect()
    }

    fn body(&mut self, x: &XBody) -> Result<usize> {
        // body: lump, wire, transform
        let body = self.add("body", true, vec![F::Ref(None); 3]);
        let mut edges: HashMap<usize, EdgeOut> = HashMap::new();
        let mut vertices: HashMap<usize, usize> = HashMap::new();
        let mut prev_lump: Option<usize> = None;
        for shells in &x.lumps {
            // lump: next, shell, body
            let lump = self.add(
                "lump",
                true,
                vec![F::Ref(None), F::Ref(None), F::Ref(Some(body))],
            );
            match prev_lump {
                Some(p) => self.set(p, 0, Some(lump)),
                None => self.set(body, 0, Some(lump)),
            }
            prev_lump = Some(lump);
            let mut prev_shell: Option<usize> = None;
            for sh in shells {
                // shell: next, subshell, face, wire, lump
                let shell = self.add(
                    "shell",
                    true,
                    vec![
                        F::Ref(None),
                        F::Ref(None),
                        F::Ref(None),
                        F::Ref(None),
                        F::Ref(Some(lump)),
                    ],
                );
                match prev_shell {
                    Some(p) => self.set(p, 0, Some(shell)),
                    None => self.set(lump, 1, Some(shell)),
                }
                prev_shell = Some(shell);
                let mut prev_face: Option<usize> = None;
                for f in &sh.faces {
                    let face = self.face(x, f, shell, sh.closed, &mut edges, &mut vertices)?;
                    match prev_face {
                        Some(p) => self.set(p, 0, Some(face)),
                        None => self.set(shell, 2, Some(face)),
                    }
                    prev_face = Some(face);
                }
            }
        }
        for wire in x.wires.iter().filter(|w| !w.is_empty()) {
            let lump = self.wire(x, body, wire, &mut edges, &mut vertices)?;
            match prev_lump {
                Some(p) => self.set(p, 0, Some(lump)),
                None => self.set(body, 0, Some(lump)),
            }
            prev_lump = Some(lump);
        }
        // Partner rings: the coedges of each edge in the order they were made.
        for e in edges.values() {
            let n = e.coedges.len();
            if n < 2 {
                continue;
            }
            for k in 0..n {
                let next = e.coedges[(k + 1) % n];
                self.set(e.coedges[k], 2, Some(next));
            }
        }
        Ok(body)
    }

    /// A lump whose shell holds a wire and no face. The coedges at the open ends of the
    /// wire name themselves as their neighbour.
    fn wire(
        &mut self,
        x: &XBody,
        body: usize,
        chain: &[XCoedge],
        edges: &mut HashMap<usize, EdgeOut>,
        vertices: &mut HashMap<usize, usize>,
    ) -> Result<usize> {
        // lump: next, shell, body
        let lump = self.add(
            "lump",
            true,
            vec![F::Ref(None), F::Ref(None), F::Ref(Some(body))],
        );
        // shell: next, subshell, face, wire, lump
        let mut fields = vec![F::Ref(None); 4];
        fields.push(F::Ref(Some(lump)));
        let shell = self.add("shell", true, fields);
        self.set(lump, 1, Some(shell));
        // wire: next, coedge, shell, subshell, containment
        let wire = self.add(
            "wire",
            true,
            vec![
                F::Ref(None),
                F::Ref(None),
                F::Ref(Some(shell)),
                F::Ref(None),
                lit(Field::Bool(false, "out", "in")),
            ],
        );
        self.set(shell, 3, Some(wire));
        let mut ring = Vec::with_capacity(chain.len());
        for c in chain {
            ring.push(self.coedge(x, *c, wire, edges, vertices)?);
        }
        let ends = |c: &XCoedge| {
            let e = &x.edges[c.edge];
            if c.forward {
                (e.start, e.end)
            } else {
                (e.end, e.start)
            }
        };
        let n = ring.len();
        // A single closed edge follows itself either way.
        let closed = ends(&chain[0]).0 == ends(&chain[n - 1]).1;
        for k in 0..n {
            let next = if k + 1 < n || closed { (k + 1) % n } else { k };
            let prev = if k > 0 || closed { (k + n - 1) % n } else { k };
            self.set(ring[k], 0, Some(ring[next]));
            self.set(ring[k], 1, Some(ring[prev]));
        }
        self.set(wire, 1, Some(ring[0]));
        Ok(lump)
    }

    /// The coedge record of `c`, owned by a loop or wire, with its edge.
    fn coedge(
        &mut self,
        x: &XBody,
        c: XCoedge,
        owner: usize,
        edges: &mut HashMap<usize, EdgeOut>,
        vertices: &mut HashMap<usize, usize>,
    ) -> Result<usize> {
        // coedge: next, prev, partner, edge, sense, owner, [side,] pcurve
        let mut fields = vec![
            F::Ref(None),
            F::Ref(None),
            F::Ref(None),
            F::Ref(None),
            lit(Field::Bool(!c.forward, "forward", "reversed")),
            F::Ref(Some(owner)),
        ];
        if self.target.is_asm() {
            fields.push(lit(Field::Int(0)));
        }
        fields.push(F::Ref(None));
        let ce = self.add("coedge", true, fields);
        let e = match edges.get(&c.edge) {
            Some(e) => e.node,
            None => {
                let node = self.edge(x, c.edge, ce, vertices)?;
                edges.insert(
                    c.edge,
                    EdgeOut {
                        node,
                        coedges: Vec::new(),
                    },
                );
                node
            }
        };
        if let Some(eo) = edges.get_mut(&c.edge) {
            eo.coedges.push(ce);
        }
        self.set(ce, 3, Some(e));
        Ok(ce)
    }

    #[allow(clippy::too_many_arguments)]
    fn face(
        &mut self,
        x: &XBody,
        f: &XFace,
        shell: usize,
        closed: bool,
        edges: &mut HashMap<usize, EdgeOut>,
        vertices: &mut HashMap<usize, usize>,
    ) -> Result<usize> {
        let probe = f
            .loops
            .iter()
            .flatten()
            .find(|c| !x.edges[c.edge].degenerate)
            .map(|c| x.vertices[x.edges[c.edge].start])
            .or_else(|| whole_surface_point(&f.surface));
        let (surface, normal) = self.surface(x, f)?;
        // The face is reversed when its material normal points against the record
        // surface's normal.
        let reversed = probe.is_some_and(|q| {
            let material = f
                .surface
                .normal_at_point(q)
                .ok()
                .map(|n| if f.same_sense { n } else { n * -1.0 });
            match (material, normal(q)) {
                (Some(m), Some(n)) => m.dot(n) < 0.0,
                _ => false,
            }
        });
        let mut fields = vec![
            F::Ref(None),
            F::Ref(None),
            F::Ref(Some(shell)),
            F::Ref(None),
            F::Ref(Some(surface)),
            lit(Field::Bool(reversed, "forward", "reversed")),
        ];
        if closed {
            fields.push(lit(Field::Bool(false, "single", "double")));
        } else {
            fields.push(lit(Field::Bool(true, "single", "double")));
            fields.push(lit(Field::Bool(false, "out", "in")));
        }
        // face: next, loop, shell, subshell, surface, sense, sides[, containment]
        let face = self.add("face", true, fields);
        let mut prev_loop: Option<usize> = None;
        for lp in &f.loops {
            if lp.is_empty() {
                continue;
            }
            // loop: next, coedge, face
            let l = self.add(
                "loop",
                true,
                vec![F::Ref(None), F::Ref(None), F::Ref(Some(face))],
            );
            match prev_loop {
                Some(p) => self.set(p, 0, Some(l)),
                None => self.set(face, 1, Some(l)),
            }
            prev_loop = Some(l);
            let mut ring = Vec::with_capacity(lp.len());
            for c in lp {
                ring.push(self.coedge(x, *c, l, edges, vertices)?);
            }
            let n = ring.len();
            for k in 0..n {
                self.set(ring[k], 0, Some(ring[(k + 1) % n]));
                self.set(ring[k], 1, Some(ring[(k + n - 1) % n]));
            }
            self.set(l, 1, Some(ring[0]));
        }
        Ok(face)
    }

    fn vertex(
        &mut self,
        x: &XBody,
        v: usize,
        edge: usize,
        end: bool,
        vertices: &mut HashMap<usize, usize>,
    ) -> usize {
        if let Some(&n) = vertices.get(&v) {
            return n;
        }
        let point = self.add("point", true, vec![lit(pos(x.vertices[v]))]);
        // vertex: edge, [which end of that edge,] point
        let mut fields = vec![F::Ref(Some(edge))];
        if self.target.is_asm() {
            fields.push(lit(Field::Int(i64::from(end))));
        }
        fields.push(F::Ref(Some(point)));
        let n = self.add("vertex", true, fields);
        vertices.insert(v, n);
        n
    }

    fn edge(
        &mut self,
        x: &XBody,
        k: usize,
        coedge: usize,
        vertices: &mut HashMap<usize, usize>,
    ) -> Result<usize> {
        let e = &x.edges[k];
        // edge: start, start param, end, end param, coedge, curve, sense, convexity
        let edge = self.add(
            "edge",
            true,
            vec![
                F::Ref(None),
                lit(Field::Real(0.0)),
                F::Ref(None),
                lit(Field::Real(0.0)),
                F::Ref(Some(coedge)),
                F::Ref(None),
                lit(Field::Bool(false, "forward", "reversed")),
                lit(Field::Str("unknown".into())),
            ],
        );
        let s = self.vertex(x, e.start, edge, false, vertices);
        let t = self.vertex(x, e.end, edge, true, vertices);
        self.set(edge, 0, Some(s));
        self.set(edge, 2, Some(t));
        if !e.degenerate {
            let (curve, t0, t1) = self.curve(x, e)?;
            self.nodes[edge].fields[1] = lit(Field::Real(t0));
            self.nodes[edge].fields[3] = lit(Field::Real(t1));
            self.set(edge, 5, Some(curve));
        }
        Ok(edge)
    }

    /// The curve record of an edge and the edge's start and end parameters on it.
    fn curve(&mut self, x: &XBody, e: &XEdge) -> Result<(usize, f64, f64)> {
        let (p0, p1) = (x.vertices[e.start], x.vertices[e.end]);
        let closed = e.start == e.end;
        let mut f = Vec::new();
        let ellipse = |f: &mut Vec<F>, c: Point3, n: Vector3, major: Vector3, a: f64, b: f64| {
            let n = n.normalized();
            let m = major.normalized();
            let y = n.cross(m);
            let angle = |p: Point3| {
                let d = p - c;
                (d.dot(y) / b).atan2(d.dot(m) / a)
            };
            let t0 = angle(p0);
            let mut t1 = if closed { t0 + TAU } else { angle(p1) };
            while t1 <= t0 {
                t1 += TAU;
            }
            f.push(lit(pos(c)));
            f.push(lit(dir(n)));
            f.push(lit(dir(m * a)));
            f.push(lit(Field::Real(b / a)));
            interval_unbounded(f, 2);
            (t0, t1)
        };
        let (name, t0, t1) = match &e.curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
                let d = p1 - p0;
                let len = d.length();
                if len <= 0.0 {
                    return Err(unsupported("a straight edge of zero length"));
                }
                f.push(lit(pos(p0)));
                f.push(lit(dir(d * (1.0 / len))));
                interval_unbounded(&mut f, 2);
                ("straight-curve", 0.0, len)
            }
            Curve3D::Circle(c) => {
                let (t0, t1) = ellipse(
                    &mut f,
                    c.center(),
                    c.normal(),
                    c.reference_vector(),
                    c.radius(),
                    c.radius(),
                );
                ("ellipse-curve", t0, t1)
            }
            Curve3D::Arc(c) => {
                let (t0, t1) = ellipse(
                    &mut f,
                    c.center(),
                    c.normal(),
                    c.reference_vector(),
                    c.radius(),
                    c.radius(),
                );
                ("ellipse-curve", t0, t1)
            }
            Curve3D::Ellipse(el) => {
                let (c, n, m, a, b) = el.get_data();
                let (t0, t1) = ellipse(&mut f, c, n, m, a, b);
                ("ellipse-curve", t0, t1)
            }
            Curve3D::EllipticalArc(el) => {
                let (t0, t1) = ellipse(
                    &mut f,
                    el.center(),
                    el.normal(),
                    el.major_axis(),
                    el.major_radius(),
                    el.minor_radius(),
                );
                ("ellipse-curve", t0, t1)
            }
            Curve3D::Nurbs(n) => {
                let (t0, t1) = edge_span(e, &x.vertices).unwrap_or_else(|| {
                    let r = n.parameter_range();
                    (r.start, r.end)
                });
                f.push(lit(Field::Bool(false, "forward", "reversed")));
                f.push(lit(Field::Open));
                self.exact_curve(n, &mut f);
                f.push(lit(Field::Close));
                interval_unbounded(&mut f, 2);
                ("intcurve-curve", t0, t1)
            }
            Curve3D::Polyline(_) => return Err(unsupported("a polyline edge")),
            _ => return Err(unsupported("an edge curve of an unknown kind")),
        };
        Ok((self.add(name, true, f), t0, t1))
    }

    /// The subtype data of an exact interpolated curve.
    fn exact_curve(&self, n: &NurbsCurve3, f: &mut Vec<F>) {
        let asm = self.target.is_asm();
        let nl = || lit(Field::Newline);
        f.push(lit(Field::Word(if asm {
            "exact_int_cur"
        } else {
            "exactcur"
        })));
        if asm {
            f.push(lit(Field::Int(SUBTYPE_TAG)));
        }
        f.push(lit(Field::Enum(0, "full")));
        bs3_curve(n, f);
        f.push(lit(Field::Real(0.0)));
        f.extend([nl(), nl()]);
        for w in ["null_surface", "null_surface", "nullbs", "nullbs"] {
            f.push(lit(Field::Word(w)));
            f.push(nl());
        }
        interval_unbounded(f, 2);
        f.push(nl());
        for _ in 0..3 {
            f.push(lit(Field::Int(0)));
            f.push(nl());
        }
        if asm {
            f.push(nl());
            f.push(lit(Field::Int(0)));
        }
        empty_extension(f);
        if asm {
            f.push(lit(Field::Enum(0, "UNEXTENDED")));
            f.push(lit(Field::Enum(0, "UNEXTENDED")));
        }
    }

    /// The surface record of a face and the normal the record defines.
    #[allow(clippy::type_complexity)]
    fn surface(
        &mut self,
        x: &XBody,
        face: &XFace,
    ) -> Result<(usize, Box<dyn Fn(Point3) -> Option<Vector3>>)> {
        let mut f = Vec::new();
        let tail = |f: &mut Vec<F>| interval_unbounded(f, 4);
        let (name, normal): (&'static str, Box<dyn Fn(Point3) -> Option<Vector3>>) =
            match &face.surface {
                Surface::Plane(p) => {
                    let n = p.unit_normal();
                    f.push(lit(pos(p.origin())));
                    f.push(lit(dir(n)));
                    f.push(lit(dir(p.u_direction().normalized())));
                    f.push(lit(Field::Bool(false, "forward_v", "reverse_v")));
                    tail(&mut f);
                    ("plane-surface", Box::new(move |_| Some(n)))
                }
                Surface::Cylinder(c) => {
                    let (o, a, r) = c.get_data();
                    let cone = Cone {
                        c: o,
                        n: a.normalized(),
                        m: c.reference_direction().normalized() * r,
                        ratio: 1.0,
                        sine: 0.0,
                        cosine: 1.0,
                    };
                    cone.fields(&mut f);
                    ("cone-surface", Box::new(move |q| cone.normal(q)))
                }
                Surface::EllipticalCylinder(c) => {
                    let (o, a, m, big, small) = c.get_data();
                    let cone = Cone {
                        c: o,
                        n: a.normalized(),
                        m: m.normalized() * big,
                        ratio: small / big,
                        sine: 0.0,
                        cosine: 1.0,
                    };
                    cone.fields(&mut f);
                    ("cone-surface", Box::new(move |q| cone.normal(q)))
                }
                Surface::Cone(c) => {
                    let (o, a, r, half) = c.get_data();
                    let a = a.normalized();
                    let (o, r) = off_apex(o, a, r, half.tan());
                    let cone = Cone {
                        c: o,
                        n: a,
                        m: c.reference_direction().normalized() * r,
                        ratio: 1.0,
                        sine: half.sin(),
                        cosine: half.cos(),
                    };
                    cone.fields(&mut f);
                    ("cone-surface", Box::new(move |q| cone.normal(q)))
                }
                Surface::EllipticalCone(c) => {
                    let (o, a, m, big, small, half) = c.get_data();
                    let a = a.normalized();
                    let (o2, big2) = off_apex(o, a, big, half.tan());
                    let small2 = if big > 0.0 { small * big2 / big } else { small };
                    let cone = Cone {
                        c: o2,
                        n: a,
                        m: m.normalized() * big2,
                        ratio: small2 / big2,
                        sine: half.sin(),
                        cosine: half.cos(),
                    };
                    cone.fields(&mut f);
                    ("cone-surface", Box::new(move |q| cone.normal(q)))
                }
                Surface::Sphere(s) => {
                    let (o, r) = s.get_data();
                    f.push(lit(pos(o)));
                    f.push(lit(Field::Real(r)));
                    f.push(lit(dir(s.reference_direction())));
                    f.push(lit(dir(s.pole())));
                    f.push(lit(Field::Bool(
                        s.longitude_reversed(),
                        "forward_v",
                        "reverse_v",
                    )));
                    tail(&mut f);
                    (
                        "sphere-surface",
                        Box::new(move |q| {
                            let d = q - o;
                            (d.length() > 0.0).then(|| d.normalized())
                        }),
                    )
                }
                Surface::Torus(t) => {
                    let (o, a, big, small) = t.get_data();
                    let a = a.normalized();
                    f.push(lit(pos(o)));
                    f.push(lit(dir(a)));
                    f.push(lit(Field::Real(big)));
                    f.push(lit(Field::Real(small)));
                    f.push(lit(dir(t.reference_direction().normalized())));
                    f.push(lit(Field::Bool(
                        t.longitude_reversed(),
                        "forward_v",
                        "reverse_v",
                    )));
                    tail(&mut f);
                    (
                        "torus-surface",
                        Box::new(move |q| {
                            let d = q - o;
                            let radial = d - a * d.dot(a);
                            let ring = if radial.length() > 0.0 {
                                o + radial.normalized() * big
                            } else {
                                o
                            };
                            let n = q - ring;
                            (n.length() > 0.0).then(|| n.normalized())
                        }),
                    )
                }
                Surface::Nurbs(n) => {
                    f.push(lit(Field::Bool(false, "forward", "reversed")));
                    f.push(lit(Field::Open));
                    self.exact_surface(n, &mut f);
                    f.push(lit(Field::Close));
                    tail(&mut f);
                    let probe = Surface::Nurbs(n.clone());
                    (
                        "spline-surface",
                        Box::new(move |q| probe.normal_at_point(q).ok()),
                    )
                }
                _ => return Err(unsupported("a surface of an unknown kind")),
            };
        let _ = x;
        Ok((self.add(name, true, f), normal))
    }

    /// The subtype data of an exact spline surface.
    fn exact_surface(&self, n: &NurbsSurface, f: &mut Vec<F>) {
        let asm = self.target.is_asm();
        let nl = || lit(Field::Newline);
        f.push(lit(Field::Word(if asm {
            "exact_spl_sur"
        } else {
            "exactsur"
        })));
        if asm {
            f.push(lit(Field::Int(SUBTYPE_TAG)));
        }
        f.push(lit(Field::Enum(0, "full")));
        bs3_surface(n, f);
        f.push(lit(Field::Real(0.0)));
        f.extend([nl(), nl()]);
        // No discontinuities in u or in v: three empty lists each.
        for _ in 0..6 {
            f.push(lit(Field::Int(0)));
            f.push(nl());
        }
        if asm {
            // No illegal region.
            f.push(lit(Field::Bool(false, "F", "T")));
        }
        empty_extension(f);
        empty_extension(f);
        if asm {
            f.push(lit(Field::Enum(0, "UNEXTENDED")));
        }
    }
}

/// The empty extension interval: `F 1 F 0`.
fn empty_extension(f: &mut Vec<F>) {
    f.push(lit(Field::Bool(true, "I", "F")));
    f.push(lit(Field::Real(1.0)));
    f.push(lit(Field::Bool(true, "I", "F")));
    f.push(lit(Field::Real(0.0)));
}

struct EdgeOut {
    node: usize,
    coedges: Vec<usize>,
}

/// A cone record's data (cylinders too).
#[derive(Clone, Copy, Debug)]
struct Cone {
    c: Point3,
    n: Vector3,
    m: Vector3,
    ratio: f64,
    sine: f64,
    cosine: f64,
}

impl Cone {
    fn fields(&self, f: &mut Vec<F>) {
        f.push(lit(pos(self.c)));
        f.push(lit(dir(self.n)));
        f.push(lit(dir(self.m)));
        f.push(lit(Field::Real(self.ratio)));
        interval_unbounded(f, 2);
        f.push(lit(Field::Real(self.sine)));
        f.push(lit(Field::Real(self.cosine)));
        f.push(lit(Field::Real(self.m.length())));
        f.push(lit(Field::Bool(false, "forward", "reversed")));
        interval_unbounded(f, 4);
    }

    fn normal(&self, q: Point3) -> Option<Vector3> {
        super::geometry::ConeSense::new(self.sine, self.cosine).normal(self.c, self.n, q)
    }
}

/// A cone's base moved off its apex: the record needs a base of nonzero radius.
fn off_apex(o: Point3, axis: Vector3, r: f64, k: f64) -> (Point3, f64) {
    if r > 1e-9 || k.abs() <= 1e-15 {
        return (o, r);
    }
    let h = k.signum();
    (o + axis * h, r + h * k)
}

/// A point on a whole sphere or torus, for faces that have no edges.
fn whole_surface_point(s: &Surface) -> Option<Point3> {
    match s {
        Surface::Sphere(sp) => Some(sp.origin() + Vector3::new(0.0, 0.0, sp.radius())),
        Surface::Torus(t) => Some(
            t.origin()
                + t.reference_direction().normalized() * (t.major_radius() + t.minor_radius()),
        ),
        _ => None,
    }
}

/// Knot pairs with a line break after every fifth and after the last.
fn knot_lines(knots: &[f64], f: &mut Vec<F>) {
    let pairs = layout::stored_knots(knots);
    for (i, (k, m)) in pairs.iter().enumerate() {
        f.push(lit(Field::Real(*k)));
        f.push(lit(Field::Int(*m)));
        if (i + 1) % 5 == 0 && i + 1 != pairs.len() {
            f.push(lit(Field::Newline));
        }
    }
    f.push(lit(Field::Newline));
}

fn closure(first: Point3, last: Point3, periodic: bool) -> Field {
    if periodic {
        Field::Enum(2, "periodic")
    } else if first.distance_to(last) <= 1e-10 {
        Field::Enum(1, "closed")
    } else {
        Field::Enum(0, "open")
    }
}

/// A 3D B-spline curve's data.
fn bs3_curve(n: &NurbsCurve3, f: &mut Vec<F>) {
    let pts = n.control_points();
    let w = n.weights();
    f.push(lit(Field::Word(if w.is_some() { "nurbs" } else { "nubs" })));
    f.push(lit(Field::Int(n.degree() as i64)));
    let (first, last) = (pts[0], pts[pts.len() - 1]);
    f.push(lit(closure(first, last, n.period().is_some())));
    f.push(lit(
        Field::Int(layout::stored_knots(n.knots()).len() as i64),
    ));
    f.push(lit(Field::Newline));
    knot_lines(n.knots(), f);
    for (i, p) in pts.iter().enumerate() {
        f.push(lit(Field::Real(p.x)));
        f.push(lit(Field::Real(p.y)));
        f.push(lit(Field::Real(p.z)));
        if let Some(w) = &w {
            f.push(lit(Field::Real(w[i])));
        }
        f.push(lit(Field::Newline));
    }
}

/// A 3D B-spline surface's data, the points with u varying fastest.
fn bs3_surface(n: &NurbsSurface, f: &mut Vec<F>) {
    // The file holds the surface as the kernel does: clamped.
    let held = cw_geom::kernel::kernel_spline_surface(n);
    let n: &NurbsSurface = &held;
    let (cu, cv) = (n.control_point_count_u(), n.control_point_count_v());
    let w = n.weights();
    f.push(lit(Field::Word(if w.is_some() { "nurbs" } else { "nubs" })));
    f.push(lit(Field::Int(n.degree_u() as i64)));
    f.push(lit(Field::Int(n.degree_v() as i64)));
    if w.is_some() {
        f.push(lit(Field::Word(layout::rational_word(
            n.rational_directions(),
        ))));
    }
    for form in n.kernel_forms() {
        let (v, w) = layout::CLOSURE
            .iter()
            .find(|(_, v)| *v == i64::from(form))
            .map_or((0, "open"), |(w, v)| (*v, *w));
        f.push(lit(Field::Enum(v, w)));
    }
    for s in n.singularity() {
        let (v, w) = layout::SINGULARITY
            .iter()
            .find(|(_, v)| *v == i64::from(s))
            .map_or((0, "none"), |(w, v)| (*v, *w));
        f.push(lit(Field::Enum(v, w)));
    }
    f.push(lit(Field::Int(
        layout::stored_knots(n.knots_u()).len() as i64
    )));
    f.push(lit(Field::Int(
        layout::stored_knots(n.knots_v()).len() as i64
    )));
    f.push(lit(Field::Newline));
    knot_lines(n.knots_u(), f);
    knot_lines(n.knots_v(), f);
    for j in 0..cv {
        for i in 0..cu {
            let p = n.control_point(i, j);
            f.push(lit(Field::Real(p.x)));
            f.push(lit(Field::Real(p.y)));
            f.push(lit(Field::Real(p.z)));
            if let Some(w) = w {
                f.push(lit(Field::Real(w[i * cv + j])));
            }
            f.push(lit(Field::Newline));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_nurbs::NurbsSurfaceProperties;

    /// A surface's recorded singularity is written as its words, after the closures.
    #[test]
    fn surface_writes_its_recorded_singularity() {
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 1.0),
        ];
        let k = [0.0, 0.0, 1.0, 1.0];
        let n = NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &k,
            &[],
            NurbsSurfaceProperties::NONE,
            NurbsSurfaceProperties::NONE,
        )
        .unwrap()
        .with_singularity([3, 0]);
        let mut f = Vec::new();
        bs3_surface(&n, &mut f);
        let words: Vec<&Field> = f
            .iter()
            .filter_map(|x| match x {
                F::Lit(w) => Some(w),
                F::Ref(_) => None,
            })
            .collect();
        assert_eq!(words[5], &Field::Enum(3, "both"));
        assert_eq!(words[6], &Field::Enum(0, "none"));
    }

    /// A surface given unclamped knots is written as the kernel holds it: clamped, with the
    /// control points recomputed and the shape unchanged.
    #[test]
    fn unclamped_surface_is_written_clamped() {
        let pts: Vec<Point3> = (0..7)
            .flat_map(|i| {
                (0..2).map(move |j| Point3::new(i as f64, j as f64, (i * i) as f64 * 0.1))
            })
            .collect();
        let ku: Vec<f64> = (0..11).map(|i| (i as f64 - 3.0) / 4.0).collect();
        let kv = [0.0, 0.0, 1.0, 1.0];
        let o = NurbsSurfaceProperties::OPEN;
        let n = NurbsSurface::create(3, 1, 7, 2, &pts, &ku, &kv, &[], o, o).unwrap();
        let held = cw_geom::kernel::kernel_spline_surface(&n);
        assert_eq!(held.knots_u()[..4], [0.0; 4]);
        let mut f = Vec::new();
        bs3_surface(&n, &mut f);
        let reals: Vec<f64> = f
            .iter()
            .filter_map(|x| match x {
                F::Lit(Field::Real(r)) => Some(*r),
                _ => None,
            })
            .collect();
        // The first written knot is the range start, and the first point the corner of the
        // clamped net (the surface's value there), not the given first control point.
        assert_eq!(reals[0], 0.0);
        let corner = held.control_point(0, 0);
        assert!(
            reals
                .windows(3)
                .any(|w| w == [corner.x, corner.y, corner.z])
        );
        assert_ne!(corner, pts[0]);
    }

    /// A rational surface names its rational directions after the degrees: `u`, `v` or `both`.
    #[test]
    fn surface_writes_its_rational_directions() {
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 1.0),
        ];
        let k = [0.0, 0.0, 1.0, 1.0];
        let r = NurbsSurfaceProperties::RATIONAL;
        let n =
            NurbsSurface::create(1, 1, 2, 2, &pts, &k, &k, &[1.0, 2.0, 1.0, 1.0], r, r).unwrap();
        for (dirs, word) in [
            ([true, true], "both"),
            ([true, false], "u"),
            ([false, true], "v"),
        ] {
            let mut f = Vec::new();
            bs3_surface(&n.clone().with_rational_directions(dirs), &mut f);
            assert!(
                matches!(&f[3], F::Lit(Field::Word(w)) if *w == word),
                "{dirs:?}"
            );
        }
    }
}

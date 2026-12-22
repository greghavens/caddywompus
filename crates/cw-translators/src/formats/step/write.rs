//! The STEP writer: product structure, units, colours and materials, and the exact
//! B-Rep of every body (advanced faces on analytic surfaces where the surface is
//! analytic, B-splines otherwise; edge curves without parameter-space curves).

use std::collections::HashMap;

use cw_geom::{Curve3D, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Matrix4, Point3, Vector3};
use cw_nurbs::NurbsSurface;

use super::p21::{Writer, logical, r, real, reals, refs, string};
use crate::atf::model::{AtfData, NodeId, RenderStyle, Universe};
use crate::atf::processor::EventManager;
use crate::error::Result;
use crate::formats::exchange::{XBody, XEdge, XFace, from_body, surface_as_nurbs};
use crate::options::{StepConsumerOptions, StepProtocol};
use crate::units::AtfUnit;

/// The `FILE_SCHEMA` name of a protocol.
#[must_use]
pub const fn schema(p: StepProtocol) -> &'static str {
    match p {
        StepProtocol::Ap214 => "AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }",
        StepProtocol::Ap242 => {
            "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 2 1 4 }"
        }
        StepProtocol::Ap203e2 => "CONFIG_CONTROL_DESIGN",
    }
}

/// The application protocol definition of a protocol: the application interpreted model
/// schema name and its year.
#[must_use]
pub const fn protocol_definition(p: StepProtocol) -> (&'static str, i32) {
    match p {
        StepProtocol::Ap214 => ("automotive_design", 2009),
        StepProtocol::Ap242 => ("ap242_managed_model_based_3d_engineering", 2011),
        StepProtocol::Ap203e2 => (
            "ap203_configuration_controlled_3d_design_of_mechanical_parts_and_assemblies_mim_lf",
            2004,
        ),
    }
}

/// The application context description of a protocol.
const fn application_context(p: StepProtocol) -> &'static str {
    match p {
        StepProtocol::Ap214 => "automotive design",
        StepProtocol::Ap242 => "managed model based 3d engineering",
        StepProtocol::Ap203e2 => {
            "configuration controlled 3d designs of mechanical parts and assemblies"
        }
    }
}

/// The identifier of the PMI recommended practice an AP242 file declares in its
/// description.
pub const PMI_PRACTICE: &str = "CAx-IF Rec.Pracs.---Representation and Presentation of Product Manufacturing Information (PMI)---4.0---2014-10-13";

/// This toolkit's name as the header's pre-processor and originating system.
pub const TOOLKIT: &str = "caddywompus";

/// The model's fixed distance uncertainty, 0.001 cm, written in the file's unit.
pub const UNCERTAINTY_CM: f64 = 0.001;

/// Writes a number with 15 decimals, trailing zeros removed (colour fractions).
fn fraction(v: f64) -> String {
    format!("{v:.15}").trim_end_matches('0').to_string()
}

/// The entity text of a length unit and its id (conversion-based units add their own
/// support instances).
fn length_unit(w: &mut Writer, unit: AtfUnit) -> u64 {
    let si = |w: &mut Writer, prefix: &str| {
        w.add(format!(
            "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT({prefix},.METRE.))"
        ))
    };
    let conv = |w: &mut Writer, name: &str, mm: f64| {
        let base = si(w, ".MILLI.");
        let m = w.add(format!(
            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),{})",
            real(mm),
            r(base)
        ));
        let d = w.add("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)");
        w.add(format!(
            "(CONVERSION_BASED_UNIT({},{})LENGTH_UNIT()NAMED_UNIT({}))",
            string(name),
            r(m),
            r(d)
        ))
    };
    match unit {
        AtfUnit::Millimeter => si(w, ".MILLI."),
        AtfUnit::Meter => si(w, "$"),
        AtfUnit::Inch => conv(w, "INCH", 25.4),
        AtfUnit::Foot => conv(w, "FOOT", 304.8),
        _ => si(w, ".CENTI."),
    }
}

/// The length units a STEP file states directly; others are written in centimetres.
#[must_use]
pub fn file_unit(unit: Option<AtfUnit>) -> AtfUnit {
    match unit {
        Some(
            u @ (AtfUnit::Millimeter
            | AtfUnit::Centimeter
            | AtfUnit::Meter
            | AtfUnit::Inch
            | AtfUnit::Foot),
        ) => u,
        _ => AtfUnit::Centimeter,
    }
}

struct Out<'a> {
    w: Writer,
    /// Centimetres to the file unit.
    scale: f64,
    unit: AtfUnit,
    ctx: u64,
    events: &'a mut EventManager,
}

impl Out<'_> {
    fn point(&mut self, p: Point3) -> u64 {
        let s = self.scale;
        self.w.add(format!(
            "CARTESIAN_POINT('',{})",
            reals(&[p.x * s, p.y * s, p.z * s])
        ))
    }

    fn dir(&mut self, v: Vector3) -> u64 {
        let v = v.normalized();
        self.w
            .add(format!("DIRECTION('',{})", reals(&[v.x, v.y, v.z])))
    }

    fn placement(&mut self, o: Point3, z: Vector3, x: Vector3) -> u64 {
        let p = self.point(o);
        let zd = self.dir(z);
        // The reference direction made exactly perpendicular to the axis.
        let zn = z.normalized();
        let xp = x - zn * x.dot(zn);
        let xp = if xp.length() < 1e-12 {
            zn.arbitrary_perpendicular()
        } else {
            xp
        };
        let xd = self.dir(xp);
        self.w.add(format!(
            "AXIS2_PLACEMENT_3D('',{},{},{})",
            r(p),
            r(zd),
            r(xd)
        ))
    }

    fn knots(knots: &[f64]) -> (String, String) {
        let mut ks: Vec<f64> = Vec::new();
        let mut ms: Vec<String> = Vec::new();
        for &k in knots {
            if ks.last() == Some(&k) {
                if let Some(m) = ms.last_mut() {
                    *m = (m.parse::<usize>().unwrap_or(0) + 1).to_string();
                }
            } else {
                ks.push(k);
                ms.push("1".into());
            }
        }
        (format!("({})", ms.join(",")), reals(&ks))
    }

    fn bspline_curve(&mut self, n: &cw_geom::NurbsCurve3) -> u64 {
        let pts: Vec<u64> = n.control_points().iter().map(|p| self.point(*p)).collect();
        let (mults, knots) = Self::knots(n.knots());
        let deg = n.degree();
        match n.weights() {
            Some(wts) => self.w.add(format!(
                "(BOUNDED_CURVE()B_SPLINE_CURVE({deg},{},.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS({mults},{knots},.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE({})REPRESENTATION_ITEM(''))",
                refs(&pts),
                reals(wts)
            )),
            None => self.w.add(format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{deg},{},.UNSPECIFIED.,.F.,.F.,{mults},{knots},.UNSPECIFIED.)",
                refs(&pts)
            )),
        }
    }

    fn bspline_surface(&mut self, n: &NurbsSurface) -> u64 {
        let (cu, cv) = (n.control_point_count_u(), n.control_point_count_v());
        let mut rows = Vec::with_capacity(cu);
        for i in 0..cu {
            let row: Vec<u64> = (0..cv).map(|j| self.point(n.control_point(i, j))).collect();
            rows.push(refs(&row));
        }
        let grid = format!("({})", rows.join(","));
        let (mu, ku) = Self::knots(n.knots_u());
        let (mv, kv) = Self::knots(n.knots_v());
        let (du, dv) = (n.degree_u(), n.degree_v());
        match n.weights() {
            Some(wts) => {
                let wrows: Vec<String> = wts.chunks(cv).map(reals).collect();
                self.w.add(format!(
                    "(BOUNDED_SURFACE()B_SPLINE_SURFACE({du},{dv},{grid},.UNSPECIFIED.,.F.,.F.,.F.)B_SPLINE_SURFACE_WITH_KNOTS({mu},{mv},{ku},{kv},.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({}))REPRESENTATION_ITEM('')SURFACE())",
                    wrows.join(",")
                ))
            }
            None => self.w.add(format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{du},{dv},{grid},.UNSPECIFIED.,.F.,.F.,.F.,{mu},{mv},{ku},{kv},.UNSPECIFIED.)"
            )),
        }
    }

    /// The curve of an edge.
    fn curve(&mut self, e: &XEdge, vertices: &[Point3]) -> u64 {
        match &e.curve {
            Curve3D::Arc(a) => {
                let pl = self.placement(a.center(), a.normal(), a.reference_vector());
                self.w.add(format!(
                    "CIRCLE('',{},{})",
                    r(pl),
                    real(a.radius() * self.scale)
                ))
            }
            Curve3D::Circle(c) => {
                let pl = self.placement(c.center(), c.normal(), c.reference_vector());
                self.w.add(format!(
                    "CIRCLE('',{},{})",
                    r(pl),
                    real(c.radius() * self.scale)
                ))
            }
            Curve3D::Ellipse(el) => {
                let pl = self.placement(el.center(), el.normal(), el.major_axis());
                self.w.add(format!(
                    "ELLIPSE('',{},{},{})",
                    r(pl),
                    real(el.major_radius() * self.scale),
                    real(el.minor_radius() * self.scale)
                ))
            }
            Curve3D::EllipticalArc(el) => {
                let pl = self.placement(el.center(), el.normal(), el.major_axis());
                self.w.add(format!(
                    "ELLIPSE('',{},{},{})",
                    r(pl),
                    real(el.major_radius() * self.scale),
                    real(el.minor_radius() * self.scale)
                ))
            }
            Curve3D::Nurbs(n) => self.bspline_curve(n),
            Curve3D::Polyline(pl) => {
                let pts: Vec<u64> = pl.points().iter().map(|p| self.point(*p)).collect();
                self.w.add(format!("POLYLINE('',{})", refs(&pts)))
            }
            _ => {
                // Lines (bounded or not) run from the start vertex to the end vertex.
                let (a, b) = (vertices[e.start], vertices[e.end]);
                let d = b - a;
                let len = d.length();
                let p = self.point(a);
                let dir = self.dir(if len > 0.0 {
                    d
                } else {
                    Vector3::new(1.0, 0.0, 0.0)
                });
                let v = self.w.add(format!(
                    "VECTOR('',{},{})",
                    r(dir),
                    real(len.max(1e-12) * self.scale)
                ));
                self.w.add(format!("LINE('',{},{})", r(p), r(v)))
            }
        }
    }

    /// The surface of a face and whether its normal is the kernel surface's normal.
    fn surface(&mut self, x: &XBody, f: &XFace) -> Result<(u64, bool)> {
        let pts = x.face_points(f);
        let probe = pts.first().copied();
        // The written surface's normal at a point, for the analytic forms.
        let agree = |n_step: Vector3| -> bool {
            probe
                .and_then(|p| f.surface.normal_at_point(p).ok())
                .is_none_or(|n| n.dot(n_step) >= 0.0)
        };
        let s = self.scale;
        Ok(match &f.surface {
            Surface::Plane(p) => {
                let n = p.unit_normal();
                let pl = self.placement(p.origin(), n, p.u_direction());
                (self.w.add(format!("PLANE('',{})", r(pl))), agree(n))
            }
            Surface::Cylinder(c) => {
                let pl = self.placement(c.origin(), c.axis(), c.reference_direction());
                let radial = probe.map(|q| {
                    let d = q - c.origin();
                    d - c.axis().normalized() * d.dot(c.axis().normalized())
                });
                let id = self.w.add(format!(
                    "CYLINDRICAL_SURFACE('',{},{})",
                    r(pl),
                    real(c.radius() * s)
                ));
                (id, radial.is_none_or(&agree))
            }
            Surface::Cone(c) => {
                let (o, a, rad, half) = c.get_data();
                let apex = c.apex();
                let a = a.normalized();
                // The axis points the way the cone widens.
                let z = if rad > 0.0 && (o - apex).length() > 0.0 {
                    (o - apex).normalized()
                } else if half < 0.0 {
                    -a
                } else {
                    a
                };
                let pl = self.placement(o, z, c.reference_direction());
                let id = self.w.add(format!(
                    "CONICAL_SURFACE('',{},{},{})",
                    r(pl),
                    real(rad * s),
                    real(half.abs())
                ));
                // The outward normal leans back toward the apex.
                let n = probe.map(|q| {
                    let d = q - apex;
                    let radial = d - z * d.dot(z);
                    let rl = radial.length();
                    if rl == 0.0 {
                        radial
                    } else {
                        radial.normalized() * half.abs().cos() - z * half.abs().sin()
                    }
                });
                (id, n.is_none_or(&agree))
            }
            Surface::Sphere(sp) => {
                let pl = self.placement(
                    sp.origin(),
                    Vector3::new(0.0, 0.0, 1.0),
                    Vector3::new(1.0, 0.0, 0.0),
                );
                let id = self.w.add(format!(
                    "SPHERICAL_SURFACE('',{},{})",
                    r(pl),
                    real(sp.radius() * s)
                ));
                (id, probe.is_none_or(|q| agree(q - sp.origin())))
            }
            Surface::Torus(t) => {
                let pl = self.placement(t.origin(), t.axis(), t.reference_direction());
                let id = self.w.add(format!(
                    "TOROIDAL_SURFACE('',{},{},{})",
                    r(pl),
                    real(t.major_radius() * s),
                    real(t.minor_radius() * s)
                ));
                let n = probe.map(|q| {
                    let ax = t.axis().normalized();
                    let d = q - t.origin();
                    let radial = d - ax * d.dot(ax);
                    let c = if radial.length() > 0.0 {
                        t.origin() + radial.normalized() * t.major_radius()
                    } else {
                        t.origin()
                    };
                    q - c
                });
                (id, n.is_none_or(&agree))
            }
            other => {
                let n = surface_as_nurbs(other, &pts, false)?;
                (self.bspline_surface(&n), true)
            }
        })
    }

    /// The topological items of a body: one solid model per lump of closed shells, one
    /// shell-based surface model for the open shells. Returns (solids, sheets).
    fn body(&mut self, x: &XBody, name: &str) -> Result<(Vec<u64>, Vec<u64>)> {
        let vids: Vec<u64> = x
            .vertices
            .iter()
            .map(|p| {
                let cp = self.point(*p);
                self.w.add(format!("VERTEX_POINT('',{})", r(cp)))
            })
            .collect();
        let mut eids: HashMap<usize, u64> = HashMap::new();
        let mut solids = Vec::new();
        let mut sheet_shells = Vec::new();
        for lump in &x.lumps {
            let mut shell_ids = Vec::new();
            for shell in lump {
                let mut faces = Vec::new();
                for f in &shell.faces {
                    let (surf, agree) = self.surface(x, f)?;
                    let mut bounds = Vec::new();
                    for (k, lp) in f.loops.iter().enumerate() {
                        let real_edges: Vec<_> =
                            lp.iter().filter(|c| !x.edges[c.edge].degenerate).collect();
                        let loop_id = if real_edges.is_empty() {
                            match lp.first() {
                                Some(c) => {
                                    let v = vids[x.edges[c.edge].start];
                                    self.w.add(format!("VERTEX_LOOP('',{})", r(v)))
                                }
                                None => continue,
                            }
                        } else {
                            let mut oes = Vec::new();
                            for c in real_edges {
                                let ec = match eids.get(&c.edge) {
                                    Some(&id) => id,
                                    None => {
                                        let e = &x.edges[c.edge];
                                        let cv = self.curve(e, &x.vertices);
                                        let id = self.w.add(format!(
                                            "EDGE_CURVE('',{},{},{},.T.)",
                                            r(vids[e.start]),
                                            r(vids[e.end]),
                                            r(cv)
                                        ));
                                        eids.insert(c.edge, id);
                                        id
                                    }
                                };
                                oes.push(self.w.add(format!(
                                    "ORIENTED_EDGE('',*,*,{},{})",
                                    r(ec),
                                    logical(c.forward)
                                )));
                            }
                            self.w.add(format!("EDGE_LOOP('',{})", refs(&oes)))
                        };
                        let kind = if k == 0 {
                            "FACE_OUTER_BOUND"
                        } else {
                            "FACE_BOUND"
                        };
                        bounds.push(self.w.add(format!("{kind}('',{},.T.)", r(loop_id))));
                    }
                    if bounds.is_empty() {
                        // A whole closed surface (a sphere or torus with no edges): a
                        // face needs a bound, so it gets a vertex loop at one point of
                        // the surface (a sphere's pole).
                        let Some(p) = whole_surface_point(&f.surface) else {
                            self.events.warning(format!(
                                "a face of {name} has no boundary and is left out"
                            ));
                            continue;
                        };
                        let cp = self.point(p);
                        let v = self.w.add(format!("VERTEX_POINT('',{})", r(cp)));
                        let vl = self.w.add(format!("VERTEX_LOOP('',{})", r(v)));
                        bounds.push(self.w.add(format!("FACE_BOUND('',{},.T.)", r(vl))));
                    }
                    let sense = f.same_sense == agree;
                    faces.push(self.w.add(format!(
                        "ADVANCED_FACE('',{},{},{})",
                        refs(&bounds),
                        r(surf),
                        logical(sense)
                    )));
                }
                let kind = if shell.closed {
                    "CLOSED_SHELL"
                } else {
                    "OPEN_SHELL"
                };
                let id = self.w.add(format!("{kind}('',{})", refs(&faces)));
                shell_ids.push((id, shell.closed));
            }
            if shell_ids.iter().all(|s| s.1) && !shell_ids.is_empty() {
                let outer = shell_ids[0].0;
                let id = if shell_ids.len() == 1 {
                    self.w.add(format!(
                        "MANIFOLD_SOLID_BREP({},{})",
                        string(name),
                        r(outer)
                    ))
                } else {
                    let voids: Vec<u64> = shell_ids[1..]
                        .iter()
                        .map(|s| {
                            self.w
                                .add(format!("ORIENTED_CLOSED_SHELL('',*,{},.F.)", r(s.0)))
                        })
                        .collect();
                    self.w.add(format!(
                        "BREP_WITH_VOIDS({},{},{})",
                        string(name),
                        r(outer),
                        refs(&voids)
                    ))
                };
                solids.push(id);
            } else {
                sheet_shells.extend(shell_ids.iter().map(|s| s.0));
            }
        }
        let sheets = if sheet_shells.is_empty() {
            Vec::new()
        } else {
            vec![self.w.add(format!(
                "SHELL_BASED_SURFACE_MODEL({},{})",
                string(name),
                refs(&sheet_shells)
            ))]
        };
        Ok((solids, sheets))
    }

    /// The presentation of a body colour: a styled item over the representation item.
    fn style(&mut self, item: u64, style: &RenderStyle, name: &str) -> u64 {
        let [rr, g, b, _] = style.color.to_unit();
        let c = self.w.add(format!(
            "COLOUR_RGB({},{},{},{})",
            string(name),
            fraction(rr),
            fraction(g),
            fraction(b)
        ));
        let fasc = self.w.add(format!("FILL_AREA_STYLE_COLOUR('',{})", r(c)));
        let fas = self.w.add(format!("FILL_AREA_STYLE('',({}))", r(fasc)));
        let ssfa = self.w.add(format!("SURFACE_STYLE_FILL_AREA({})", r(fas)));
        let sss = self.w.add(format!("SURFACE_SIDE_STYLE('',({}))", r(ssfa)));
        let ssu = self
            .w
            .add(format!("SURFACE_STYLE_USAGE(.BOTH.,{})", r(sss)));
        let psa = self
            .w
            .add(format!("PRESENTATION_STYLE_ASSIGNMENT(({}))", r(ssu)));
        self.w
            .add(format!("STYLED_ITEM('color',({}),{})", r(psa), r(item)))
    }
}

/// The point a whole closed surface's vertex loop sits at: the pole of a sphere (along
/// the world Z axis, the axis the sphere is written with), the outer equator point of a
/// torus on its reference direction.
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

/// One product of the file: its definition and its shape representation.
#[derive(Clone, Copy)]
struct Product {
    pd: u64,
    sr: u64,
    origin: u64,
}

struct Ctx<'u> {
    u: &'u Universe,
    product_context: u64,
    pd_context: u64,
    styled: Vec<u64>,
    done: HashMap<NodeId, Product>,
}

fn matrix_placement(o: &mut Out<'_>, m: &Matrix4) -> u64 {
    let origin = Point3::new(m.m[0][3], m.m[1][3], m.m[2][3]);
    let z = Vector3::new(m.m[0][2], m.m[1][2], m.m[2][2]);
    let x = Vector3::new(m.m[0][0], m.m[1][0], m.m[2][0]);
    o.placement(origin, z, x)
}

fn product(o: &mut Out<'_>, c: &mut Ctx<'_>, id: NodeId) -> Result<Product> {
    if let Some(p) = c.done.get(&id) {
        return Ok(*p);
    }
    let node = c.u.node(id);
    let name = string(&node.name);
    let prod = o.w.add(format!(
        "PRODUCT({name},{name},'',({}))",
        r(c.product_context)
    ));
    o.w.add(format!(
        "PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,({}))",
        r(prod)
    ));
    let pdf =
        o.w.add(format!("PRODUCT_DEFINITION_FORMATION('',$,{})", r(prod)));
    let pd = o.w.add(format!(
        "PRODUCT_DEFINITION({name},{name},{},{})",
        r(pdf),
        r(c.pd_context)
    ));
    let pds =
        o.w.add(format!("PRODUCT_DEFINITION_SHAPE('','',{})", r(pd)));
    let origin = o.placement(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
    );
    // The shape representation's items are filled in once the children are known.
    let sr = o.w.add(String::new());
    o.w.add(format!(
        "SHAPE_DEFINITION_REPRESENTATION({},{})",
        r(pds),
        r(sr)
    ));
    let me = Product { pd, sr, origin };
    c.done.insert(id, me);
    let mut items = vec![origin];
    let mut solids = Vec::new();
    let mut sheets = Vec::new();
    let mut stack: Vec<NodeId> = node.data.children().iter().rev().copied().collect();
    let mut nauo_n = 0;
    while let Some(ch) = stack.pop() {
        let child = c.u.node(ch);
        match &child.data {
            AtfData::Instance { target, transform } => {
                let sub = product(o, c, *target)?;
                nauo_n += 1;
                let to = matrix_placement(o, transform);
                items.push(to);
                let nauo = o.w.add(format!(
                    "NEXT_ASSEMBLY_USAGE_OCCURRENCE({},{},{},{},{},$)",
                    string(&nauo_n.to_string()),
                    string(&child.name),
                    string(&child.name),
                    r(pd),
                    r(sub.pd)
                ));
                let pds_n =
                    o.w.add(format!("PRODUCT_DEFINITION_SHAPE('','',{})", r(nauo)));
                let idt = o.w.add(format!(
                    "ITEM_DEFINED_TRANSFORMATION('','',{},{})",
                    r(sub.origin),
                    r(to)
                ));
                let rel = o.w.add(format!(
                    "(REPRESENTATION_RELATIONSHIP('','',{},{})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION({})SHAPE_REPRESENTATION_RELATIONSHIP())",
                    r(sub.sr),
                    r(sr),
                    r(idt)
                ));
                o.w.add(format!(
                    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION({},{})",
                    r(rel),
                    r(pds_n)
                ));
            }
            AtfData::Brep { body, .. } => {
                if !child.visible {
                    continue;
                }
                let x = from_body(body)?;
                let (s, sh) = o.body(&x, &child.name)?;
                let style = child.style.and_then(|s| match &c.u.node(s).data {
                    AtfData::RenderStyle(rs) => Some((c.u.node(s).name.clone(), rs.clone())),
                    _ => None,
                });
                if let Some((sname, rs)) = style {
                    for &i in s.iter().chain(&sh) {
                        let st = o.style(i, &rs, &sname);
                        c.styled.push(st);
                    }
                }
                solids.extend(s);
                sheets.extend(sh);
            }
            AtfData::PolygonMesh(_) => {
                o.events
                    .warning(format!("mesh body {} is not written to STEP", child.name));
            }
            d if d.kind().is_container() => {
                stack.extend(d.children().iter().rev().copied());
            }
            _ => {}
        }
    }
    let ctx = o.ctx;
    for (kind, list) in [
        ("ADVANCED_BREP_SHAPE_REPRESENTATION", &solids),
        ("SHAPE_REPRESENTATION", &sheets),
    ] {
        if list.is_empty() {
            continue;
        }
        let mut its = vec![origin];
        its.extend(list.iter().copied());
        let rep = o.w.add(format!("{kind}('',{},{})", refs(&its), r(ctx)));
        o.w.add(format!(
            "SHAPE_REPRESENTATION_RELATIONSHIP('','',{},{})",
            r(sr),
            r(rep)
        ));
    }
    // Material: the name and the density as property definitions.
    if let Some(mid) = node.material
        && let AtfData::Material(m) = &c.u.node(mid).data
    {
        let mname = string(&c.u.node(mid).name);
        let pdm = o.w.add(format!(
            "PROPERTY_DEFINITION('material property','material name',{})",
            r(pd)
        ));
        let dri =
            o.w.add(format!("DESCRIPTIVE_REPRESENTATION_ITEM({mname},{mname})"));
        let rep = o.w.add(format!(
            "REPRESENTATION('material name',({}),{})",
            r(dri),
            r(ctx)
        ));
        o.w.add(format!(
            "PROPERTY_DEFINITION_REPRESENTATION({},{})",
            r(pdm),
            r(rep)
        ));
        if let Some(d) = m.density {
            let kg = o.w.add("(MASS_UNIT()NAMED_UNIT(*)SI_UNIT(.KILO.,.GRAM.))");
            let metre = o.w.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.))");
            let e1 = o.w.add(format!("DERIVED_UNIT_ELEMENT({},1.)", r(kg)));
            let e2 = o.w.add(format!("DERIVED_UNIT_ELEMENT({},-3.)", r(metre)));
            let du = o.w.add(format!("DERIVED_UNIT(({},{}))", r(e1), r(e2)));
            let pdd = o.w.add(format!(
                "PROPERTY_DEFINITION('material property','density',{})",
                r(pd)
            ));
            let mri = o.w.add(format!(
                "MEASURE_REPRESENTATION_ITEM('density',POSITIVE_RATIO_MEASURE({}),{})",
                real(d),
                r(du)
            ));
            let rep =
                o.w.add(format!("REPRESENTATION('density',({}),{})", r(mri), r(ctx)));
            o.w.add(format!(
                "PROPERTY_DEFINITION_REPRESENTATION({},{})",
                r(pdd),
                r(rep)
            ));
        }
    }
    o.w.set(
        sr,
        format!("SHAPE_REPRESENTATION({name},{},{})", refs(&items), r(ctx)),
    );
    Ok(me)
}

/// The header entities of a file.
fn header(
    file_name: &str,
    protocol: StepProtocol,
    options: &StepConsumerOptions,
    stamp: &str,
) -> Vec<String> {
    let mut desc = vec![string(&options.description)];
    if protocol == StepProtocol::Ap242 {
        desc.push(string(PMI_PRACTICE));
    }
    let originating = if options.originating_system.is_empty() {
        format!("{TOOLKIT} {}", env!("CARGO_PKG_VERSION"))
    } else {
        options.originating_system.clone()
    };
    vec![
        format!("FILE_DESCRIPTION(({}),'2;1')", desc.join(",")),
        format!(
            "FILE_NAME({},{},({}),({}),{},{},{})",
            string(file_name),
            string(stamp),
            string(&options.author),
            string(&options.organization),
            string(&format!("{TOOLKIT} STEP writer")),
            string(&originating),
            string(&options.authorization)
        ),
        format!("FILE_SCHEMA(({}))", string(schema(protocol))),
    ]
}

/// Writes a universe as a STEP file: the text of the whole exchange structure.
///
/// `file_name` is the bare target name for the header, `unit` the length unit of the
/// file (a unit STEP cannot state falls back to centimetres) and `stamp` the header time
/// stamp.
///
/// # Errors
/// A body the exchange form cannot take.
pub fn write(
    u: &Universe,
    file_name: &str,
    options: &StepConsumerOptions,
    unit: Option<AtfUnit>,
    stamp: &str,
    events: &mut EventManager,
) -> Result<String> {
    let protocol = StepProtocol::from_value(options.application_protocol);
    let unit = file_unit(unit);
    let mut o = Out {
        w: Writer::default(),
        scale: AtfUnit::Centimeter.factor_to(unit),
        unit,
        ctx: 0,
        events,
    };
    let (schema_name, year) = protocol_definition(protocol);
    let app = o.w.add(format!(
        "APPLICATION_CONTEXT({})",
        string(application_context(protocol))
    ));
    o.w.add(format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard',{},{year},{})",
        string(schema_name),
        r(app)
    ));
    let product_context = o.w.add(format!(
        "PRODUCT_CONTEXT('part definition',{},'mechanical')",
        r(app)
    ));
    let pd_context = o.w.add(format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',{},'design')",
        r(app)
    ));
    let len = length_unit(&mut o.w, o.unit);
    let ang =
        o.w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
    let sol =
        o.w.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
    let unc = o.w.add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),{},'DISTANCE_ACCURACY_VALUE','')",
        real(UNCERTAINTY_CM * o.scale),
        r(len)
    ));
    o.ctx = o.w.add(format!(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({}))GLOBAL_UNIT_ASSIGNED_CONTEXT(({},{},{}))REPRESENTATION_CONTEXT('',''))",
        r(unc),
        r(len),
        r(ang),
        r(sol)
    ));
    let mut c = Ctx {
        u,
        product_context,
        pd_context,
        styled: Vec::new(),
        done: HashMap::new(),
    };
    product(&mut o, &mut c, u.root())?;
    if !c.styled.is_empty() {
        o.w.add(format!(
            "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',{},{})",
            refs(&c.styled),
            r(o.ctx)
        ));
    }
    Ok(o.w.finish(&header(file_name, protocol, options, stamp)))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::atf::model::{AtfNode, Rgba};
    use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};

    /// The kernel primitives the STEP tests use: box, cylinder, pointed cone, sphere,
    /// torus and elliptical cylinder.
    pub(crate) fn primitives() -> Vec<(&'static str, BRepBody)> {
        let m = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            3.0,
            4.0,
        )
        .unwrap();
        let o = Point3::new(0.0, 0.0, 0.0);
        let z2 = Point3::new(0.0, 0.0, 2.0);
        vec![
            ("box", m.create_box(&obb).unwrap()),
            (
                "cylinder",
                m.create_cylinder_or_cone(o, 1.0, z2, 1.0).unwrap().unwrap(),
            ),
            (
                "cone",
                m.create_cylinder_or_cone(o, 1.0, z2, 0.0).unwrap().unwrap(),
            ),
            (
                "frustum",
                m.create_cylinder_or_cone(o, 1.0, z2, 0.5).unwrap().unwrap(),
            ),
            (
                "sphere",
                m.create_sphere(Point3::new(1.0, 2.0, 3.0), 1.5).unwrap(),
            ),
            (
                "torus",
                m.create_torus(o, Vector3::new(0.0, 0.0, 1.0), 3.0, 1.0)
                    .unwrap(),
            ),
            (
                "ellcyl",
                m.create_elliptical_cylinder_or_cone(
                    o,
                    2.0,
                    1.0,
                    z2,
                    2.0,
                    Vector3::new(1.0, 0.0, 0.0),
                )
                .unwrap(),
            ),
        ]
    }

    pub(crate) fn universe(bodies: Vec<(&'static str, BRepBody)>, unit: AtfUnit) -> Universe {
        let mut u = Universe::new("Part 1", Some(unit), false);
        let style = u.add(AtfNode::new(
            "Paint - Blue",
            AtfData::RenderStyle(RenderStyle {
                color: Rgba {
                    r: 0,
                    g: 0,
                    b: 255,
                    a: 255,
                },
                texture: None,
            }),
        ));
        for (name, b) in bodies {
            let mut n = AtfNode::new(
                name,
                AtfData::Brep {
                    body: Box::new(b),
                    solid: true,
                },
            );
            n.style = Some(style);
            u.add_child(u.root(), n);
        }
        u
    }

    #[test]
    fn primitives_as_ap214() {
        let u = universe(primitives(), AtfUnit::Millimeter);
        let mut ev = EventManager::default();
        let text = write(
            &u,
            "part.stp",
            &StepConsumerOptions::default(),
            u.file.length_unit,
            "2026-01-02T03:04:05+00:00",
            &mut ev,
        )
        .unwrap();
        assert!(text.starts_with("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n"));
        assert!(text.contains("FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));"));
        assert!(text.contains("'2026-01-02T03:04:05+00:00'"));
        assert!(text.contains("SI_UNIT(.MILLI.,.METRE.)"));
        assert!(text.contains("LENGTH_MEASURE(0.01)"));
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 7);
        for e in [
            "CYLINDRICAL_SURFACE",
            "CONICAL_SURFACE",
            "SPHERICAL_SURFACE",
            "TOROIDAL_SURFACE",
            "B_SPLINE_SURFACE_WITH_KNOTS",
            "PLANE(",
        ] {
            assert!(text.contains(e), "{e}");
        }
        assert_eq!(text.matches("STYLED_ITEM('color'").count(), 7);
        assert!(text.contains("COLOUR_RGB('Paint - Blue',0.,0.,1.)"));
        assert!(ev.events().is_empty(), "{:?}", ev.events());
        let ex = super::super::p21::parse(text.as_bytes()).unwrap();
        assert_eq!(ex.all("PRODUCT").len(), 1);
    }
}

//! The STEP writer: product structure, units, colours and materials, and the exact
//! B-Rep of every body (advanced faces on analytic surfaces where the surface is
//! analytic, B-splines otherwise; edge curves without parameter-space curves).

use std::collections::{HashMap, HashSet};

use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point3, Vector3};
use cw_nurbs::NurbsSurface;

use super::p21::{Writer, logical, r, real, reals, refs, string};
use crate::atf::extension::ExtensionData;
use crate::atf::model::{AtfData, AtfMesh, NodeId, RenderStyle, Universe};
use crate::atf::processor::EventManager;
use crate::error::Result;
use crate::ext::physical_material::{
    PHYSICAL_MATERIAL_TYPE_ID, PhysicalMaterialExtensionData2, mass_code, split_unit, volume_code,
};
use crate::formats::exchange::{XBody, XEdge, XFace, face_walk, from_body, surface_as_nurbs};
use crate::options::{StepConsumerOptions, StepProtocol};
use crate::units::AtfUnit;

#[path = "write_pmi.rs"]
pub mod pmi;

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

/// Writes a number to 15 significant digits (colour fractions).
fn fraction(v: f64) -> String {
    real(format!("{v:.14e}").parse().unwrap_or(v))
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
        AtfUnit::Yard => conv(w, "YARD", 914.4),
        AtfUnit::Mile => conv(w, "MILE", 1_609_344.0),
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
    /// Units made once and found again by name (the context length unit and the
    /// material units).
    named_units: HashMap<String, u64>,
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
                reals(&wts)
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
        self.basis(&e.curve, vertices[e.start], vertices[e.end])
    }

    /// The basis curve entity of a curve; a line runs from `a` to `b`.
    fn basis(&mut self, curve: &Curve3D, a: Point3, b: Point3) -> u64 {
        match curve {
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
                // Lines (bounded or not) run from the start point to the end point.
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
    /// shell-based surface model for the open shells, and the face entity of every face
    /// in walk order (none for a face left out).
    fn body(&mut self, x: &XBody, name: &str) -> Result<BodyOut> {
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
        let mut face_out = Vec::new();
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
                            face_out.push(None);
                            continue;
                        };
                        let cp = self.point(p);
                        let v = self.w.add(format!("VERTEX_POINT('',{})", r(cp)));
                        let vl = self.w.add(format!("VERTEX_LOOP('',{})", r(v)));
                        bounds.push(self.w.add(format!("FACE_BOUND('',{},.T.)", r(vl))));
                    }
                    let sense = f.same_sense == agree;
                    let face = self.w.add(format!(
                        "ADVANCED_FACE('',{},{},{})",
                        refs(&bounds),
                        r(surf),
                        logical(sense)
                    ));
                    faces.push(face);
                    face_out.push(Some(face));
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
        Ok(BodyOut {
            solids,
            sheets,
            faces: face_out,
        })
    }

    /// A free (wireframe) curve: bounded curves are trimmed at their end points.
    fn free_curve(&mut self, c: &Curve3D) -> Option<u64> {
        if let Curve3D::InfiniteLine(l) = c {
            let o = l.origin();
            return Some(self.basis(c, o, o + l.direction()));
        }
        let range = c.parameter_range();
        let a = c.evaluate(range.start, 0).ok()?.point;
        let b = c.evaluate(range.end, 0).ok()?.point;
        let basis = self.basis(c, a, b);
        match c {
            Curve3D::Line(_) | Curve3D::Arc(_) | Curve3D::EllipticalArc(_) => {
                let (pa, pb) = (self.point(a), self.point(b));
                Some(self.w.add(format!(
                    "TRIMMED_CURVE('',{},({}),({}),.T.,.CARTESIAN.)",
                    r(basis),
                    r(pa),
                    r(pb)
                )))
            }
            _ => Some(basis),
        }
    }

    /// A triangle mesh as a complex triangulated surface set, one strip per triangle.
    /// The set is a representation item of its own: a tessellated solid wrapping it
    /// (with no geometric link) is not read by every STEP reader.
    fn mesh(&mut self, m: &AtfMesh, name: &str) -> Option<u64> {
        if m.triangles.is_empty() {
            return None;
        }
        let s = self.scale;
        let pts: Vec<String> = m
            .positions
            .iter()
            .map(|p| reals(&[p.x * s, p.y * s, p.z * s]))
            .collect();
        let coords = self.w.add(format!(
            "COORDINATES_LIST('',{},({}))",
            m.positions.len(),
            pts.join(",")
        ));
        let normals = if m.normals.len() == m.positions.len()
            && m.normals.iter().all(|n| n.length() > 1e-15)
        {
            m.normals
                .iter()
                .map(|n| reals(&[n.x, n.y, n.z]))
                .collect::<Vec<_>>()
                .join(",")
        } else {
            String::new()
        };
        let strips: Vec<String> = m
            .triangles
            .iter()
            .map(|t| format!("({},{},{})", t[0] + 1, t[1] + 1, t[2] + 1))
            .collect();
        Some(self.w.add(format!(
            "COMPLEX_TRIANGULATED_SURFACE_SET({},{},{},({normals}),(),({}),())",
            string(name),
            r(coords),
            m.positions.len(),
            strips.join(",")
        )))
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
        let name = string(name);
        let fasc = self
            .w
            .add(format!("FILL_AREA_STYLE_COLOUR({name},{})", r(c)));
        let fas = self.w.add(format!("FILL_AREA_STYLE({name},({}))", r(fasc)));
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

/// The items written for one body.
struct BodyOut {
    solids: Vec<u64>,
    sheets: Vec<u64>,
    faces: Vec<Option<u64>>,
}

struct Ctx<'u> {
    u: &'u Universe,
    protocol: StepProtocol,
    /// The objects the run admitted; every object when absent.
    admitted: Option<&'u HashSet<NodeId>>,
    product_context: u64,
    pd_context: u64,
    styled: Vec<u64>,
    invisible: Vec<u64>,
    done: HashMap<NodeId, Product>,
    /// Whether semantic PMI is written (AP242 with the option on).
    semantic_pmi: bool,
    pmi: pmi::Counters,
    /// The faces of the products written so far that PMI may name.
    pmi_faces: Vec<pmi::FaceRef>,
}

impl Ctx<'_> {
    /// Whether an object is written: admitted by the run, or, without a run, visible.
    fn writes(&self, id: NodeId) -> bool {
        match self.admitted {
            Some(a) => a.contains(&id),
            None => self.u.node(id).visible,
        }
    }

    /// The render style of a style node.
    fn style_of(&self, s: NodeId) -> Option<(String, RenderStyle)> {
        match &self.u.node(s).data {
            AtfData::RenderStyle(rs) => Some((self.u.node(s).name.clone(), rs.clone())),
            _ => None,
        }
    }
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
    let mut meshes = Vec::new();
    let mut curve_sets = Vec::new();
    let mut geoset = Vec::new();
    // (body key, sub-entity id, face entity, in a solid) of the faces PMI may name.
    let mut pmi_faces: Vec<(String, String, u64, bool)> = Vec::new();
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
                if !c.writes(ch) {
                    continue;
                }
                let x = from_body(body)?;
                let out = o.body(&x, &child.name)?;
                let mut styled_here = Vec::new();
                if let Some((sname, rs)) = child.style.and_then(|s| c.style_of(s)) {
                    for &i in out.solids.iter().chain(&out.sheets) {
                        styled_here.push(o.style(i, &rs, &sname));
                    }
                }
                if !child.face_styles.is_empty() {
                    let walk = face_walk(body);
                    for (fid, sid) in &child.face_styles {
                        let Some(k) = walk.iter().position(|f| f == fid) else {
                            continue;
                        };
                        let (Some(Some(face)), Some((sname, rs))) =
                            (out.faces.get(k), c.style_of(*sid))
                        else {
                            continue;
                        };
                        styled_here.push(o.style(*face, &rs, &sname));
                    }
                }
                if !child.visible {
                    if styled_here.is_empty() {
                        // Invisibility lists styled items: give the body a null style.
                        for &i in out.solids.iter().chain(&out.sheets) {
                            let psa =
                                o.w.add("PRESENTATION_STYLE_ASSIGNMENT((NULL_STYLE(.NULL.)))");
                            styled_here.push(o.w.add(format!(
                                "STYLED_ITEM('',({}),{})",
                                r(psa),
                                r(i)
                            )));
                        }
                    }
                    c.invisible.extend(styled_here.iter().copied());
                }
                c.styled.extend(styled_here);
                if c.semantic_pmi && !child.sub_entities.is_empty() {
                    let walk = face_walk(body);
                    let key = child
                        .persistent_id
                        .clone()
                        .unwrap_or_else(|| child.name.clone());
                    for (fid, sub) in &child.sub_entities {
                        if let Some(k) = walk.iter().position(|f| f == fid)
                            && let Some(Some(face)) = out.faces.get(k)
                        {
                            pmi_faces.push((
                                key.clone(),
                                sub.clone(),
                                *face,
                                !out.solids.is_empty(),
                            ));
                        }
                    }
                }
                solids.extend(out.solids);
                sheets.extend(out.sheets);
            }
            AtfData::PolygonMesh(m) => {
                if !c.writes(ch) {
                    continue;
                }
                if c.protocol != StepProtocol::Ap242 {
                    o.events.warning(format!(
                        "mesh body {} is written to AP242 files only",
                        child.name
                    ));
                    continue;
                }
                if let Some(id) = o.mesh(m, &child.name) {
                    if let Some((sname, rs)) = child.style.and_then(|s| c.style_of(s)) {
                        let st = o.style(id, &rs, &sname);
                        c.styled.push(st);
                    }
                    meshes.push(id);
                }
            }
            AtfData::GeometricSet { children } => {
                if !c.writes(ch) {
                    continue;
                }
                let mut members = Vec::new();
                let mut inner: Vec<NodeId> = children.iter().rev().copied().collect();
                while let Some(m) = inner.pop() {
                    if !c.writes(m) {
                        continue;
                    }
                    match &c.u.node(m).data {
                        AtfData::Curve(cv) => members.extend(o.free_curve(cv)),
                        AtfData::Point(p) => members.push(o.point(*p)),
                        AtfData::GeometricSet { children } => {
                            inner.extend(children.iter().rev().copied());
                        }
                        AtfData::Sketch { curves, points, .. } => {
                            members.extend(curves.iter().filter_map(|cv| o.free_curve(cv)));
                            members.extend(points.iter().map(|p| o.point(*p)));
                        }
                        _ => {}
                    }
                }
                if !members.is_empty() {
                    curve_sets.push(o.w.add(format!(
                        "GEOMETRIC_CURVE_SET({},{})",
                        string(&child.name),
                        refs(&members)
                    )));
                }
            }
            AtfData::Sketch { curves, points, .. } => {
                if !c.writes(ch) {
                    continue;
                }
                let mut members: Vec<u64> =
                    curves.iter().filter_map(|cv| o.free_curve(cv)).collect();
                members.extend(points.iter().map(|p| o.point(*p)));
                if !members.is_empty() {
                    curve_sets.push(o.w.add(format!(
                        "GEOMETRIC_CURVE_SET({},{})",
                        string(&child.name),
                        refs(&members)
                    )));
                }
            }
            AtfData::Curve(cv) => {
                if c.writes(ch) {
                    geoset.extend(o.free_curve(cv));
                }
            }
            AtfData::Point(p) => {
                if c.writes(ch) {
                    let pt = o.point(*p);
                    geoset.push(pt);
                }
            }
            AtfData::WorkPlane {
                origin: po,
                normal,
                x_axis,
            } => {
                if c.writes(ch) {
                    let pl = o.placement(*po, *normal, *x_axis);
                    let plane = o.w.add(format!("PLANE({},{})", string(&child.name), r(pl)));
                    geoset.push(plane);
                }
            }
            d if d.kind().is_container() => {
                stack.extend(d.children().iter().rev().copied());
            }
            _ => {}
        }
    }
    let ctx = o.ctx;
    let mut solid_rep = None;
    let mut sheet_rep = None;
    for (kind, list) in [
        ("ADVANCED_BREP_SHAPE_REPRESENTATION", &solids),
        ("SHAPE_REPRESENTATION", &sheets),
        ("TESSELLATED_SHAPE_REPRESENTATION", &meshes),
    ] {
        if list.is_empty() {
            continue;
        }
        let mut its = vec![origin];
        its.extend(list.iter().copied());
        if kind == "TESSELLATED_SHAPE_REPRESENTATION" {
            its.remove(0);
        }
        let rep = o.w.add(format!("{kind}('',{},{})", refs(&its), r(ctx)));
        match kind {
            "ADVANCED_BREP_SHAPE_REPRESENTATION" => solid_rep = Some(rep),
            "SHAPE_REPRESENTATION" => sheet_rep = Some(rep),
            _ => {}
        }
        o.w.add(format!(
            "SHAPE_REPRESENTATION_RELATIONSHIP('','',{},{})",
            r(sr),
            r(rep)
        ));
    }
    if !curve_sets.is_empty() {
        if c.protocol == StepProtocol::Ap242 {
            let rep = o.w.add(format!(
                "CONSTRUCTIVE_GEOMETRY_REPRESENTATION('',{},{})",
                refs(&curve_sets),
                r(ctx)
            ));
            o.w.add(format!(
                "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP('','',{},{})",
                r(sr),
                r(rep)
            ));
        } else {
            let mut its = vec![origin];
            its.extend(curve_sets.iter().copied());
            let rep = o.w.add(format!(
                "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION('',{},{})",
                refs(&its),
                r(ctx)
            ));
            o.w.add(format!(
                "SHAPE_REPRESENTATION_RELATIONSHIP('','',{},{})",
                r(sr),
                r(rep)
            ));
        }
    }
    if !geoset.is_empty() {
        let set =
            o.w.add(format!("GEOMETRIC_SET('GEOSET',{})", refs(&geoset)));
        let rep = o.w.add(format!(
            "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION('',({},{}),{})",
            r(origin),
            r(set),
            r(ctx)
        ));
        o.w.add(format!(
            "SHAPE_REPRESENTATION_RELATIONSHIP('','',{},{})",
            r(sr),
            r(rep)
        ));
    }
    // The faces PMI may name, kept for this product and every product written later:
    // an aspect's usage names the representation that holds its face, which may be a
    // product below the one carrying the PMI.
    c.pmi_faces
        .extend(pmi_faces.iter().filter_map(|(key, sub, face, solid)| {
            let rep = if *solid { solid_rep } else { sheet_rep }?;
            Some(pmi::FaceRef {
                key: key.clone(),
                sub: sub.clone(),
                face: *face,
                rep,
            })
        }));
    // Semantic PMI of the product (AP242): its aspects are of this product's shape.
    if c.semantic_pmi
        && let Some(ext) = node.extension(crate::ext::pmi::SemanticExtensionData::TYPE_ID)
    {
        match crate::ext::pmi::SemanticExtensionData::from_bytes(&ext.data) {
            Ok(data) => {
                let faces = std::mem::take(&mut c.pmi_faces);
                pmi::write(o, &mut c.pmi, &data, pd, pds, &faces);
                c.pmi_faces = faces;
            }
            Err(e) => o
                .events
                .warning(format!("the PMI of {} is unreadable: {e}", node.name)),
        }
    }
    // Material: the physical-material extension data of the part, as the material name and
    // the density property definitions.
    if let Some(content) = node.extension(PHYSICAL_MATERIAL_TYPE_ID)
        && let Ok(m) = PhysicalMaterialExtensionData2::from_content(content)
    {
        material(o, &m, pd);
    }
    o.w.set(
        sr,
        format!("SHAPE_REPRESENTATION({name},{},{})", refs(&items), r(ctx)),
    );
    Ok(me)
}

/// The name a length unit is found again by.
fn unit_key(unit: AtfUnit) -> &'static str {
    match unit {
        AtfUnit::Meter => "meter",
        AtfUnit::Millimeter => "millimeter",
        AtfUnit::Inch => "inch",
        AtfUnit::Foot => "foot",
        AtfUnit::Yard => "yard",
        AtfUnit::Mile => "mile",
        _ => "centimeter",
    }
}

/// The length unit of a volume code: metre, millimetre, inch, foot, yard and mile;
/// everything else (the centimetre, the mil, no unit) is the centimetre. A unit already
/// made under the same name is reused.
fn volume_length_unit(o: &mut Out<'_>, code: i32) -> u64 {
    let unit = match code {
        11 => AtfUnit::Meter,
        14 => AtfUnit::Millimeter,
        28 => AtfUnit::Inch,
        31 => AtfUnit::Foot,
        32 => AtfUnit::Yard,
        33 => AtfUnit::Mile,
        _ => AtfUnit::Centimeter,
    };
    let key = unit_key(unit);
    if let Some(&id) = o.named_units.get(key) {
        return id;
    }
    let id = length_unit(&mut o.w, unit);
    o.named_units.insert(key.to_string(), id);
    id
}

/// The mass unit of a mass code: the kilogram as an SI unit, the others as conversion-based
/// units of the kilogram (made once per name); `None` for an unknown code.
fn mass_unit(o: &mut Out<'_>, code: i32) -> Option<u64> {
    let (name, kg) = match code {
        36 => ("milligram", 1e-6),
        37 => ("gram", 0.001),
        38 => return Some(o.w.add("(MASS_UNIT()NAMED_UNIT(*)SI_UNIT(.KILO.,.GRAM.))")),
        39 => ("tonne", 1000.0),
        40 => ("pound", 0.453_592_37),
        41 => ("ounce", 0.028_349_523_125),
        42 => ("slug", 14.593_903),
        43 => ("ton", 907.184_74),
        _ => return None,
    };
    if let Some(&id) = o.named_units.get(name) {
        return Some(id);
    }
    let mwu = o.w.add("");
    let base = o.w.add("(MASS_UNIT()NAMED_UNIT(*)SI_UNIT(.KILO.,.GRAM.))");
    o.w.set(
        mwu,
        format!(
            "MASS_MEASURE_WITH_UNIT(MASS_MEASURE({}),{})",
            real(kg),
            r(base)
        ),
    );
    let id = o.w.add("");
    let dims = o.w.add("DIMENSIONAL_EXPONENTS(0.,1.,0.,0.,0.,0.,0.)");
    o.w.set(
        id,
        format!(
            "(CONVERSION_BASED_UNIT({},{})MASS_UNIT()NAMED_UNIT({}))",
            string(name),
            r(mwu),
            r(dims)
        ),
    );
    o.named_units.insert(name.to_string(), id);
    Some(id)
}

/// The material property definitions of a part: the material name (its descriptive item
/// is filled only for a non-empty name) and the density of the part from property 0 (the
/// default value 0 when absent), in the derived unit its unit string names: the mass unit
/// to the power 1 and the length unit to the power −3, each only when known.
fn material(o: &mut Out<'_>, m: &PhysicalMaterialExtensionData2, pd: u64) {
    let ctx = o.ctx;
    let pdm = o.w.add(format!(
        "PROPERTY_DEFINITION('material property','material name',{})",
        r(pd)
    ));
    let dri = if m.material_name().is_empty() {
        o.w.add("DESCRIPTIVE_REPRESENTATION_ITEM($,$)")
    } else {
        let n = string(m.material_name());
        o.w.add(format!("DESCRIPTIVE_REPRESENTATION_ITEM({n},{n})"))
    };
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
    let (density, _) = m.material_property(cw_materials::physical::prop::DENSITY);
    let pdd = o.w.add(format!(
        "PROPERTY_DEFINITION('material property','density of part',{})",
        r(pd)
    ));
    let mri = o.w.add("");
    let du = o.w.add("");
    let (mass, volume) = split_unit(&density.unit);
    let mut elements = Vec::new();
    if let Some(mu) = mass_unit(o, mass_code(mass)) {
        elements.push(o.w.add(format!("DERIVED_UNIT_ELEMENT({},1.)", r(mu))));
    }
    let lu = volume_length_unit(o, volume_code(volume));
    elements.push(o.w.add(format!("DERIVED_UNIT_ELEMENT({},-3.)", r(lu))));
    o.w.set(du, format!("DERIVED_UNIT({})", refs(&elements)));
    o.w.set(
        mri,
        format!(
            "MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE({}),{})",
            real(density.value),
            r(du)
        ),
    );
    let rep =
        o.w.add(format!("REPRESENTATION('density',({}),{})", r(mri), r(ctx)));
    o.w.add(format!(
        "PROPERTY_DEFINITION_REPRESENTATION({},{})",
        r(pdd),
        r(rep)
    ));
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
/// stamp. Every visible object is written.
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
    write_admitted(u, None, file_name, options, unit, stamp, events)
}

/// As [`write`], writing the objects of `admitted` (the objects a translation run
/// passed to the consumer), visible or not; hidden ones are listed as invisible.
///
/// # Errors
/// A body the exchange form cannot take.
pub fn write_admitted(
    u: &Universe,
    admitted: Option<&HashSet<NodeId>>,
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
        named_units: HashMap::new(),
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
    o.named_units.insert(unit_key(o.unit).to_string(), len);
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
        protocol,
        admitted,
        product_context,
        pd_context,
        styled: Vec::new(),
        invisible: Vec::new(),
        done: HashMap::new(),
        semantic_pmi: protocol == StepProtocol::Ap242 && options.want_semantic_pmi,
        pmi: pmi::Counters::default(),
        pmi_faces: Vec::new(),
    };
    product(&mut o, &mut c, u.root())?;
    if !c.styled.is_empty() {
        o.w.add(format!(
            "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',{},{})",
            refs(&c.styled),
            r(o.ctx)
        ));
    }
    if !c.invisible.is_empty() {
        o.w.add(format!("INVISIBILITY({})", refs(&c.invisible)));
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
                m.create_cylinder_or_cone(o, 1.0, z2, 1.0).unwrap(),
            ),
            ("cone", m.create_cylinder_or_cone(o, 1.0, z2, 0.0).unwrap()),
            (
                "frustum",
                m.create_cylinder_or_cone(o, 1.0, z2, 0.5).unwrap(),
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

    /// PMI on an assembly naming a face of a body in a part below it: the aspect is of
    /// the assembly's shape and its usage names the part's representation that holds the
    /// face.
    #[test]
    fn assembly_pmi_names_the_representation_holding_the_face() {
        use crate::atf::extension::{ExtensionData, ExtensionDataContent};
        use crate::ext::pmi::{PmiObject, PmiObjectKind, SemanticExtensionData, SubEntityRef};
        let mut prims = primitives();
        prims.truncate(1);
        let (_, b) = prims.remove(0);
        let walk = face_walk(&b);
        let mut u = Universe::new("Asm", Some(AtfUnit::Millimeter), true);
        let part = u.add(AtfNode::new(
            "Part",
            AtfData::Part {
                children: Vec::new(),
            },
        ));
        let mut body = AtfNode::new(
            "Body",
            AtfData::Brep {
                body: Box::new(b),
                solid: true,
            },
        );
        body.persistent_id = Some("b1".into());
        body.sub_entities.push((walk[0], "s0".into()));
        u.add_child(part, body);
        u.add_child(
            u.root(),
            AtfNode::new(
                "Part:1",
                AtfData::Instance {
                    target: part,
                    transform: Matrix4::IDENTITY,
                },
            ),
        );
        let mut d = SemanticExtensionData::default();
        d.add_object(PmiObject {
            id: "sa1".into(),
            name: "Face".into(),
            description: String::new(),
            attributes: Vec::new(),
            kind: PmiObjectKind::ShapeAspect {
                items: vec![SubEntityRef {
                    path: vec!["occ".into(), "b1".into()],
                    sub_entity_id: "s0".into(),
                }],
                whole_component: false,
            },
        });
        let root = u.root();
        u.node_mut(root).extensions.push(ExtensionDataContent::new(
            SemanticExtensionData::TYPE_ID,
            d.to_bytes(),
        ));
        let options = StepConsumerOptions {
            application_protocol: 3,
            want_semantic_pmi: true,
            ..StepConsumerOptions::default()
        };
        let mut ev = EventManager::default();
        let text = write(
            &u,
            "a.stp",
            &options,
            Some(AtfUnit::Millimeter),
            "t",
            &mut ev,
        )
        .unwrap();
        let line = |needle: &str| -> String {
            text.lines()
                .find(|l| l.contains(needle))
                .unwrap_or_else(|| panic!("{needle}"))
                .to_string()
        };
        let id = |l: &str| l.split('=').next().unwrap().trim().to_string();
        let args = |l: &str| {
            let a = &l[l.find('(').unwrap() + 1..l.rfind(')').unwrap()];
            a.split(',')
                .map(|x| x.trim().to_string())
                .collect::<Vec<_>>()
        };
        let pd_asm = id(&line("PRODUCT_DEFINITION('Asm'"));
        let pds_asm = id(&line(&format!("PRODUCT_DEFINITION_SHAPE('','',{pd_asm})")));
        let aspect = line("SHAPE_ASPECT('Face'");
        assert_eq!(args(&aspect)[2], pds_asm);
        let usage = args(&line("GEOMETRIC_ITEM_SPECIFIC_USAGE("));
        assert_eq!(usage[2], id(&aspect));
        let rep = line(&format!("{}=ADVANCED_BREP_SHAPE_REPRESENTATION(", usage[3]));
        // The representation is the part's, related to the part's shape representation.
        let pd_part = id(&line("PRODUCT_DEFINITION('Part'"));
        let pds_part = id(&line(&format!("PRODUCT_DEFINITION_SHAPE('','',{pd_part})")));
        let sdr = args(&line(&format!(
            "SHAPE_DEFINITION_REPRESENTATION({pds_part},"
        )));
        assert!(text.contains(&format!(
            "SHAPE_REPRESENTATION_RELATIONSHIP('','',{},{})",
            sdr[1],
            id(&rep)
        )));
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

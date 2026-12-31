//! Records to bodies: the walk from each `body` record through its lumps, shells, faces,
//! loops and coedges to the exchange form, with the geometry rebuilt as kernel curves
//! and surfaces.

use std::cell::Cell;
use std::collections::HashMap;

use cw_geom::blend::RollingBall;
use cw_geom::{
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalCone, EllipticalCylinder,
    InfiniteLine3D, Line3D, NurbsCurve3, NurbsSurface, NurbsSurfaceProperties, Plane, Sphere,
    Surface, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};

use super::form::{XBody, XCoedge, XEdge, XFace, XShell};
use super::geometry::trim_curve;
use crate::acis::layout::{self, Version};
use crate::acis::model::{Cursor, Decoded, RawRecord, Tok, bad};
use crate::acis::{AcisError, Result};
use crate::header::{FUSION_UNITS, HISTORY_FLAG, history_units};

/// A placement applied to everything a body holds: its transform record and the file's
/// unit, as `p ↦ ((p·A)·s + t)·u`.
#[derive(Clone, Copy, Debug)]
struct Place {
    rows: [[f64; 3]; 3],
    t: [f64; 3],
    s: f64,
    u: f64,
}

impl Place {
    fn point(&self, p: [f64; 3]) -> Point3 {
        let mut q = [0.0; 3];
        for (k, qk) in q.iter_mut().enumerate() {
            *qk = (p[0] * self.rows[0][k] + p[1] * self.rows[1][k] + p[2] * self.rows[2][k])
                * self.s
                + self.t[k];
            *qk *= self.u;
        }
        Point3::new(q[0], q[1], q[2])
    }

    fn dir(&self, d: [f64; 3]) -> Vector3 {
        let mut q = [0.0; 3];
        for (k, qk) in q.iter_mut().enumerate() {
            *qk = d[0] * self.rows[0][k] + d[1] * self.rows[1][k] + d[2] * self.rows[2][k];
        }
        Vector3::new(q[0], q[1], q[2])
    }

    fn length(&self, l: f64) -> f64 {
        l * self.s * self.u
    }

    /// Whether the placement mirrors (loops then run the other way round).
    fn mirrors(&self) -> bool {
        let r = self.rows;
        let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        det * self.s < 0.0
    }
}

/// A refusal: the record type that cannot be read and why.
pub fn refused(record: &str, why: &str) -> AcisError {
    AcisError::Unsupported(format!("ACIS record {record}: {why}"))
}

/// The file's records with the lookups the walk needs.
#[derive(Debug)]
pub struct Reader<'a> {
    d: &'a Decoded,
    v: Version,
    /// Every subtype block that is not a reference, in file order: (record, token index
    /// of the block's first token after the opening brace).
    subtypes: Vec<(usize, usize)>,
}

/// The surface of a face as read: the kernel surface and the normal the record defines
/// at a point.
struct FaceSurface {
    surface: Surface,
    /// The record's own normal direction at a point near it.
    normal: Box<dyn Fn(Point3) -> Option<Vector3>>,
    /// The exact parameterization of a rolling-ball blend's fitted spline.
    blend: Option<RollingBall>,
}

impl<'a> Reader<'a> {
    /// A reader over decoded records.
    #[must_use]
    pub fn new(d: &'a Decoded) -> Self {
        let mut subtypes = Vec::new();
        for (ri, r) in d.records.iter().enumerate() {
            for (ti, t) in r.toks.iter().enumerate() {
                if matches!(t, Tok::Open) {
                    let is_ref = matches!(r.toks.get(ti + 1),
                        Some(Tok::Ident(n) | Tok::Word(n)) if n == "ref");
                    if !is_ref {
                        subtypes.push((ri, ti + 1));
                    }
                }
            }
        }
        Self {
            d,
            v: Version::from_header(d.header.version),
            subtypes,
        }
    }

    fn rec(&self, p: i64) -> Result<&'a RawRecord> {
        usize::try_from(p)
            .ok()
            .and_then(|i| self.d.records.get(i))
            .ok_or_else(|| bad(format!("pointer ${p} out of range")))
    }

    /// A cursor after the common head of an entity record (attribute pointer, the
    /// integer that follows it, and the pattern pointer from 7.0 on).
    fn entity(&self, p: i64, kind: &str) -> Result<(&'a RawRecord, Cursor<'a>)> {
        let r = self.rec(p)?;
        let base = r.name.rsplit('-').next().unwrap_or_default();
        if base != kind {
            return Err(bad(format!("${p} is a {} record, not a {kind}", r.name)));
        }
        let mut c = Cursor::new(&r.toks, &r.name);
        c.ptr()?;
        if self.v.has_entity_id() {
            c.int()?;
        }
        // Transforms carry no pattern pointer.
        if self.v.has_pattern() && kind != "transform" {
            c.ptr()?;
        }
        Ok((r, c))
    }

    /// Indexes of the `body` records.
    #[must_use]
    pub fn bodies(&self) -> Vec<i64> {
        (0..self.d.records.len())
            .filter(|&i| self.d.records[i].name == "body")
            .map(|i| i as i64)
            .collect()
    }

    /// The colour set on the entity record at `p` (red, green, blue and alpha, 0 to 1):
    /// its RGB attribute, else the entry its colour-number attribute names.
    #[must_use]
    pub fn color(&self, p: i64) -> Option<[f64; 4]> {
        let mut c = Cursor::new(&self.rec(p).ok()?.toks, "entity");
        let mut at = c.ptr().ok()?;
        let mut numbered = None;
        for _ in 0..self.d.records.len() {
            if at < 0 {
                break;
            }
            let r = self.rec(at).ok()?;
            let (_, mut c) = self.entity(at, "attrib").ok()?;
            at = c.ptr().ok()?;
            let (_previous, _owner) = (c.ptr().ok()?, c.ptr().ok()?);
            if r.name == "rgb_color-st-attrib" {
                let [red, green, blue] = [c.real().ok()?, c.real().ok()?, c.real().ok()?];
                // Later versions add the opacity.
                let alpha = c.real().unwrap_or(1.0);
                return Some([red, green, blue, alpha].map(|v| v.clamp(0.0, 1.0)));
            }
            if r.name == "colour-tsl-attrib" && numbered.is_none() {
                numbered = c.int().ok();
            }
        }
        // Black, red, green, blue, cyan, yellow, magenta, white.
        let [red, green, blue] = match numbered?.unsigned_abs() % 8 {
            0 => [0.0, 0.0, 0.0],
            1 => [1.0, 0.0, 0.0],
            2 => [0.0, 1.0, 0.0],
            3 => [0.0, 0.0, 1.0],
            4 => [0.0, 1.0, 1.0],
            5 => [1.0, 1.0, 0.0],
            6 => [1.0, 0.0, 1.0],
            _ => [1.0, 1.0, 1.0],
        };
        Some([red, green, blue, 1.0])
    }

    fn place(&self, transform: i64) -> Result<Place> {
        let h = &self.d.header;
        // A body saved with its modelling history carries the writing kernel's version
        // where the units go; its model unit is the centimetre like any other stored body.
        let version_in_units =
            h.flags & HISTORY_FLAG != 0 && h.units == history_units(h.kernel.as_bytes());
        let u = if version_in_units {
            FUSION_UNITS / 10.0
        } else {
            h.units / 10.0
        };
        let mut p = Place {
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0; 3],
            s: 1.0,
            // A header without a usable unit leaves the coordinates as centimetres.
            u: if u.is_finite() && u > 0.0 { u } else { 1.0 },
        };
        if transform >= 0 {
            let (_, mut c) = self.entity(transform, "transform")?;
            p.rows = [c.vec3()?, c.vec3()?, c.vec3()?];
            p.t = c.vec3()?;
            p.s = c.real()?;
        }
        Ok(p)
    }

    /// Whether the body record at `p` holds wires: its own, or one of its shells'.
    #[must_use]
    pub fn has_wires(&self, p: i64) -> bool {
        let shell_wires = |mut shell: i64| -> Result<bool> {
            for _ in 0..self.d.records.len() {
                if shell < 0 {
                    break;
                }
                let (_, mut c) = self.entity(shell, "shell")?;
                shell = c.ptr()?;
                let (_subshell, _face) = (c.ptr()?, c.ptr()?);
                if c.ptr()? >= 0 {
                    return Ok(true);
                }
            }
            Ok(false)
        };
        let body_wires = || -> Result<bool> {
            let (_, mut c) = self.entity(p, "body")?;
            let mut lump = c.ptr()?;
            if c.ptr()? >= 0 {
                return Ok(true);
            }
            for _ in 0..self.d.records.len() {
                if lump < 0 {
                    break;
                }
                let (_, mut c) = self.entity(lump, "lump")?;
                lump = c.ptr()?;
                if shell_wires(c.ptr()?)? {
                    return Ok(true);
                }
            }
            Ok(false)
        };
        body_wires().unwrap_or(false)
    }

    /// The exchange form of the body record at `p`.
    ///
    /// # Errors
    /// A malformed record, or geometry this reader refuses.
    pub fn body(&self, p: i64) -> Result<XBody> {
        let (_, mut c) = self.entity(p, "body")?;
        let mut lump = c.ptr()?;
        let _wire = c.ptr()?;
        let place = self.place(c.ptr()?)?;
        let mut b = Build {
            rd: self,
            place,
            x: XBody::default(),
            vertices: HashMap::new(),
            edges: HashMap::new(),
            depth: Cell::new(0),
        };
        let mut guard = 0usize;
        while lump >= 0 {
            guard += 1;
            if guard > self.d.records.len() {
                return Err(bad("lump list loops"));
            }
            let (_, mut lc) = self.entity(lump, "lump")?;
            let next = lc.ptr()?;
            let mut shell = lc.ptr()?;
            let mut shells = Vec::new();
            while shell >= 0 {
                guard += 1;
                if guard > self.d.records.len() {
                    return Err(bad("shell list loops"));
                }
                let (_, mut sc) = self.entity(shell, "shell")?;
                let next_shell = sc.ptr()?;
                let subshell = sc.ptr()?;
                let face = sc.ptr()?;
                let mut faces = Vec::new();
                b.faces(face, &mut faces)?;
                b.subshell_faces(subshell, &mut faces, 0)?;
                if !faces.is_empty() {
                    let closed = closed(&faces, &b.x);
                    shells.push(XShell { faces, closed });
                }
                shell = next_shell;
            }
            if !shells.is_empty() {
                b.x.lumps.push(shells);
            }
            lump = next;
        }
        Ok(b.x)
    }

    /// The tokens of the subtype block starting at the cursor (after the opening brace
    /// has been read), following a reference to an earlier block.
    fn block(&self, c: &mut Cursor<'a>, what: &str) -> Result<Cursor<'a>> {
        let first = c.peek();
        if matches!(first, Some(Tok::Ident(n) | Tok::Word(n)) if n == "ref") {
            c.skip();
            let n = c.int()?;
            c.close_block()?;
            let &(ri, ti) = usize::try_from(n)
                .ok()
                .and_then(|i| self.subtypes.get(i))
                .ok_or_else(|| bad(format!("{what}: subtype reference {n} out of range")))?;
            let r = &self.d.records[ri];
            let mut sub = Cursor::new(&r.toks, &r.name);
            for _ in 0..ti {
                sub.skip();
            }
            return Ok(sub);
        }
        let sub = c.clone();
        c.close_block()?;
        Ok(sub)
    }
}

/// Whether every edge of a set of faces is used twice, once each way (a closed shell).
fn closed(faces: &[XFace], x: &XBody) -> bool {
    let mut uses: HashMap<usize, (u32, u32)> = HashMap::new();
    for c in faces.iter().flat_map(|f| f.loops.iter().flatten()) {
        let e = uses.entry(c.edge).or_default();
        if c.forward {
            e.0 += 1;
        } else {
            e.1 += 1;
        }
    }
    !faces.is_empty()
        && uses
            .iter()
            .all(|(k, &(f, r))| x.edges[*k].degenerate || (f == 1 && r == 1))
}

struct Build<'r, 'a> {
    rd: &'r Reader<'a>,
    place: Place,
    x: XBody,
    vertices: HashMap<i64, usize>,
    /// The exchange edge of an edge record and whether it runs the record's way.
    edges: HashMap<i64, (usize, bool)>,
    /// How many surfaces the one being read supports: a blend's supports may be blends,
    /// but data that refers to itself never ends.
    depth: Cell<usize>,
}

impl<'a> Build<'_, 'a> {
    fn subshell_faces(&mut self, p: i64, out: &mut Vec<XFace>, depth: usize) -> Result<()> {
        if p < 0 {
            return Ok(());
        }
        if depth > 64 {
            return Err(bad("subshells nest too deep"));
        }
        let (_, mut c) = self.rd.entity(p, "subshell")?;
        let _parent = c.ptr()?;
        let next = c.ptr()?;
        let child = c.ptr()?;
        let face = c.ptr()?;
        self.faces(face, out)?;
        self.subshell_faces(child, out, depth + 1)?;
        self.subshell_faces(next, out, depth + 1)
    }

    fn faces(&mut self, mut face: i64, out: &mut Vec<XFace>) -> Result<()> {
        let mut guard = 0usize;
        while face >= 0 {
            guard += 1;
            if guard > self.rd.d.records.len() {
                return Err(bad("face list loops"));
            }
            let (next, f) = self.face(face)?;
            out.push(f);
            face = next;
        }
        Ok(())
    }

    fn face(&mut self, p: i64) -> Result<(i64, XFace)> {
        let (_, mut c) = self.rd.entity(p, "face")?;
        let next = c.ptr()?;
        let mut lp = c.ptr()?;
        let _shell = c.ptr()?;
        let _subshell = c.ptr()?;
        let surface = c.ptr()?;
        let reversed = c.logical("forward", "reversed")?;
        let fs = self.surface(surface)?;
        let mut loops = Vec::new();
        let mut guard = 0usize;
        while lp >= 0 {
            guard += 1;
            if guard > self.rd.d.records.len() {
                return Err(bad("loop list loops"));
            }
            let (_, mut lc) = self.rd.entity(lp, "loop")?;
            let next_loop = lc.ptr()?;
            let first = lc.ptr()?;
            let mut cs = Vec::new();
            let mut ce = first;
            loop {
                if cs.len() > self.rd.d.records.len() {
                    return Err(bad("coedge ring does not close"));
                }
                let (_, mut cc) = self.rd.entity(ce, "coedge")?;
                let next_ce = cc.ptr()?;
                let _prev = cc.ptr()?;
                let _partner = cc.ptr()?;
                let edge = cc.ptr()?;
                let co_reversed = cc.logical("forward", "reversed")?;
                let (ei, along) = self.edge(edge)?;
                cs.push(XCoedge {
                    edge: ei,
                    forward: along != co_reversed,
                });
                if next_ce < 0 || next_ce == first {
                    break;
                }
                ce = next_ce;
            }
            if self.place.mirrors() {
                cs.reverse();
                for c in &mut cs {
                    c.forward = !c.forward;
                }
            }
            loops.push(cs);
            lp = next_loop;
        }
        // The face's material normal is the record surface's normal, reversed with the
        // face; the kernel surface may face the other way.
        let probe = loops
            .iter()
            .flatten()
            .find(|c| !self.x.edges[c.edge].degenerate)
            .map(|c| self.x.vertices[self.x.edges[c.edge].start])
            .or_else(|| whole_surface_point(&fs.surface));
        let flip =
            probe.is_some_and(
                |q| match ((fs.normal)(q), fs.surface.normal_at_point(q).ok()) {
                    (Some(a), Some(b)) => a.dot(b) < 0.0,
                    _ => false,
                },
            );
        Ok((
            next,
            XFace {
                surface: fs.surface,
                same_sense: reversed == flip,
                loops,
                blend: fs.blend,
            },
        ))
    }

    fn vertex(&mut self, p: i64) -> Result<usize> {
        if let Some(&i) = self.vertices.get(&p) {
            return Ok(i);
        }
        let (_, mut c) = self.rd.entity(p, "vertex")?;
        let _edge = c.ptr()?;
        // From ASM 218 on an integer follows the edge pointer.
        while c.is_int() {
            c.int()?;
        }
        let point = c.ptr()?;
        let (_, mut pc) = self.rd.entity(point, "point")?;
        let q = self.place.point(pc.vec3()?);
        self.x.vertices.push(q);
        let i = self.x.vertices.len() - 1;
        self.vertices.insert(p, i);
        Ok(i)
    }

    /// The exchange edge of an edge record and whether the exchange edge runs from the
    /// record's start vertex to its end vertex.
    fn edge(&mut self, p: i64) -> Result<(usize, bool)> {
        if let Some(&e) = self.edges.get(&p) {
            return Ok(e);
        }
        let (_, mut c) = self.rd.entity(p, "edge")?;
        let sv = c.ptr()?;
        let start_param = if self.rd.v.has_edge_params() {
            Some(c.real()?)
        } else {
            None
        };
        let ev = c.ptr()?;
        let end_param = if self.rd.v.has_edge_params() {
            Some(c.real()?)
        } else {
            None
        };
        let _coedge = c.ptr()?;
        let curve = c.ptr()?;
        let reversed = c.logical("forward", "reversed")?;
        let (s, e) = (self.vertex(sv)?, self.vertex(ev)?);
        let out = if curve < 0 {
            let q = self.x.vertices[s];
            let stand_in = Line3D::create(q, q + Vector3::new(1.0, 0.0, 0.0))
                .map_err(|e| bad(format!("pole edge: {e}")))?;
            self.x.edges.push(XEdge {
                curve: Curve3D::Line(stand_in),
                start: s,
                end: e,
                degenerate: true,
                params: None,
                discontinuities: None,
            });
            (self.x.edges.len() - 1, true)
        } else {
            let discontinuities = self.stored_discontinuities(curve);
            let (curve, exact) = self.curve(curve)?;
            // The exchange edge runs along its curve.
            let (a, b) = if reversed { (e, s) } else { (s, e) };
            let (p0, p1) = (self.x.vertices[a], self.x.vertices[b]);
            // A closed edge round a whole circle keeps the stored parameters: its range
            // starts at the edge's start parameter when the vertex lies there.
            let curve = match (&curve, start_param) {
                (Curve3D::Circle(k), Some(t)) if a == b => {
                    let moved = k.with_range_start(t);
                    let on = moved
                        .evaluate(t, 0)
                        .is_ok_and(|d| d.point.distance_to(p0) <= 1e-12 * k.radius().max(1.0));
                    if on { Curve3D::Circle(moved) } else { curve }
                }
                _ => curve,
            };
            let mut trimmed = trim_curve(&curve, p0, p1, a == b)?;
            if !exact {
                snap_ends(&mut trimmed, p0, p1)?;
            }
            self.x.edges.push(XEdge {
                curve: trimmed,
                start: a,
                end: b,
                degenerate: false,
                // The stored parameters run in the edge's own sense, from `sv` to `ev`.
                params: start_param
                    .zip(end_param)
                    .map(|(t0, t1)| if reversed { (t1, t0) } else { (t0, t1) }),
                discontinuities,
            });
            (self.x.edges.len() - 1, !reversed)
        };
        self.edges.insert(p, out);
        Ok(out)
    }

    /// The discontinuities an intersection curve record stores (parameter and order, 1 to
    /// 3, in the parameters of the curve [`Build::curve`] reads); `None` for any other
    /// curve, or a record whose data does not read as an intersection curve's.
    fn stored_discontinuities(&self, p: i64) -> Option<Vec<(f64, u8)>> {
        let r = self.rd.rec(p).ok()?;
        if r.name != "intcurve-curve" {
            return None;
        }
        let (_, mut c) = self.rd.entity(p, "curve").ok()?;
        let reversed = c.logical("forward", "reversed").ok()?;
        c.open().ok()?;
        let mut sub = self.rd.block(&mut c, &r.name).ok()?;
        let (n, _) = self.spline_curve(&mut sub, &r.name).ok()?;
        let range = n.parameter_range();
        let stored = int_cur_discontinuities(&mut sub, self.rd.v).ok()?;
        // A reversed curve is read reversed: its parameters run the other way.
        Some(
            stored
                .into_iter()
                .map(|(t, o)| {
                    if reversed {
                        (range.start + range.end - t, o)
                    } else {
                        (t, o)
                    }
                })
                .collect(),
        )
    }

    /// The kernel curve of a curve record and whether it is exact (not a fitted
    /// approximation of a procedural curve).
    fn curve(&self, p: i64) -> Result<(Curve3D, bool)> {
        let r = self.rd.rec(p)?;
        let geom = |e: cw_geom::GeomError| bad(format!("{}: {e}", r.name));
        let (_, mut c) = self.rd.entity(p, "curve")?;
        let pl = self.place;
        match r.name.as_str() {
            "straight-curve" => {
                let o = pl.point(c.vec3()?);
                let d = pl.dir(c.vec3()?);
                Ok((
                    Curve3D::InfiniteLine(InfiniteLine3D::create(o, d).map_err(geom)?),
                    true,
                ))
            }
            "ellipse-curve" => {
                let center = pl.point(c.vec3()?);
                let normal = pl.dir(c.vec3()?).normalized();
                let major = pl.dir(c.vec3()?);
                let ratio = c.real()?;
                let a = pl.length(major.length());
                let curve = if (ratio - 1.0).abs() <= 1e-12 {
                    // The stored major axis is the circle's parameter origin.
                    Curve3D::Circle(
                        Circle3D::create_with_reference(center, normal, major, a)
                            .or_else(|_| Circle3D::create_by_center(center, normal, a))
                            .map_err(geom)?,
                    )
                } else if ratio < 1.0 {
                    Curve3D::Ellipse(
                        Ellipse3D::create(center, normal, major.normalized(), a, a * ratio)
                            .map_err(geom)?,
                    )
                } else {
                    // The longer axis is the minor one turned a quarter about the normal.
                    let y = normal.cross(major.normalized());
                    Curve3D::Ellipse(
                        Ellipse3D::create(center, normal, y, a * ratio, a).map_err(geom)?,
                    )
                };
                Ok((curve, true))
            }
            "intcurve-curve" => {
                let reversed = c.logical("forward", "reversed")?;
                c.open()?;
                let mut sub = self.rd.block(&mut c, &r.name)?;
                let (mut n, exact) = self.spline_curve(&mut sub, &r.name)?;
                if reversed {
                    n.reverse();
                }
                Ok((Curve3D::Nurbs(n), exact))
            }
            other => Err(refused(other, "this curve kind is not supported")),
        }
    }

    /// The fitted or exact B-spline of an interpolated-curve block, placed.
    fn spline_curve(&self, sub: &mut Cursor<'_>, what: &str) -> Result<(NurbsCurve3, bool)> {
        let class = sub.ident()?.to_string();
        let exact = layout::EXACT_CURVE_CLASSES.contains(&class.as_str());
        if !find_bs3(sub) {
            return Err(refused(
                what,
                &format!("subtype {class} stores no full B-spline approximation"),
            ));
        }
        let b = layout::read_bs3_curve(sub)?;
        let n = bs3_curve(&b)?;
        // A curve stored periodic is held as stored and wraps its parameter.
        Ok((
            self.place_curve(&n)?.with_kernel_periodic(b.closure == 2),
            exact,
        ))
    }

    fn place_curve(&self, n: &NurbsCurve3) -> Result<NurbsCurve3> {
        let pts: Vec<Point3> = n
            .control_points()
            .iter()
            .map(|p| self.place.point([p.x, p.y, p.z]))
            .collect();
        let r = match n.weights() {
            Some(w) => NurbsCurve3::create_rational(&pts, n.degree(), n.knots(), &w, false),
            None => NurbsCurve3::create_non_rational(&pts, n.degree(), n.knots(), false),
        };
        r.map_err(|e| bad(format!("B-spline curve: {e}")))
    }

    /// The kernel surface of a surface record.
    fn surface(&self, p: i64) -> Result<FaceSurface> {
        let r = self.rd.rec(p)?;
        let (_, mut c) = self.rd.entity(p, "surface")?;
        self.surface_body(&r.name, &mut c)
    }

    /// The kernel surface of a surface definition of kind `name` (a record name such as
    /// `cone-surface`), read from `c`.
    fn surface_body(&self, name: &str, c: &mut Cursor<'a>) -> Result<FaceSurface> {
        if self.depth.get() >= 32 {
            return Err(bad(format!("{name}: supports nest too deeply")));
        }
        self.depth.set(self.depth.get() + 1);
        let read = self.surface_definition(name, c);
        self.depth.set(self.depth.get() - 1);
        read
    }

    fn surface_definition(&self, name: &str, c: &mut Cursor<'a>) -> Result<FaceSurface> {
        let geom = |e: cw_geom::GeomError| bad(format!("{name}: {e}"));
        let pl = self.place;
        match name {
            "plane-surface" => {
                let o = pl.point(c.vec3()?);
                let n = pl.dir(c.vec3()?).normalized();
                let mut u = pl.dir(c.vec3()?);
                u = u - n * u.dot(n);
                if u.length() < 1e-12 {
                    u = any_perpendicular(n);
                }
                let u = u.normalized();
                let v = n.cross(u);
                let s = Plane::create_using_directions(o, u, v).map_err(geom)?;
                Ok(FaceSurface {
                    blend: None,
                    surface: Surface::Plane(s),
                    normal: Box::new(move |_| Some(n)),
                })
            }
            "cone-surface" => {
                let center = pl.point(c.vec3()?);
                let axis = pl.dir(c.vec3()?).normalized();
                let major = pl.dir(c.vec3()?);
                let ratio = c.real()?;
                c.logical("I", "F")?.then(|| c.real()).transpose()?;
                c.logical("I", "F")?.then(|| c.real()).transpose()?;
                let sine = c.real()?;
                let cosine = c.real()?;
                let a = pl.length(major.length());
                let x = major.normalized();
                let cone = super::geometry::ConeSense::new(sine, cosine);
                let surface = if sine.abs() <= 1e-15 {
                    if (ratio - 1.0).abs() <= 1e-12 {
                        // v = 0 on the stored major axis: the faceter lays its lines round
                        // the axis from there.
                        let mut cyl = Cylinder::create(center, axis, a).map_err(geom)?;
                        cyl.set_reference_direction(x).map_err(geom)?;
                        Surface::Cylinder(cyl)
                    } else {
                        let (dir, big, small) = major_minor(axis, x, a, ratio);
                        Surface::EllipticalCylinder(
                            EllipticalCylinder::create(center, axis, dir, big, small)
                                .map_err(geom)?,
                        )
                    }
                } else {
                    let (kaxis, half) = cone.kernel_axis_and_half_angle(axis);
                    if (ratio - 1.0).abs() <= 1e-12 {
                        let mut cone = Cone::create(center, kaxis, a, half).map_err(geom)?;
                        cone.set_reference_direction(x).map_err(geom)?;
                        Surface::Cone(cone)
                    } else {
                        let (dir, big, small) = major_minor(axis, x, a, ratio);
                        Surface::EllipticalCone(
                            EllipticalCone::create(center, kaxis, dir, big, small, half)
                                .map_err(geom)?,
                        )
                    }
                };
                Ok(FaceSurface {
                    blend: None,
                    surface,
                    normal: Box::new(move |q| cone.normal(center, axis, q)),
                })
            }
            "sphere-surface" => {
                let center = pl.point(c.vec3()?);
                let radius = c.real()?;
                // The direction of zero longitude, then the pole: the faceter lays its
                // latitude and longitude lines on these axes.
                let reference = pl.dir(c.vec3()?);
                let pole = pl.dir(c.vec3()?);
                let mut reversed = c.logical("forward_v", "reverse_v")?;
                if pl.mirrors() {
                    reversed = !reversed;
                }
                let s =
                    Sphere::with_axes(center, pl.length(radius.abs()), pole, reference, reversed)
                        .map_err(geom)?;
                let sign = if radius < 0.0 { -1.0 } else { 1.0 };
                Ok(FaceSurface {
                    blend: None,
                    surface: Surface::Sphere(s),
                    normal: Box::new(move |q| {
                        let d = q - center;
                        (d.length() > 0.0).then(|| d.normalized() * sign)
                    }),
                })
            }
            "torus-surface" => {
                let center = pl.point(c.vec3()?);
                let axis = pl.dir(c.vec3()?).normalized();
                let big = c.real()?;
                let small = c.real()?;
                // The direction of v = 0: the faceter lays its lines round the axis from it.
                let reference = pl.dir(c.vec3()?);
                let mut reversed = c.logical("forward_v", "reverse_v")?;
                if pl.mirrors() {
                    reversed = !reversed;
                }
                let s = Torus::with_reference(
                    center,
                    axis,
                    pl.length(big.abs()),
                    pl.length(small.abs()),
                    reference,
                    reversed,
                )
                .map_err(geom)?;
                let big_l = pl.length(big.abs());
                let sign = if small < 0.0 { -1.0 } else { 1.0 };
                Ok(FaceSurface {
                    blend: None,
                    surface: Surface::Torus(s),
                    normal: Box::new(move |q| {
                        let d = q - center;
                        let radial = d - axis * d.dot(axis);
                        let ring = if radial.length() > 0.0 {
                            center + radial.normalized() * big_l
                        } else {
                            center
                        };
                        let n = q - ring;
                        (n.length() > 0.0).then(|| n.normalized() * sign)
                    }),
                })
            }
            "spline-surface" => {
                let reversed = c.logical("forward", "reversed")?;
                c.open()?;
                let mut sub = self.rd.block(c, name)?;
                let class = sub.ident()?.to_string();
                let start = sub.clone();
                if !find_bs3(&mut sub) {
                    return Err(refused(
                        name,
                        &format!("subtype {class} stores no full B-spline approximation"),
                    ));
                }
                let mut blend = if class == "rb_blend_spl_sur" {
                    self.rolling_ball(&mut start.clone())
                } else {
                    None
                };
                let data = layout::read_bs3_surface(&mut sub)?;
                if let Some(b) = blend.as_mut() {
                    b.v_periodic = data.closure[1] == 2;
                }
                let n = bs3_surface(&data)?;
                let n = self.place_surface(&n)?;
                let sign = if reversed { -1.0 } else { 1.0 };
                let probe = Surface::Nurbs(n.clone());
                Ok(FaceSurface {
                    blend,
                    surface: Surface::Nurbs(n),
                    normal: Box::new(move |q| probe.normal_at_point(q).ok().map(|v| v * sign)),
                })
            }
            other => Err(refused(other, "this surface kind is not supported")),
        }
    }

    /// The supports, radii and spine of a rolling-ball blend's block, read from just
    /// after its class name; `None` when any part is missing or of a kind not read.
    fn rolling_ball(&self, c: &mut Cursor<'a>) -> Option<RollingBall> {
        let mut supports = Vec::new();
        let mut spine = None;
        while let Some(t) = c.peek() {
            match t {
                Tok::Str(s) if s == "blend_support_surface" && supports.len() < 2 => {
                    c.skip();
                    let kind = c.ident().ok()?.to_string();
                    let fs = self.surface_body(&format!("{kind}-surface"), c).ok()?;
                    supports.push(fs.surface);
                }
                Tok::Ident(s) | Tok::Word(s) if s == "intcurve" && supports.len() == 2 => {
                    c.skip();
                    if c.logical("forward", "reversed").ok()? {
                        // A reversed spine runs against its own parameters.
                        return None;
                    }
                    c.open().ok()?;
                    let mut sub = self.rd.block(c, "rb_blend_spl_sur").ok()?;
                    let (n, _) = self.spline_curve(&mut sub, "rb_blend_spl_sur").ok()?;
                    let safe = int_cur_safe_range(&mut sub, self.rd.v).ok()?;
                    spine = Some((n, safe));
                    break;
                }
                Tok::Close => return None,
                _ => c.skip(),
            }
        }
        let (spine, spine_safe_range) = spine?;
        // The blend's radii follow the spine's block, after its two side flags.
        let mut radii = [0.0; 2];
        let mut k = 0;
        while k < 2 {
            match c.peek()? {
                Tok::Real(_) | Tok::Word(_) if c.clone().real().is_ok() => {
                    radii[k] = self.place.length(c.real().ok()?.abs());
                    k += 1;
                }
                Tok::Bool(_) | Tok::Word(_) => c.skip(),
                _ => return None,
            }
        }
        let supports: [Surface; 2] = supports.try_into().ok()?;
        Some(RollingBall {
            supports,
            radii,
            spine,
            spine_safe_range,
            // Set from the fitted surface's own closure once it is read.
            v_periodic: false,
        })
    }

    fn place_surface(&self, n: &NurbsSurface) -> Result<NurbsSurface> {
        let (cu, cv) = (n.control_point_count_u(), n.control_point_count_v());
        let mut pts = Vec::with_capacity(cu * cv);
        for i in 0..cu {
            for j in 0..cv {
                let p = n.control_point(i, j);
                pts.push(self.place.point([p.x, p.y, p.z]));
            }
        }
        let w = n.weights().map(<[f64]>::to_vec);
        NurbsSurface::from_kernel_file_net(
            [n.degree_u(), n.degree_v()],
            [cu, cv],
            pts,
            w,
            [n.evaluation_knots_u(), n.evaluation_knots_v()],
        )
        .map(|p| {
            p.with_singularity(n.singularity())
                .with_rational_directions(n.rational_directions())
                .with_kernel_forms(n.kernel_forms())
        })
        .ok_or_else(|| bad("B-spline surface: malformed definition".to_string()))
    }
}

/// The major direction and the larger and smaller radius of an elliptical section whose
/// stored major axis has length `a` and whose minor radius is `a·ratio`.
fn major_minor(axis: Vector3, x: Vector3, a: f64, ratio: f64) -> (Vector3, f64, f64) {
    if ratio <= 1.0 {
        (x, a, a * ratio)
    } else {
        (axis.cross(x), a * ratio, a)
    }
}

fn any_perpendicular(n: Vector3) -> Vector3 {
    let t = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    (t - n * t.dot(n)).normalized()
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

/// The tail of an intersection curve's data after its approximation: the fit tolerance,
/// the two surfaces and two parameter curves it lies on, its range, and its stored
/// discontinuities, three counted lists of parameters (first, second and third order).
fn int_cur_discontinuities(c: &mut Cursor<'_>, v: Version) -> Result<Vec<(f64, u8)>> {
    // Discontinuity lists are stored from version 3.0, the range from version 1.7.
    if v.0 < 300 {
        return Err(bad("intersection curve data older than version 3.0"));
    }
    c.real()?;
    skip_surface(c)?;
    skip_surface(c)?;
    layout::skip_bs2_curve(c)?;
    layout::skip_bs2_curve(c)?;
    skip_interval(c)?;
    let mut out = Vec::new();
    for order in 1..=3u8 {
        let n = c.int()?;
        for _ in 0..n {
            out.push((c.real()?, order));
        }
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(out)
}

/// The stored safe range of intersection curve data, read from just after its
/// approximation: each end `None` when unbounded.
fn int_cur_safe_range(c: &mut Cursor<'_>, v: Version) -> Result<(Option<f64>, Option<f64>)> {
    // The range is stored from version 1.7.
    if v.0 < 107 {
        return Ok((None, None));
    }
    c.real()?;
    skip_surface(c)?;
    skip_surface(c)?;
    layout::skip_bs2_curve(c)?;
    layout::skip_bs2_curve(c)?;
    let mut end = || -> Result<Option<f64>> {
        Ok(if c.logical("I", "F")? {
            Some(c.real()?)
        } else {
            None
        })
    };
    let lo = end()?;
    let hi = end()?;
    Ok((lo, hi))
}

/// Skips a range: each end `I` (unbounded) or `F` and its value.
fn skip_interval(c: &mut Cursor<'_>) -> Result<()> {
    for _ in 0..2 {
        if c.logical("I", "F")? {
            c.real()?;
        }
    }
    Ok(())
}

/// Skips a surface held inside other data: its kind, its fields and, for any surface but
/// none, its u and v ranges.
fn skip_surface(c: &mut Cursor<'_>) -> Result<()> {
    match c.ident()? {
        "null_surface" => return Ok(()),
        "plane" => {
            c.vec3()?;
            c.vec3()?;
            c.vec3()?;
            c.logical("forward_v", "reverse_v")?;
        }
        "cone" => {
            c.vec3()?;
            c.vec3()?;
            c.vec3()?;
            c.real()?;
            skip_interval(c)?;
            c.real()?;
            c.real()?;
            c.real()?;
            c.logical("forward", "reversed")?;
        }
        "sphere" => {
            c.vec3()?;
            c.real()?;
            c.vec3()?;
            c.vec3()?;
            c.logical("forward_v", "reverse_v")?;
        }
        "torus" => {
            c.vec3()?;
            c.vec3()?;
            c.real()?;
            c.real()?;
            c.vec3()?;
            c.logical("forward_v", "reverse_v")?;
        }
        "spline" => {
            c.logical("forward", "reversed")?;
            c.open()?;
            c.close_block()?;
        }
        other => return Err(bad(format!("surface kind {other} inside curve data"))),
    }
    skip_interval(c)?;
    skip_interval(c)
}

/// Moves the cursor to the first full B-spline description at the top level of a
/// subtype block (the save level word or value, then `nubs` or `nurbs`), leaving it on
/// the B-spline kind. False when the block has none before it closes.
fn find_bs3(c: &mut Cursor<'_>) -> bool {
    let mut depth = 0usize;
    let mut prev_full = false;
    loop {
        let Some(t) = c.peek() else {
            return false;
        };
        match t {
            Tok::Open => depth += 1,
            Tok::Close if depth == 0 => return false,
            Tok::Close => depth -= 1,
            Tok::Ident(n) | Tok::Word(n)
                if depth == 0 && prev_full && (n == "nubs" || n == "nurbs") =>
            {
                return true;
            }
            _ => {}
        }
        prev_full = depth == 0 && layout::is_full_level(t);
        c.skip();
    }
}

/// Moves the ends of a fitted curve onto its vertices (the fit misses them by up to its
/// tolerance): the end control points of a clamped B-spline are its end points.
fn snap_ends(curve: &mut Curve3D, p0: Point3, p1: Point3) -> Result<()> {
    let Curve3D::Nurbs(n) = curve else {
        return Ok(());
    };
    let mut pts = n.control_points().to_vec();
    if pts.len() < 2 {
        return Ok(());
    }
    pts[0] = p0;
    let last = pts.len() - 1;
    pts[last] = p1;
    let r = match n.weights() {
        Some(w) => NurbsCurve3::create_rational(&pts, n.degree(), n.knots(), &w, false),
        None => NurbsCurve3::create_non_rational(&pts, n.degree(), n.knots(), false),
    };
    let periodic = n.is_kernel_periodic();
    *n = r
        .map_err(|e| bad(format!("fitted edge curve: {e}")))?
        .with_kernel_periodic(periodic);
    Ok(())
}

/// The surface properties of a NURBS read from a file: none claimed.
pub const PROPS: NurbsSurfaceProperties = NurbsSurfaceProperties::NONE;

fn point_of(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

/// A curve data block as a NURBS curve.
fn bs3_curve(b: &layout::Bs3Curve) -> Result<NurbsCurve3> {
    let pts: Vec<Point3> = b.points.iter().copied().map(point_of).collect();
    let r = if b.weights.is_empty() {
        NurbsCurve3::create_non_rational(&pts, b.degree, &b.knots, false)
    } else {
        NurbsCurve3::create_rational(&pts, b.degree, &b.knots, &b.weights, false)
    };
    r.map_err(|e| bad(format!("B-spline curve: {e}")))
}

/// A surface data block as a NURBS surface.
fn bs3_surface(b: &layout::Bs3Surface) -> Result<NurbsSurface> {
    // The net is held as the kernel holds it, which can repeat an end knot more often than
    // an API-built surface may.
    let pts: Vec<Point3> = b.points.iter().copied().map(point_of).collect();
    let weights = (!b.weights.is_empty()).then(|| b.weights.clone());
    NurbsSurface::from_kernel_file_net(b.degree, b.count, pts, weights, [&b.knots[0], &b.knots[1]])
        .map(|n| {
            n.with_singularity(b.singularity.map(|v| v as u8))
                .with_rational_directions(b.rational)
                .with_kernel_forms(b.closure.map(|c| u8::try_from(c).unwrap_or(u8::MAX)))
        })
        .ok_or_else(|| bad("B-spline surface: malformed definition".to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A text stream holding one `spline-surface` record of a rolling-ball blend: a ball of
    /// radius 1 rolled between the planes z = 0 and x = 0, its spine the line x = z = 1
    /// parameterized by y over [0, 10] and stored with `spine_closure`, its spine curve
    /// `spine_sense`, its fitted surface the bilinear patch between the contact lines.
    fn rolling_ball_text(spine_sense: &str, spine_closure: &str) -> String {
        let floor = "plane 0 0 0 0 0 1 1 0 0 forward_v I I I I";
        let wall = "plane 0 0 0 1 0 0 0 1 0 forward_v I I I I";
        format!(
            "700 0 1 0\n4 test 4 test 4 test\n10 1e-06 1e-10\n\
             spline-surface $-1 -1 $-1 forward {{ rb_blend_spl_sur \
             @21 blend_support_surface {floor} @21 blend_support_surface {wall} \
             intcurve {spine_sense} {{ off_int_cur full nubs 1 {spine_closure} 2 0 1 10 1 \
             1 0 1 1 10 1 0.001 {floor} {wall} nullbs nullbs F 0 F 10 }} F F 1 -1 \
             full nubs 1 1 open open none none 2 2 0 1 1 1 0 1 10 1 \
             1 0 0 0 0 1 1 10 0 0 10 1 }} I I I I #\nEnd-of-ACIS-data "
        )
    }

    /// The blend read from a stream made by [`rolling_ball_text`].
    fn read_rolling_ball(text: &str) -> Option<RollingBall> {
        let d = crate::acis::text::decode(text.as_bytes()).expect("decode");
        let rd = Reader::new(&d);
        let b = Build {
            rd: &rd,
            place: Place {
                rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                t: [0.0; 3],
                s: 1.0,
                u: 1.0,
            },
            x: XBody::default(),
            vertices: HashMap::new(),
            edges: HashMap::new(),
            depth: Cell::new(0),
        };
        b.surface(0).expect("surface").blend
    }

    /// A rolling-ball blend's spline surface keeps its supports, radii, spine and the
    /// spine's safe range, and points on it take the blend's own parameters.
    #[test]
    fn rolling_ball_blend_is_read_with_its_exact_parameterization() {
        let b = read_rolling_ball(&rolling_ball_text("forward", "open")).expect("blend");
        assert!(matches!(b.supports, [Surface::Plane(_), Surface::Plane(_)]));
        assert_eq!(b.radii, [1.0, 1.0]);
        assert_eq!(b.spine_safe_range, (Some(0.0), Some(10.0)));
        assert!(!b.v_periodic);
        assert!(!b.spine.is_kernel_periodic());
        let at = |t: f64| b.spine.evaluate(t, 0).expect("spine").point;
        assert!((at(0.0) - Point3::new(1.0, 0.0, 1.0)).length() < 1e-12);
        assert!((at(10.0) - Point3::new(1.0, 10.0, 1.0)).length() < 1e-12);
        // Halfway round the quarter arc at y = 4.
        let h = std::f64::consts::FRAC_PI_4;
        let p = Point3::new(1.0 - h.sin(), 4.0, 1.0 - h.cos());
        let uv = b
            .parameters(p, Some(cw_math::Point2::new(0.5, 4.2)))
            .expect("parameters");
        assert!(
            (uv.x - 0.5).abs() < 1e-9 && (uv.y - 4.0).abs() < 1e-9,
            "{uv:?}"
        );
    }

    /// A spine stored periodic is read as one; a spine running against its parameters is
    /// not read, and the face keeps only its fitted surface.
    #[test]
    fn rolling_ball_spine_closure_and_sense_are_honoured() {
        let b = read_rolling_ball(&rolling_ball_text("forward", "periodic")).expect("blend");
        assert!(b.spine.is_kernel_periodic());
        assert!(read_rolling_ball(&rolling_ball_text("reversed", "open")).is_none());
    }

    /// A surface data block's singularity (`low`, `high`) is kept on the surface.
    #[test]
    fn surface_keeps_its_recorded_singularity() {
        let b = layout::Bs3Surface {
            degree: [1, 1],
            closure: [0, 0],
            singularity: [1, 2],
            knots: [vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]],
            count: [2, 2],
            points: vec![
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 1.0],
            ],
            weights: Vec::new(),
            rational: [false; 2],
        };
        assert_eq!(bs3_surface(&b).unwrap().singularity(), [1, 2]);
    }

    /// A surface data block's rational directions are kept on the surface.
    #[test]
    fn surface_with_the_kernels_extra_end_knot_is_read() {
        // A clamp in the kernel can leave the range start four times at degree 2, which an
        // API-built surface may not have; the file's net is still held.
        let b = layout::Bs3Surface {
            degree: [2, 1],
            closure: [0, 0],
            singularity: [0, 0],
            knots: [
                vec![0.5, 0.5, 0.5, 0.5, 0.6, 0.6, 0.6],
                vec![0.0, 0.0, 1.0, 1.0],
            ],
            count: [4, 2],
            points: (0..8)
                .map(|i| [f64::from(i / 2), f64::from(i % 2), 0.0])
                .collect(),
            weights: vec![],
            rational: [false, false],
        };
        let n = bs3_surface(&b).unwrap();
        assert!(!n.is_empty());
        assert_eq!(n.evaluation_knots_u(), &b.knots[0][..]);
        let mut bad = b.clone();
        bad.knots[0].pop();
        assert!(bs3_surface(&bad).is_err());
    }

    #[test]
    fn surface_keeps_its_rational_directions() {
        let b = layout::Bs3Surface {
            degree: [1, 1],
            closure: [0, 0],
            singularity: [0, 0],
            knots: [vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]],
            count: [2, 2],
            points: vec![
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 1.0],
            ],
            weights: vec![1.0, 1.0, 2.0, 2.0],
            rational: [true, false],
        };
        assert_eq!(
            bs3_surface(&b).unwrap().rational_directions(),
            [true, false]
        );
    }
}

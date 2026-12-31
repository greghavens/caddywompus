//! The sketch DXF writer: the text DXF a sketch's Save As DXF produces, which the
//! flat-pattern export's default route also uses (sketch.md, translators-and-derivatives.md
//! §11.2).
//!
//! The file is a small fixed frame (a header with the unit, the symbol tables a reader
//! needs, empty model and paper space blocks and the root dictionaries) around the
//! entities. Lines end in CR LF, numbers are written with 17 significant digits, handles
//! count up in decimal from 100, and only layer `0` is declared: the other layers the
//! entities name are left for the reader to create.
//!
//! Geometry is taken in sketch space, in centimetres, scaled to the chosen unit.

use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;

use cw_geom::Curve3D;
use cw_math::{CurveEvaluator, Point3, Vector3};

use super::cad::ocs_axes;
use super::export2d::sample_curve;
use crate::error::{Result, TranslatorError};

/// A sketch curve with the facts the writer filters on.
#[derive(Clone, Debug, PartialEq)]
pub struct DxfSketchCurve {
    /// The geometry, in sketch space (cm).
    pub curve: Curve3D,
    /// Construction geometry (written dashed).
    pub construction: bool,
    /// Projected from elsewhere.
    pub projected: bool,
    /// The layer the geometry-to-layer map gives it (`0` when unmapped).
    pub layer: Option<String>,
}

impl DxfSketchCurve {
    /// A plain curve on layer `0`.
    #[must_use]
    pub fn new(curve: Curve3D) -> Self {
        Self {
            curve,
            construction: false,
            projected: false,
            layer: None,
        }
    }

    fn layer(&self) -> &str {
        self.layer.as_deref().unwrap_or("0")
    }
}

/// A sketch point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DxfSketchPoint {
    /// Where it is (sketch space, cm).
    pub point: Point3,
    /// Projected from elsewhere.
    pub projected: bool,
    /// A point the user placed (curve end points that are not are skipped).
    pub user: bool,
}

/// One sketch as the writer sees it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DxfSketch {
    /// The points, in sketch order.
    pub points: Vec<DxfSketchPoint>,
    /// The curves, in sketch order.
    pub curves: Vec<DxfSketchCurve>,
    /// The outline curves of the sketch's text.
    pub text: Vec<Curve3D>,
}

/// The options of a sketch DXF export, with their defaults.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchDxfOptions {
    /// The unit to write in (a unit system id); empty uses `active_unit_system`.
    pub save_to_units: String,
    /// The design's active unit system id; empty means none (nothing is written).
    pub active_unit_system: String,
    /// The length unit of a `Custom` unit system.
    pub custom_length_unit: Option<String>,
    /// Write splines as polylines.
    pub spline_to_polyline: bool,
    /// The polyline tolerance (cm).
    pub spline_to_polyline_tolerance: f64,
    /// Write bend centre lines (layer `BEND`).
    pub include_center_line: bool,
    /// Write bend extent lines (layer `BEND_EXTENT`).
    pub include_extent_line: bool,
    /// Write user points.
    pub export_points: bool,
    /// Write construction geometry.
    pub export_construction: bool,
    /// Write projected geometry.
    pub export_projected: bool,
}

impl Default for SketchDxfOptions {
    fn default() -> Self {
        Self {
            save_to_units: String::new(),
            active_unit_system: String::new(),
            custom_length_unit: None,
            spline_to_polyline: false,
            spline_to_polyline_tolerance: 0.01,
            include_center_line: true,
            include_extent_line: true,
            export_points: true,
            export_construction: true,
            export_projected: true,
        }
    }
}

/// The scale from centimetres and the `$INSUNITS` code of a unit system id (compared
/// without regard to case); an unknown id writes centimetres.
#[must_use]
pub fn unit_scale(id: &str) -> (f64, i32) {
    const TABLE: [(&str, f64, i32); 10] = [
        ("MmMKS", 10.0, 4),
        ("CmMKS", 1.0, 5),
        ("MMKS", 0.01, 6),
        ("InchImperial", 0.393_700_787_401_574_77, 1),
        ("Imperial", 0.032_808_398_950_131_23, 2),
        ("Yard", 0.010_936_132_983_377_079, 10),
        ("Micron", 10000.0, 13),
        ("Hectometer", 0.0001, 16),
        ("Mile", 6.213_711_922_373_34e-6, 3),
        ("Mil", 393.700_787_401_574_76, 9),
    ];
    TABLE
        .iter()
        .find(|(k, _, _)| k.eq_ignore_ascii_case(id))
        .map_or((1.0, 5), |&(_, s, u)| (s, u))
}

impl SketchDxfOptions {
    /// The unit system id the file is written in; `None` when there is none.
    #[must_use]
    pub fn unit_key(&self) -> Option<String> {
        if !self.save_to_units.is_empty() {
            return Some(self.save_to_units.clone());
        }
        if self.active_unit_system.is_empty() {
            return None;
        }
        if self.active_unit_system == "Custom" {
            return Some(super::export2d::Export2DUnit::custom_system_id(
                self.custom_length_unit.as_deref(),
            ));
        }
        Some(self.active_unit_system.clone())
    }
}

/// A number with 17 significant digits, as C's `%.17g` prints it.
#[must_use]
pub fn g17(v: f64) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() { "-nan" } else { "nan" }.into();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf" } else { "inf" }.into();
    }
    if v == 0.0 {
        return if v.is_sign_negative() { "-0" } else { "0" }.into();
    }
    let e_form = format!("{v:.16e}");
    let (mant, exp) = e_form.split_once('e').unwrap_or((&e_form, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let trim = |s: &str| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s.to_string()
        }
    };
    if !(-4..17).contains(&exp) {
        format!(
            "{}e{}{:02}",
            trim(mant),
            if exp < 0 { '-' } else { '+' },
            exp.abs()
        )
    } else {
        let decimals = usize::try_from(16 - exp).unwrap_or(0);
        trim(&format!("{v:.decimals$}"))
    }
}

/// The DASHED line type's description: a name and a picture of the pattern.
const DASHED_DESCRIPTION: &str = "Dashed __ __ __ __ __ __ __ __ __ __ __ __ __ _";

fn frame_head(insunits: i32) -> String {
    let mut s = format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n{insunits}\n");
    s.push_str("9\n$ACADVER\n1\nAC1014\n9\n$HANDSEED\n5\nFFFF\n0\nENDSEC\n");
    s.push_str("0\nSECTION\n2\nTABLES\n");
    s.push_str("0\nTABLE\n2\nVPORT\n5\n8\n100\nAcDbSymbolTable\n0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nLTYPE\n5\n5\n100\nAcDbSymbolTable\n");
    for (h, name) in [("14", "BYBLOCK"), ("15", "BYLAYER")] {
        let _ = write!(
            s,
            "0\nLTYPE\n5\n{h}\n100\nAcDbSymbolTableRecord\n100\nAcDbLinetypeTableRecord\n2\n{name}\n70\n0\n"
        );
    }
    let _ = write!(
        s,
        "0\nLTYPE\n5\n16\n100\nAcDbSymbolTableRecord\n100\nAcDbLinetypeTableRecord\n2\nDASHED\n70\n0\n3\n{DASHED_DESCRIPTION}\n72\n65\n73\n2\n40\n0.75\n49\n0.5\n74\n0\n49\n-0.25\n74\n0\n"
    );
    s.push_str("0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nLAYER\n5\n2\n100\nAcDbSymbolTable\n70\n2\n");
    s.push_str("0\nLAYER\n5\n50\n100\nAcDbSymbolTableRecord\n100\nAcDbLayerTableRecord\n2\n0\n70\n0\n62\n7\n6\nCONTINUOUS\n");
    s.push_str("0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nSTYLE\n5\n3\n100\nAcDbSymbolTable\n70\n1\n");
    s.push_str("0\nSTYLE\n5\n11\n100\nAcDbSymbolTableRecord\n100\nAcDbTextStyleTableRecord\n2\nSTANDARD\n70\n0\n");
    s.push_str("0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nVIEW\n5\n6\n100\nAcDbSymbolTable\n70\n0\n0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nUCS\n5\n7\n100\nAcDbSymbolTable\n70\n0\n0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nAPPID\n5\n9\n100\nAcDbSymbolTable\n70\n2\n");
    s.push_str(
        "0\nAPPID\n5\n12\n100\nAcDbSymbolTableRecord\n100\nAcDbRegAppTableRecord\n2\nACAD\n70\n0\n",
    );
    s.push_str("0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nDIMSTYLE\n5\nA\n100\nAcDbSymbolTable\n70\n1\n0\nENDTAB\n");
    s.push_str("0\nTABLE\n2\nBLOCK_RECORD\n5\n1\n100\nAcDbSymbolTable\n70\n1\n");
    for (h, name) in [("1F", "*MODEL_SPACE"), ("1B", "*PAPER_SPACE")] {
        let _ = write!(
            s,
            "0\nBLOCK_RECORD\n5\n{h}\n100\nAcDbSymbolTableRecord\n100\nAcDbBlockTableRecord\n2\n{name}\n"
        );
    }
    s.push_str("0\nENDTAB\n0\nENDSEC\n");
    s.push_str("0\nSECTION\n2\nBLOCKS\n");
    for (b, e, name) in [("20", "21", "*MODEL_SPACE"), ("1C", "1D", "*PAPER_SPACE")] {
        let _ = write!(
            s,
            "0\nBLOCK\n5\n{b}\n100\nAcDbEntity\n100\nAcDbBlockBegin\n2\n{name}\n0\nENDBLK\n5\n{e}\n100\nAcDbEntity\n100\nAcDbBlockEnd\n"
        );
    }
    s.push_str("0\nENDSEC\n");
    s.push_str("0\nSECTION\n2\nENTITIES\n");
    s
}

const FRAME_TAIL: &str = "0\nENDSEC\n0\nSECTION\n2\nOBJECTS\n0\nDICTIONARY\n5\nC\n100\nAcDbDictionary\n3\nACAD_GROUP\n350\nD\n3\nACAD_MLINESTYLE\n350\n17\n0\nDICTIONARY\n5\nD\n100\nAcDbDictionary\n0\nDICTIONARY\n5\n1A\n330\nC\n100\nAcDbDictionary\n0\nDICTIONARY\n5\n17\n100\nAcDbDictionary\n0\nENDSEC\n0\nEOF\n";

/// The entity text and handle counter of one export.
struct Writer {
    out: String,
    handle: u64,
    k: f64,
}

impl Writer {
    fn head(&mut self, kind: &str, layer: &str) {
        let _ = write!(
            self.out,
            "0\n{kind}\n5\n{}\n100\nAcDbEntity\n8\n{layer}\n",
            self.handle
        );
        self.handle += 1;
    }

    fn dashed(&mut self, construction: bool) {
        if construction {
            self.out.push_str("6\nDASHED\n");
        }
    }

    fn point3(&mut self, base: u32, p: Point3) {
        let _ = write!(
            self.out,
            "{}\n{}\n{}\n{}\n{}\n{}\n",
            base,
            g17(p.x),
            base + 10,
            g17(p.y),
            base + 20,
            g17(p.z)
        );
    }

    fn scaled(&self, p: Point3) -> Point3 {
        Point3::new(p.x * self.k, p.y * self.k, p.z * self.k)
    }

    fn line(&mut self, a: Point3, b: Point3, layer: &str, construction: bool) {
        self.head("LINE", layer);
        self.out.push_str("100\nAcDbLine\n");
        self.point3(10, self.scaled(a));
        self.point3(11, self.scaled(b));
        self.dashed(construction);
    }

    /// A circle or arc about `normal`; `ends` gives the arc's start and end points.
    fn circular(
        &mut self,
        center: Point3,
        normal: Vector3,
        radius: f64,
        ends: Option<(Point3, Point3)>,
        layer: &str,
        construction: bool,
    ) {
        let (ax, ay, az) = ocs_axes(normal);
        let to_ocs = |p: Point3| {
            let v = p - Point3::ORIGIN;
            Point3::new(v.dot(ax), v.dot(ay), v.dot(az))
        };
        let c = self.scaled(to_ocs(center));
        let angles = match ends {
            Some((s, e)) => {
                let (s, e) = (self.scaled(to_ocs(s)), self.scaled(to_ocs(e)));
                let (ds, de) = (
                    Vector3::new(s.x - c.x, s.y - c.y, 0.0),
                    Vector3::new(e.x - c.x, e.y - c.y, 0.0),
                );
                if ds.length() == 0.0 || de.length() == 0.0 {
                    return;
                }
                let mut a = ds.y.atan2(ds.x).rem_euclid(TAU);
                let b = de.y.atan2(de.x).rem_euclid(TAU);
                if b < a {
                    a -= TAU;
                }
                Some((a * 180.0 / PI, b * 180.0 / PI))
            }
            None => None,
        };
        self.head(if angles.is_some() { "ARC" } else { "CIRCLE" }, layer);
        self.out.push_str("100\nAcDbCircle\n");
        self.point3(10, c);
        let _ = writeln!(self.out, "40\n{}", g17(radius * self.k));
        let _ = write!(
            self.out,
            "210\n{}\n220\n{}\n230\n{}\n",
            g17(normal.x),
            g17(normal.y),
            g17(normal.z)
        );
        if let Some((a, b)) = angles {
            let _ = write!(self.out, "100\nAcDbArc\n50\n{}\n51\n{}\n", g17(a), g17(b));
        }
        self.dashed(construction);
    }

    #[allow(clippy::too_many_arguments)]
    fn ellipse(
        &mut self,
        center: Point3,
        normal: Vector3,
        major_dir: Vector3,
        major: f64,
        minor: f64,
        span: (f64, f64),
        layer: &str,
        construction: bool,
    ) {
        let (mut start, mut end) = span;
        let mut minor_dir = normal.cross(major_dir);
        // Turned to face +Z: the minor axis reverses and the span runs backwards.
        if major_dir.cross(minor_dir).z < 0.0 {
            minor_dir *= -1.0;
            (start, end) = (-end, -start);
        }
        let (axis, mut ratio) = if minor > major {
            (minor_dir * minor, major / minor)
        } else {
            (major_dir * major, minor / major)
        };
        if ratio > 1.0 {
            ratio = 1.0 / ratio;
            start -= PI / 2.0;
            end -= PI / 2.0;
        }
        self.head("ELLIPSE", layer);
        self.out.push_str("100\nAcDbEllipse\n");
        self.point3(10, self.scaled(center));
        let m = self.scaled(Point3::new(axis.x, axis.y, axis.z));
        let z = if (m.z + 0.0).abs() <= 1e-8 {
            "0.0".to_string()
        } else {
            g17(m.z + 0.0)
        };
        let _ = write!(
            self.out,
            "11\n{}\n21\n{}\n31\n{}\n40\n{}\n41\n{}\n42\n{}\n",
            g17(m.x + 0.0),
            g17(m.y + 0.0),
            z,
            g17(ratio),
            g17(start),
            g17(end)
        );
        self.dashed(construction);
    }

    fn spline(&mut self, nc: &cw_nurbs::NurbsCurve3, layer: &str, construction: bool) {
        let rational = nc.is_rational();
        let flags = if rational { 4 } else { 0 } + if nc.is_periodic() { 2 } else { 0 };
        self.head("SPLINE", layer);
        let _ = write!(
            self.out,
            "100\nAcDbSpline\n70\n{flags}\n71\n{}\n72\n{}\n73\n{}\n74\n0\n42\n0.000000001\n43\n0.0000000001\n44\n0.0000000001\n",
            nc.degree(),
            nc.knots().len(),
            nc.control_points().len()
        );
        for k in nc.knots() {
            let _ = writeln!(self.out, "40\n{}", g17(*k));
        }
        if let Some(w) = nc.weights().filter(|_| rational) {
            for x in w {
                let _ = writeln!(self.out, "41\n{}", g17(x));
            }
        }
        for p in nc.control_points() {
            self.point3(10, self.scaled(p));
        }
        self.dashed(construction);
    }

    fn polyline(&mut self, points: &[Point3], closed: bool, layer: &str, construction: bool) {
        self.head("LWPOLYLINE", layer);
        let _ = write!(
            self.out,
            "100\nAcDbPolyline\n90\n{}\n70\n{}\n43\n0.0\n",
            points.len(),
            u8::from(closed)
        );
        for p in points {
            let p = self.scaled(*p);
            let _ = write!(self.out, "10\n{}\n20\n{}\n", g17(p.x), g17(p.y));
        }
        self.dashed(construction);
    }

    /// Writes one curve on its own; `false` for a curve that writes nothing.
    fn single(&mut self, c: &Curve3D, layer: &str, construction: bool, options: &SketchDxfOptions) {
        match c {
            Curve3D::Line(l) => self.line(l.start_point(), l.end_point(), layer, construction),
            Curve3D::Circle(a) => {
                self.circular(
                    a.center(),
                    a.normal(),
                    a.radius(),
                    None,
                    layer,
                    construction,
                );
            }
            Curve3D::Arc(a) => {
                let (s, e) = (a.start_point(), a.end_point());
                let ends = (s.distance_to(e) > 0.0).then_some((s, e));
                self.circular(
                    a.center(),
                    a.normal(),
                    a.radius(),
                    ends,
                    layer,
                    construction,
                );
            }
            Curve3D::Ellipse(e) => {
                let (c, n, d, r1, r2) = (
                    e.center(),
                    e.normal(),
                    e.major_axis(),
                    e.major_radius(),
                    e.minor_radius(),
                );
                self.ellipse(c, n, d, r1, r2, (0.0, TAU), layer, construction);
            }
            Curve3D::EllipticalArc(e) => {
                let span = (e.start_angle(), e.end_angle());
                let (c, n, d, r1, r2) = (
                    e.center(),
                    e.normal(),
                    e.major_axis(),
                    e.major_radius(),
                    e.minor_radius(),
                );
                self.ellipse(c, n, d, r1, r2, span, layer, construction);
            }
            Curve3D::Nurbs(nc) => {
                if options.spline_to_polyline {
                    let r = c.parameter_range();
                    let pts = sample_curve(c, r.start, r.end, options.spline_to_polyline_tolerance);
                    let closed = pts.len() > 2 && pts[0] == pts[pts.len() - 1];
                    let kept = if closed {
                        &pts[..pts.len() - 1]
                    } else {
                        &pts[..]
                    };
                    self.polyline(kept, closed, layer, construction);
                } else {
                    self.spline(nc, layer, construction);
                }
            }
            Curve3D::Polyline(p) => {
                let pts = p.points();
                self.polyline(pts, false, layer, construction);
            }
            _ => {}
        }
    }
}

/// A chainable piece: its ends in running order and its bulge.
#[derive(Clone, Copy, Debug)]
struct Link {
    index: usize,
    a: Point3,
    b: Point3,
    bulge: f64,
}

fn link_of(index: usize, c: &Curve3D) -> Option<Link> {
    match c {
        Curve3D::Line(l) => Some(Link {
            index,
            a: l.start_point(),
            b: l.end_point(),
            bulge: 0.0,
        }),
        Curve3D::Arc(a) => {
            let q = (a.sweep() / 4.0).tan();
            Some(Link {
                index,
                a: a.start_point(),
                b: a.end_point(),
                bulge: if a.normal().z < 0.0 { -q } else { q },
            })
        }
        _ => None,
    }
}

/// The closed loop of lines and open arcs that starts with curve `first`, joined end to
/// start (pieces turned round as needed); `None` when it does not close.
fn closed_chain(sketch: &DxfSketch, first: usize, eligible: &[bool]) -> Option<Vec<Link>> {
    const TOL: f64 = 1e-6;
    let start = link_of(first, &sketch.curves[first].curve)?;
    let mut used = vec![false; sketch.curves.len()];
    used[first] = true;
    let mut chain = vec![start];
    loop {
        let end = chain[chain.len() - 1].b;
        if chain.len() > 1 && end.distance_to(chain[0].a) <= TOL {
            return Some(chain);
        }
        let next = (0..sketch.curves.len()).find_map(|i| {
            if used[i] || !eligible[i] {
                return None;
            }
            let l = link_of(i, &sketch.curves[i].curve)?;
            if l.a.distance_to(end) <= TOL {
                Some(l)
            } else if l.b.distance_to(end) <= TOL {
                Some(Link {
                    index: i,
                    a: l.b,
                    b: l.a,
                    bulge: -l.bulge,
                })
            } else {
                None
            }
        })?;
        used[next.index] = true;
        chain.push(next);
    }
}

/// The DXF text of `sketches`, or `None` when no unit system is set (nothing is
/// written then).
#[must_use]
pub fn write_sketch_dxf(sketches: &[DxfSketch], options: &SketchDxfOptions) -> Option<String> {
    let key = options.unit_key()?;
    let (k, insunits) = unit_scale(&key);
    let mut w = Writer {
        out: frame_head(insunits),
        handle: 100,
        k,
    };
    let dropped_single = |layer: &str| {
        (!options.include_center_line && layer == "BEND")
            || (!options.include_extent_line && layer == "BEND_EXTENT")
    };
    let dropped_chain = |layer: &str| {
        (!options.include_center_line && layer == "BEND")
            || (!options.include_extent_line && layer == "BEND EXTENT")
    };
    for sketch in sketches {
        if options.export_points {
            for p in &sketch.points {
                if !p.user || (p.projected && !options.export_projected) {
                    continue;
                }
                w.head("POINT", "0");
                w.out.push_str("100\nAcDbPoint\n");
                w.point3(10, w.scaled(p.point));
            }
        }
        let mut written = vec![false; sketch.curves.len()];
        let eligible: Vec<bool> = sketch
            .curves
            .iter()
            .map(|c| {
                !c.construction
                    && (options.export_projected || !c.projected)
                    && match &c.curve {
                        Curve3D::Line(_) => true,
                        Curve3D::Arc(a) => a.start_point().distance_to(a.end_point()) > 0.0,
                        _ => false,
                    }
            })
            .collect();
        for i in 0..sketch.curves.len() {
            if written[i] {
                continue;
            }
            let c = &sketch.curves[i];
            if c.projected && !options.export_projected {
                continue;
            }
            if eligible[i]
                && let Some(chain) = closed_chain(sketch, i, &eligible)
                    .filter(|ch| ch.len() >= 2 && ch.iter().all(|l| !written[l.index]))
            {
                for l in &chain {
                    written[l.index] = true;
                }
                if dropped_chain(c.layer()) {
                    continue;
                }
                w.head("LWPOLYLINE", c.layer());
                let _ = write!(
                    w.out,
                    "100\nAcDbPolyline\n90\n{}\n70\n1\n43\n0.0\n",
                    chain.len()
                );
                for l in &chain {
                    let p = w.scaled(l.a);
                    let _ = write!(w.out, "10\n{}\n20\n{}\n", g17(p.x), g17(p.y));
                    if l.bulge != 0.0 || matches!(sketch.curves[l.index].curve, Curve3D::Arc(_)) {
                        let _ = writeln!(w.out, "42\n{}", g17(l.bulge));
                    }
                }
                continue;
            }
            written[i] = true;
            let spline_bypass = options.spline_to_polyline && matches!(c.curve, Curve3D::Nurbs(_));
            if c.construction && !options.export_construction && !spline_bypass {
                continue;
            }
            if dropped_single(c.layer()) {
                continue;
            }
            w.single(&c.curve, c.layer(), c.construction, options);
        }
        let plain = SketchDxfOptions {
            spline_to_polyline: false,
            ..options.clone()
        };
        for t in &sketch.text {
            w.single(t, "0", false, &plain);
        }
    }
    w.out.push_str(FRAME_TAIL);
    Some(w.out)
}

/// Writes `sketches` to `path` as DXF with CR LF line ends. Returns `false` (and writes
/// nothing) when no unit system is set.
///
/// # Errors
/// The file cannot be written.
pub fn export_sketch_dxf(
    path: &std::path::Path,
    sketches: &[DxfSketch],
    options: &SketchDxfOptions,
) -> Result<bool> {
    let Some(text) = write_sketch_dxf(sketches, options) else {
        return Ok(false);
    };
    let text = text.replace('\n', "\r\n");
    cw_design::export::place::place(path, cw_design::export::place::Allowed::Any, |p| {
        std::fs::write(p, &text)
    })
    .map(drop)
    .map_err(|e| TranslatorError::io(path, &e.into(), true))?;
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::{Arc3D, Line3D};

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn line(a: Point3, b: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create(a, b).unwrap())
    }

    fn mm() -> SketchDxfOptions {
        SketchDxfOptions {
            active_unit_system: "MmMKS".into(),
            ..SketchDxfOptions::default()
        }
    }

    /// The entities section of a file.
    fn entities(text: &str) -> &str {
        let a = text.find("2\nENTITIES\n").unwrap() + "2\nENTITIES\n".len();
        let b = text[a..].find("0\nENDSEC\n").unwrap();
        &text[a..a + b]
    }

    #[test]
    fn numbers_as_c_prints_them() {
        assert_eq!(g17(10.0), "10");
        assert_eq!(g17(0.1), "0.10000000000000001");
        assert_eq!(g17(-0.0), "-0");
        assert_eq!(g17(1e-5), "1.0000000000000001e-05");
        assert_eq!(g17(1e20), "1e+20");
        assert_eq!(g17(123_456.5), "123456.5");
        assert_eq!(g17(f64::NAN), "nan");
        assert_eq!(g17(f64::NEG_INFINITY), "-inf");
    }

    #[test]
    fn empty_sketch_frame_and_units() {
        let text = write_sketch_dxf(&[DxfSketch::default()], &mm()).unwrap();
        assert!(
            text.starts_with(
                "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n9\n$ACADVER\n1\nAC1014\n"
            )
        );
        assert!(text.ends_with("0\nENDSEC\n0\nEOF\n"));
        assert_eq!(entities(&text), "");
        assert!(text.contains("2\nDASHED\n70\n0\n3\nDashed __"));
        // Only layer 0 is declared, with a count of 2.
        assert!(text.contains("2\nLAYER\n5\n2\n100\nAcDbSymbolTable\n70\n2\n0\nLAYER\n5\n50\n"));
        assert_eq!(text.matches("\n0\nLAYER\n").count(), 1);
        assert_eq!(unit_scale("inchimperial"), (0.393_700_787_401_574_77, 1));
        assert_eq!(unit_scale("Furlong"), (1.0, 5));
        // No unit system: nothing.
        assert!(write_sketch_dxf(&[], &SketchDxfOptions::default()).is_none());
        let custom = SketchDxfOptions {
            active_unit_system: "Custom".into(),
            custom_length_unit: Some("inch".into()),
            ..SketchDxfOptions::default()
        };
        assert_eq!(custom.unit_key().as_deref(), Some("InchImperial"));
        let forced = SketchDxfOptions {
            save_to_units: "Imperial".into(),
            ..mm()
        };
        assert_eq!(forced.unit_key().as_deref(), Some("Imperial"));
    }

    #[test]
    fn entities_in_order_with_handles_and_layers() {
        let arc = Arc3D::create_by_center(p(0.0, 0.0), Vector3::Z, Vector3::X, 1.0, 0.0, PI / 2.0)
            .unwrap();
        let sketch = DxfSketch {
            points: vec![
                DxfSketchPoint {
                    point: p(1.0, 2.0),
                    projected: false,
                    user: true,
                },
                DxfSketchPoint {
                    point: p(9.0, 9.0),
                    projected: false,
                    user: false,
                },
            ],
            curves: vec![
                DxfSketchCurve {
                    construction: true,
                    ..DxfSketchCurve::new(line(p(0.0, 0.0), p(2.0, 0.0)))
                },
                DxfSketchCurve {
                    layer: Some("BEND".into()),
                    ..DxfSketchCurve::new(Curve3D::Arc(arc))
                },
            ],
            text: vec![line(p(5.0, 5.0), p(6.0, 5.0))],
        };
        let text = write_sketch_dxf(std::slice::from_ref(&sketch), &mm()).unwrap();
        let e = entities(&text);
        assert!(e.starts_with(
            "0\nPOINT\n5\n100\n100\nAcDbEntity\n8\n0\n100\nAcDbPoint\n10\n10\n20\n20\n30\n0\n\
             0\nLINE\n5\n101\n100\nAcDbEntity\n8\n0\n100\nAcDbLine\n10\n0\n20\n0\n30\n0\n11\n20\n21\n0\n31\n0\n6\nDASHED\n\
             0\nARC\n5\n102\n100\nAcDbEntity\n8\nBEND\n100\nAcDbCircle\n10\n0\n20\n0\n30\n0\n40\n10\n210\n0\n220\n0\n230\n1\n100\nAcDbArc\n50\n0\n51\n90\n"
        ));
        assert!(e.ends_with("0\nLINE\n5\n103\n100\nAcDbEntity\n8\n0\n100\nAcDbLine\n10\n50\n20\n50\n30\n0\n11\n60\n21\n50\n31\n0\n"));
        // Filters: centre lines off drops BEND, construction off drops the line.
        let off = SketchDxfOptions {
            include_center_line: false,
            export_construction: false,
            export_points: false,
            ..mm()
        };
        let e2 = write_sketch_dxf(std::slice::from_ref(&sketch), &off).unwrap();
        let e2 = entities(&e2);
        // Only the text is left: it is never filtered.
        assert_eq!(
            e2,
            "0\nLINE\n5\n100\n100\nAcDbEntity\n8\n0\n100\nAcDbLine\n10\n50\n20\n50\n30\n0\n11\n60\n21\n50\n31\n0\n"
        );
    }

    #[test]
    fn closed_loops_become_polylines() {
        let arc = Arc3D::create_by_center(p(1.0, 1.0), Vector3::Z, Vector3::Y * -1.0, 1.0, 0.0, PI)
            .unwrap();
        // A square with one side reversed in the list, then a D shape with an arc.
        let sketch = DxfSketch {
            curves: vec![
                DxfSketchCurve::new(line(p(0.0, 0.0), p(1.0, 0.0))),
                DxfSketchCurve::new(line(p(1.0, 1.0), p(1.0, 0.0))),
                DxfSketchCurve::new(line(p(1.0, 1.0), p(0.0, 1.0))),
                DxfSketchCurve::new(line(p(0.0, 1.0), p(0.0, 0.0))),
                DxfSketchCurve::new(Curve3D::Arc(arc)),
                DxfSketchCurve::new(line(p(1.0, 2.0), p(1.0, 0.0))),
                DxfSketchCurve::new(line(p(5.0, 5.0), p(6.0, 6.0))),
            ],
            ..DxfSketch::default()
        };
        let options = SketchDxfOptions {
            active_unit_system: "CmMKS".into(),
            ..SketchDxfOptions::default()
        };
        let text = write_sketch_dxf(std::slice::from_ref(&sketch), &options).unwrap();
        let e = entities(&text);
        assert!(e.starts_with(
            "0\nLWPOLYLINE\n5\n100\n100\nAcDbEntity\n8\n0\n100\nAcDbPolyline\n90\n4\n70\n1\n43\n0.0\n\
             10\n0\n20\n0\n10\n1\n20\n0\n10\n1\n20\n1\n10\n0\n20\n1\n"
        ), "{e}");
        // The arc runs from (1, 0) round to (1, 2): a half turn, bulge tan(pi / 4).
        assert!(
            e.contains("90\n2\n70\n1\n43\n0.0\n10\n1\n20\n0\n42\n0.99999999999999989\n10\n1\n20\n2\n0\nLINE\n"),
            "{e}"
        );
        assert!(e.ends_with("0\nLINE\n5\n102\n100\nAcDbEntity\n8\n0\n100\nAcDbLine\n10\n5\n20\n5\n30\n0\n11\n6\n21\n6\n31\n0\n"));
    }

    #[test]
    fn splines_ellipses_and_crlf_file() {
        let nc = cw_nurbs::NurbsCurve3::create_non_rational(
            &[p(0.0, 0.0), p(1.0, 2.0), p(3.0, 2.0), p(4.0, 0.0)],
            3,
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            false,
        )
        .unwrap();
        let ell =
            cw_geom::Ellipse3D::create(p(0.0, 0.0), Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
        let sketch = DxfSketch {
            curves: vec![
                DxfSketchCurve::new(Curve3D::Nurbs(nc.clone())),
                DxfSketchCurve::new(Curve3D::Ellipse(ell)),
            ],
            ..DxfSketch::default()
        };
        let options = SketchDxfOptions {
            active_unit_system: "CmMKS".into(),
            ..SketchDxfOptions::default()
        };
        let text = write_sketch_dxf(std::slice::from_ref(&sketch), &options).unwrap();
        let e = entities(&text);
        assert!(e.starts_with("0\nSPLINE\n5\n100\n100\nAcDbEntity\n8\n0\n100\nAcDbSpline\n70\n0\n71\n3\n72\n8\n73\n4\n74\n0\n42\n0.000000001\n43\n0.0000000001\n44\n0.0000000001\n40\n0\n"));
        assert!(e.contains("0\nELLIPSE\n5\n101\n100\nAcDbEntity\n8\n0\n100\nAcDbEllipse\n10\n0\n20\n0\n30\n0\n11\n2\n21\n0\n31\n0.0\n40\n0.5\n41\n0\n42\n6.2831853071795862\n"));
        // As a polyline, open, its ends on the curve's.
        let poly = SketchDxfOptions {
            spline_to_polyline: true,
            ..options.clone()
        };
        let text = write_sketch_dxf(std::slice::from_ref(&sketch), &poly).unwrap();
        let e = entities(&text);
        assert!(e.starts_with("0\nLWPOLYLINE\n5\n100\n"));
        assert!(e.contains("70\n0\n43\n0.0\n10\n0\n20\n0\n"));
        let dir = std::env::temp_dir().join(format!("cw_sketch_dxf_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("s.dxf");
        assert!(export_sketch_dxf(&f, std::slice::from_ref(&sketch), &options).unwrap());
        let bytes = std::fs::read(&f).unwrap();
        assert!(bytes.ends_with(b"0\r\nEOF\r\n"));
        assert!(!bytes.windows(2).any(|w| w[1] == b'\n' && w[0] != b'\r'));
        assert!(!export_sketch_dxf(&dir.join("t.dxf"), &[], &SketchDxfOptions::default()).unwrap());
        assert!(!dir.join("t.dxf").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}

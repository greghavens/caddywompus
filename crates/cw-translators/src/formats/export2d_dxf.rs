//! The text DXF a 2D export document is written as: the 2018 release, holding the
//! tables and objects the 2D exporter's database starts with, the template's layers after
//! layer 0, the entities, and the objects the save itself adds.
//!
//! Handles run on from the fixed tables: the made layers, the application the first of
//! them registers for its extended data, then the entities (a 3D polyline takes one for
//! itself, one for each vertex and one for its end marker), then the objects the save
//! adds, then the handle seed.

use std::fmt::Write as _;

use cw_drawing::dxf::{DEGREES_PER_RADIAN, escape_text};
use cw_math::{Point3, Vector3};

use super::cad::{CadColor, CadEntity, CadKind};
use super::dxf_spline::{FitData, spline_out};
use super::export2d::{Document, Export2DUnit, MadeLayer, WriteError};

/// The fixed part of the file: see the notes at its top.
const FRAME: &str = include_str!("export2d_frame.txt");

/// The first handle after the fixed tables.
const FIRST_HANDLE: u64 = 0x78;

/// The application a made layer's extended data belongs to.
const LAYER_APP: &str = "AcAecLayerStandard";

/// The handle of the model space block record, the owner of every entity.
const MODEL_SPACE: u64 = 0x70;

/// The digits a real is written with.
const PRECISION: i32 = 16;

/// When the file is written and the identifiers it carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp {
    /// The local date: the Julian day number and the milliseconds since midnight.
    pub local: (i32, i32),
    /// The universal date, in the same form.
    pub universal: (i32, i32),
    /// The fingerprint identifier's bytes.
    pub fingerprint: [u8; 16],
    /// The version identifier's bytes.
    pub version: [u8; 16],
    /// The whole seconds the drawing was open before it was saved, or `None` to count
    /// them from `opened` when the header is written.
    pub in_drawing: Option<i64>,
    /// The second (since 1970) the drawing was made in.
    pub opened: i64,
}

impl Stamp {
    /// The present second, in the system's zone, and two fresh identifiers.
    #[must_use]
    pub fn now() -> Self {
        let d = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        let unix = i64::try_from(d.as_secs()).unwrap_or(0);
        let offset = crate::clock::Zone::system().offset_at(unix);
        let seed = d.as_nanos() as u64 ^ u64::from(std::process::id()).rotate_left(32);
        Self {
            local: julian(unix + i64::from(offset)),
            universal: julian(unix),
            fingerprint: identifier(seed),
            version: identifier(seed ^ 0x5bd1_e995_9e37_79b9),
            in_drawing: None,
            opened: unix,
        }
    }
}

/// A count of seconds since 1970-01-01 as a Julian day number and the milliseconds of
/// that day's whole seconds (the day starting at midnight).
fn julian(seconds: i64) -> (i32, i32) {
    let day = 2_440_588 + seconds.div_euclid(86_400);
    let ms = seconds.rem_euclid(86_400) * 1000;
    (
        i32::try_from(day).unwrap_or(i32::MAX),
        i32::try_from(ms).unwrap_or(0),
    )
}

/// A date as the header holds it: the day plus the fraction of it.
fn date_value((day, ms): (i32, i32)) -> f64 {
    f64::from(ms) / 86_400_000.0 + f64::from(day)
}

/// The present second since 1970.
fn unix_now() -> i64 {
    let d = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    i64::try_from(d.as_secs()).unwrap_or(0)
}

/// Sixteen random bytes as a version 4 identifier: the version in the high half of the
/// eighth byte, the variant in the top bits of the ninth.
fn identifier(seed: u64) -> [u8; 16] {
    let mut z = seed;
    let mut next = || {
        z = z.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut x = z;
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        x ^ (x >> 31)
    };
    let mut b = [0u8; 16];
    b[..8].copy_from_slice(&next().to_le_bytes());
    b[8..].copy_from_slice(&next().to_le_bytes());
    b[7] = (b[7] & 0x0f) | 0x40;
    b[8] = (b[8] & 0x3f) | 0x80;
    b
}

/// An identifier as the header writes it: the bytes in order as upper-case hexadecimal,
/// grouped 4-2-2-2-6 in braces.
fn identifier_text(b: &[u8; 16]) -> String {
    let h = |r: std::ops::Range<usize>| b[r].iter().map(|x| format!("{x:02X}")).collect::<String>();
    format!(
        "{{{}-{}-{}-{}-{}}}",
        h(0..4),
        h(4..6),
        h(6..8),
        h(8..10),
        h(10..16)
    )
}

/// The width an integer value of a group is right-aligned to: 6 for 16-bit and
/// boolean groups, 9 for 32-bit groups, 18 for 64-bit groups; 0 for the others.
fn value_width(code: i32) -> usize {
    match code {
        60..=79 | 170..=179 | 270..=299 | 370..=389 | 400..=409 | 1060..=1070 => 6,
        90..=99 | 420..=429 | 440..=459 | 1071 => 9,
        160..=169 => 18,
        _ => 0,
    }
}

/// The file being written.
struct Out {
    s: String,
}

impl Out {
    /// A group: the code right-aligned to three columns, the value (an integer
    /// right-aligned by [`value_width`]), each line ended by CR LF.
    fn pair(&mut self, code: i32, value: &str) {
        let w = value_width(code);
        let _ = write!(self.s, "{code:>3}\r\n{value:>w$}\r\n");
    }

    fn int(&mut self, code: i32, v: i64) {
        self.pair(code, &v.to_string());
    }

    fn text(&mut self, code: i32, v: &str) {
        self.pair(code, &escape_text(v));
    }

    fn real(&mut self, code: i32, v: f64) {
        self.pair(code, &cw_drawing::dxf_real::format(v, PRECISION));
    }

    fn point(&mut self, code: i32, p: Point3) {
        self.real(code, p.x);
        self.real(code + 10, p.y);
        self.real(code + 20, p.z);
    }

    fn vector(&mut self, code: i32, v: Vector3) {
        self.real(code, v.x);
        self.real(code + 10, v.y);
        self.real(code + 20, v.z);
    }

    fn handle(&mut self, code: i32, h: u64) {
        self.pair(code, &format!("{h:X}"));
    }
}

/// The document as text DXF.
///
/// # Errors
/// The [`WriteError`] of an entity that cannot be expressed (see
/// [`Document::to_database`]).
pub fn write(doc: &Document, stamp: &Stamp) -> Result<String, WriteError> {
    let db = doc.to_database()?;
    let (made, _) = doc.layer_plan();
    let unit = doc.units.unwrap_or(Export2DUnit::Centimeter);
    let mut next = FIRST_HANDLE;
    let mut take = || {
        let h = next;
        next += 1;
        h
    };
    // Layers, with the application registered when the first one is made.
    let mut layer_handles = Vec::with_capacity(made.len());
    let mut app = None;
    for i in 0..made.len() {
        layer_handles.push(take());
        if i == 0 {
            app = Some(take());
        }
    }
    let mut entities = Out { s: String::new() };
    for e in &db.entities {
        let layer = db.layers.get(e.layer).map_or("0", |l| l.name.as_str());
        entity(&mut entities, e, layer, &mut take);
    }
    let dynamic = next - FIRST_HANDLE;
    let mut o = Out {
        s: String::with_capacity(FRAME.len() + entities.s.len() + 4096),
    };
    for line in FRAME.lines() {
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        match line {
            "@layers" => layers(&mut o, &made, &layer_handles),
            "@appids" => {
                if let Some(h) = app {
                    o.text(0, "APPID");
                    o.handle(5, h);
                    o.handle(330, 9);
                    o.text(100, "AcDbSymbolTableRecord");
                    o.text(100, "AcDbRegAppTableRecord");
                    o.text(2, LAYER_APP);
                    o.int(70, 0);
                }
            }
            "@entities" => o.s.push_str(&entities.s),
            _ => {
                let (code, value) = line.split_once(' ').unwrap_or((line, ""));
                let code: i32 = code.parse().unwrap_or(999);
                let value = placeholder(value, unit, stamp, &made, app.is_some(), dynamic);
                o.pair(code, &value);
            }
        }
    }
    Ok(o.s)
}

/// A frame value with its placeholder, if it is one, filled in.
fn placeholder(
    value: &str,
    unit: Export2DUnit,
    stamp: &Stamp,
    made: &[MadeLayer],
    app: bool,
    dynamic: u64,
) -> String {
    let Some(name) = value.strip_prefix('@') else {
        return value.to_owned();
    };
    // Dates keep their trailing zeros; times in the drawing are printed to ten places.
    let date = |v: f64| cw_drawing::dxf_real::format_fixed(v, PRECISION);
    match name {
        "insunits" => unit.insunits().to_string(),
        "tdcreate" | "tdupdate" => date(date_value(stamp.local)),
        "tducreate" | "tduupdate" => date(date_value(stamp.universal)),
        "tdindwg" => {
            let seconds = stamp
                .in_drawing
                .unwrap_or_else(|| (unix_now() - stamp.opened).max(0));
            let ms = i32::try_from(seconds.saturating_mul(1000)).unwrap_or(i32::MAX);
            cw_drawing::dxf_real::format_fixed(f64::from(ms) / 86_400_000.0, 10)
        }
        "guid0" => identifier_text(&stamp.fingerprint),
        "guid1" => identifier_text(&stamp.version),
        "layercount" => (1 + made.len()).to_string(),
        "appidcount" => (2 + usize::from(app)).to_string(),
        _ => match name.strip_prefix('h').and_then(|n| n.parse::<u64>().ok()) {
            Some(n) => format!("{:X}", FIRST_HANDLE + dynamic + n),
            None => value.to_owned(),
        },
    }
}

/// The made layers' records: colour 7 (negated when hidden), Continuous, the default
/// weight and plot style, and the template name as extended data.
fn layers(o: &mut Out, made: &[MadeLayer], handles: &[u64]) {
    for (l, h) in made.iter().zip(handles) {
        o.text(0, "LAYER");
        o.handle(5, *h);
        o.handle(330, 2);
        o.text(100, "AcDbSymbolTableRecord");
        o.text(100, "AcDbLayerTableRecord");
        o.text(2, &l.name);
        o.int(70, 0);
        o.int(62, if l.visible { 7 } else { -7 });
        o.text(6, "Continuous");
        o.int(370, -3);
        o.handle(390, 0xF);
        o.handle(347, 0x21);
        o.handle(348, 0);
        o.text(1001, LAYER_APP);
        o.text(1000, "");
        o.text(1000, &l.original);
    }
}

/// The common start of an entity: its handle, owner, layer and (unless by layer) colour.
fn head(o: &mut Out, kind: &str, h: u64, owner: u64, layer: &str, color: CadColor) {
    o.text(0, kind);
    o.handle(5, h);
    o.handle(330, owner);
    o.text(100, "AcDbEntity");
    o.text(8, layer);
    match color {
        CadColor::ByLayer => {}
        CadColor::ByBlock => o.int(62, 0),
        CadColor::Index(i) => o.int(62, i64::from(i)),
        _ => {}
    }
}

/// The normal, when not +Z.
fn normal(o: &mut Out, n: Vector3) {
    if (n.x, n.y, n.z) != (0.0, 0.0, 1.0) {
        o.vector(210, n);
    }
}

/// One entity in the layout the 2D exporter writes it in.
fn entity(o: &mut Out, e: &CadEntity, layer: &str, take: &mut impl FnMut() -> u64) {
    let h = take();
    let c = e.color;
    match &e.kind {
        CadKind::Line { start, end } => {
            head(o, "LINE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbLine");
            o.point(10, *start);
            o.point(11, *end);
        }
        CadKind::Circle {
            center,
            radius,
            normal: n,
        } => {
            head(o, "CIRCLE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbCircle");
            o.point(10, *center);
            o.real(40, *radius);
            normal(o, *n);
        }
        CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal: n,
        } => {
            head(o, "ARC", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbCircle");
            o.point(10, *center);
            o.real(40, *radius);
            normal(o, *n);
            o.text(100, "AcDbArc");
            o.real(50, start_angle * DEGREES_PER_RADIAN);
            o.real(51, end_angle * DEGREES_PER_RADIAN);
        }
        CadKind::Ellipse {
            center,
            major_axis,
            normal: n,
            ratio,
            start,
            end,
        } => {
            head(o, "ELLIPSE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbEllipse");
            o.point(10, *center);
            o.vector(11, *major_axis);
            o.vector(210, *n);
            o.real(40, *ratio);
            o.real(41, *start);
            o.real(42, *end);
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal: n,
            closed,
        } => {
            head(o, "LWPOLYLINE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbPolyline");
            o.int(90, i64::try_from(vertices.len()).unwrap_or(i64::MAX));
            o.int(70, i64::from(*closed));
            o.real(43, 0.0);
            if *elevation != 0.0 {
                o.real(38, *elevation);
            }
            for v in vertices {
                o.real(10, v.x);
                o.real(20, v.y);
                if v.bulge != 0.0 {
                    o.real(42, v.bulge);
                }
            }
            normal(o, *n);
        }
        CadKind::Polyline3d { points, closed } => {
            head(o, "POLYLINE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDb3dPolyline");
            o.int(66, 1);
            o.point(10, Point3::new(0.0, 0.0, 0.0));
            o.int(70, 8 | i64::from(*closed));
            for p in points {
                let v = take();
                head(o, "VERTEX", v, h, layer, c);
                o.text(100, "AcDbVertex");
                o.text(100, "AcDb3dPolylineVertex");
                o.point(10, *p);
                o.int(70, 32);
            }
            let end = take();
            head(o, "SEQEND", end, h, layer, c);
        }
        CadKind::Spline {
            degree,
            knots,
            control_points,
            weighted_points,
            weights,
            rational,
            knot_tolerance,
            periodic,
            fit,
            control_hull,
            ..
        } => {
            head(o, "SPLINE", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbSpline");
            let curve = super::dxf::spline_curve(
                *degree,
                knots,
                control_points,
                weighted_points,
                weights,
                *rational,
                *knot_tolerance,
                *periodic,
            );
            let fit = fit.as_ref().map(|f| FitData {
                points: f.points.iter().map(|q| [q.x, q.y, q.z]).collect(),
                start_tangent: [f.start_tangent.x, f.start_tangent.y, f.start_tangent.z],
                end_tangent: [f.end_tangent.x, f.end_tangent.y, f.end_tangent.z],
                tolerance: f.tolerance,
                parameterization: f.parameterization,
            });
            let out = spline_out(&curve, fit.as_ref(), *control_hull);
            let v = |q: [f64; 3]| Vector3::new(q[0], q[1], q[2]);
            let pt = |q: [f64; 3]| Point3::new(q[0], q[1], q[2]);
            if let Some(n) = out.normal {
                o.vector(210, v(n));
            }
            let count = |n: usize| i64::try_from(n).unwrap_or(i64::MAX);
            o.int(70, i64::from(out.flags));
            o.int(71, count(out.degree));
            o.int(72, count(out.knots.len()));
            o.int(73, count(out.control_points.len()));
            o.int(74, count(out.fit.as_ref().map_or(0, |f| f.points.len())));
            o.real(42, out.knot_tolerance);
            o.real(43, out.control_point_tolerance);
            if let Some(f) = &out.fit {
                o.real(44, f.tolerance);
                if let Some(t) = f.start_tangent {
                    o.vector(12, v(t));
                }
                if let Some(t) = f.end_tangent {
                    o.vector(13, v(t));
                }
            }
            for k in &out.knots {
                o.real(40, *k);
            }
            for (i, q) in out.control_points.iter().enumerate() {
                o.point(10, pt(*q));
                if let Some(w) = out.weights.get(i) {
                    o.real(41, *w);
                }
            }
            if let Some(f) = &out.fit {
                for q in &f.points {
                    o.point(11, pt(*q));
                }
            }
        }
        CadKind::Point(p) => {
            head(o, "POINT", h, MODEL_SPACE, layer, c);
            o.text(100, "AcDbPoint");
            o.point(10, *p);
        }
        _ => {}
    }
}

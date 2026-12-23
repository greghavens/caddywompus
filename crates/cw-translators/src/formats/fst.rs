//! The DXF translator behind Insert DXF (ui-commands-file-io.md §12): reads a DXF, sorts
//! its model-space geometry into one sketch per layer and writes the sketches to an `.fst`
//! file, which the Insert DXF command then reads back.
//!
//! **Walk.** Model space is walked in drawing order. Each top-level entity's layer gets a
//! sketch the first time it is met; geometry inside block references goes into the sketch
//! of the top-level reference's layer, mapped by the accumulated block transforms. Lines,
//! circles, arcs, ellipses and splines keep their form (a fit-point spline is interpolated
//! through its fit points; a periodic spline is written clamped over its range; an
//! elliptical arc is bounded by its start and end angles taken as parameters).
//! Lightweight polylines and plain or curve-fit 2D polylines are split into line segments
//! and arcs; spline-fit 2D polylines give nothing. 3D polylines become line segments
//! through their simple vertices (control vertices when spline-fit), and 2D solids their
//! outlines. A multiple insert counts as one insert. Points go to the
//! sketch's point list in their own coordinates, untouched by block transforms. Text and
//! multiline text (only when asked for) become text fragments. 3D solids and surfaces give
//! nothing but mark the file as holding 3D content; other kinds are passed over. Sketches
//! left empty are dropped.
//!
//! **Units.** The file's `$INSUNITS` is used when it is one of the supported units,
//! otherwise the fallback unit. Everything is scaled to centimetres by that unit's factor.
//!
//! **Sketch transform.** A layer may carry extended data under `NFusion_SketchTransform`,
//! whose first string holds 16 numbers split by `;` (a row-major matrix). Its sketch then
//! records that matrix, and the sketch's geometry is mapped by its inverse.
//!
//! **File layout** (all little-endian): the flags word (u64), the sketch count (u32), then
//! per sketch:
//! 1. the name as a UTF-16 count and units;
//! 2. the transform in compact form;
//! 3. the curves: count, then per curve a type code, its field block and its source handle (u64);
//! 4. the points: count, then per point the code 3, three doubles and the handle;
//! 5. the text fragments: count, then per fragment its fields.
//!
//! Curves are written in ascending handle order.

use cw_math::{Matrix4, Point3, Vector3};

use super::cad::{from_ocs, ocs_axes};
use super::dxf::{DxfPair, extrusion, int, num, objects_of, parse_pairs, point, sections, text};
use crate::error::{Result, TranslatorError};

/// The unit table: `$INSUNITS` code, flag bit, centimetres per unit.
pub const UNITS: [(i32, u64, f64); 17] = [
    (1, 0x8, 2.54),
    (2, 0x10, 30.48),
    (3, 0x800, 160934.4),
    (4, 0x20, 0.1),
    (5, 0x40, 1.0),
    (6, 0x80, 100.0),
    (7, 0x2000, 100000.0),
    (8, 0x4000, 2.54e-6),
    (9, 0x100, 0.00254),
    (10, 0x1000, 91.44),
    (11, 0x8000, 1e-8),
    (12, 0x10000, 1e-7),
    (13, 0x200, 1e-4),
    (14, 0x20000, 10.0),
    (15, 0x40000, 1000.0),
    (16, 0x400, 10000.0),
    (17, 0x80000, 1e11),
];

/// Flag: the file holds 3D solids or surfaces.
pub const FLAG_3D: u64 = 0x1;
/// Flag: the file declares a unit (or unitless is supported).
pub const FLAG_HAS_UNITS: u64 = 0x2;
/// Flag: the declared unit is supported.
pub const FLAG_UNIT_SUPPORTED: u64 = 0x4;

/// The centimetres per unit of a unit code (1 outside 1–17).
#[must_use]
pub fn unit_factor(code: i32) -> f64 {
    UNITS.iter().find(|u| u.0 == code).map_or(1.0, |u| u.2)
}

/// The flag bit of a unit code (none outside 1–17).
#[must_use]
pub fn unit_flag(code: i32) -> u64 {
    UNITS.iter().find(|u| u.0 == code).map_or(0, |u| u.1)
}

/// The unit code a flags word records, if any.
#[must_use]
pub fn unit_of_flags(flags: u64) -> Option<i32> {
    UNITS.iter().find(|u| flags & u.1 != 0).map(|u| u.0)
}

/// The points scale is only applied beyond this distance from 1.
pub const SCALE_TOLERANCE: f64 = 1e-10;

/// The tolerance recorded with knot vectors.
pub const KNOT_TOLERANCE: f64 = 1e-9;

/// The extended-data application whose first string holds a sketch transform.
pub const SKETCH_TRANSFORM_APP: &str = "NFusion_SketchTransform";

/// A curve as the file records it.
#[derive(Clone, Debug, PartialEq)]
pub enum FstCurve {
    /// A circular arc (type 0xb): angles about the normal from the reference axis.
    Arc {
        /// The centre.
        center: Point3,
        /// The unit normal.
        normal: Vector3,
        /// The unit reference axis.
        reference: Vector3,
        /// The radius.
        radius: f64,
        /// The start angle.
        start: f64,
        /// The end angle.
        end: f64,
    },
    /// An elliptical arc (type 0x11).
    EllipticalArc {
        /// The centre.
        center: Point3,
        /// The unit major axis.
        major_axis: Vector3,
        /// The unit minor axis.
        minor_axis: Vector3,
        /// The major radius.
        major_radius: f64,
        /// The minor radius.
        minor_radius: f64,
        /// The start parameter.
        start: f64,
        /// The end parameter.
        end: f64,
    },
    /// A line segment (type 0x17).
    Line {
        /// The start.
        start: Point3,
        /// The end.
        end: Point3,
    },
    /// A NURBS curve (type 0x2a).
    Nurbs {
        /// The degree.
        degree: u32,
        /// The knots.
        knots: Vec<f64>,
        /// The weights (empty when not rational).
        weights: Vec<f64>,
        /// The control points.
        control_points: Vec<Point3>,
    },
}

impl FstCurve {
    /// The type code.
    #[must_use]
    pub fn code(&self) -> u32 {
        match self {
            Self::Arc { .. } => 0xb,
            Self::EllipticalArc { .. } => 0x11,
            Self::Line { .. } => 0x17,
            Self::Nurbs { .. } => 0x2a,
        }
    }

    /// The curve mapped by an affine transform. An arc that the transform does not keep
    /// circular becomes an elliptical arc.
    #[must_use]
    pub fn transformed(&self, m: &Matrix4) -> Self {
        match self {
            Self::Line { start, end } => Self::Line {
                start: m.transform_point(*start),
                end: m.transform_point(*end),
            },
            Self::Arc {
                center,
                normal,
                reference,
                radius,
                start,
                end,
            } => {
                let x = m.transform_vector(*reference * *radius);
                let y = m.transform_vector(normal.cross(*reference) * *radius);
                let c = m.transform_point(*center);
                let (lx, ly) = (x.length(), y.length());
                if (lx - ly).abs() <= 1e-12 * lx.max(1.0)
                    && x.dot(y).abs() <= 1e-12 * lx * ly.max(1.0)
                {
                    let n = x.cross(y).normalized();
                    Self::Arc {
                        center: c,
                        normal: n,
                        reference: x.normalized(),
                        radius: lx,
                        start: *start,
                        end: *end,
                    }
                } else {
                    ellipse_from_axes(c, x, y, *start, *end)
                }
            }
            Self::EllipticalArc {
                center,
                major_axis,
                minor_axis,
                major_radius,
                minor_radius,
                start,
                end,
            } => {
                let x = m.transform_vector(*major_axis * *major_radius);
                let y = m.transform_vector(*minor_axis * *minor_radius);
                ellipse_from_axes(m.transform_point(*center), x, y, *start, *end)
            }
            Self::Nurbs {
                degree,
                knots,
                weights,
                control_points,
            } => Self::Nurbs {
                degree: *degree,
                knots: knots.clone(),
                weights: weights.clone(),
                control_points: control_points
                    .iter()
                    .map(|p| m.transform_point(*p))
                    .collect(),
            },
        }
    }
}

/// An elliptical arc from two conjugate semi-axes (the images of perpendicular radii):
/// turned to its principal axes, the parameters shifted to match.
fn ellipse_from_axes(center: Point3, x: Vector3, y: Vector3, start: f64, end: f64) -> FstCurve {
    // P(t) = c + x cos t + y sin t; principal directions where x·y-terms vanish.
    let (xx, yy, xy) = (x.dot(x), y.dot(y), x.dot(y));
    let t0 = 0.5 * (2.0 * xy).atan2(xx - yy);
    let a = x * t0.cos() + y * t0.sin();
    let b =
        x * (t0 + std::f64::consts::FRAC_PI_2).cos() + y * (t0 + std::f64::consts::FRAC_PI_2).sin();
    let (major, minor, shift) = if a.length() >= b.length() {
        (a, b, t0)
    } else {
        (b, -a, t0 + std::f64::consts::FRAC_PI_2)
    };
    // Keep the minor axis on the side that runs the curve the same way.
    let n = x.cross(y);
    let minor = if major.cross(minor).dot(n) < 0.0 {
        -minor
    } else {
        minor
    };
    FstCurve::EllipticalArc {
        center,
        major_axis: major.normalized(),
        minor_axis: minor.normalized(),
        major_radius: major.length(),
        minor_radius: minor.length(),
        start: start - shift,
        end: end - shift,
    }
}

/// A text fragment.
#[derive(Clone, Debug, PartialEq)]
pub struct FstText {
    /// The position.
    pub position: Point3,
    /// The plane normal.
    pub normal: Vector3,
    /// The baseline direction.
    pub direction: Vector3,
    /// The text.
    pub text: String,
    /// The font file.
    pub font: String,
    /// The big-font file.
    pub big_font: String,
    /// The cap height.
    pub cap_height: f64,
    /// The width factor.
    pub width_factor: f64,
    /// The oblique angle (radians).
    pub oblique: f64,
    /// The tracking factor.
    pub tracking: f64,
    /// The upper part of a stack.
    pub stack_top: bool,
    /// The lower part of a stack.
    pub stack_bottom: bool,
    /// Underlined.
    pub underline: bool,
    /// Overlined.
    pub overline: bool,
    /// Struck through.
    pub strikethrough: bool,
    /// The font family name.
    pub font_name: String,
    /// Bold.
    pub bold: bool,
    /// Italic.
    pub italic: bool,
    /// The source handle.
    pub handle: u64,
}

/// One sketch of the file.
#[derive(Clone, Debug, PartialEq)]
pub struct FstSketch {
    /// The name (the layer's).
    pub name: String,
    /// The sketch transform.
    pub transform: Matrix4,
    /// The curves with their source handles.
    pub curves: Vec<(FstCurve, u64)>,
    /// The points with their source handles.
    pub points: Vec<(Point3, u64)>,
    /// The text fragments.
    pub texts: Vec<FstText>,
}

impl FstSketch {
    fn new(name: &str, transform: Matrix4) -> Self {
        Self {
            name: name.to_owned(),
            transform,
            curves: Vec::new(),
            points: Vec::new(),
            texts: Vec::new(),
        }
    }

    fn is_empty(&self) -> bool {
        self.curves.is_empty() && self.points.is_empty() && self.texts.is_empty()
    }
}

/// An `.fst` file.
#[derive(Clone, Debug, PartialEq)]
pub struct Fst {
    /// The flags word.
    pub flags: u64,
    /// The sketches.
    pub sketches: Vec<FstSketch>,
}

struct Writer(Vec<u8>);

impl Writer {
    fn u16(&mut self, v: u16) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn i32(&mut self, v: i32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn p3(&mut self, p: Point3) {
        self.f64(p.x);
        self.f64(p.y);
        self.f64(p.z);
    }
    fn v3(&mut self, v: Vector3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }
    fn string(&mut self, s: &str) {
        let units: Vec<u16> = s.encode_utf16().collect();
        self.u32(units.len() as u32);
        for u in units {
            self.u16(u);
        }
    }
    fn bool8(&mut self, b: bool) {
        self.0.push(u8::from(b));
    }
    /// An array header: logical length, physical length (0 when empty, else at least 8),
    /// grow length 8.
    fn array_header(&mut self, n: usize) {
        let n = n as i32;
        self.i32(n);
        self.i32(if n == 0 { 0 } else { n.max(8) });
        self.i32(8);
    }
    /// The compact matrix: a mask of +1 cells, a mask of 0 cells (both: −1), then the
    /// other cells in storage order.
    fn matrix(&mut self, m: &Matrix4) {
        let cells = m.as_array();
        let (mut ones, mut zeros) = (0u16, 0u16);
        for (i, &v) in cells.iter().enumerate() {
            if v == 1.0 {
                ones |= 1 << i;
            } else if v == 0.0 {
                zeros |= 1 << i;
            } else if v == -1.0 {
                ones |= 1 << i;
                zeros |= 1 << i;
            }
        }
        self.u16(ones);
        self.u16(zeros);
        for (i, &v) in cells.iter().enumerate() {
            if (ones | zeros) & (1 << i) == 0 {
                self.f64(v);
            }
        }
    }
}

impl Fst {
    /// The file bytes.
    #[must_use]
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer(Vec::new());
        w.u64(self.flags);
        w.u32(self.sketches.len() as u32);
        for s in &self.sketches {
            w.string(&s.name);
            w.matrix(&s.transform);
            w.u32(s.curves.len() as u32);
            for (c, h) in &s.curves {
                w.u32(c.code());
                match c {
                    FstCurve::Arc {
                        center,
                        normal,
                        reference,
                        radius,
                        start,
                        end,
                    } => {
                        w.p3(*center);
                        w.v3(*normal);
                        w.v3(*reference);
                        w.f64(*radius);
                        w.f64(*start);
                        w.f64(*end);
                    }
                    FstCurve::EllipticalArc {
                        center,
                        major_axis,
                        minor_axis,
                        major_radius,
                        minor_radius,
                        start,
                        end,
                    } => {
                        w.p3(*center);
                        w.v3(*major_axis);
                        w.v3(*minor_axis);
                        w.f64(*major_radius);
                        w.f64(*minor_radius);
                        w.f64(*start);
                        w.f64(*end);
                    }
                    FstCurve::Line { start, end } => {
                        w.p3(*start);
                        w.v3(*end - *start);
                    }
                    FstCurve::Nurbs {
                        degree,
                        knots,
                        weights,
                        control_points,
                    } => {
                        // Evaluation mode, the (always cleared) periodic slot, the degree.
                        w.u32(0);
                        w.u32(0);
                        w.i32(*degree as i32);
                        w.f64(KNOT_TOLERANCE);
                        w.array_header(knots.len());
                        for k in knots {
                            w.f64(*k);
                        }
                        w.array_header(weights.len());
                        for x in weights {
                            w.f64(*x);
                        }
                        w.array_header(control_points.len());
                        for p in control_points {
                            w.p3(*p);
                        }
                    }
                }
                w.u64(*h);
            }
            w.u32(s.points.len() as u32);
            for (p, h) in &s.points {
                w.u32(3);
                w.p3(*p);
                w.u64(*h);
            }
            w.u32(s.texts.len() as u32);
            for t in &s.texts {
                w.p3(t.position);
                w.v3(t.normal);
                w.v3(t.direction);
                w.string(&t.text);
                w.string(&t.font);
                w.string(&t.big_font);
                w.f64(t.cap_height);
                w.f64(t.width_factor);
                w.f64(t.oblique);
                w.f64(t.tracking);
                for b in [
                    t.stack_top,
                    t.stack_bottom,
                    t.underline,
                    t.overline,
                    t.strikethrough,
                ] {
                    w.bool8(b);
                }
                w.string(&t.font_name);
                w.bool8(t.bold);
                w.bool8(t.italic);
                w.u64(t.handle);
            }
        }
        w.0
    }

    /// Reads a file.
    ///
    /// # Errors
    /// A file cut short, an unknown curve type or trailing bytes.
    pub fn from_bytes(data: &[u8]) -> Result<Self> {
        let mut r = Reader { data, at: 0 };
        let flags = r.u64()?;
        let n = r.u32()?;
        let mut sketches = Vec::new();
        for _ in 0..n {
            let name = r.string()?;
            let transform = r.matrix()?;
            let mut s = FstSketch::new(&name, transform);
            for _ in 0..r.u32()? {
                let code = r.u32()?;
                let c = match code {
                    0xb => FstCurve::Arc {
                        center: r.p3()?,
                        normal: r.v3()?,
                        reference: r.v3()?,
                        radius: r.f64()?,
                        start: r.f64()?,
                        end: r.f64()?,
                    },
                    0x11 => FstCurve::EllipticalArc {
                        center: r.p3()?,
                        major_axis: r.v3()?,
                        minor_axis: r.v3()?,
                        major_radius: r.f64()?,
                        minor_radius: r.f64()?,
                        start: r.f64()?,
                        end: r.f64()?,
                    },
                    0x17 => {
                        let start = r.p3()?;
                        let d = r.v3()?;
                        FstCurve::Line {
                            start,
                            end: start + d,
                        }
                    }
                    0x2a => {
                        let _mode = r.u32()?;
                        let _periodic = r.u32()?;
                        let degree = r.i32()?.max(0) as u32;
                        let _tol = r.f64()?;
                        let knots = r.doubles()?;
                        let weights = r.doubles()?;
                        let n = r.array_len()?;
                        let mut control_points = Vec::with_capacity(n.min(1 << 16));
                        for _ in 0..n {
                            control_points.push(r.p3()?);
                        }
                        FstCurve::Nurbs {
                            degree,
                            knots,
                            weights,
                            control_points,
                        }
                    }
                    other => {
                        return Err(TranslatorError::parse(format!(
                            "FST: curve type {other:#x}"
                        )));
                    }
                };
                s.curves.push((c, r.u64()?));
            }
            for _ in 0..r.u32()? {
                let code = r.u32()?;
                if code != 3 {
                    return Err(TranslatorError::parse(format!("FST: point type {code}")));
                }
                let p = r.p3()?;
                s.points.push((p, r.u64()?));
            }
            for _ in 0..r.u32()? {
                let position = r.p3()?;
                let normal = r.v3()?;
                let direction = r.v3()?;
                let text = r.string()?;
                let font = r.string()?;
                let big_font = r.string()?;
                let cap_height = r.f64()?;
                let width_factor = r.f64()?;
                let oblique = r.f64()?;
                let tracking = r.f64()?;
                let f = r.bytes(5)?.to_vec();
                let font_name = r.string()?;
                let style = r.bytes(2)?.to_vec();
                s.texts.push(FstText {
                    position,
                    normal,
                    direction,
                    text,
                    font,
                    big_font,
                    cap_height,
                    width_factor,
                    oblique,
                    tracking,
                    stack_top: f[0] != 0,
                    stack_bottom: f[1] != 0,
                    underline: f[2] != 0,
                    overline: f[3] != 0,
                    strikethrough: f[4] != 0,
                    font_name,
                    bold: style[0] != 0,
                    italic: style[1] != 0,
                    handle: r.u64()?,
                });
            }
            sketches.push(s);
        }
        if r.at != data.len() {
            return Err(TranslatorError::parse("FST: trailing bytes"));
        }
        Ok(Self { flags, sketches })
    }
}

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn bytes(&mut self, n: usize) -> Result<&[u8]> {
        let v = self
            .data
            .get(self.at..self.at + n)
            .ok_or_else(|| TranslatorError::parse("FST cut short"))?;
        self.at += n;
        Ok(v)
    }
    fn u16(&mut self) -> Result<u16> {
        let b = self.bytes(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }
    fn u32(&mut self) -> Result<u32> {
        let b = self.bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn i32(&mut self) -> Result<i32> {
        Ok(self.u32()? as i32)
    }
    fn u64(&mut self) -> Result<u64> {
        let b = self.bytes(8)?;
        Ok(u64::from_le_bytes(b.try_into().unwrap_or_default()))
    }
    fn f64(&mut self) -> Result<f64> {
        Ok(f64::from_bits(self.u64()?))
    }
    fn p3(&mut self) -> Result<Point3> {
        Ok(Point3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn v3(&mut self) -> Result<Vector3> {
        Ok(Vector3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn string(&mut self) -> Result<String> {
        let n = self.u32()? as usize;
        let raw = self.bytes(
            n.checked_mul(2)
                .ok_or_else(|| TranslatorError::parse("FST: string"))?,
        )?;
        let units: Vec<u16> = raw
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes(*c))
            .collect();
        Ok(String::from_utf16_lossy(&units))
    }
    fn array_len(&mut self) -> Result<usize> {
        let n = self.i32()?;
        let _physical = self.i32()?;
        let _grow = self.i32()?;
        usize::try_from(n).map_err(|_| TranslatorError::parse("FST: negative array length"))
    }
    fn doubles(&mut self) -> Result<Vec<f64>> {
        let n = self.array_len()?;
        let mut v = Vec::with_capacity(n.min(1 << 16));
        for _ in 0..n {
            v.push(self.f64()?);
        }
        Ok(v)
    }
    fn matrix(&mut self) -> Result<Matrix4> {
        let ones = self.u16()?;
        let zeros = self.u16()?;
        let mut cells = [0.0; 16];
        for (i, cell) in cells.iter_mut().enumerate() {
            let (o, z) = (ones & (1 << i) != 0, zeros & (1 << i) != 0);
            *cell = match (o, z) {
                (true, false) => 1.0,
                (false, true) => 0.0,
                (true, true) => -1.0,
                (false, false) => self.f64()?,
            };
        }
        Matrix4::from_array(&cells).map_err(|_| TranslatorError::parse("FST: matrix"))
    }
}

// ---------------------------------------------------------------------------
// The walk.
// ---------------------------------------------------------------------------

/// One entity with the sub-entities that follow it (polyline vertices, block reference
/// attributes).
struct Raw<'a> {
    kind: &'a str,
    g: &'a [DxfPair],
    subs: Vec<(&'a str, &'a [DxfPair])>,
}

fn group_entities<'a>(objs: &[(&'a str, &'a [DxfPair])]) -> Vec<Raw<'a>> {
    let mut out = Vec::new();
    let mut k = 0;
    while k < objs.len() {
        let (kind, g) = objs[k];
        k += 1;
        let mut subs = Vec::new();
        let follows = kind == "POLYLINE" || (kind == "INSERT" && int(g, 66).unwrap_or(0) == 1);
        if follows {
            while k < objs.len() && matches!(objs[k].0, "VERTEX" | "ATTRIB") {
                subs.push(objs[k]);
                k += 1;
            }
            if k < objs.len() && objs[k].0 == "SEQEND" {
                k += 1;
            }
        }
        out.push(Raw { kind, g, subs });
    }
    out
}

/// A block definition: base point, flags and entities.
struct Block<'a> {
    name: String,
    base: Point3,
    xref: bool,
    entities: Vec<Raw<'a>>,
}

/// A text style: font file, big-font file, family name, bold, italic, width factor and
/// oblique angle.
#[derive(Clone, Debug, Default)]
struct Style {
    font: String,
    big_font: String,
    family: String,
    bold: bool,
    italic: bool,
    width: f64,
    oblique: f64,
}

struct Drawing<'a> {
    insunits: i32,
    layer_transforms: Vec<(String, Matrix4)>,
    styles: Vec<(String, Style)>,
    blocks: Vec<Block<'a>>,
    model: Vec<Raw<'a>>,
}

fn load(pairs: &[DxfPair]) -> Result<Drawing<'_>> {
    let secs = sections(pairs);
    if secs.is_empty() {
        return Err(TranslatorError::parse("not a DXF file: no sections"));
    }
    let mut d = Drawing {
        insunits: 0,
        layer_transforms: Vec::new(),
        styles: Vec::new(),
        blocks: Vec::new(),
        model: Vec::new(),
    };
    for (name, body) in &secs {
        match *name {
            "HEADER" => {
                if let Some(i) = body
                    .iter()
                    .position(|p| p.code == 9 && p.value == "$INSUNITS")
                {
                    d.insunits = body
                        .get(i + 1)
                        .and_then(|p| p.value.parse().ok())
                        .unwrap_or(0);
                }
            }
            "TABLES" => {
                for (kind, g) in objects_of(body) {
                    match kind {
                        "LAYER" => {
                            if let (Some(n), Some(m)) = (text(g, 2), sketch_transform(g)) {
                                d.layer_transforms.push((n.to_owned(), m));
                            }
                        }
                        "STYLE" => {
                            if let Some(n) = text(g, 2) {
                                d.styles.push((n.to_owned(), style_of(g)));
                            }
                        }
                        _ => {}
                    }
                }
            }
            "BLOCKS" => {
                let objs = objects_of(body);
                let mut k = 0;
                while k < objs.len() {
                    if objs[k].0 != "BLOCK" {
                        k += 1;
                        continue;
                    }
                    let g = objs[k].1;
                    let end = (k + 1..objs.len())
                        .find(|&j| objs[j].0 == "ENDBLK")
                        .unwrap_or(objs.len());
                    d.blocks.push(Block {
                        name: text(g, 2).unwrap_or("").to_owned(),
                        base: point(g, 10),
                        xref: int(g, 70).unwrap_or(0) & (4 | 8) != 0,
                        entities: group_entities(&objs[k + 1..end]),
                    });
                    k = end + 1;
                }
            }
            "ENTITIES" => {
                let objs = objects_of(body);
                d.model = group_entities(&objs)
                    .into_iter()
                    .filter(|r| int(r.g, 67).unwrap_or(0) != 1)
                    .collect();
            }
            _ => {}
        }
    }
    Ok(d)
}

/// The sketch transform a layer record's extended data carries.
fn sketch_transform(g: &[DxfPair]) -> Option<Matrix4> {
    let start = g
        .iter()
        .position(|p| p.code == 1001 && p.value == SKETCH_TRANSFORM_APP)?;
    let first = g[start + 1..]
        .iter()
        .take_while(|p| p.code != 1001)
        .next()?;
    if first.code != 1000 {
        return None;
    }
    let nums: Vec<f64> = first
        .value
        .split(';')
        .map(|t| t.trim().parse::<f64>())
        .collect::<std::result::Result<_, _>>()
        .ok()?;
    if nums.len() != 16 {
        return None;
    }
    Matrix4::from_array(&nums).ok()
}

fn style_of(g: &[DxfPair]) -> Style {
    let mut s = Style {
        font: text(g, 3).unwrap_or("").to_owned(),
        big_font: text(g, 4).unwrap_or("").to_owned(),
        width: num(g, 41).unwrap_or(1.0),
        oblique: num(g, 50).unwrap_or(0.0).to_radians(),
        ..Style::default()
    };
    // A TrueType style names its family in the ACAD extended data, with style bits.
    if let Some(i) = g.iter().position(|p| p.code == 1001 && p.value == "ACAD") {
        let rest = &g[i + 1..];
        if let Some(f) = rest
            .iter()
            .take_while(|p| p.code != 1001)
            .find(|p| p.code == 1000)
        {
            s.family = f.value.clone();
        }
        if let Some(bits) = rest
            .iter()
            .take_while(|p| p.code != 1001)
            .find(|p| p.code == 1071)
            .and_then(|p| p.value.parse::<i64>().ok())
        {
            s.italic = bits & 0x0100_0000 != 0;
            s.bold = bits & 0x0200_0000 != 0;
        }
    }
    s
}

fn handle(g: &[DxfPair]) -> u64 {
    g.iter()
        .find(|p| p.code == 5)
        .and_then(|p| u64::from_str_radix(&p.value, 16).ok())
        .unwrap_or(0)
}

/// The DXF kinds that are 3D solids or surfaces.
const SOLID_KINDS: [&str; 8] = [
    "3DSOLID",
    "SURFACE",
    "PLANESURFACE",
    "EXTRUDEDSURFACE",
    "LOFTEDSURFACE",
    "REVOLVEDSURFACE",
    "SWEPTSURFACE",
    "NURBSURFACE",
];

struct Walk<'d, 'a> {
    d: &'d Drawing<'a>,
    text: bool,
    flags: u64,
    sketches: Vec<FstSketch>,
    inverse: Vec<Matrix4>,
    scale: Matrix4,
}

impl Walk<'_, '_> {
    fn sketch_for(&mut self, layer: &str) -> usize {
        if let Some(i) = self.sketches.iter().position(|s| s.name == layer) {
            return i;
        }
        let m = self
            .d
            .layer_transforms
            .iter()
            .find(|(n, _)| n == layer)
            .map_or(Matrix4::IDENTITY, |(_, m)| *m);
        self.sketches.push(FstSketch::new(layer, m));
        self.inverse
            .push(super::invert(&m).unwrap_or(Matrix4::IDENTITY));
        self.sketches.len() - 1
    }

    fn curve(&mut self, s: usize, c: FstCurve, xf: &Matrix4, h: u64) {
        let m = self.inverse[s] * *xf;
        self.sketches[s].curves.push((c.transformed(&m), h));
    }

    /// One entity: `xf` maps its coordinates to the scaled model; `in_block` tells
    /// whether it sits in a block definition; `attribs` are the enclosing reference's
    /// attribute values by tag.
    fn entity(
        &mut self,
        r: &Raw,
        s: usize,
        xf: &Matrix4,
        in_block: bool,
        attribs: &[(String, String)],
        depth: usize,
    ) {
        let g = r.g;
        let h = handle(g);
        match r.kind {
            "LINE" => self.curve(
                s,
                FstCurve::Line {
                    start: point(g, 10),
                    end: point(g, 11),
                },
                xf,
                h,
            ),
            "CIRCLE" | "ARC" => {
                let n = extrusion(g);
                let (ax, _, _) = ocs_axes(n);
                let Some(radius) = num(g, 40) else { return };
                let (start, end) = if r.kind == "CIRCLE" {
                    (0.0, std::f64::consts::TAU)
                } else {
                    (
                        num(g, 50).unwrap_or(0.0).to_radians(),
                        num(g, 51).unwrap_or(0.0).to_radians(),
                    )
                };
                let c = FstCurve::Arc {
                    center: from_ocs(point(g, 10), n),
                    normal: n,
                    reference: ax,
                    radius,
                    start,
                    end,
                };
                self.curve(s, c, xf, h);
            }
            "ELLIPSE" => {
                let n = extrusion(g);
                let m = point(g, 11);
                let major = Vector3::new(m.x, m.y, m.z);
                let ratio = num(g, 40).unwrap_or(1.0);
                let a = major.length();
                if a <= 0.0 {
                    return;
                }
                // The arc is bounded by the ellipse's start and end angles (not its
                // parameters), each taken as an angle at the parameter it stands for.
                let p0 = num(g, 41).unwrap_or(0.0);
                let mut p1 = num(g, 42).unwrap_or(std::f64::consts::TAU);
                while p1 < p0 {
                    p1 += std::f64::consts::TAU;
                }
                let start = angle_at_parameter(ratio, p0);
                let mut end = angle_at_parameter(ratio, p1);
                while end < start {
                    end += std::f64::consts::TAU;
                }
                let c = FstCurve::EllipticalArc {
                    center: point(g, 10),
                    major_axis: major.normalized(),
                    minor_axis: n.cross(major).normalized(),
                    major_radius: a,
                    minor_radius: a * ratio,
                    start,
                    end,
                };
                self.curve(s, c, xf, h);
            }
            "SPLINE" => {
                if let Some(c) = spline(g) {
                    self.curve(s, c, xf, h);
                }
            }
            "LWPOLYLINE" => {
                let mut vs: Vec<(f64, f64, f64)> = Vec::new();
                for p in g {
                    let v: f64 = p.value.parse().unwrap_or(0.0);
                    match p.code {
                        10 => vs.push((v, 0.0, 0.0)),
                        20 => {
                            if let Some(l) = vs.last_mut() {
                                l.1 = v;
                            }
                        }
                        42 => {
                            if let Some(l) = vs.last_mut() {
                                l.2 = v;
                            }
                        }
                        _ => {}
                    }
                }
                let closed = int(g, 70).unwrap_or(0) & 1 != 0;
                for c in explode_bulged(&vs, closed, num(g, 38).unwrap_or(0.0), extrusion(g)) {
                    self.curve(s, c, xf, h);
                }
            }
            "POLYLINE" => {
                let flags = int(g, 70).unwrap_or(0);
                let closed = flags & 1 != 0;
                let verts: Vec<&[DxfPair]> = r
                    .subs
                    .iter()
                    .filter(|(k, _)| *k == "VERTEX")
                    .map(|(_, v)| *v)
                    .collect();
                if flags & 8 != 0 {
                    // A spline-fit 3D polyline gives its control frame.
                    let frame = flags & 4 != 0;
                    let pts: Vec<Point3> = verts
                        .iter()
                        .filter(|v| {
                            // Control vertices of a spline-fit one, simple vertices otherwise.
                            let f = int(v, 70).unwrap_or(0);
                            if frame {
                                f & 16 != 0
                            } else {
                                f & (8 | 16) == 0
                            }
                        })
                        .map(|v| point(v, 10))
                        .collect();
                    if pts.len() < 2 {
                        return;
                    }
                    let mut segs: Vec<(Point3, Point3)> =
                        pts.windows(2).map(|w| (w[0], w[1])).collect();
                    if closed {
                        segs.push((pts[pts.len() - 1], pts[0]));
                    }
                    for (a, b) in segs {
                        self.curve(s, FstCurve::Line { start: a, end: b }, xf, h);
                    }
                } else if flags & (4 | 16 | 64) == 0 {
                    // A plain or curve-fit 2D polyline: split like a lightweight one, from
                    // a copy that has no handle. Spline control vertices are left out; a
                    // vertex carrying extended data makes the copy fail, so the polyline
                    // gives nothing.
                    if verts.iter().any(|v| v.iter().any(|p| p.code == 1001)) {
                        return;
                    }
                    let vs: Vec<(f64, f64, f64)> = verts
                        .iter()
                        .filter(|v| int(v, 70).unwrap_or(0) & 16 == 0)
                        .map(|v| {
                            (
                                num(v, 10).unwrap_or(0.0),
                                num(v, 20).unwrap_or(0.0),
                                num(v, 42).unwrap_or(0.0),
                            )
                        })
                        .collect();
                    for c in explode_bulged(&vs, closed, num(g, 30).unwrap_or(0.0), extrusion(g)) {
                        self.curve(s, c, xf, 0);
                    }
                }
            }
            "SOLID" => {
                let n = extrusion(g);
                let mut c: Vec<Point3> = [10, 11, 12, 13]
                    .iter()
                    .map(|&k| from_ocs(point(g, k), n))
                    .collect();
                c.swap(2, 3);
                for i in 0..4 {
                    self.curve(
                        s,
                        FstCurve::Line {
                            start: c[i],
                            end: c[(i + 1) % 4],
                        },
                        xf,
                        h,
                    );
                }
            }
            "POINT" => {
                // Points keep their own coordinates: only the model-space scale applies
                // to top-level ones, never a block transform.
                let p = point(g, 10);
                let p = if in_block {
                    p
                } else {
                    self.scale.transform_point(p)
                };
                let p = self.inverse[s].transform_point(p);
                self.sketches[s].points.push((p, h));
            }
            // A multiple insert (column and row counts) is one insert: only its first
            // instance is taken, its rows and columns are not repeated.
            "INSERT" => {
                if depth > 64 {
                    return;
                }
                let Some(name) = text(g, 2) else { return };
                let d = self.d;
                let Some(b) = d.blocks.iter().find(|b| b.name.eq_ignore_ascii_case(name)) else {
                    return;
                };
                if b.xref {
                    return;
                }
                let n = extrusion(g);
                let (ax, ay, az) = ocs_axes(n);
                let ocs = Matrix4::from_coordinate_system(Point3::new(0.0, 0.0, 0.0), ax, ay, az);
                let ins = point(g, 10);
                let m = ocs
                    * Matrix4::from_translation(Vector3::new(ins.x, ins.y, ins.z))
                    * Matrix4::rotation_about_axis(
                        num(g, 50).unwrap_or(0.0).to_radians(),
                        Vector3::new(0.0, 0.0, 1.0),
                    )
                    * scale_matrix(
                        num(g, 41).unwrap_or(1.0),
                        num(g, 42).unwrap_or(1.0),
                        num(g, 43).unwrap_or(1.0),
                    )
                    * Matrix4::from_translation(Vector3::new(-b.base.x, -b.base.y, -b.base.z));
                let xf = *xf * m;
                let values: Vec<(String, String)> = r
                    .subs
                    .iter()
                    .filter(|(k, _)| *k == "ATTRIB")
                    .filter_map(|(_, a)| {
                        Some((text(a, 2)?.to_owned(), text(a, 1).unwrap_or("").to_owned()))
                    })
                    .collect();
                for e in &b.entities {
                    self.entity(e, s, &xf, true, &values, depth + 1);
                }
            }
            "TEXT" | "MTEXT" | "ATTDEF" if self.text => {
                let value = if r.kind == "ATTDEF" {
                    if !in_block {
                        return;
                    }
                    let tag = text(g, 2).unwrap_or("");
                    attribs
                        .iter()
                        .find(|(t, _)| t.eq_ignore_ascii_case(tag))
                        .map_or_else(|| text(g, 1).unwrap_or("").to_owned(), |(_, v)| v.clone())
                } else if r.kind == "MTEXT" {
                    // The text runs over the 3 groups, then the 1 group.
                    let mut v: String = g
                        .iter()
                        .filter(|p| p.code == 3)
                        .map(|p| p.value.as_str())
                        .collect();
                    v.push_str(text(g, 1).unwrap_or(""));
                    v
                } else {
                    text(g, 1).unwrap_or("").to_owned()
                };
                let frags = if r.kind == "MTEXT" {
                    self.mtext(g, &value, h)
                } else {
                    self.single_text(g, &value, h)
                };
                let m = self.inverse[s] * *xf;
                for mut f in frags {
                    f.position = m.transform_point(f.position);
                    f.normal = m.transform_vector(f.normal).normalized();
                    // Text scales with the transform along its baseline.
                    let d = m.transform_vector(f.direction);
                    f.cap_height *= d.length();
                    f.direction = d.normalized();
                    self.sketches[s].texts.push(f);
                }
            }
            k if SOLID_KINDS.contains(&k) => self.flags |= FLAG_3D,
            _ => {}
        }
    }
}

/// The geometric angle from the major axis of the point at parameter `t` of an ellipse
/// with minor-to-major ratio `ratio`, taken within half a turn of `t`.
#[must_use]
pub fn angle_at_parameter(ratio: f64, t: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let mut a = (ratio * t.sin()).atan2(t.cos());
    while t + PI < a {
        a -= TAU;
    }
    while a < t - PI {
        a += TAU;
    }
    a
}

fn scale_matrix(x: f64, y: f64, z: f64) -> Matrix4 {
    Matrix4::from_rows([
        [x, 0.0, 0.0, 0.0],
        [0.0, y, 0.0, 0.0],
        [0.0, 0.0, z, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
}

/// Splits a bulged polyline (OCS x, y, bulge per vertex) into line segments and arcs,
/// skipping segments whose ends coincide.
fn explode_bulged(
    vs: &[(f64, f64, f64)],
    closed: bool,
    elevation: f64,
    n: Vector3,
) -> Vec<FstCurve> {
    let mut out = Vec::new();
    let count = if closed {
        vs.len()
    } else {
        vs.len().saturating_sub(1)
    };
    if vs.len() < 2 {
        return out;
    }
    let (ax, _, _) = ocs_axes(n);
    for i in 0..count {
        let (x0, y0, b) = vs[i];
        let (x1, y1, _) = vs[(i + 1) % vs.len()];
        let chord = (x1 - x0).hypot(y1 - y0);
        if chord <= 0.0 {
            continue;
        }
        let w = |x: f64, y: f64| from_ocs(Point3::new(x, y, elevation), n);
        if b.abs() <= 1e-12 {
            out.push(FstCurve::Line {
                start: w(x0, y0),
                end: w(x1, y1),
            });
            continue;
        }
        // The centre lies off the chord's midpoint along its left normal by
        // chord·(1 − b²)/(4b); the radius is chord·(1 + b²)/(4|b|).
        let (mx, my) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let (dx, dy) = ((x1 - x0) / chord, (y1 - y0) / chord);
        let off = chord * (1.0 - b * b) / (4.0 * b);
        let r = chord * (1.0 + b * b) / (4.0 * b.abs());
        let (cx, cy) = (mx - dy * off, my + dx * off);
        let a0 = (y0 - cy).atan2(x0 - cx);
        let a1 = (y1 - cy).atan2(x1 - cx);
        // Arcs run anticlockwise about the normal: a clockwise piece goes end to start.
        let (start, end) = if b > 0.0 { (a0, a1) } else { (a1, a0) };
        let end = if end <= start {
            end + std::f64::consts::TAU
        } else {
            end
        };
        out.push(FstCurve::Arc {
            center: w(cx, cy),
            normal: n,
            reference: ax,
            radius: r,
            start,
            end,
        });
    }
    out
}

/// A SPLINE entity's curve: interpolated through its fit points when it has them,
/// otherwise its control data.
fn spline(g: &[DxfPair]) -> Option<FstCurve> {
    let fit = super::dxf::coords(g, 11);
    if !fit.is_empty() {
        return interpolate(&fit);
    }
    let cps = super::dxf::coords(g, 10);
    if cps.len() < 2 {
        return None;
    }
    let knots: Vec<f64> = g
        .iter()
        .filter(|p| p.code == 40)
        .filter_map(|p| p.value.parse().ok())
        .collect();
    let weights: Vec<f64> = g
        .iter()
        .filter(|p| p.code == 41)
        .filter_map(|p| p.value.parse().ok())
        .collect();
    let degree = u32::try_from(int(g, 71).unwrap_or(3)).ok()?;
    let flags = int(g, 70).unwrap_or(0);
    let rational = flags & 4 != 0 || !weights.is_empty();
    let weights = if rational && weights.len() == cps.len() {
        weights
    } else {
        Vec::new()
    };
    if flags & 2 != 0 {
        // A periodic spline is written as its non-periodic copy: the same curve, clamped
        // over its range.
        if let Some(c) = non_periodic(&cps, degree as usize, &knots, &weights) {
            return Some(c);
        }
    }
    Some(FstCurve::Nurbs {
        degree,
        knots,
        weights,
        control_points: cps,
    })
}

/// The clamped, non-periodic form of a periodic spline's data: knots in the expanded
/// layout (one more than control points plus degree) or one knot per control point.
fn non_periodic(cps: &[Point3], degree: usize, knots: &[f64], weights: &[f64]) -> Option<FstCurve> {
    use cw_nurbs::NurbsCurve;
    let periodic_layout = knots.len() == cps.len();
    if !periodic_layout && knots.len() != cps.len() + degree + 1 {
        return None;
    }
    let curve = if weights.is_empty() {
        NurbsCurve::create_non_rational(cps, degree, knots, periodic_layout).ok()?
    } else {
        NurbsCurve::create_rational(cps, degree, knots, weights, periodic_layout).ok()?
    };
    let d = curve.to_clamped().get_data();
    Some(FstCurve::Nurbs {
        degree: u32::try_from(d.degree).ok()?,
        knots: d.knots,
        weights: if weights.is_empty() {
            Vec::new()
        } else {
            d.weights
        },
        control_points: d.control_points,
    })
}

/// A curve through points: cubic (or lower for fewer points) with chord-length
/// parameters and averaged knots, ends clamped. Repeated points are merged.
#[must_use]
pub fn interpolate(points: &[Point3]) -> Option<FstCurve> {
    let mut q: Vec<Point3> = Vec::new();
    for p in points {
        if q.last().is_none_or(|l: &Point3| l.distance_to(*p) > 1e-10) {
            q.push(*p);
        }
    }
    let n = q.len();
    if n < 2 {
        return None;
    }
    let p = (n - 1).min(3);
    let total: f64 = q.windows(2).map(|w| w[0].distance_to(w[1])).sum();
    let mut u = vec![0.0; n];
    for k in 1..n {
        u[k] = u[k - 1] + q[k - 1].distance_to(q[k]) / total;
    }
    u[n - 1] = 1.0;
    let mut knots = vec![0.0; p + 1];
    for j in 1..n - p {
        knots.push((j..j + p).map(|i| u[i]).sum::<f64>() / p as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    // Solve N·P = Q for the control points.
    let mut a = vec![vec![0.0; n]; n];
    for (k, row) in a.iter_mut().enumerate() {
        let span = find_span(n - 1, p, u[k], &knots);
        let b = basis(span, u[k], p, &knots);
        for (j, v) in b.iter().enumerate() {
            row[span - p + j] = *v;
        }
    }
    let solve = |rhs: Vec<f64>| solve_dense(a.clone(), rhs);
    let xs = solve(q.iter().map(|p| p.x).collect())?;
    let ys = solve(q.iter().map(|p| p.y).collect())?;
    let zs = solve(q.iter().map(|p| p.z).collect())?;
    Some(FstCurve::Nurbs {
        degree: p as u32,
        knots,
        weights: Vec::new(),
        control_points: (0..n).map(|i| Point3::new(xs[i], ys[i], zs[i])).collect(),
    })
}

fn find_span(n: usize, p: usize, u: f64, k: &[f64]) -> usize {
    if u >= k[n + 1] {
        return n;
    }
    let (mut lo, mut hi) = (p, n + 1);
    let mut mid = (lo + hi) / 2;
    while u < k[mid] || u >= k[mid + 1] {
        if u < k[mid] {
            hi = mid;
        } else {
            lo = mid;
        }
        mid = (lo + hi) / 2;
    }
    mid
}

fn basis(span: usize, u: f64, p: usize, k: &[f64]) -> Vec<f64> {
    let mut n = vec![0.0; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    n[0] = 1.0;
    for j in 1..=p {
        left[j] = u - k[span + 1 - j];
        right[j] = k[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let den = right[r + 1] + left[j - r];
            let t = if den == 0.0 { 0.0 } else { n[r] / den };
            n[r] = saved + right[r + 1] * t;
            saved = left[j - r] * t;
        }
        n[j] = saved;
    }
    n
}

fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let piv = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[piv][c].abs() < 1e-14 {
            return None;
        }
        a.swap(c, piv);
        b.swap(c, piv);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            if f != 0.0 {
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

// ---------------------------------------------------------------------------
// Text.
// ---------------------------------------------------------------------------

/// The advance of a run in drawing units: from the installed TrueType face of the
/// family when there is one (its cap height taken as the text height), otherwise six
/// tenths of the height per character.
fn run_width(t: &str, family: &str, bold: bool, italic: bool, height: f64, width: f64) -> f64 {
    if !family.is_empty()
        && let Some(f) = super::system_fonts::system_font(family, bold, italic)
    {
        let cap = f.scale_1000(f.cap_height).max(1.0);
        let em = height * 1000.0 / cap;
        return t.chars().map(|c| f.width_1000(c)).sum::<f64>() / 1000.0 * em * width;
    }
    t.chars().count() as f64 * 0.6 * height * width
}

impl Walk<'_, '_> {
    fn style(&self, g: &[DxfPair]) -> Style {
        let name = text(g, 7).unwrap_or("Standard");
        self.d
            .styles
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, s)| s.clone())
            .unwrap_or(Style {
                width: 1.0,
                ..Style::default()
            })
    }

    fn fragment(
        &self,
        st: &Style,
        text: String,
        (position, normal, direction): (Point3, Vector3, Vector3),
        height: f64,
        h: u64,
    ) -> FstText {
        FstText {
            position,
            normal,
            direction,
            text,
            font: st.font.clone(),
            big_font: st.big_font.clone(),
            cap_height: height,
            width_factor: st.width,
            oblique: st.oblique,
            tracking: 1.0,
            stack_top: false,
            stack_bottom: false,
            underline: false,
            overline: false,
            strikethrough: false,
            font_name: st.family.clone(),
            bold: st.bold,
            italic: st.italic,
            handle: h,
        }
    }

    /// Single-line text: split into runs where `%%u` or `%%o` toggles underline or
    /// overline; `%%d`, `%%p`, `%%c` and `%%%` read as their symbols.
    fn single_text(&self, g: &[DxfPair], value: &str, h: u64) -> Vec<FstText> {
        let mut st = self.style(g);
        if let Some(w) = num(g, 41) {
            st.width = w;
        }
        if let Some(o) = num(g, 51) {
            st.oblique = o.to_radians();
        }
        let n = extrusion(g);
        let height = num(g, 40).unwrap_or(1.0);
        let aligned = int(g, 72).unwrap_or(0) != 0 || int(g, 73).unwrap_or(0) != 0;
        let base = from_ocs(point(g, if aligned { 11 } else { 10 }), n);
        let rot = num(g, 50).unwrap_or(0.0).to_radians();
        let (ax, ay, _) = ocs_axes(n);
        let dir = ax * rot.cos() + ay * rot.sin();
        let mut runs: Vec<(String, bool, bool)> = vec![(String::new(), false, false)];
        let chars: Vec<char> = value.chars().collect();
        let mut i = 0;
        while i < chars.len() {
            if chars[i] == '%' && chars.get(i + 1) == Some(&'%') && i + 2 < chars.len() {
                let code = chars[i + 2].to_ascii_lowercase();
                let (u, o) = (
                    runs.last().is_some_and(|r| r.1),
                    runs.last().is_some_and(|r| r.2),
                );
                match code {
                    'u' | 'o' => {
                        let (u, o) = if code == 'u' { (!u, o) } else { (u, !o) };
                        runs.push((String::new(), u, o));
                    }
                    'd' => runs.last_mut().map_or((), |r| r.0.push('\u{b0}')),
                    'p' => runs.last_mut().map_or((), |r| r.0.push('\u{b1}')),
                    'c' => runs.last_mut().map_or((), |r| r.0.push('\u{2300}')),
                    '%' => runs.last_mut().map_or((), |r| r.0.push('%')),
                    other => runs.last_mut().map_or((), |r| {
                        r.0.push_str("%%");
                        r.0.push(other);
                    }),
                }
                i += 3;
                continue;
            }
            if let Some(r) = runs.last_mut() {
                r.0.push(chars[i]);
            }
            i += 1;
        }
        let mut out = Vec::new();
        let mut at = base;
        for (t, u, o) in runs.into_iter().filter(|r| !r.0.is_empty()) {
            let w = run_width(&t, &st.family, st.bold, st.italic, height, st.width);
            let mut f = self.fragment(&st, t, (at, n, dir), height, h);
            f.underline = u;
            f.overline = o;
            at += dir * w;
            out.push(f);
        }
        out
    }

    /// Multiline text: split into fragments at paragraph breaks and format changes
    /// (`\P` new line, `\L`/`\l` underline, `\O`/`\o` overline, `\K`/`\k` strike-through,
    /// `\f` font with `|b1|i1` style, `\H` height, `\W` width, `\Q` oblique, `\T`
    /// tracking, `\S a^b;` or `a/b` or `a#b` stacks, braces scoping changes). Lines run
    /// down from the insertion point by the line spacing (5/3 of the height times the
    /// spacing factor).
    fn mtext(&self, g: &[DxfPair], value: &str, h: u64) -> Vec<FstText> {
        let base_style = self.style(g);
        let n = extrusion(g);
        let height = num(g, 40).unwrap_or(1.0);
        let dir = match (num(g, 11), num(g, 21)) {
            (Some(x), Some(y)) => {
                let v = Vector3::new(x, y, num(g, 31).unwrap_or(0.0));
                if v.length() > 0.0 {
                    v.normalized()
                } else {
                    ocs_axes(n).0
                }
            }
            _ => {
                let (ax, ay, _) = ocs_axes(n);
                let r = num(g, 50).unwrap_or(0.0);
                ax * r.cos() + ay * r.sin()
            }
        };
        let down = n.cross(dir).normalized() * -1.0;
        let spacing = 5.0 / 3.0 * height * num(g, 44).unwrap_or(1.0);
        let origin = point(g, 10);
        #[derive(Clone)]
        struct Fmt {
            st: Style,
            height: f64,
            tracking: f64,
            u: bool,
            o: bool,
            k: bool,
        }
        let mut fmt = Fmt {
            st: base_style,
            height,
            tracking: 1.0,
            u: false,
            o: false,
            k: false,
        };
        let mut stack: Vec<Fmt> = Vec::new();
        let mut out: Vec<FstText> = Vec::new();
        let mut line = 0usize;
        let mut x = 0.0;
        let mut cur = String::new();
        let chars: Vec<char> = value.chars().collect();
        let flush =
            |cur: &mut String, x: &mut f64, line: usize, fmt: &Fmt, out: &mut Vec<FstText>| {
                if cur.is_empty() {
                    return;
                }
                let pos = origin + dir * *x + down * (spacing * line as f64);
                let mut f =
                    self.fragment(&fmt.st, std::mem::take(cur), (pos, n, dir), fmt.height, h);
                f.tracking = fmt.tracking;
                f.underline = fmt.u;
                f.overline = fmt.o;
                f.strikethrough = fmt.k;
                *x += run_width(
                    &f.text,
                    &fmt.st.family,
                    fmt.st.bold,
                    fmt.st.italic,
                    fmt.height,
                    fmt.st.width,
                ) * fmt.tracking;
                out.push(f);
            };
        // The argument of a format code up to its `;`.
        let arg = |i: &mut usize| -> String {
            let start = *i;
            while *i < chars.len() && chars[*i] != ';' {
                *i += 1;
            }
            let s: String = chars[start..*i].iter().collect();
            *i += 1;
            s
        };
        let mut i = 0;
        while i < chars.len() {
            let c = chars[i];
            match c {
                '{' => {
                    flush(&mut cur, &mut x, line, &fmt, &mut out);
                    stack.push(fmt.clone());
                    i += 1;
                }
                '}' => {
                    flush(&mut cur, &mut x, line, &fmt, &mut out);
                    if let Some(f) = stack.pop() {
                        fmt = f;
                    }
                    i += 1;
                }
                '\\' if i + 1 < chars.len() => {
                    let code = chars[i + 1];
                    i += 2;
                    match code {
                        'P' => {
                            flush(&mut cur, &mut x, line, &fmt, &mut out);
                            line += 1;
                            x = 0.0;
                        }
                        'L' | 'l' | 'O' | 'o' | 'K' | 'k' => {
                            flush(&mut cur, &mut x, line, &fmt, &mut out);
                            let on = code.is_ascii_uppercase();
                            match code.to_ascii_uppercase() {
                                'L' => fmt.u = on,
                                'O' => fmt.o = on,
                                _ => fmt.k = on,
                            }
                        }
                        'f' | 'F' => {
                            flush(&mut cur, &mut x, line, &fmt, &mut out);
                            let a = arg(&mut i);
                            let mut parts = a.split('|');
                            fmt.st.family = parts.next().unwrap_or("").to_owned();
                            for p in parts {
                                match p.get(..1) {
                                    Some("b") => fmt.st.bold = p.ends_with('1'),
                                    Some("i") => fmt.st.italic = p.ends_with('1'),
                                    _ => {}
                                }
                            }
                        }
                        'H' | 'W' | 'Q' | 'T' => {
                            flush(&mut cur, &mut x, line, &fmt, &mut out);
                            let a = arg(&mut i);
                            let rel = a.ends_with('x');
                            let v: f64 = a.trim_end_matches('x').parse().unwrap_or(1.0);
                            match code {
                                'H' => fmt.height = if rel { fmt.height * v } else { v },
                                'W' => fmt.st.width = if rel { fmt.st.width * v } else { v },
                                'Q' => fmt.st.oblique = v.to_radians(),
                                _ => fmt.tracking = if rel { fmt.tracking * v } else { v },
                            }
                        }
                        'S' => {
                            flush(&mut cur, &mut x, line, &fmt, &mut out);
                            let a = arg(&mut i);
                            let (top, bottom) = a
                                .split_once(['^', '/', '#'])
                                .map_or((a.as_str(), ""), |(t, b)| (t, b));
                            let small = Fmt {
                                height: fmt.height * 0.7,
                                ..fmt.clone()
                            };
                            let start = x;
                            for (part, top_part) in [(top, true), (bottom, false)] {
                                if part.is_empty() {
                                    continue;
                                }
                                let mut xs = start;
                                let mut s = part.to_owned();
                                flush(&mut s, &mut xs, line, &small, &mut out);
                                if let Some(f) = out.last_mut() {
                                    f.stack_top = top_part;
                                    f.stack_bottom = !top_part;
                                    if !top_part {
                                        f.position += down * (fmt.height * 0.5);
                                    }
                                }
                                x = x.max(xs);
                            }
                        }
                        'A' | 'C' | 'c' | 'p' => {
                            // Alignment, colour and paragraph settings change no text.
                            let _ = arg(&mut i);
                        }
                        '~' => cur.push('\u{a0}'),
                        other => cur.push(other),
                    }
                }
                _ => {
                    cur.push(c);
                    i += 1;
                }
            }
        }
        flush(&mut cur, &mut x, line, &fmt, &mut out);
        out
    }
}

// ---------------------------------------------------------------------------
// The translation and the program.
// ---------------------------------------------------------------------------

/// Translates a DXF (text or binary) into sketches: the flags word and the sketches.
/// `units` is the supported unit set, `fallback` the unit used when the file's own is not
/// in it, `text` whether text is taken.
///
/// # Errors
/// A file that cannot be read as DXF.
pub fn translate(bytes: &[u8], units: &[i32], fallback: i32, text_too: bool) -> Result<Fst> {
    let pairs = parse_pairs(bytes)?;
    let d = load(&pairs)?;
    let mut flags = 0;
    if !(d.insunits == 0 && !units.contains(&0)) {
        flags |= FLAG_HAS_UNITS;
    }
    let supported = units.contains(&d.insunits);
    if supported {
        flags |= FLAG_UNIT_SUPPORTED;
    }
    let effective = if supported { d.insunits } else { fallback };
    flags |= unit_flag(effective);
    let f = unit_factor(effective);
    let scale = if (f - 1.0).abs() > SCALE_TOLERANCE {
        scale_matrix(f, f, f)
    } else {
        Matrix4::IDENTITY
    };
    let mut w = Walk {
        d: &d,
        text: text_too,
        flags,
        sketches: Vec::new(),
        inverse: Vec::new(),
        scale,
    };
    for r in &d.model {
        let layer = text(r.g, 8).unwrap_or("0").to_owned();
        let s = w.sketch_for(&layer);
        w.entity(r, s, &scale, false, &[], 0);
    }
    let mut sketches: Vec<FstSketch> = w.sketches.into_iter().filter(|s| !s.is_empty()).collect();
    for s in &mut sketches {
        s.curves.sort_by_key(|c| c.1);
    }
    Ok(Fst {
        flags: w.flags,
        sketches,
    })
}

/// The arguments of the translator program.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Arguments {
    /// The DXF to read.
    pub input: std::path::PathBuf,
    /// The folder that receives the `.fst`.
    pub output_dir: std::path::PathBuf,
    /// The helper executable path (checked to exist, otherwise unused).
    pub helper: std::path::PathBuf,
    /// The supported unit codes.
    pub units: Vec<i32>,
    /// The fallback unit code.
    pub fallback: i32,
    /// `--export-mtext=…` was given.
    pub export_mtext: bool,
}

/// Splits a command line (without the program name) into named options and positional
/// arguments. `--name=value` is an option (the first of a name wins); a `--` argument
/// without `=` is dropped; everything else is positional.
#[must_use]
pub fn split_arguments(args: &[String]) -> (Vec<(String, String)>, Vec<String>) {
    let mut options: Vec<(String, String)> = Vec::new();
    let mut positional = Vec::new();
    for a in args {
        if let Some(rest) = a.strip_prefix("--") {
            if let Some((name, value)) = rest.split_once('=')
                && !options.iter().any(|(n, _)| n == name)
            {
                options.push((name.to_owned(), value.to_owned()));
            }
            continue;
        }
        positional.push(a.clone());
    }
    (options, positional)
}

/// Parses and checks the arguments: exactly five positional ones (an existing DXF file,
/// an existing folder, an existing helper file, a comma-separated list of unit codes, a
/// fallback code from that list). `None` when anything is off.
#[must_use]
pub fn parse_arguments(args: &[String]) -> Option<Arguments> {
    let (options, pos) = split_arguments(args);
    if pos.len() != 5 {
        return None;
    }
    let input = std::path::PathBuf::from(&pos[0]);
    let output_dir = std::path::PathBuf::from(&pos[1]);
    let helper = std::path::PathBuf::from(&pos[2]);
    if !input.is_file() || !output_dir.is_dir() || !helper.is_file() {
        return None;
    }
    let units: Vec<i32> = pos[3]
        .split(',')
        .filter(|t| !t.trim().is_empty())
        .map(|t| t.trim().parse::<i32>())
        .collect::<std::result::Result<_, _>>()
        .ok()?;
    let fallback: i32 = pos[4].trim().parse().ok()?;
    if !units.contains(&fallback) {
        return None;
    }
    Some(Arguments {
        input,
        output_dir,
        helper,
        units,
        fallback,
        export_mtext: options.iter().any(|(n, _)| n == "export-mtext"),
    })
}

/// The `.fst` path for a DXF in an output folder: the DXF's name with its extension
/// replaced.
#[must_use]
pub fn output_path(input: &std::path::Path, dir: &std::path::Path) -> std::path::PathBuf {
    let stem = input
        .file_stem()
        .map(|s| s.to_os_string())
        .unwrap_or_default();
    let mut name = stem;
    name.push(".fst");
    dir.join(name)
}

/// Result: success.
pub const RESULT_OK: i32 = 0;
/// Result: invalid arguments.
pub const RESULT_INVALID_ARGUMENTS: i32 = 1;
/// Result: the drawing could not be loaded.
pub const RESULT_LOAD_FAILED: i32 = 2;
/// Result: the `.fst` could not be saved.
pub const RESULT_SAVE_FAILED: i32 = 4;

/// Runs the translator program on its arguments and returns its result code. Drawings
/// are read by extension (`.dxf` text or binary; any other extension does not load).
#[must_use]
pub fn run(args: &[String]) -> i32 {
    let Some(a) = parse_arguments(args) else {
        return RESULT_INVALID_ARGUMENTS;
    };
    let ext = a
        .input
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    if ext != "dxf" {
        return RESULT_LOAD_FAILED;
    }
    let Ok(bytes) = std::fs::read(&a.input) else {
        return RESULT_LOAD_FAILED;
    };
    let Ok(fst) = translate(&bytes, &a.units, a.fallback, a.export_mtext) else {
        return RESULT_LOAD_FAILED;
    };
    match std::fs::write(output_path(&a.input, &a.output_dir), fst.to_bytes()) {
        Ok(()) => RESULT_OK,
        Err(_) => RESULT_SAVE_FAILED,
    }
}

// ---------------------------------------------------------------------------
// The Insert DXF side.
// ---------------------------------------------------------------------------

/// The unit code of a unit-system id as Insert DXF passes it (`InchImperial` 1,
/// `Imperial` 2, `MmMKS` 4, `CmMKS` 5, `MMKS` 6, yard 10, micron 13, hectometer 16, mile
/// 3, mil 9).
#[must_use]
pub fn unit_system_code(id: &str) -> Option<i32> {
    Some(match id.to_ascii_lowercase().as_str() {
        "inchimperial" | "inch" => 1,
        "imperial" | "foot" => 2,
        "mmmks" | "millimeter" => 4,
        "cmmks" | "centimeter" => 5,
        "mmks" | "meter" => 6,
        "yard" => 10,
        "micron" => 13,
        "hectometer" => 16,
        "mile" => 3,
        "mil" => 9,
        _ => return None,
    })
}

/// The supported-units argument for a document's unit systems: each system's code and a
/// comma; `Custom` adds `10,13,16,3,9,`.
#[must_use]
pub fn supported_units_argument<S: AsRef<str>>(systems: &[S]) -> String {
    let mut out = String::new();
    for s in systems {
        let s = s.as_ref();
        if s == "Custom" {
            out.push_str("10,13,16,3,9,");
        } else if let Some(c) = unit_system_code(s) {
            out.push_str(&format!("{c},"));
        }
    }
    out
}

/// The fallback-unit argument: the active unit system's code, or for `Custom` its active
/// length unit's; empty when neither is known.
#[must_use]
pub fn fallback_argument(active_system: &str, custom_length_unit: Option<&str>) -> String {
    let id = if active_system == "Custom" {
        custom_length_unit.unwrap_or("")
    } else {
        active_system
    };
    unit_system_code(id)
        .map(|c| c.to_string())
        .unwrap_or_default()
}

/// What Insert DXF tells the user about a read file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InsertNotice {
    /// The file mixes 2D and 3D content (`lclzContain2dAnd3dObjects`).
    Mixed2dAnd3d,
    /// The file holds only 3D content (`lclzOnlyContain3dObjects`).
    Only3d,
    /// The file declares no units (`lclzDoesNotHaveUnits`).
    NoUnits,
    /// The file's unit is not supported (`lclzDoesNotSupportUnits`).
    UnsupportedUnits,
}

impl InsertNotice {
    /// The message id.
    #[must_use]
    pub fn message_id(self) -> &'static str {
        match self {
            Self::Mixed2dAnd3d => "lclzContain2dAnd3dObjects",
            Self::Only3d => "lclzOnlyContain3dObjects",
            Self::NoUnits => "lclzDoesNotHaveUnits",
            Self::UnsupportedUnits => "lclzDoesNotSupportUnits",
        }
    }
}

/// The message id for a translator failure.
pub const FAILS_TO_INSERT: &str = "lclzFailsToInsert";

/// The notices for a read file: 3D content (mixed or only, a file with no sketches
/// counting as only 3D), missing units, unsupported units.
#[must_use]
pub fn notices(fst: &Fst) -> Vec<InsertNotice> {
    let mut out = Vec::new();
    if fst.sketches.is_empty() {
        out.push(InsertNotice::Only3d);
    } else if fst.flags & FLAG_3D != 0 {
        out.push(InsertNotice::Mixed2dAnd3d);
    }
    if fst.flags & FLAG_HAS_UNITS == 0 {
        out.push(InsertNotice::NoUnits);
    } else if fst.flags & FLAG_UNIT_SUPPORTED == 0 {
        out.push(InsertNotice::UnsupportedUnits);
    }
    out
}

impl Fst {
    /// The sketches as Insert DXF reads them: each sketch's curves in ascending handle
    /// order.
    #[must_use]
    pub fn sorted(mut self) -> Self {
        for s in &mut self.sketches {
            s.curves.sort_by_key(|c| c.1);
        }
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A DXF in millimetres: layer A carries a sketch transform (a shift of 10 cm along
    /// X), B is plain; a block with a line and a point; model-space geometry of every
    /// handled kind; a 3D solid on C and a paper-space line on D.
    fn drawing() -> String {
        let g = |pairs: &[(i32, &str)]| -> String {
            pairs
                .iter()
                .map(|(c, v)| format!("{c:>3}\n{v}\n"))
                .collect()
        };
        let mut s = String::new();
        s += &g(&[
            (0, "SECTION"),
            (2, "HEADER"),
            (9, "$ACADVER"),
            (1, "AC1032"),
            (9, "$INSUNITS"),
            (70, "4"),
            (0, "ENDSEC"),
        ]);
        s += &g(&[(0, "SECTION"), (2, "TABLES"), (0, "TABLE"), (2, "LAYER")]);
        s += &g(&[
            (0, "LAYER"),
            (2, "A"),
            (70, "0"),
            (62, "7"),
            (6, "Continuous"),
            (1001, SKETCH_TRANSFORM_APP),
            (1000, "1;0;0;10;0;1;0;0;0;0;1;0;0;0;0;1"),
        ]);
        s += &g(&[
            (0, "LAYER"),
            (2, "B"),
            (70, "0"),
            (62, "7"),
            (6, "Continuous"),
        ]);
        s += &g(&[
            (0, "ENDTAB"),
            (0, "TABLE"),
            (2, "STYLE"),
            (0, "STYLE"),
            (2, "Standard"),
            (3, "txt"),
            (41, "1.0"),
            (0, "ENDTAB"),
            (0, "ENDSEC"),
        ]);
        s += &g(&[(0, "SECTION"), (2, "BLOCKS")]);
        s += &g(&[
            (0, "BLOCK"),
            (8, "0"),
            (2, "BLK"),
            (70, "0"),
            (10, "1"),
            (20, "0"),
            (30, "0"),
        ]);
        s += &g(&[
            (0, "LINE"),
            (5, "50"),
            (8, "0"),
            (10, "1"),
            (20, "0"),
            (30, "0"),
            (11, "2"),
            (21, "0"),
            (31, "0"),
        ]);
        s += &g(&[
            (0, "POINT"),
            (5, "51"),
            (8, "0"),
            (10, "5"),
            (20, "5"),
            (30, "0"),
        ]);
        s += &g(&[(0, "ENDBLK"), (8, "0"), (0, "ENDSEC")]);
        s += &g(&[(0, "SECTION"), (2, "ENTITIES")]);
        s += &g(&[
            (0, "LINE"),
            (5, "20"),
            (8, "A"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (11, "10"),
            (21, "0"),
            (31, "0"),
        ]);
        s += &g(&[
            (0, "LWPOLYLINE"),
            (5, "10"),
            (8, "B"),
            (90, "4"),
            (70, "1"),
            (10, "0"),
            (20, "0"),
            (42, "1"),
            (10, "10"),
            (20, "0"),
            (10, "10"),
            (20, "10"),
            (10, "0"),
            (20, "10"),
        ]);
        s += &g(&[
            (0, "CIRCLE"),
            (5, "30"),
            (8, "B"),
            (10, "5"),
            (20, "5"),
            (30, "0"),
            (40, "2"),
        ]);
        s += &g(&[
            (0, "INSERT"),
            (5, "40"),
            (8, "A"),
            (2, "BLK"),
            (10, "100"),
            (20, "0"),
            (30, "0"),
            (41, "2"),
            (42, "2"),
            (43, "2"),
            (50, "90"),
        ]);
        s += &g(&[
            (0, "POINT"),
            (5, "60"),
            (8, "B"),
            (10, "1"),
            (20, "2"),
            (30, "3"),
        ]);
        s += &g(&[(0, "3DSOLID"), (5, "70"), (8, "C")]);
        s += &g(&[
            (0, "SPLINE"),
            (5, "80"),
            (8, "B"),
            (70, "8"),
            (71, "3"),
            (74, "3"),
            (11, "0"),
            (21, "0"),
            (31, "0"),
            (11, "5"),
            (21, "3"),
            (31, "0"),
            (11, "10"),
            (21, "0"),
            (31, "0"),
        ]);
        s += &g(&[
            (0, "TEXT"),
            (5, "90"),
            (8, "B"),
            (10, "0"),
            (20, "20"),
            (30, "0"),
            (40, "5"),
            (1, "a%%ub"),
            (7, "Standard"),
        ]);
        s += &g(&[
            (0, "SOLID"),
            (5, "A0"),
            (8, "B"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (11, "1"),
            (21, "0"),
            (31, "0"),
            (12, "0"),
            (22, "1"),
            (32, "0"),
            (13, "1"),
            (23, "1"),
            (33, "0"),
        ]);
        s += &g(&[
            (0, "LINE"),
            (5, "B0"),
            (67, "1"),
            (8, "D"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (11, "1"),
            (21, "0"),
            (31, "0"),
        ]);
        s += &g(&[(0, "ENDSEC"), (0, "EOF")]);
        s
    }

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-9
    }

    fn at(nc: &cw_nurbs::NurbsCurve<Point3>, t: f64) -> Point3 {
        let e = nc.eval_at(t, 0);
        Point3::new(e[0][0], e[0][1], e[0][2])
    }

    fn line(c: &FstCurve) -> (Point3, Point3) {
        let FstCurve::Line { start, end } = c else {
            panic!("{c:?}")
        };
        (*start, *end)
    }

    /// Model-space entities on layer E only, in centimetres.
    fn entities(body: &[&[(i32, &str)]]) -> String {
        let mut s =
            String::from("  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n5\n  0\nENDSEC\n");
        s += "  0\nSECTION\n  2\nENTITIES\n";
        for e in body {
            for (c, v) in *e {
                s += &format!("{c:>3}\n{v}\n");
            }
        }
        s += "  0\nENDSEC\n  0\nEOF\n";
        s
    }

    #[test]
    fn curves_as_the_translator_takes_them() {
        let vertex =
            |x: &'static str, y: &'static str, f: &'static str| -> Vec<(i32, &'static str)> {
                vec![
                    (0, "VERTEX"),
                    (8, "E"),
                    (10, x),
                    (20, y),
                    (30, "0"),
                    (70, f),
                ]
            };
        // A curve-fit 2D polyline: its fit vertices are kept, its control vertex is not.
        let mut fit: Vec<(i32, &str)> =
            vec![(0, "POLYLINE"), (5, "11"), (8, "E"), (66, "1"), (70, "2")];
        fit.extend(vertex("0", "0", "0"));
        fit.extend(vertex("1", "1", "1"));
        fit.extend(vertex("9", "9", "16"));
        fit.extend(vertex("2", "0", "0"));
        fit.push((0, "SEQEND"));
        // A spline-fit 2D polyline gives nothing.
        let mut spl: Vec<(i32, &str)> =
            vec![(0, "POLYLINE"), (5, "12"), (8, "E"), (66, "1"), (70, "4")];
        spl.extend(vertex("0", "0", "16"));
        spl.extend(vertex("5", "5", "8"));
        spl.push((0, "SEQEND"));
        // A plain 2D polyline whose vertex carries extended data gives nothing.
        let mut xd: Vec<(i32, &str)> =
            vec![(0, "POLYLINE"), (5, "13"), (8, "E"), (66, "1"), (70, "0")];
        xd.extend(vertex("0", "0", "0"));
        xd.extend([(1001, "APP"), (1000, "x")]);
        xd.extend(vertex("3", "0", "0"));
        xd.push((0, "SEQEND"));
        // A quarter of an ellipse with ratio 1/2, from parameter 0.3 to 1.2.
        let ell: &[(i32, &str)] = &[
            (0, "ELLIPSE"),
            (5, "14"),
            (8, "E"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (11, "4"),
            (21, "0"),
            (31, "0"),
            (40, "0.5"),
            (41, "0.3"),
            (42, "1.2"),
        ];
        // A periodic cubic in the expanded layout: seven control points (the first three
        // repeated at the end) over uniform knots.
        let per: &[(i32, &str)] = &[
            (0, "SPLINE"),
            (5, "15"),
            (8, "E"),
            (70, "11"),
            (71, "3"),
            (72, "11"),
            (73, "7"),
            (40, "0"),
            (40, "1"),
            (40, "2"),
            (40, "3"),
            (40, "4"),
            (40, "5"),
            (40, "6"),
            (40, "7"),
            (40, "8"),
            (40, "9"),
            (40, "10"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (10, "4"),
            (20, "0"),
            (30, "0"),
            (10, "4"),
            (20, "4"),
            (30, "0"),
            (10, "0"),
            (20, "4"),
            (30, "0"),
            (10, "0"),
            (20, "0"),
            (30, "0"),
            (10, "4"),
            (20, "0"),
            (30, "0"),
            (10, "4"),
            (20, "4"),
            (30, "0"),
        ];
        // A plain 3D polyline takes only its simple vertices.
        let mut p3: Vec<(i32, &str)> =
            vec![(0, "POLYLINE"), (5, "16"), (8, "E"), (66, "1"), (70, "8")];
        p3.extend(vertex("0", "0", "32"));
        p3.extend(vertex("7", "7", "40"));
        p3.extend(vertex("0", "5", "32"));
        p3.push((0, "SEQEND"));
        let d = entities(&[&fit, &spl, &xd, ell, per, &p3]);
        let fst = translate(d.as_bytes(), &[5], 5, false).unwrap();
        let e = &fst.sketches[0];
        let by = |h: u64| -> Vec<&FstCurve> {
            e.curves.iter().filter(|c| c.1 == h).map(|c| &c.0).collect()
        };
        // The curve-fit polyline's pieces carry no handle: three vertices, two lines.
        let pieces = by(0);
        assert_eq!(pieces.len(), 2);
        assert_eq!(
            line(pieces[0]),
            (Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0))
        );
        assert_eq!(
            line(pieces[1]),
            (Point3::new(1.0, 1.0, 0.0), Point3::new(2.0, 0.0, 0.0))
        );
        assert!(by(0x12).is_empty() && by(0x13).is_empty());
        let p3 = by(0x16);
        assert_eq!(p3.len(), 1);
        assert_eq!(
            line(p3[0]),
            (Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 5.0, 0.0))
        );
        // The ellipse is bounded by its angles, used as parameters.
        let [FstCurve::EllipticalArc { start, end, .. }] = by(0x14)[..] else {
            panic!("{:?}", by(0x14))
        };
        assert!((start - (0.5 * 0.3f64.sin()).atan2(0.3f64.cos())).abs() < 1e-15);
        assert!((end - (0.5 * 1.2f64.sin()).atan2(1.2f64.cos())).abs() < 1e-15);
        // The periodic spline is clamped over its range [3, 7] and keeps its shape.
        let [
            FstCurve::Nurbs {
                degree,
                knots,
                control_points,
                ..
            },
        ] = by(0x15)[..]
        else {
            panic!("{:?}", by(0x15))
        };
        assert_eq!(*degree, 3);
        assert_eq!((knots[0], knots[3], knots[4]), (3.0, 3.0, 4.0));
        assert_eq!(knots[knots.len() - 4..], [7.0; 4]);
        let clamped =
            cw_nurbs::NurbsCurve::<Point3>::create_non_rational(control_points, 3, knots, false)
                .unwrap();
        let src: Vec<Point3> = [
            (0., 0.),
            (4., 0.),
            (4., 4.),
            (0., 4.),
            (0., 0.),
            (4., 0.),
            (4., 4.),
        ]
        .iter()
        .map(|&(x, y)| Point3::new(x, y, 0.0))
        .collect();
        let raw = cw_nurbs::NurbsCurve::<Point3>::create_non_rational(
            &src,
            3,
            &(0..11).map(f64::from).collect::<Vec<_>>(),
            false,
        )
        .unwrap();
        for t in [3.0, 4.5, 5.0, 6.25, 7.0] {
            assert!(close(at(&clamped, t), at(&raw, t)));
        }
        assert!(close(at(&clamped, 3.0), at(&clamped, 7.0)));
    }

    #[test]
    fn angles_at_parameters() {
        use std::f64::consts::{PI, TAU};
        assert_eq!(angle_at_parameter(0.5, 0.0), 0.0);
        assert!((angle_at_parameter(0.5, PI / 2.0) - PI / 2.0).abs() < 1e-15);
        // A whole turn stays a whole turn.
        assert!((angle_at_parameter(0.5, TAU) - TAU).abs() < 1e-12);
        assert!(angle_at_parameter(0.5, 3.0 * PI / 4.0) < 3.0 * PI / 4.0 + 0.5);
    }

    #[test]
    fn translates_a_drawing() {
        let fst = translate(drawing().as_bytes(), &[4, 5], 5, true).unwrap();
        assert_eq!(
            fst.flags,
            FLAG_3D | FLAG_HAS_UNITS | FLAG_UNIT_SUPPORTED | 0x20
        );
        let names: Vec<&str> = fst.sketches.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["A", "B"]);
        let a = &fst.sketches[0];
        assert_eq!(a.transform.as_array()[3], 10.0);
        // The line in centimetres, shifted back by the sketch transform.
        let handles: Vec<u64> = a.curves.iter().map(|c| c.1).collect();
        assert_eq!(handles, [0x20, 0x50]);
        let (s0, e0) = line(&a.curves[0].0);
        assert!(close(s0, Point3::new(-10.0, 0.0, 0.0)) && close(e0, Point3::new(-9.0, 0.0, 0.0)));
        // The block line: base removed, scaled 2, turned 90°, placed at 100 mm.
        let (s1, e1) = line(&a.curves[1].0);
        assert!(
            close(s1, Point3::new(0.0, 0.0, 0.0)) && close(e1, Point3::new(0.0, 0.2, 0.0)),
            "{s1:?} {e1:?}"
        );
        // The block point keeps its definition coordinates (only the sketch inverse).
        assert_eq!(a.points.len(), 1);
        assert!(close(a.points[0].0, Point3::new(-5.0, 5.0, 0.0)) && a.points[0].1 == 0x51);
        let b = &fst.sketches[1];
        let handles: Vec<u64> = b.curves.iter().map(|c| c.1).collect();
        assert_eq!(
            handles,
            [0x10, 0x10, 0x10, 0x10, 0x30, 0x80, 0xA0, 0xA0, 0xA0, 0xA0]
        );
        // The bulge-1 segment is a half circle below its chord.
        let FstCurve::Arc {
            center,
            radius,
            start,
            end,
            normal,
            ..
        } = &b.curves[0].0
        else {
            panic!()
        };
        assert!(close(*center, Point3::new(0.5, 0.0, 0.0)) && (radius - 0.5).abs() < 1e-12);
        assert!(
            (start - std::f64::consts::PI).abs() < 1e-12
                && (end - std::f64::consts::TAU).abs() < 1e-12
        );
        assert_eq!(*normal, Vector3::new(0.0, 0.0, 1.0));
        let FstCurve::Arc {
            radius, start, end, ..
        } = &b.curves[4].0
        else {
            panic!()
        };
        assert!((radius - 0.2).abs() < 1e-12 && *start == 0.0 && *end == std::f64::consts::TAU);
        // The fit spline passes through its fit points.
        let FstCurve::Nurbs {
            degree,
            control_points,
            knots,
            weights,
        } = &b.curves[5].0
        else {
            panic!()
        };
        assert_eq!((*degree, control_points.len(), knots.len()), (2, 3, 6));
        assert!(weights.is_empty());
        let nc = cw_nurbs::NurbsCurve::<Point3>::create_non_rational(
            control_points,
            *degree as usize,
            knots,
            false,
        )
        .unwrap();
        let mid = at(&nc, 0.5);
        assert!(close(mid, Point3::new(0.5, 0.3, 0.0)), "{mid:?}");
        // The solid's outline: corners 3 and 4 swapped.
        let (s6, _) = line(&b.curves[6].0);
        let (s8, _) = line(&b.curves[8].0);
        assert!(close(s6, Point3::new(0.0, 0.0, 0.0)) && close(s8, Point3::new(0.1, 0.1, 0.0)));
        assert!(close(b.points[0].0, Point3::new(0.1, 0.2, 0.3)));
        // Text in two runs, the second underlined, heights in centimetres.
        assert_eq!(b.texts.len(), 2);
        assert_eq!(
            (b.texts[0].text.as_str(), b.texts[1].text.as_str()),
            ("a", "b")
        );
        assert!(!b.texts[0].underline && b.texts[1].underline);
        assert!((b.texts[0].cap_height - 0.5).abs() < 1e-12);
        assert!(
            close(b.texts[1].position, Point3::new(0.3, 2.0, 0.0)),
            "{:?}",
            b.texts[1].position
        );
        assert_eq!(b.texts[0].font, "txt");
        // Without the option there is no text.
        let plain = translate(drawing().as_bytes(), &[4, 5], 5, false).unwrap();
        assert!(plain.sketches[1].texts.is_empty());
        // The file reads back as written.
        let bytes = fst.to_bytes();
        assert_eq!(Fst::from_bytes(&bytes).unwrap(), fst);
        assert!(Fst::from_bytes(&bytes[..bytes.len() - 1]).is_err());
    }

    #[test]
    fn units_and_flags() {
        let d = drawing();
        // Millimetres not supported: the fallback (inches) is used.
        let f = translate(d.as_bytes(), &[1, 5], 1, false).unwrap();
        assert_eq!(f.flags & !FLAG_3D, FLAG_HAS_UNITS | 0x8);
        let (s, _) = line(&f.sketches[0].curves[0].0);
        assert!(close(s, Point3::new(-10.0, 0.0, 0.0)));
        let (_, e) = line(&f.sketches[0].curves[0].0);
        assert!(close(e, Point3::new(25.4 - 10.0, 0.0, 0.0)), "{e:?}");
        // A unitless file without unitless support declares nothing.
        let unitless = d.replace("$INSUNITS\n 70\n4\n", "$INSUNITS\n 70\n0\n");
        let f = translate(unitless.as_bytes(), &[4, 5], 5, false).unwrap();
        assert_eq!(f.flags & !FLAG_3D, 0x40);
        assert_eq!(unit_of_flags(f.flags), Some(5));
        let f = translate(unitless.as_bytes(), &[0, 5], 5, false).unwrap();
        assert_eq!(f.flags & !FLAG_3D, FLAG_HAS_UNITS | FLAG_UNIT_SUPPORTED);
        assert_eq!(unit_factor(17), 1e11);
        assert_eq!(unit_factor(0), 1.0);
        assert!(translate(b"junk\n", &[4], 4, false).is_err());
    }

    #[test]
    fn compact_matrices() {
        let mut w = Writer(Vec::new());
        w.matrix(&Matrix4::IDENTITY);
        assert_eq!(w.0, [0x21, 0x84, 0xDE, 0x7B]);
        let mut m = Matrix4::IDENTITY;
        m.m[0][0] = -1.0;
        m.m[1][3] = 2.5;
        let mut w = Writer(Vec::new());
        w.matrix(&m);
        assert_eq!(w.0.len(), 4 + 8);
        let mut r = Reader { data: &w.0, at: 0 };
        assert_eq!(r.matrix().unwrap(), m);
    }

    #[test]
    fn bulges() {
        // A clockwise quarter turn from (1, 0) to (0, −1) about the origin.
        let q = (std::f64::consts::FRAC_PI_2 / 4.0).tan();
        let c = explode_bulged(
            &[(1.0, 0.0, -q), (0.0, -1.0, 0.0)],
            false,
            2.0,
            Vector3::new(0.0, 0.0, 1.0),
        );
        let FstCurve::Arc {
            center,
            radius,
            start,
            end,
            ..
        } = &c[0]
        else {
            panic!()
        };
        assert!(close(*center, Point3::new(0.0, 0.0, 2.0)) && (radius - 1.0).abs() < 1e-12);
        assert!((start + std::f64::consts::FRAC_PI_2).abs() < 1e-12 && end.abs() < 1e-12);
        // Coincident vertices give nothing.
        assert!(
            explode_bulged(
                &[(1.0, 1.0, 0.5), (1.0, 1.0, 0.0)],
                true,
                0.0,
                Vector3::new(0.0, 0.0, 1.0)
            )
            .is_empty()
        );
    }

    #[test]
    fn transformed_arcs() {
        let arc = FstCurve::Arc {
            center: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            reference: Vector3::new(1.0, 0.0, 0.0),
            radius: 1.0,
            start: 0.0,
            end: 1.0,
        };
        // Uniform scale keeps an arc; a stretch makes an elliptical arc on the same points.
        let FstCurve::Arc { radius, .. } = arc.transformed(&scale_matrix(2.0, 2.0, 2.0)) else {
            panic!()
        };
        assert_eq!(radius, 2.0);
        let e = arc.transformed(&scale_matrix(3.0, 1.0, 1.0));
        let FstCurve::EllipticalArc {
            center,
            major_axis,
            minor_axis,
            major_radius,
            minor_radius,
            start,
            ..
        } = e
        else {
            panic!()
        };
        assert!((major_radius - 3.0).abs() < 1e-12 && (minor_radius - 1.0).abs() < 1e-12);
        let p = center
            + major_axis * (major_radius * start.cos())
            + minor_axis * (minor_radius * start.sin());
        assert!(close(p, Point3::new(3.0, 0.0, 0.0)), "{p:?}");
    }

    #[test]
    fn the_program() {
        let a = |v: &[&str]| v.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
        let (o, p) = split_arguments(&a(&[
            "--export-mtext=0",
            "--x",
            "--export-mtext=1",
            "f",
            "--y=",
            "g",
        ]));
        assert_eq!(
            o,
            [
                ("export-mtext".to_owned(), "0".to_owned()),
                ("y".to_owned(), String::new())
            ]
        );
        assert_eq!(p, ["f", "g"]);
        let dir = std::env::temp_dir().join(format!("cw_fst_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let dxf = dir.join("Plate.dxf");
        std::fs::write(&dxf, drawing()).unwrap();
        let helper = dir.join("helper");
        std::fs::write(&helper, b"").unwrap();
        let ds = |x: &std::path::Path| x.to_string_lossy().into_owned();
        let args = |units: &str, fb: &str| {
            a(&[
                &ds(&dxf),
                &ds(&dir),
                &ds(&helper),
                units,
                fb,
                "--export-mtext",
            ])
        };
        assert_eq!(run(&args("4,5,", "6")), RESULT_INVALID_ARGUMENTS);
        assert_eq!(run(&args("4,x", "4")), RESULT_INVALID_ARGUMENTS);
        assert_eq!(run(&a(&[&ds(&dxf)])), RESULT_INVALID_ARGUMENTS);
        assert_eq!(run(&args("4,5,", "5")), RESULT_OK);
        let fst = Fst::from_bytes(&std::fs::read(dir.join("Plate.fst")).unwrap()).unwrap();
        // `--export-mtext` without `=` is not the option: no text.
        assert!(fst.sketches.iter().all(|s| s.texts.is_empty()));
        let other = dir.join("Plate.txt");
        std::fs::write(&other, drawing()).unwrap();
        assert_eq!(
            run(&a(&[&ds(&other), &ds(&dir), &ds(&helper), "4", "4"])),
            RESULT_LOAD_FAILED
        );
        std::fs::write(&dxf, b"not a drawing").unwrap();
        assert_eq!(run(&args("4", "4")), RESULT_LOAD_FAILED);
        assert_eq!(
            output_path(std::path::Path::new("a/b.c.dxf"), std::path::Path::new("o")),
            std::path::PathBuf::from("o/b.c.fst")
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn insert_dxf_side() {
        assert_eq!(
            supported_units_argument(&["MmMKS", "Custom", "nonsense"]),
            "4,10,13,16,3,9,"
        );
        assert_eq!(fallback_argument("InchImperial", None), "1");
        assert_eq!(fallback_argument("Custom", Some("hectometer")), "16");
        assert_eq!(fallback_argument("Custom", None), "");
        let mut f = Fst {
            flags: FLAG_3D | FLAG_HAS_UNITS,
            sketches: vec![],
        };
        assert_eq!(
            notices(&f),
            [InsertNotice::Only3d, InsertNotice::UnsupportedUnits]
        );
        f.sketches.push(FstSketch::new("0", Matrix4::IDENTITY));
        f.flags = FLAG_3D | FLAG_HAS_UNITS | FLAG_UNIT_SUPPORTED;
        assert_eq!(notices(&f), [InsertNotice::Mixed2dAnd3d]);
        f.flags = 0;
        assert_eq!(notices(&f), [InsertNotice::NoUnits]);
        assert_eq!(InsertNotice::NoUnits.message_id(), "lclzDoesNotHaveUnits");
    }

    #[test]
    fn interpolation_passes_through_its_points() {
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(3.0, 3.0, 1.0),
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(6.0, 1.0, 0.0),
        ];
        let Some(FstCurve::Nurbs {
            degree,
            knots,
            control_points,
            ..
        }) = interpolate(&pts)
        else {
            panic!()
        };
        assert_eq!(degree, 3);
        let nc =
            cw_nurbs::NurbsCurve::<Point3>::create_non_rational(&control_points, 3, &knots, false)
                .unwrap();
        let total: f64 = pts.windows(2).map(|w| w[0].distance_to(w[1])).sum();
        let mut u = 0.0;
        for k in 0..pts.len() {
            if k > 0 {
                u += pts[k - 1].distance_to(pts[k]) / total;
            }
            let at = at(&nc, u.min(1.0));
            assert!(close(at, pts[k]), "{k} {at:?}");
        }
        assert!(interpolate(&[Point3::new(1.0, 1.0, 1.0)]).is_none());
    }
}

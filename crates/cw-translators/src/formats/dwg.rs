//! DWG writer: a [`CadDatabase`] as a drawing file of release 2007 (`AC1021`), 2010
//! (`AC1024`), 2013 (`AC1027`) or 2018 (`AC1032`), after the Open Design Specification for
//! .dwg files.
//!
//! Every object is a bit stream; since release 2007 its strings sit in a string stream at
//! the end of the data and its references in a separate handle stream. Releases 2010, 2013
//! and 2018 keep the sections in the paged container release 2004 introduced: a masked file
//! header with a CRC-32, data pages of up to 0x7400 bytes compressed with the 2004 LZ77
//! variant behind masked page headers with Adler-style checksums, a section map and a page
//! map. Release 2007 has a container of its own: a Reed–Solomon coded file header with
//! 64-bit CRCs and check data, the page map and section map as Reed–Solomon coded system
//! pages, and data pages stored uncompressed under Reed–Solomon coding.
//!
//! A written drawing holds the header variables, the classes it uses, the object map, the
//! nine symbol tables with their standard records, the model and paper space blocks with
//! their layouts, the named-object dictionary with its standard dictionaries, the block
//! definitions and the entities.

use std::time::{SystemTime, UNIX_EPOCH};

use cw_math::{Point3, Vector3};

use super::cad::{
    CadBlock, CadColor, CadDatabase, CadEntity, CadKind, CadVersion, DEFAULT_MATERIAL,
    DEFAULT_MATERIALS, DEFAULT_VARIABLE_COUNT, DEFAULT_VISUAL_STYLES, STANDARD_MLEADER_STYLE,
    SplineFit, VisualStyleDef, classes_of, default_scales, default_variables, from_ocs,
    standard_table_style,
};
use super::dxf_nurbs::make_non_periodic;
use super::dxf_spline::has_repeated_knot;
use super::export2d::rgb_to_aci;
use super::view_styles::{ViewLine, ViewText, detail_view_style, section_view_style};
use super::visual_styles::{PROPERTIES_2010, RECORDED_PROPERTIES, StyleValue};
use crate::error::{Result, TranslatorError};

/// Writes a database as a DWG file of a release.
///
/// # Errors
/// An invalid-argument error when the database cannot be written as it stands: an entity on
/// a layer or an insert of a block that does not exist, a block that inserts itself, an
/// empty, over-long or duplicated layer or block name, a spline whose knots, weights or
/// control points do not agree with its degree, a polyface face naming a missing vertex, or
/// a coordinate that is not finite.
pub fn write_dwg(db: &CadDatabase, version: CadVersion) -> Result<Vec<u8>> {
    Ok(write_indexed(db, version, Stamp::now())?.0)
}

/// The handle and type code of every object written, in handle order.
type ObjectIndex = Vec<(u64, u16)>;

/// The file and the handle and type code of every object written, in handle order.
fn write_indexed(
    db: &CadDatabase,
    version: CadVersion,
    stamp: Stamp,
) -> Result<(Vec<u8>, ObjectIndex)> {
    validate(db)?;
    let plan = Plan::new(db, version, stamp);
    let mut objects = emit_objects(&plan);
    objects.sort_by_key(|o| o.handle);
    let index = objects.iter().map(|o| (o.handle, o.type_code)).collect();
    let sections = build_sections(&plan, &objects);
    let bytes = match version {
        CadVersion::R2007 => r2007::write_file(&plan, sections),
        _ => r2004::write_file(&plan, sections),
    };
    Ok((bytes, index))
}

// ---------------------------------------------------------------------------------------
// Validation.

fn validate(db: &CadDatabase) -> Result<()> {
    let bad = |m: String| Err(TranslatorError::invalid(format!("DWG: {m}")));
    if db.layers.is_empty() {
        return bad("the database has no layers".into());
    }
    check_names(db.layers.iter().map(|l| l.name.as_str()), "layer")?;
    check_names(db.blocks.iter().map(|b| b.name.as_str()), "block")?;
    for b in &db.blocks {
        if b.name.starts_with('*') {
            return bad(format!("block name `{}` is reserved", b.name));
        }
        finite(&[b.base.x, b.base.y, b.base.z])?;
        for e in &b.entities {
            check_entity(db, e)?;
        }
    }
    for e in &db.entities {
        check_entity(db, e)?;
    }
    check_layouts(db)?;
    // A block must not insert itself, directly or through other blocks.
    let mut state = vec![0u8; db.blocks.len()];
    for i in 0..db.blocks.len() {
        if block_cycle(db, i, &mut state) {
            return bad(format!("block `{}` inserts itself", db.blocks[i].name));
        }
    }
    Ok(())
}

/// The layouts: unique names (not `Model`), a finite positive paper, an active layout
/// that exists, and valid entities.
fn check_layouts(db: &CadDatabase) -> Result<()> {
    if db.layouts.is_empty() {
        return Ok(());
    }
    check_layout_names(std::iter::once("Model").chain(db.layouts.iter().map(|l| l.name.as_str())))?;
    if db.active_layout >= db.layouts.len() {
        return Err(TranslatorError::invalid(format!(
            "DWG: the active layout is {} of {}",
            db.active_layout,
            db.layouts.len()
        )));
    }
    for l in &db.layouts {
        if !(l.paper.iter().all(|v| v.is_finite() && *v > 0.0)) {
            return Err(TranslatorError::invalid(format!(
                "DWG: layout `{}` has no paper size",
                l.name
            )));
        }
        for e in &l.entities {
            check_entity(db, e)?;
        }
    }
    Ok(())
}

/// Layout names: 1 to 255 UTF-16 units, and no two equal as the layout dictionary compares
/// its keys (the engine refuses a layout whose name the dictionary already has; see
/// [`cw_drawing::image::dictionary_key_order`]).
fn check_layout_names<'a>(names: impl Iterator<Item = &'a str>) -> Result<()> {
    let mut seen: Vec<&str> = Vec::new();
    for n in names {
        let units = n.encode_utf16().count();
        if units == 0 || units > 255 {
            return Err(TranslatorError::invalid(format!(
                "DWG: layout name `{n}` must have 1 to 255 characters"
            )));
        }
        if seen
            .iter()
            .any(|s| cw_drawing::image::dictionary_key_order(s, n) == std::cmp::Ordering::Equal)
        {
            return Err(TranslatorError::invalid(format!(
                "DWG: layout name `{n}` is used twice"
            )));
        }
        seen.push(n);
    }
    Ok(())
}

fn check_names<'a>(names: impl Iterator<Item = &'a str>, what: &str) -> Result<()> {
    let mut seen: Vec<String> = Vec::new();
    for n in names {
        let units = n.encode_utf16().count();
        if units == 0 || units > 255 {
            return Err(TranslatorError::invalid(format!(
                "DWG: {what} name `{n}` must have 1 to 255 characters"
            )));
        }
        let key = n.to_lowercase();
        if seen.contains(&key) {
            return Err(TranslatorError::invalid(format!(
                "DWG: {what} name `{n}` is used twice"
            )));
        }
        seen.push(key);
    }
    Ok(())
}

fn finite(values: &[f64]) -> Result<()> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(TranslatorError::invalid(
            "DWG: an entity has a coordinate that is not finite",
        ))
    }
}

fn p3(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn v3(v: Vector3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn check_entity(db: &CadDatabase, e: &CadEntity) -> Result<()> {
    if e.layer >= db.layers.len() {
        return Err(TranslatorError::invalid(format!(
            "DWG: an entity is on layer {} of {}",
            e.layer,
            db.layers.len()
        )));
    }
    match &e.kind {
        CadKind::Text {
            position,
            height,
            rotation,
            align,
            halign,
            ..
        } => {
            if !(0..=5).contains(halign) {
                return Err(TranslatorError::invalid(format!(
                    "DWG: a text has horizontal alignment {halign}"
                )));
            }
            finite(&[&p3(*position)[..], &p3(*align)[..], &[*height, *rotation]].concat())
        }
        CadKind::Solid { corners } => {
            finite(&corners.iter().flat_map(|c| p3(*c)).collect::<Vec<_>>())
        }
        CadKind::Image {
            definition,
            origin,
            u,
            v,
        } => {
            if *definition >= db.images.len() {
                return Err(TranslatorError::invalid(format!(
                    "DWG: an image names definition {definition} of {}",
                    db.images.len()
                )));
            }
            finite(&[p3(*origin), v3(*u), v3(*v)].concat())
        }
        CadKind::Line { start, end } => finite(&[p3(*start), p3(*end)].concat()),
        CadKind::Circle {
            center,
            radius,
            normal,
        } => finite(&[&p3(*center)[..], &[*radius], &v3(*normal)].concat()),
        CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal,
        } => finite(
            &[
                &p3(*center)[..],
                &[*radius, *start_angle, *end_angle],
                &v3(*normal),
            ]
            .concat(),
        ),
        CadKind::Ellipse {
            center,
            major_axis,
            normal,
            ratio,
            start,
            end,
        } => finite(
            &[
                &p3(*center)[..],
                &v3(*major_axis),
                &v3(*normal),
                &[*ratio, *start, *end],
            ]
            .concat(),
        ),
        CadKind::Spline {
            degree,
            knots,
            control_points,
            weights,
            periodic,
            rational,
            closed,
            knot_tolerance,
            ..
        } => {
            let n = control_points.len();
            let d = *degree as usize;
            // A periodic curve may be in the compact form it is kept in: one knot more than
            // control points.
            let compact = *periodic && n >= 1 && knots.len() == n + 1;
            if d == 0 || (!compact && (n < d + 1 || knots.len() != n + d + 1)) {
                return Err(TranslatorError::invalid(format!(
                    "DWG: a spline of degree {d} has {n} control points and {} knots",
                    knots.len()
                )));
            }
            // A rational curve is written with one weight after each control point.
            if (*rational || !weights.is_empty()) && weights.len() != n {
                return Err(TranslatorError::invalid(format!(
                    "DWG: a spline has {n} control points and {} weights",
                    weights.len()
                )));
            }
            finite(knots)?;
            finite(weights)?;
            for p in control_points {
                finite(&p3(*p))?;
            }
            // only a curve the reference's spline constructor accepts can be in a drawing
            let points: Vec<[f64; 3]> = control_points.iter().map(|q| p3(*q)).collect();
            let rational_weights: &[f64] = if *rational { weights } else { &[] };
            if super::dxf_nurbs::build(
                d,
                *rational,
                *closed,
                *periodic,
                &points,
                knots,
                *knot_tolerance,
                rational_weights,
            )
            .is_none()
            {
                return Err(TranslatorError::invalid(
                    "DWG: a spline's knots are not a curve's knots",
                ));
            }
            Ok(())
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            ..
        } => {
            finite(&[&[*elevation][..], &v3(*normal)].concat())?;
            for v in vertices {
                finite(&[v.x, v.y, v.bulge])?;
            }
            Ok(())
        }
        CadKind::Polyline3d { points, .. } => {
            for p in points {
                finite(&p3(*p))?;
            }
            Ok(())
        }
        CadKind::PolyfaceMesh { vertices, faces } => {
            if vertices.len() > i16::MAX as usize || faces.len() > i16::MAX as usize {
                return Err(TranslatorError::invalid(
                    "DWG: a polyface mesh has more than 32767 vertices or faces",
                ));
            }
            for p in vertices {
                finite(&p3(*p))?;
            }
            for f in faces {
                let used = if f[3] == 0 { &f[..3] } else { &f[..] };
                if used.iter().any(|&i| i == 0 || i as usize > vertices.len()) {
                    return Err(TranslatorError::invalid(format!(
                        "DWG: a polyface face {f:?} names a vertex of {} that does not exist",
                        vertices.len()
                    )));
                }
            }
            Ok(())
        }
        CadKind::Point(p) => finite(&p3(*p)),
        CadKind::Insert {
            block,
            position,
            scale,
            rotation,
            normal,
        } => {
            if *block >= db.blocks.len() {
                return Err(TranslatorError::invalid(format!(
                    "DWG: an insert names block {block} of {}",
                    db.blocks.len()
                )));
            }
            finite(&[&p3(*position)[..], &scale[..], &[*rotation], &v3(*normal)].concat())
        }
    }
}

/// Whether block `i` reaches itself through inserts (0 unvisited, 1 on the path, 2 done).
fn block_cycle(db: &CadDatabase, i: usize, state: &mut [u8]) -> bool {
    match state[i] {
        1 => return true,
        2 => return false,
        _ => {}
    }
    state[i] = 1;
    for e in &db.blocks[i].entities {
        if let CadKind::Insert { block, .. } = e.kind
            && block_cycle(db, block, state)
        {
            return true;
        }
    }
    state[i] = 2;
    false
}

// ---------------------------------------------------------------------------------------
// Time.

/// The moment of writing as the drawing records it: a Julian day number and the
/// milliseconds into that day (UTC), and a seed for identifiers.
#[derive(Clone, Copy, Debug)]
struct Stamp {
    day: u32,
    ms: u32,
    seed: u64,
}

impl Stamp {
    fn now() -> Self {
        let d = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        let secs = d.as_secs();
        Self {
            // The Julian day number of 1970-01-01 is 2440588.
            day: 2_440_588 + (secs / 86_400) as u32,
            ms: ((secs % 86_400) * 1000 + u64::from(d.subsec_millis())) as u32,
            seed: d.as_nanos() as u64 ^ 0x9e37_79b9_7f4a_7c15,
        }
    }
}

/// A 64-bit mixing step (splitmix64), for identifiers and the random padding seed.
fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// A brace-enclosed GUID string from a seed.
fn guid(seed: u64) -> String {
    let a = mix(seed);
    let b = mix(a);
    format!(
        "{{{:08X}-{:04X}-{:04X}-{:04X}-{:012X}}}",
        a >> 32,
        (a >> 16) & 0xffff,
        (a & 0x0fff) | 0x4000,
        ((b >> 48) & 0x3fff) | 0x8000,
        b & 0xffff_ffff_ffff
    )
}

// ---------------------------------------------------------------------------------------
// Checksums.

const fn crc16_table() -> [u16; 256] {
    let mut t = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u16;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xa001
            } else {
                c >> 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

static CRC16: [u16; 256] = crc16_table();

/// The 16-bit CRC of objects and sections (the spec's "8-bit CRC").
pub(super) fn crc16(mut crc: u16, data: &[u8]) -> u16 {
    for &b in data {
        crc = (crc >> 8) ^ CRC16[usize::from(b ^ crc as u8)];
    }
    crc
}

/// The checksum of release 2004 page headers and page data.
pub(super) fn page_checksum(seed: u32, data: &[u8]) -> u32 {
    let mut sum1 = u64::from(seed & 0xffff);
    let mut sum2 = u64::from(seed >> 16);
    for chunk in data.chunks(0x15b0) {
        for &b in chunk {
            sum1 += u64::from(b);
            sum2 += sum1;
        }
        sum1 %= 0xfff1;
        sum2 %= 0xfff1;
    }
    ((sum2 << 16) | (sum1 & 0xffff)) as u32
}

/// The order release 2007 feeds the bytes of an 8-byte group, and of a shorter tail, to
/// its checksum and CRCs.
fn group_order(len: usize) -> &'static [usize] {
    match len {
        1 => &[0],
        2 => &[0, 1],
        3 => &[0, 1, 2],
        4 => &[2, 3, 0, 1],
        5 => &[2, 3, 0, 1, 4],
        6 => &[2, 3, 0, 1, 4, 5],
        7 => &[2, 3, 0, 1, 4, 5, 6],
        8 => &[6, 7, 4, 5, 2, 3, 0, 1],
        _ => &[],
    }
}

/// The release 2007 data page checksum.
pub(super) fn r21_checksum(seed: u64, data: &[u8]) -> u32 {
    let seed = seed
        .wrapping_add(data.len() as u64)
        .wrapping_mul(0x343fd)
        .wrapping_add(0x269ec3);
    let mut sum1 = seed & 0xffff;
    let mut sum2 = (seed >> 16) & 0xffff;
    for big in data.chunks(0x15b0) {
        for group in big.chunks(8) {
            for &i in group_order(group.len()) {
                sum1 += u64::from(group[i]);
                sum2 += sum1;
            }
        }
        sum1 %= 0xfff1;
        sum2 %= 0xfff1;
    }
    ((sum2 << 16) | (sum1 & 0xffff)) as u32
}

const fn crc64_normal_table() -> [u64; 256] {
    let mut t = [0u64; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = (i as u64) << 56;
        let mut k = 0;
        while k < 8 {
            c = if c >> 63 != 0 {
                (c << 1) ^ 0x42f0_e1eb_a9ea_3693
            } else {
                c << 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

const fn crc64_mirrored_table() -> [u64; 256] {
    let mut t = [0u64; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u64;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x95ac_9329_ac4b_c9b5
            } else {
                c >> 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

static CRC64_NORMAL: [u64; 256] = crc64_normal_table();
static CRC64_MIRRORED: [u64; 256] = crc64_mirrored_table();

/// The release 2007 "normal" 64-bit CRC from an initial value (inverted at the end).
pub(super) fn crc64_normal(init: u64, data: &[u8]) -> u64 {
    let mut crc = init;
    for group in data.chunks(8) {
        for &i in group_order(group.len()) {
            crc = CRC64_NORMAL[((crc >> 56) as u8 ^ group[i]) as usize] ^ (crc << 8);
        }
    }
    !crc
}

/// The release 2007 "mirrored" 64-bit CRC from an initial value.
pub(super) fn crc64_mirrored(init: u64, data: &[u8]) -> u64 {
    let mut crc = init;
    for group in data.chunks(8) {
        for &i in group_order(group.len()) {
            crc = CRC64_MIRRORED[(crc as u8 ^ group[i]) as usize] ^ (crc >> 8);
        }
    }
    crc
}

/// The first CRC seed update of release 2007.
pub(super) fn update_seed1(seed: u64, len: usize) -> u64 {
    let mut s = seed
        .wrapping_add(len as u64)
        .wrapping_mul(0x343fd)
        .wrapping_add(0x269ec3);
    s |= s.wrapping_mul(0x343fd << 32).wrapping_add(0x269ec3 << 32);
    !s
}

/// The second CRC seed update of release 2007.
pub(super) fn update_seed2(seed: u64, len: usize) -> u64 {
    let mut s = seed
        .wrapping_add(len as u64)
        .wrapping_mul(0x343fd)
        .wrapping_add(0x269ec3);
    s = s
        .wrapping_mul((1u64 << 32) + 0x343fd)
        .wrapping_add(len as u64 + 0x269ec3);
    !s
}

// ---------------------------------------------------------------------------------------
// Bit streams.

/// A stream of bits, most significant bit of each byte first.
#[derive(Clone, Debug, Default)]
struct BitWriter {
    buf: Vec<u8>,
    len: usize,
}

impl BitWriter {
    fn bit(&mut self, b: bool) {
        if self.len.is_multiple_of(8) {
            self.buf.push(0);
        }
        if b {
            self.buf[self.len / 8] |= 0x80 >> (self.len % 8);
        }
        self.len += 1;
    }

    fn get(&self, i: usize) -> bool {
        self.buf[i / 8] & (0x80 >> (i % 8)) != 0
    }

    fn bits(&mut self, v: u64, n: u32) {
        for i in (0..n).rev() {
            self.bit((v >> i) & 1 != 0);
        }
    }

    fn rc(&mut self, v: u8) {
        self.bits(u64::from(v), 8);
    }

    fn rs(&mut self, v: u16) {
        for b in v.to_le_bytes() {
            self.rc(b);
        }
    }

    fn rl(&mut self, v: u32) {
        for b in v.to_le_bytes() {
            self.rc(b);
        }
    }

    fn rd(&mut self, v: f64) {
        for b in v.to_le_bytes() {
            self.rc(b);
        }
    }

    fn rd2(&mut self, x: f64, y: f64) {
        self.rd(x);
        self.rd(y);
    }

    fn bb(&mut self, v: u8) {
        self.bits(u64::from(v & 3), 2);
    }

    fn bs(&mut self, v: i16) {
        match v {
            0 => self.bb(2),
            256 => self.bb(3),
            1..=255 => {
                self.bb(1);
                self.rc(v as u8);
            }
            _ => {
                self.bb(0);
                self.rs(v as u16);
            }
        }
    }

    fn bl(&mut self, v: i32) {
        match v {
            0 => self.bb(2),
            1..=255 => {
                self.bb(1);
                self.rc(v as u8);
            }
            _ => {
                self.bb(0);
                self.rl(v as u32);
            }
        }
    }

    /// A bit-long that is a count.
    fn blu(&mut self, v: usize) {
        self.bl(i32::try_from(v).unwrap_or(i32::MAX));
    }

    /// A bit-long-long of value zero: a three-bit length of no bytes.
    fn bll_zero(&mut self) {
        self.bits(0, 3);
    }

    /// A bit double: one for exactly 1.0, zero for either zero (the sign bit is not
    /// looked at, so -0.0 is written as zero), otherwise the raw double.
    fn bd(&mut self, v: f64) {
        if v.to_bits() == 1.0f64.to_bits() {
            self.bb(1);
        } else if v.to_bits() & !(1u64 << 63) == 0 {
            self.bb(2);
        } else {
            self.bb(0);
            self.rd(v);
        }
    }

    fn bd2(&mut self, x: f64, y: f64) {
        self.bd(x);
        self.bd(y);
    }

    fn bd3(&mut self, v: [f64; 3]) {
        for c in v {
            self.bd(c);
        }
    }

    /// A double stored against a default: unchanged, its low four bytes, its low six
    /// bytes, or in full.
    fn dd(&mut self, v: f64, default: f64) {
        let a = v.to_le_bytes();
        let d = default.to_le_bytes();
        if a == d {
            self.bb(0);
        } else if a[4..] == d[4..] {
            self.bb(1);
            for &b in &a[..4] {
                self.rc(b);
            }
        } else if a[6..] == d[6..] {
            self.bb(2);
            self.rc(a[4]);
            self.rc(a[5]);
            for &b in &a[..4] {
                self.rc(b);
            }
        } else {
            self.bb(3);
            self.rd(v);
        }
    }

    /// An extrusion: one bit for the Z axis, otherwise the vector.
    fn be(&mut self, n: [f64; 3]) {
        if n == [0.0, 0.0, 1.0] {
            self.bit(true);
        } else {
            self.bit(false);
            self.bd3(n);
        }
    }

    /// A thickness: one bit for zero, otherwise the value.
    fn bt(&mut self, t: f64) {
        if t == 0.0 {
            self.bit(true);
        } else {
            self.bit(false);
            self.bd(t);
        }
    }

    /// The object type of release 2010 and later.
    fn ot(&mut self, t: u16) {
        if t < 256 {
            self.bb(0);
            self.rc(t as u8);
        } else if (0x1f0..0x2f0).contains(&t) {
            self.bb(1);
            self.rc((t - 0x1f0) as u8);
        } else {
            self.bb(2);
            self.rs(t);
        }
    }

    /// A handle reference: a 4-bit code, a 4-bit byte count, the bytes most significant
    /// first.
    fn handle(&mut self, code: u8, h: u64) {
        let bytes = handle_bytes(h);
        self.rc((code << 4) | bytes.len() as u8);
        for b in bytes {
            self.rc(b);
        }
    }

    /// A colour of releases 2004 and later: an index of 0, the colour with its method in
    /// the top byte, and no name.
    fn cmc(&mut self, rgb: u32) {
        self.bs(0);
        self.bl(rgb as i32);
        self.rc(0);
    }

    /// An entity colour.
    fn enc(&mut self, c: CadColor) {
        match c {
            CadColor::ByLayer => self.bs(256),
            CadColor::ByBlock => self.bs(0),
            CadColor::Index(i) => self.bs(i.clamp(1, 255)),
            CadColor::Rgb(rgb) => {
                self.bs(0x8000u16 as i16 | rgb_to_aci(rgb) as i16);
                self.bl(true_color(rgb) as i32);
            }
        }
    }

    fn append(&mut self, other: &BitWriter) {
        if self.len.is_multiple_of(8) {
            self.buf.extend_from_slice(&other.buf);
            self.len += other.len;
            return;
        }
        for i in 0..other.len {
            self.bit(other.get(i));
        }
    }

    /// Overwrites 32 bits (a raw long) at a bit position.
    fn patch_rl(&mut self, pos: usize, v: u32) {
        for (k, b) in v.to_le_bytes().into_iter().enumerate() {
            for j in 0..8 {
                let i = pos + k * 8 + j;
                let mask = 0x80 >> (i % 8);
                if b & (0x80 >> j) != 0 {
                    self.buf[i / 8] |= mask;
                } else {
                    self.buf[i / 8] &= !mask;
                }
            }
        }
    }

    fn pad_to_byte(&mut self) {
        while !self.len.is_multiple_of(8) {
            self.bit(false);
        }
    }
}

/// A handle's bytes, most significant first, without leading zeros.
fn handle_bytes(h: u64) -> Vec<u8> {
    let b = h.to_be_bytes();
    let skip = b.iter().take_while(|&&x| x == 0).count();
    b[skip..].to_vec()
}

/// A true colour as a colour value: method 0xc2 and the RGB bytes.
fn true_color(rgb: [u8; 3]) -> u32 {
    0xc200_0000 | (u32::from(rgb[0]) << 16) | (u32::from(rgb[1]) << 8) | u32::from(rgb[2])
}

/// A colour index as a colour value (method 0xc3).
fn index_color(i: i16) -> u32 {
    0xc300_0000 | u32::from(i.unsigned_abs().clamp(1, 255))
}

const BY_LAYER_COLOR: u32 = 0xc000_0000;
const BY_BLOCK_COLOR: u32 = 0xc100_0000;

/// A modular short: 15-bit groups, least significant first, the top bit of each short set
/// when another follows.
fn modular_short(n: usize) -> Vec<u8> {
    let mut out = Vec::new();
    let mut v = n;
    loop {
        let part = (v & 0x7fff) as u16;
        v >>= 15;
        if v == 0 {
            out.extend_from_slice(&part.to_le_bytes());
            return out;
        }
        out.extend_from_slice(&(part | 0x8000).to_le_bytes());
    }
}

/// An unsigned modular char: 7-bit groups, the top bit set when another byte follows.
fn modular_char_unsigned(n: u64) -> Vec<u8> {
    let mut out = Vec::new();
    let mut v = n;
    loop {
        let part = (v & 0x7f) as u8;
        v >>= 7;
        if v == 0 {
            out.push(part);
            return out;
        }
        out.push(part | 0x80);
    }
}

/// A signed modular char: 7-bit groups and a final byte of six bits with 0x40 as the sign.
fn modular_char_signed(n: i64) -> Vec<u8> {
    let mut out = Vec::new();
    let mut v = n.unsigned_abs();
    while v >= 0x40 {
        out.push((v & 0x7f) as u8 | 0x80);
        v >>= 7;
    }
    out.push(v as u8 | if n < 0 { 0x40 } else { 0 });
    out
}

/// The three streams of an object, header or class section of release 2007 and later.
#[derive(Debug)]
struct Streams {
    ver: CadVersion,
    d: BitWriter,
    s: BitWriter,
    h: BitWriter,
    strings: bool,
    rl_pos: Option<usize>,
}

impl Streams {
    fn new(ver: CadVersion) -> Self {
        Self {
            ver,
            d: BitWriter::default(),
            s: BitWriter::default(),
            h: BitWriter::default(),
            strings: false,
            rl_pos: None,
        }
    }

    /// An object with extended data: per application its data size in bytes, the
    /// application's record handle and the data items, then a zero size.
    fn object_with_eed(ver: CadVersion, type_code: u16, handle: u64, eed: &[(u64, &[u8])]) -> Self {
        let mut s = Self::new(ver);
        if ver == CadVersion::R2007 {
            s.d.bs(type_code as i16);
            s.rl_pos = Some(s.d.len);
            s.d.rl(0);
        } else {
            s.d.ot(type_code);
        }
        s.d.handle(0, handle);
        for &(app, data) in eed {
            s.d.bs(data.len() as i16);
            s.d.handle(5, app);
            for &b in data {
                s.d.rc(b);
            }
        }
        s.d.bs(0);
        s
    }

    /// A text in the string stream: its length in UTF-16 units with the terminator, the
    /// units and the terminator (no units at all for an empty text).
    fn tv(&mut self, text: &str) {
        self.strings = true;
        let units: Vec<u16> = text.encode_utf16().collect();
        if units.is_empty() {
            self.s.bs(0);
            return;
        }
        self.s.bs((units.len() + 1) as i16);
        for u in units {
            self.s.rs(u);
        }
        self.s.rs(0);
    }

    fn hd(&mut self, code: u8, h: u64) {
        self.h.handle(code, h);
    }

    /// Ends the data: the string stream, its size and its flag bit. Returns the bit
    /// position after the flag, where the handle stream starts.
    fn close_data(&mut self) -> usize {
        if self.strings {
            let s = std::mem::take(&mut self.s);
            self.d.append(&s);
            let n = s.len;
            if n >= 0x8000 {
                self.d.rs(((n >> 15) & 0xffff) as u16);
                self.d.rs((n & 0x7fff) as u16 | 0x8000);
            } else {
                self.d.rs(n as u16);
            }
            self.d.bit(true);
        } else {
            self.d.bit(false);
        }
        self.d.len
    }

    /// The encoded object: its size, (2010 and later) the size of its handle stream, the
    /// streams and the CRC.
    fn finish(mut self) -> Vec<u8> {
        let end = self.close_data();
        if let Some(pos) = self.rl_pos {
            self.d.patch_rl(pos, end as u32);
        }
        let h = std::mem::take(&mut self.h);
        self.d.append(&h);
        self.d.pad_to_byte();
        let body = self.d.buf;
        let mut out = modular_short(body.len());
        if self.ver != CadVersion::R2007 {
            out.extend(modular_char_unsigned((body.len() * 8 - end) as u64));
        }
        out.extend_from_slice(&body);
        let crc = crc16(0xc0c1, &out);
        out.extend_from_slice(&crc.to_le_bytes());
        out
    }
}

fn at_least(v: CadVersion, w: CadVersion) -> bool {
    rank(v) >= rank(w)
}

fn rank(v: CadVersion) -> u8 {
    match v {
        CadVersion::R2007 => 0,
        CadVersion::R2010 => 1,
        CadVersion::R2013 => 2,
        CadVersion::R2018 => 3,
    }
}

/// Whether the header and class sections carry the high half of their size (2010 and 2013
/// with a maintenance release above 3, and 2018).
fn has_size_hi(v: CadVersion) -> bool {
    v != CadVersion::R2007
}

// ---------------------------------------------------------------------------------------
// Object types and classes.

mod ty {
    pub const BLOCK: u16 = 4;
    pub const ENDBLK: u16 = 5;
    pub const SEQEND: u16 = 6;
    pub const INSERT: u16 = 7;
    pub const VERTEX_3D: u16 = 0x0b;
    pub const VERTEX_PFACE: u16 = 0x0d;
    pub const VERTEX_PFACE_FACE: u16 = 0x0e;
    pub const POLYLINE_3D: u16 = 0x10;
    pub const ARC: u16 = 0x11;
    pub const CIRCLE: u16 = 0x12;
    pub const LINE: u16 = 0x13;
    pub const POINT: u16 = 0x1b;
    pub const POLYLINE_PFACE: u16 = 0x1d;
    pub const ELLIPSE: u16 = 0x23;
    pub const SPLINE: u16 = 0x24;
    pub const DICTIONARY: u16 = 0x2a;
    pub const BLOCK_CONTROL: u16 = 0x30;
    pub const BLOCK_HEADER: u16 = 0x31;
    pub const LAYER_CONTROL: u16 = 0x32;
    pub const LAYER: u16 = 0x33;
    pub const STYLE_CONTROL: u16 = 0x34;
    pub const STYLE: u16 = 0x35;
    pub const LTYPE_CONTROL: u16 = 0x38;
    pub const LTYPE: u16 = 0x39;
    pub const VIEW_CONTROL: u16 = 0x3c;
    pub const UCS_CONTROL: u16 = 0x3e;
    pub const VPORT_CONTROL: u16 = 0x40;
    pub const VPORT: u16 = 0x41;
    pub const APPID_CONTROL: u16 = 0x42;
    pub const APPID: u16 = 0x43;
    pub const DIMSTYLE_CONTROL: u16 = 0x44;
    pub const DIMSTYLE: u16 = 0x45;
    pub const MLINESTYLE: u16 = 0x49;
    pub const LWPOLYLINE: u16 = 0x4d;
    /// The first class number; the classes follow in [`DRAWING_CLASSES`] order.
    ///
    /// [`DRAWING_CLASSES`]: crate::formats::cad::DRAWING_CLASSES
    pub const DICTIONARYWDFLT: u16 = 500;
    pub const PLACEHOLDER: u16 = 501;
    pub const LAYOUT: u16 = 502;
    pub const MATERIAL: u16 = 503;
    pub const VISUALSTYLE: u16 = 504;
    pub const SCALE: u16 = 505;
    pub const TABLESTYLE: u16 = 506;
    pub const MLEADERSTYLE: u16 = 507;
    pub const DICTIONARYVAR: u16 = 508;
    pub const DETAILVIEWSTYLE: u16 = 509;
    pub const SECTIONVIEWSTYLE: u16 = 510;
    /// The image classes, declared after the drawing classes when a drawing has images.
    pub const IMAGE: u16 = 511;
    pub const IMAGEDEF: u16 = 512;
    pub const IMAGEDEF_REACTOR: u16 = 513;
    pub const RASTERVARIABLES: u16 = 514;
    pub const TEXT: u16 = 1;
    pub const SOLID: u16 = 0x1f;
}

// ---------------------------------------------------------------------------------------
// Handles.

/// The handles of a block: its record, its BLOCK and ENDBLK entities and its layout (0
/// for a block definition).
#[derive(Clone, Copy, Debug, Default)]
struct BlockH {
    record: u64,
    begin: u64,
    end: u64,
    layout: u64,
}

/// The handles of an entity: its own, those of its vertices (and polyface faces) and of
/// its SEQEND (0 when it has none).
#[derive(Clone, Debug, Default)]
struct EntH {
    main: u64,
    subs: Vec<u64>,
    seqend: u64,
}

/// Where an entity lives: model space, paper space, or a block definition (by record).
#[derive(Clone, Copy, Debug)]
enum Space {
    Model,
    Paper(u64),
    Block(u64),
}

/// Every handle of the drawing, assigned before any object is encoded.
#[derive(Debug)]
struct Plan<'a> {
    db: &'a CadDatabase,
    ver: CadVersion,
    stamp: Stamp,
    block_control: u64,
    layer_control: u64,
    style_control: u64,
    ltype_control: u64,
    view_control: u64,
    ucs_control: u64,
    vport_control: u64,
    appid_control: u64,
    dimstyle_control: u64,
    nod: u64,
    group_dict: u64,
    layout_dict: u64,
    mlinestyle_dict: u64,
    plotsettings_dict: u64,
    plotstyle_dict: u64,
    plotstyle_normal: u64,
    material_dict: u64,
    color_dict: u64,
    visualstyle_dict: u64,
    scalelist_dict: u64,
    tablestyle_dict: u64,
    mleaderstyle_dict: u64,
    detailviewstyle_dict: u64,
    sectionviewstyle_dict: u64,
    variable_dict: u64,
    mlinestyle: u64,
    /// The materials, in [`DEFAULT_MATERIALS`] order.
    materials: Vec<u64>,
    /// The visual styles, in [`DEFAULT_VISUAL_STYLES`] order.
    visual_styles: Vec<u64>,
    /// The annotation scales, in [`default_scales`] order.
    scales: Vec<u64>,
    /// The drawing variables, in [`default_variables`] order.
    variables: Vec<u64>,
    tablestyle: u64,
    mleaderstyle: u64,
    detailviewstyle: u64,
    sectionviewstyle: u64,
    ltype_byblock: u64,
    ltype_bylayer: u64,
    ltype_continuous: u64,
    /// The extra linetypes by name, continuous records.
    ltype_extra: Vec<(String, u64)>,
    layers: Vec<u64>,
    style: u64,
    appid: u64,
    /// Release 2007 only: the application that marks the newer multileader style format
    /// (0 in later releases, which carry the format version in the object).
    appid_mleaderver: u64,
    dimstyle: u64,
    /// The annotative copies of the dimension style and text style "Standard", and the
    /// application their annotative marks belong to.
    dimstyle_annotative: u64,
    style_annotative: u64,
    appid_annotative: u64,
    /// The applications a spline's extended data needs before release 2013 (0: none).
    appid_spline_data: u64,
    appid_spline_data2: u64,
    vport: u64,
    /// The image dictionary, the raster variables and the image definitions (0 and empty
    /// when the drawing has no images).
    image_dict: u64,
    raster_vars: u64,
    image_defs: Vec<u64>,
    ms: BlockH,
    /// The paper-space block: the active layout's, or the empty `Layout1`.
    ps: BlockH,
    /// The blocks of the layouts in [`CadDatabase::layouts`] order (the active one is
    /// [`Plan::ps`]), and their entities.
    layout_blocks: Vec<BlockH>,
    layout_ents: Vec<Vec<EntH>>,
    blocks: Vec<BlockH>,
    model_ents: Vec<EntH>,
    block_ents: Vec<Vec<EntH>>,
    /// The INSERT handles referencing each block.
    inserts: Vec<Vec<u64>>,
    /// The next free handle.
    seed: u64,
    extents: Bbox,
    /// The extents of the active layout's entities.
    paper_extents: Bbox,
}

impl<'a> Plan<'a> {
    fn new(db: &'a CadDatabase, ver: CadVersion, stamp: Stamp) -> Self {
        let mut next = 1u64;
        let mut take = || {
            let h = next;
            next += 1;
            h
        };
        let block_control = take();
        let layer_control = take();
        let style_control = take();
        let ltype_control = take();
        let view_control = take();
        let ucs_control = take();
        let vport_control = take();
        let appid_control = take();
        let dimstyle_control = take();
        let nod = take();
        let group_dict = take();
        let layout_dict = take();
        let mlinestyle_dict = take();
        let plotsettings_dict = take();
        let plotstyle_dict = take();
        let plotstyle_normal = take();
        let material_dict = take();
        let color_dict = take();
        let visualstyle_dict = take();
        let scalelist_dict = take();
        let tablestyle_dict = take();
        let mleaderstyle_dict = take();
        let variable_dict = take();
        let mlinestyle = take();
        let materials = DEFAULT_MATERIALS.iter().map(|_| take()).collect();
        let visual_styles = DEFAULT_VISUAL_STYLES.iter().map(|_| take()).collect();
        let scales = default_scales(db.measurement != 0)
            .iter()
            .map(|_| take())
            .collect();
        let variables = (0..DEFAULT_VARIABLE_COUNT).map(|_| take()).collect();
        let tablestyle = take();
        let mleaderstyle = take();
        let detailviewstyle_dict = take();
        let sectionviewstyle_dict = take();
        let detailviewstyle = take();
        let sectionviewstyle = take();
        let ltype_byblock = take();
        let ltype_bylayer = take();
        let ltype_continuous = take();
        let ltype_extra = db
            .extra_linetypes()
            .into_iter()
            .map(|n| (n, take()))
            .collect();
        let layers = db.layers.iter().map(|_| take()).collect();
        let style = take();
        let appid = take();
        let appid_mleaderver = if ver == CadVersion::R2007 { take() } else { 0 };
        let dimstyle = take();
        let dimstyle_annotative = take();
        let style_annotative = take();
        let appid_annotative = take();
        let vport = take();
        let has_images = db.has_images();
        let image_dict = if has_images { take() } else { 0 };
        let raster_vars = if has_images { take() } else { 0 };
        let image_defs = if has_images {
            db.images.iter().map(|_| take()).collect()
        } else {
            Vec::new()
        };
        let block_h = |layout: bool, take: &mut dyn FnMut() -> u64| BlockH {
            record: take(),
            begin: take(),
            end: take(),
            layout: if layout { take() } else { 0 },
        };
        let ms = block_h(true, &mut take);
        let ps = block_h(true, &mut take);
        let blocks: Vec<BlockH> = db
            .blocks
            .iter()
            .map(|_| block_h(false, &mut take))
            .collect();
        let mut inserts = vec![Vec::new(); db.blocks.len()];
        let mut ents = |list: &[CadEntity], take: &mut dyn FnMut() -> u64| -> Vec<EntH> {
            list.iter()
                .map(|e| {
                    let h = alloc_entity(&e.kind, take);
                    if let CadKind::Insert { block, .. } = e.kind {
                        inserts[block].push(h.main);
                    }
                    h
                })
                .collect()
        };
        let block_ents: Vec<Vec<EntH>> = db
            .blocks
            .iter()
            .map(|b| ents(&b.entities, &mut take))
            .collect();
        let model_ents = ents(&db.entities, &mut take);
        let layout_blocks: Vec<BlockH> = (0..db.layouts.len())
            .map(|i| {
                if i == db.active_layout {
                    ps
                } else {
                    block_h(true, &mut take)
                }
            })
            .collect();
        let layout_ents: Vec<Vec<EntH>> = db
            .layouts
            .iter()
            .map(|l| ents(&l.entities, &mut take))
            .collect();
        // Registered as the save prepares the first spline needing each list.
        let (mut needs, mut needs2) = (false, false);
        if !at_least(ver, CadVersion::R2013) {
            let all = db
                .blocks
                .iter()
                .flat_map(|b| b.entities.iter())
                .chain(db.entities.iter())
                .chain(db.layouts.iter().flat_map(|l| l.entities.iter()));
            for e in all {
                if let Some(l) = legacy_spline(&e.kind) {
                    needs |= l.data.is_some();
                    needs2 |= l.data2.is_some();
                }
            }
        }
        let appid_spline_data = if needs { take() } else { 0 };
        let appid_spline_data2 = if needs2 { take() } else { 0 };
        let seed = take();
        let extents = model_extents(db);
        let paper_extents = paper_extents(db);
        Self {
            db,
            ver,
            stamp,
            block_control,
            layer_control,
            style_control,
            ltype_control,
            view_control,
            ucs_control,
            vport_control,
            appid_control,
            dimstyle_control,
            nod,
            group_dict,
            layout_dict,
            mlinestyle_dict,
            plotsettings_dict,
            plotstyle_dict,
            plotstyle_normal,
            material_dict,
            color_dict,
            visualstyle_dict,
            scalelist_dict,
            tablestyle_dict,
            mleaderstyle_dict,
            detailviewstyle_dict,
            sectionviewstyle_dict,
            variable_dict,
            mlinestyle,
            materials,
            visual_styles,
            scales,
            variables,
            tablestyle,
            mleaderstyle,
            detailviewstyle,
            sectionviewstyle,
            ltype_byblock,
            ltype_bylayer,
            ltype_continuous,
            ltype_extra,
            layers,
            style,
            appid,
            appid_mleaderver,
            dimstyle,
            dimstyle_annotative,
            style_annotative,
            appid_annotative,
            appid_spline_data,
            appid_spline_data2,
            vport,
            image_dict,
            raster_vars,
            image_defs,
            ms,
            ps,
            layout_blocks,
            layout_ents,
            blocks,
            model_ents,
            block_ents,
            inserts,
            seed,
            extents,
            paper_extents,
        }
    }

    fn metric(&self) -> bool {
        self.db.measurement != 0
    }

    /// The linetype record of a name (compared without regard to case); Continuous when
    /// the name is unknown.
    fn ltype(&self, name: &str) -> u64 {
        if name.eq_ignore_ascii_case("ByLayer") {
            return self.ltype_bylayer;
        }
        if name.eq_ignore_ascii_case("ByBlock") {
            return self.ltype_byblock;
        }
        self.ltype_extra
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map_or(self.ltype_continuous, |(_, h)| *h)
    }
}

fn alloc_entity(kind: &CadKind, take: &mut dyn FnMut() -> u64) -> EntH {
    let main = take();
    let (subs, seqend) = match kind {
        CadKind::Polyline3d { points, .. } => {
            let subs = points.iter().map(|_| take()).collect();
            (subs, take())
        }
        CadKind::PolyfaceMesh { vertices, faces } => {
            let subs = (0..vertices.len() + faces.len()).map(|_| take()).collect();
            (subs, take())
        }
        // The image's definition reactor.
        CadKind::Image { .. } => (vec![take()], 0),
        _ => (Vec::new(), 0),
    };
    EntH { main, subs, seqend }
}

// ---------------------------------------------------------------------------------------
// Extents.

/// An axis-aligned box in world coordinates.
#[derive(Clone, Copy, Debug)]
struct Bbox {
    min: [f64; 3],
    max: [f64; 3],
}

impl Bbox {
    const EMPTY: Self = Self {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };

    fn is_empty(&self) -> bool {
        self.min[0] > self.max[0]
    }

    fn add(&mut self, p: [f64; 3]) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(p[i]);
            self.max[i] = self.max[i].max(p[i]);
        }
    }

    fn add_box(&mut self, b: &Bbox) {
        if !b.is_empty() {
            self.add(b.min);
            self.add(b.max);
        }
    }

    /// A planar circle of a centre and radius (world) about a normal: the box of the full
    /// circle.
    fn add_circle(&mut self, c: [f64; 3], r: f64, n: Vector3) {
        let n = n.normalized();
        let ext = [
            r * (1.0 - n.x * n.x).max(0.0).sqrt(),
            r * (1.0 - n.y * n.y).max(0.0).sqrt(),
            r * (1.0 - n.z * n.z).max(0.0).sqrt(),
        ];
        self.add([c[0] - ext[0], c[1] - ext[1], c[2] - ext[2]]);
        self.add([c[0] + ext[0], c[1] + ext[1], c[2] + ext[2]]);
    }
}

fn model_extents(db: &CadDatabase) -> Bbox {
    let mut cache: Vec<Option<Bbox>> = vec![None; db.blocks.len()];
    let mut b = Bbox::EMPTY;
    for e in &db.entities {
        b.add_box(&entity_extents(db, e, &mut cache));
    }
    b
}

fn paper_extents(db: &CadDatabase) -> Bbox {
    let mut cache: Vec<Option<Bbox>> = vec![None; db.blocks.len()];
    let mut b = Bbox::EMPTY;
    if let Some(l) = db.layouts.get(db.active_layout) {
        for e in &l.entities {
            b.add_box(&entity_extents(db, e, &mut cache));
        }
    }
    b
}

fn block_extents(db: &CadDatabase, i: usize, cache: &mut [Option<Bbox>]) -> Bbox {
    if let Some(b) = cache[i] {
        return b;
    }
    let block: &CadBlock = &db.blocks[i];
    let mut b = Bbox::EMPTY;
    for e in &block.entities {
        b.add_box(&entity_extents(db, e, cache));
    }
    cache[i] = Some(b);
    b
}

fn entity_extents(db: &CadDatabase, e: &CadEntity, cache: &mut [Option<Bbox>]) -> Bbox {
    let mut b = Bbox::EMPTY;
    match &e.kind {
        CadKind::Text { position, .. } => b.add(p3(*position)),
        CadKind::Solid { corners } => {
            for c in corners {
                b.add(p3(*c));
            }
        }
        CadKind::Image {
            definition,
            origin,
            u,
            v,
        } => {
            let [w, h] = db.images.get(*definition).map_or([0.0, 0.0], |d| d.size);
            let (u, v) = (*u * w, *v * h);
            for q in [*origin, *origin + u, *origin + v, *origin + u + v] {
                b.add(p3(q));
            }
        }
        CadKind::Line { start, end } => {
            b.add(p3(*start));
            b.add(p3(*end));
        }
        CadKind::Circle {
            center,
            radius,
            normal,
        }
        | CadKind::Arc {
            center,
            radius,
            normal,
            ..
        } => b.add_circle(p3(from_ocs(*center, *normal)), *radius, *normal),
        CadKind::Ellipse {
            center, major_axis, ..
        } => {
            let r = major_axis.length();
            for s in [-1.0, 1.0] {
                b.add([center.x + s * r, center.y + s * r, center.z + s * r]);
            }
        }
        CadKind::Spline { control_points, .. } => {
            for p in control_points {
                b.add(p3(*p));
            }
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            ..
        } => {
            for v in vertices {
                b.add(p3(from_ocs(Point3::new(v.x, v.y, *elevation), *normal)));
            }
        }
        CadKind::Polyline3d { points, .. } => {
            for p in points {
                b.add(p3(*p));
            }
        }
        CadKind::PolyfaceMesh { vertices, .. } => {
            for p in vertices {
                b.add(p3(*p));
            }
        }
        CadKind::Point(p) => b.add(p3(*p)),
        CadKind::Insert {
            block,
            position,
            scale,
            rotation,
            normal,
        } => {
            let inner = block_extents(db, *block, cache);
            if !inner.is_empty() {
                let base = db.blocks[*block].base;
                let (s, c) = rotation.sin_cos();
                for k in 0..8 {
                    let corner = [
                        if k & 1 == 0 {
                            inner.min[0]
                        } else {
                            inner.max[0]
                        },
                        if k & 2 == 0 {
                            inner.min[1]
                        } else {
                            inner.max[1]
                        },
                        if k & 4 == 0 {
                            inner.min[2]
                        } else {
                            inner.max[2]
                        },
                    ];
                    let x = (corner[0] - base.x) * scale[0];
                    let y = (corner[1] - base.y) * scale[1];
                    let z = (corner[2] - base.z) * scale[2];
                    let q = Point3::new(
                        position.x + x * c - y * s,
                        position.y + x * s + y * c,
                        position.z + z,
                    );
                    b.add(p3(from_ocs(q, *normal)));
                }
            }
        }
    }
    b
}

// ---------------------------------------------------------------------------------------
// Objects.

/// An encoded object.
#[derive(Debug)]
struct Rec {
    handle: u64,
    type_code: u16,
    bytes: Vec<u8>,
}

fn rec(handle: u64, type_code: u16, s: Streams) -> Rec {
    Rec {
        handle,
        type_code,
        bytes: s.finish(),
    }
}

/// A non-entity object: the common data and handles (owner and reactors, no extension
/// dictionary).
fn object(p: &Plan, type_code: u16, handle: u64, owner: u64, reactors: &[u64]) -> Streams {
    object_with_eed(p, type_code, handle, owner, reactors, &[])
}

/// A non-entity object carrying extended data.
fn object_with_eed(
    p: &Plan,
    type_code: u16,
    handle: u64,
    owner: u64,
    reactors: &[u64],
    eed: &[(u64, &[u8])],
) -> Streams {
    let mut s = Streams::object_with_eed(p.ver, type_code, handle, eed);
    s.d.blu(reactors.len());
    s.d.bit(true);
    if at_least(p.ver, CadVersion::R2013) {
        s.d.bit(false);
    }
    s.hd(4, owner);
    for &r in reactors {
        s.hd(4, r);
    }
    s
}

/// A symbol table record: the common object data, the name and the xref field. Since
/// release 2007 the record carries neither the flag-64 bit (readers take it as always
/// set) nor the xref-dependent bit, only the xref index plus one (0: not from an xref).
fn record(p: &Plan, type_code: u16, handle: u64, owner: u64, name: &str) -> Streams {
    record_with_eed(p, type_code, handle, owner, name, &[])
}

/// A symbol table record carrying extended data.
fn record_with_eed(
    p: &Plan,
    type_code: u16,
    handle: u64,
    owner: u64,
    name: &str,
    eed: &[(u64, &[u8])],
) -> Streams {
    let mut s = object_with_eed(p, type_code, handle, owner, &[], eed);
    s.tv(name);
    s.d.bs(0);
    s
}

/// A symbol table: its entries (soft owner).
fn table(p: &Plan, type_code: u16, handle: u64, entries: &[u64]) -> Streams {
    let mut s = object(p, type_code, handle, 0, &[]);
    s.d.blu(entries.len());
    for &e in entries {
        s.hd(2, e);
    }
    s
}

/// A dictionary of named entries (soft owner), with a default entry for the
/// dictionary-with-default class.
fn dictionary(
    p: &Plan,
    handle: u64,
    owner: u64,
    entries: &[(&str, u64)],
    default: Option<u64>,
) -> Rec {
    let code = if default.is_some() {
        ty::DICTIONARYWDFLT
    } else {
        ty::DICTIONARY
    };
    let reactors: &[u64] = if owner == 0 { &[] } else { &[owner] };
    // the CAD engine writes a dictionary's entries in its key order
    let names: Vec<&str> = entries.iter().map(|e| e.0).collect();
    let entries: Vec<(&str, u64)> = cw_drawing::image::dictionary_order(&names)
        .into_iter()
        .map(|i| entries[i])
        .collect();
    let mut s = object(p, code, handle, owner, reactors);
    s.d.blu(entries.len());
    s.d.bs(1);
    s.d.rc(0);
    for (name, _) in &entries {
        s.tv(name);
    }
    for (_, h) in &entries {
        s.hd(2, *h);
    }
    if let Some(d) = default {
        s.hd(5, d);
    }
    rec(handle, code, s)
}

/// The index of a line weight (hundredths of a millimetre, or −1 ByLayer, −2 ByBlock, −3
/// the default) in the DWG line weight table; a non-standard weight takes the nearest.
fn lineweight_index(w: i16) -> u8 {
    const WEIGHTS: [i16; 24] = [
        0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53, 60, 70, 80, 90, 100, 106, 120, 140, 158,
        200, 211,
    ];
    match w {
        -1 => 29,
        -2 => 30,
        i16::MIN..=-3 => 31,
        _ => WEIGHTS
            .iter()
            .enumerate()
            .min_by_key(|(_, v)| (i32::from(**v) - i32::from(w)).abs())
            .map_or(31, |(i, _)| i as u8),
    }
}

/// The raster-image objects: the image dictionary (one entry per definition), the
/// definitions with their reactors and the raster variables. Each placed image writes its
/// own definition reactor.
fn image_objects(p: &Plan, out: &mut Vec<Rec>) {
    let names = p.db.image_names();
    let entries: Vec<(&str, u64)> = cw_drawing::image::dictionary_order(&names)
        .into_iter()
        .map(|i| (names[i].as_str(), p.image_defs[i]))
        .collect();
    out.push(dictionary(p, p.image_dict, p.nod, &entries, None));
    // The reactors of each definition: those of the images that show it.
    let mut reactors: Vec<Vec<u64>> = vec![vec![p.image_dict]; p.db.images.len()];
    let placed =
        p.db.entities
            .iter()
            .zip(&p.model_ents)
            .chain(
                p.db.blocks
                    .iter()
                    .zip(&p.block_ents)
                    .flat_map(|(b, hs)| b.entities.iter().zip(hs)),
            )
            .chain(
                p.db.layouts
                    .iter()
                    .zip(&p.layout_ents)
                    .flat_map(|(l, hs)| l.entities.iter().zip(hs)),
            );
    for (e, h) in placed {
        if let CadKind::Image { definition, .. } = e.kind {
            reactors[definition].push(h.subs[0]);
        }
    }
    for ((def, &h), r) in p.db.images.iter().zip(&p.image_defs).zip(&reactors) {
        let mut s = object(p, ty::IMAGEDEF, h, p.image_dict, r);
        s.d.bl(0); // class version
        s.d.rd2(def.size[0], def.size[1]);
        s.tv(&def.file_name);
        s.d.bit(true); // loaded
        s.d.rc(0); // no resolution unit
        s.d.rd2(1.0, 1.0); // pixel size
        out.push(rec(h, ty::IMAGEDEF, s));
    }
    let mut s = object(p, ty::RASTERVARIABLES, p.raster_vars, p.nod, &[p.nod]);
    s.d.bl(0); // class version
    s.d.bs(1); // image frame shown
    s.d.bs(1); // high display quality
    s.d.bs(0); // no units
    out.push(rec(p.raster_vars, ty::RASTERVARIABLES, s));
}

fn emit_objects(p: &Plan) -> Vec<Rec> {
    let mut out = Vec::new();
    let db = p.db;

    // Symbol tables.
    let user_blocks: Vec<u64> = p
        .layout_blocks
        .iter()
        .filter(|b| b.record != p.ps.record)
        .chain(&p.blocks)
        .map(|b| b.record)
        .collect();
    let mut s = table(p, ty::BLOCK_CONTROL, p.block_control, &user_blocks);
    s.hd(3, p.ms.record);
    s.hd(3, p.ps.record);
    out.push(rec(p.block_control, ty::BLOCK_CONTROL, s));
    out.push(rec(
        p.layer_control,
        ty::LAYER_CONTROL,
        table(p, ty::LAYER_CONTROL, p.layer_control, &p.layers),
    ));
    out.push(rec(
        p.style_control,
        ty::STYLE_CONTROL,
        table(
            p,
            ty::STYLE_CONTROL,
            p.style_control,
            &[p.style, p.style_annotative],
        ),
    ));
    let mut lts = vec![p.ltype_continuous];
    lts.extend(p.ltype_extra.iter().map(|(_, h)| *h));
    let mut s = table(p, ty::LTYPE_CONTROL, p.ltype_control, &lts);
    s.hd(3, p.ltype_byblock);
    s.hd(3, p.ltype_bylayer);
    out.push(rec(p.ltype_control, ty::LTYPE_CONTROL, s));
    out.push(rec(
        p.view_control,
        ty::VIEW_CONTROL,
        table(p, ty::VIEW_CONTROL, p.view_control, &[]),
    ));
    out.push(rec(
        p.ucs_control,
        ty::UCS_CONTROL,
        table(p, ty::UCS_CONTROL, p.ucs_control, &[]),
    ));
    out.push(rec(
        p.vport_control,
        ty::VPORT_CONTROL,
        table(p, ty::VPORT_CONTROL, p.vport_control, &[p.vport]),
    ));
    let appids: Vec<u64> = [
        p.appid,
        p.appid_annotative,
        p.appid_mleaderver,
        p.appid_spline_data,
        p.appid_spline_data2,
    ]
    .into_iter()
    .filter(|&h| h != 0)
    .collect();
    out.push(rec(
        p.appid_control,
        ty::APPID_CONTROL,
        table(p, ty::APPID_CONTROL, p.appid_control, &appids),
    ));
    let mut s = object(p, ty::DIMSTYLE_CONTROL, p.dimstyle_control, 0, &[]);
    s.d.bl(2);
    // The count of further (unused) handles of releases 2000 and later.
    s.d.rc(0);
    s.hd(2, p.dimstyle);
    s.hd(2, p.dimstyle_annotative);
    out.push(rec(p.dimstyle_control, ty::DIMSTYLE_CONTROL, s));

    // Linetypes.
    let ltype = |out: &mut Vec<Rec>, h: u64, name: &str, desc: &str| {
        let mut s = record(p, ty::LTYPE, h, p.ltype_control, name);
        s.tv(desc);
        s.d.bd(0.0);
        s.d.rc(b'A');
        s.d.rc(0);
        s.hd(5, 0);
        out.push(rec(h, ty::LTYPE, s));
    };
    ltype(&mut out, p.ltype_byblock, "ByBlock", "");
    ltype(&mut out, p.ltype_bylayer, "ByLayer", "");
    ltype(&mut out, p.ltype_continuous, "Continuous", "Solid line");
    for (name, h) in &p.ltype_extra {
        match p.db.linetype_def(name) {
            Some(def) => {
                let mut s = record(p, ty::LTYPE, *h, p.ltype_control, name);
                s.tv(&def.description);
                s.d.bd(def.pattern.iter().map(|d| d.abs()).sum());
                s.d.rc(b'A');
                s.d.rc(u8::try_from(def.pattern.len()).unwrap_or(u8::MAX));
                for d in def.pattern.iter().take(255) {
                    s.d.bd(*d); // dash length
                    s.d.bs(0); // complex shape code
                    s.d.rd(0.0); // x offset
                    s.d.rd(0.0); // y offset
                    s.d.bd(1.0); // scale
                    s.d.bd(0.0); // rotation
                    s.d.bs(0); // shape flag
                }
                // No segment carries text, so the string area is empty (release 2007 and
                // later keep strings in the string stream).
                s.hd(5, 0);
                for _ in def.pattern.iter().take(255) {
                    s.hd(5, 0); // shape file
                }
                out.push(rec(*h, ty::LTYPE, s));
            }
            None => ltype(&mut out, *h, name, ""),
        }
    }

    // Layers.
    for (layer, &h) in db.layers.iter().zip(&p.layers) {
        let mut s = record(p, ty::LAYER, h, p.layer_control, &layer.name);
        let mut flags = i32::from(lineweight_index(layer.line_weight)) << 5;
        if layer.frozen {
            flags |= 1;
        }
        if !layer.on {
            flags |= 2;
        }
        if layer.plot {
            flags |= 16;
        }
        s.d.bs(flags as i16);
        s.d.cmc(match layer.true_color {
            Some(rgb) => true_color(rgb),
            None => index_color(layer.color),
        });
        s.hd(5, 0);
        s.hd(5, p.plotstyle_normal);
        s.hd(5, 0);
        s.hd(5, p.ltype(&layer.linetype));
        s.hd(5, 0);
        out.push(rec(h, ty::LAYER, s));
    }

    // Text style, application, dimension style, viewport.
    let metric = p.metric();
    let marked = annotative_eed();
    for (h, name, annotative) in [
        (p.style, "Standard", false),
        (p.style_annotative, "Annotative", true),
    ] {
        let eed: &[(u64, &[u8])] = if annotative {
            &[(p.appid_annotative, &marked)]
        } else {
            &[]
        };
        let mut s = record_with_eed(p, ty::STYLE, h, p.style_control, name, eed);
        s.d.bit(false);
        s.d.bit(false);
        s.d.bd(0.0);
        s.d.bd(1.0);
        s.d.bd(0.0);
        s.d.rc(0);
        s.d.bd(if metric { 2.5 } else { 0.2 });
        s.tv(&p.db.text_font);
        s.tv("");
        s.hd(5, 0);
        out.push(rec(h, ty::STYLE, s));
    }

    for (h, name) in [
        (p.appid, "ACAD"),
        (p.appid_annotative, "AcadAnnotative"),
        (p.appid_mleaderver, "ACAD_MLEADERVER"),
        (p.appid_spline_data, "ACAD_SPLINE_DATA"),
        (p.appid_spline_data2, "ACAD_SPLINE_DATA2"),
    ] {
        if h != 0 {
            let mut s = record(p, ty::APPID, h, p.appid_control, name);
            s.d.rc(0);
            s.hd(5, 0);
            out.push(rec(h, ty::APPID, s));
        }
    }

    out.push(dimstyle_record(p, false));
    out.push(dimstyle_record(p, true));
    out.push(vport_record(p));

    // Dictionaries.
    let mut named: Vec<(&str, u64)> = vec![
        ("ACAD_COLOR", p.color_dict),
        ("ACAD_DETAILVIEWSTYLE", p.detailviewstyle_dict),
        ("ACAD_GROUP", p.group_dict),
        ("ACAD_LAYOUT", p.layout_dict),
        ("ACAD_MATERIAL", p.material_dict),
        ("ACAD_MLEADERSTYLE", p.mleaderstyle_dict),
        ("ACAD_MLINESTYLE", p.mlinestyle_dict),
        ("ACAD_PLOTSETTINGS", p.plotsettings_dict),
        ("ACAD_PLOTSTYLENAME", p.plotstyle_dict),
        ("ACAD_SCALELIST", p.scalelist_dict),
        ("ACAD_SECTIONVIEWSTYLE", p.sectionviewstyle_dict),
        ("ACAD_TABLESTYLE", p.tablestyle_dict),
        ("ACAD_VISUALSTYLE", p.visualstyle_dict),
        ("AcDbVariableDictionary", p.variable_dict),
    ];
    if p.image_dict != 0 {
        named.push(("ACAD_IMAGE_DICT", p.image_dict));
        named.push(("ACAD_IMAGE_VARS", p.raster_vars));
    }
    named.sort_by_key(|(n, _)| *n);
    out.push(dictionary(p, p.nod, 0, &named, None));
    if p.image_dict != 0 {
        image_objects(p, &mut out);
    }
    for h in [p.color_dict, p.group_dict, p.plotsettings_dict] {
        out.push(dictionary(p, h, p.nod, &[], None));
    }
    let materials: Vec<(&str, u64)> = DEFAULT_MATERIALS
        .iter()
        .copied()
        .zip(p.materials.iter().copied())
        .collect();
    out.push(dictionary(p, p.material_dict, p.nod, &materials, None));
    let mut styles: Vec<(&str, u64)> = DEFAULT_VISUAL_STYLES
        .iter()
        .map(|v| v.name)
        .zip(p.visual_styles.iter().copied())
        .collect();
    styles.sort_by_key(|(n, _)| *n);
    out.push(dictionary(p, p.visualstyle_dict, p.nod, &styles, None));
    let scale_keys: Vec<String> = (0..default_scales(p.metric()).len())
        .map(|i| format!("A{i}"))
        .collect();
    let scales: Vec<(&str, u64)> = scale_keys
        .iter()
        .map(String::as_str)
        .zip(p.scales.iter().copied())
        .collect();
    out.push(dictionary(p, p.scalelist_dict, p.nod, &scales, None));
    out.push(dictionary(
        p,
        p.tablestyle_dict,
        p.nod,
        &[("Standard", p.tablestyle)],
        None,
    ));
    out.push(dictionary(
        p,
        p.mleaderstyle_dict,
        p.nod,
        &[(STANDARD_MLEADER_STYLE.name, p.mleaderstyle)],
        None,
    ));
    let variable_values = default_variables(p.metric());
    let mut variables: Vec<(&str, u64)> = variable_values
        .iter()
        .map(|v| v.0)
        .zip(p.variables.iter().copied())
        .collect();
    variables.sort_by_key(|(n, _)| *n);
    out.push(dictionary(p, p.variable_dict, p.nod, &variables, None));
    out.push(dictionary(
        p,
        p.layout_dict,
        p.nod,
        &layout_entries(p),
        None,
    ));
    out.push(dictionary(
        p,
        p.mlinestyle_dict,
        p.nod,
        &[("Standard", p.mlinestyle)],
        None,
    ));
    out.push(dictionary(
        p,
        p.plotstyle_dict,
        p.nod,
        &[("Normal", p.plotstyle_normal)],
        Some(p.plotstyle_normal),
    ));
    let s = object(
        p,
        ty::PLACEHOLDER,
        p.plotstyle_normal,
        p.plotstyle_dict,
        &[p.plotstyle_dict],
    );
    out.push(rec(p.plotstyle_normal, ty::PLACEHOLDER, s));
    out.push(mlinestyle_object(p));
    for (&name, &h) in DEFAULT_MATERIALS.iter().zip(&p.materials) {
        out.push(material_object(p, h, name));
    }
    for (v, &h) in DEFAULT_VISUAL_STYLES.iter().zip(&p.visual_styles) {
        out.push(visual_style_object(p, h, v));
    }
    for (sc, &h) in default_scales(p.metric()).iter().zip(&p.scales) {
        let mut s = object(p, ty::SCALE, h, p.scalelist_dict, &[p.scalelist_dict]);
        s.d.bs(0);
        s.tv(sc.name);
        s.d.bd(sc.paper_units);
        s.d.bd(sc.drawing_units);
        s.d.bit(sc.unit_scale);
        out.push(rec(h, ty::SCALE, s));
    }
    for (&(_, value), &h) in variable_values.iter().zip(&p.variables) {
        let mut s = object(p, ty::DICTIONARYVAR, h, p.variable_dict, &[p.variable_dict]);
        s.d.rc(0);
        s.tv(value);
        out.push(rec(h, ty::DICTIONARYVAR, s));
    }
    out.push(table_style_object(p));
    out.push(mleader_style_object(p));
    let view_name = section_view_style(p.metric()).name;
    out.push(dictionary(
        p,
        p.detailviewstyle_dict,
        p.nod,
        &[(view_name, p.detailviewstyle)],
        None,
    ));
    out.push(detail_view_style_object(p));
    out.push(dictionary(
        p,
        p.sectionviewstyle_dict,
        p.nod,
        &[(view_name, p.sectionviewstyle)],
        None,
    ));
    out.push(section_view_style_object(p));

    // Model space, paper space and their layouts.
    out.extend(block_records(
        p,
        &p.ms,
        "*Model_Space",
        Point3::ORIGIN,
        &p.model_ents,
        &[],
        2,
    ));
    out.push(layout_object(
        p,
        &LayoutSpec {
            handle: p.ms.layout,
            block: p.ms.record,
            name: "Model",
            tab: 0,
            model: true,
            paper: None,
            extents: p.extents,
        },
    ));
    for (e, h) in db.entities.iter().zip(&p.model_ents) {
        emit_entity(p, &mut out, e, h, Space::Model);
    }
    if db.layouts.is_empty() {
        out.extend(block_records(
            p,
            &p.ps,
            "*Paper_Space",
            Point3::ORIGIN,
            &[],
            &[],
            1,
        ));
        out.push(layout_object(
            p,
            &LayoutSpec {
                handle: p.ps.layout,
                block: p.ps.record,
                name: "Layout1",
                tab: 1,
                model: false,
                paper: None,
                extents: Bbox::EMPTY,
            },
        ));
    }
    // The active layout holds the paper-space block; the others are numbered paper-space
    // blocks in tab order.
    let mut numbered = 0;
    for (i, l) in db.layouts.iter().enumerate() {
        let bh = p.layout_blocks[i];
        let active = i == db.active_layout;
        let block_name = if active {
            "*Paper_Space".to_string()
        } else {
            numbered += 1;
            format!("*Paper_Space{}", numbered - 1)
        };
        let ents = &p.layout_ents[i];
        out.extend(block_records(
            p,
            &bh,
            &block_name,
            Point3::ORIGIN,
            ents,
            &[],
            if active { 1 } else { 0 },
        ));
        let mut cache: Vec<Option<Bbox>> = vec![None; db.blocks.len()];
        let mut extents = Bbox::EMPTY;
        for e in &l.entities {
            extents.add_box(&entity_extents(db, e, &mut cache));
        }
        out.push(layout_object(
            p,
            &LayoutSpec {
                handle: bh.layout,
                block: bh.record,
                name: &l.name,
                tab: i32::try_from(i + 1).unwrap_or(i32::MAX),
                model: false,
                paper: Some(l.paper),
                extents,
            },
        ));
        let space = if active {
            Space::Paper(bh.record)
        } else {
            Space::Block(bh.record)
        };
        for (e, h) in l.entities.iter().zip(ents) {
            emit_entity(p, &mut out, e, h, space);
        }
    }

    // Block definitions.
    for (i, b) in db.blocks.iter().enumerate() {
        let bh = p.blocks[i];
        out.extend(block_records(
            p,
            &bh,
            &b.name,
            b.base,
            &p.block_ents[i],
            &p.inserts[i],
            0,
        ));
        for (e, h) in b.entities.iter().zip(&p.block_ents[i]) {
            emit_entity(p, &mut out, e, h, Space::Block(bh.record));
        }
    }
    out
}

/// A block's record and its BLOCK and ENDBLK entities. `mode` is the entity mode of the
/// BLOCK and ENDBLK entities: 2 in model space, 1 in paper space, 0 (owned by the record)
/// in a block definition.
fn block_records(
    p: &Plan,
    bh: &BlockH,
    name: &str,
    base: Point3,
    ents: &[EntH],
    inserts: &[u64],
    mode: u8,
) -> Vec<Rec> {
    let mut s = record(p, ty::BLOCK_HEADER, bh.record, p.block_control, name);
    s.d.bit(false); // anonymous
    s.d.bit(false); // has attribute definitions
    s.d.bit(false); // is an xref
    s.d.bit(false); // overlaid xref
    s.d.bit(false); // loaded xref
    s.d.blu(ents.len());
    s.d.bd3(p3(base));
    s.tv("");
    for _ in inserts {
        s.d.rc(1);
    }
    s.d.rc(0);
    s.tv("");
    s.d.bl(0);
    s.d.bs(0);
    s.d.bit(true);
    s.d.rc(0);
    s.hd(5, 0);
    s.hd(3, bh.begin);
    for e in ents {
        s.hd(3, e.main);
    }
    s.hd(3, bh.end);
    for &i in inserts {
        s.hd(4, i);
    }
    s.hd(5, bh.layout);
    let mut out = vec![rec(bh.record, ty::BLOCK_HEADER, s)];
    let owner = if mode == 0 { bh.record } else { 0 };
    let layer0 = p.layers[0];
    let mut s = entity(
        p,
        ty::BLOCK,
        bh.begin,
        mode,
        owner,
        layer0,
        CadColor::ByLayer,
        false,
        EntStyle::BY_LAYER,
    );
    s.tv(name);
    out.push(rec(bh.begin, ty::BLOCK, s));
    let s = entity(
        p,
        ty::ENDBLK,
        bh.end,
        mode,
        owner,
        layer0,
        CadColor::ByLayer,
        false,
        EntStyle::BY_LAYER,
    );
    out.push(rec(bh.end, ty::ENDBLK, s));
    out
}

/// An entity's linetype (its handle, `None` for ByLayer), linetype scale and line weight
/// index.
#[derive(Clone, Copy, Debug)]
struct EntStyle {
    ltype: Option<u64>,
    ltscale: f64,
    lweight: u8,
}

impl EntStyle {
    /// Linetype and line weight ByLayer, scale 1.
    const BY_LAYER: Self = Self {
        ltype: None,
        ltscale: 1.0,
        lweight: 29,
    };

    fn of(p: &Plan, e: &CadEntity) -> Self {
        Self {
            ltype: e.linetype.as_deref().and_then(|n| {
                if n.eq_ignore_ascii_case("ByLayer") {
                    None
                } else {
                    Some(p.ltype(n))
                }
            }),
            ltscale: e.linetype_scale,
            lweight: e.line_weight.map_or(29, lineweight_index),
        }
    }
}

/// The common entity data and handles: entity mode (0 owned, 1 paper space, 2 model
/// space), colour, linetype, invisibility, line weight, layer.
#[allow(clippy::too_many_arguments)]
fn entity(
    p: &Plan,
    type_code: u16,
    handle: u64,
    mode: u8,
    owner: u64,
    layer: u64,
    color: CadColor,
    invisible: bool,
    style: EntStyle,
) -> Streams {
    entity_with_eed(
        p,
        type_code,
        handle,
        mode,
        owner,
        layer,
        color,
        invisible,
        style,
        &[],
    )
}

/// The common entity data and handles, after extended data.
#[allow(clippy::too_many_arguments)]
fn entity_with_eed(
    p: &Plan,
    type_code: u16,
    handle: u64,
    mode: u8,
    owner: u64,
    layer: u64,
    color: CadColor,
    invisible: bool,
    style: EntStyle,
    eed: &[(u64, &[u8])],
) -> Streams {
    let mut s = Streams::object_with_eed(p.ver, type_code, handle, eed);
    s.d.bit(false); // no graphics
    s.d.bb(mode);
    s.d.bl(0); // reactors
    s.d.bit(true); // no extension dictionary
    if at_least(p.ver, CadVersion::R2013) {
        s.d.bit(false);
    }
    s.d.enc(color);
    s.d.bd(style.ltscale);
    // Linetype: 0 ByLayer, 1 ByBlock, 2 Continuous, 3 by handle.
    let lt_flags = match style.ltype {
        None => 0,
        Some(h) if h == p.ltype_byblock => 1,
        Some(h) if h == p.ltype_continuous => 2,
        Some(_) => 3,
    };
    s.d.bb(lt_flags);
    s.d.bb(0); // plot style ByLayer
    s.d.bb(0); // material ByLayer
    s.d.rc(0); // shadows
    if at_least(p.ver, CadVersion::R2010) {
        s.d.bit(false);
        s.d.bit(false);
        s.d.bit(false);
    }
    s.d.bs(i16::from(invisible));
    s.d.rc(style.lweight);
    if mode == 0 {
        s.hd(4, owner);
    }
    s.hd(5, layer);
    if let (3, Some(lt)) = (lt_flags, style.ltype) {
        s.hd(5, lt);
    }
    s
}
/// A spline as its own data describes it.
struct SplineData<'a> {
    degree: u32,
    knots: &'a [f64],
    control_points: &'a [Point3],
    weights: &'a [f64],
    rational: bool,
    knot_tolerance: f64,
    closed: bool,
    periodic: bool,
    ends_match: bool,
    fit: Option<&'a SplineFit>,
    /// The control hull shown (in the flag word from release 2013).
    hull: bool,
}

/// A spline as the reference writer prepares it for a release before 2013: a periodic
/// curve made clamped (fit points it keeps then report custom parameterization), and the
/// extended data saying what such a release cannot: `ACAD_SPLINE_DATA` with 100 (no fit
/// data), 101 (control hull shown) and 102 (parameterization), and `ACAD_SPLINE_DATA2`
/// with 103 (periodic) and 104 (parameterization).
///
/// With fit data and no knot repeated twice to the degree times: chord parameterized
/// points get both lists only when periodic; others get the first, and the second when
/// periodic. With such a knot both lists, the first saying custom. Without fit data only
/// a periodic curve gets both, saying no fit data and custom.
struct LegacySpline {
    knots: Vec<f64>,
    control_points: Vec<Point3>,
    weights: Vec<f64>,
    knot_tolerance: f64,
    periodic: bool,
    /// Whether the curve written is closed, and whether its first derivatives at its ends
    /// agree (which sets the periodic bit before release 2013).
    closed: bool,
    ends_match: bool,
    fit: Option<SplineFit>,
    data: Option<[i16; 3]>,
    data2: Option<[i16; 2]>,
}

/// The preparation of a spline entity for a release before 2013, or `None` for any
/// other entity.
fn legacy_spline(kind: &CadKind) -> Option<LegacySpline> {
    let CadKind::Spline {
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
    } = kind
    else {
        return None;
    };
    let fit = fit.as_ref().filter(|f| !f.points.is_empty());
    let kp = fit.map_or(15, |f| f.parameterization);
    let mut out = LegacySpline {
        knots: knots.clone(),
        control_points: control_points.clone(),
        weights: weights.clone(),
        knot_tolerance: *knot_tolerance,
        periodic: *periodic,
        closed: false,
        ends_match: false,
        fit: fit.cloned(),
        data: None,
        data2: None,
    };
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
    // The closure is that of the curve written: a periodic one is first made clamped.
    (out.closed, out.ends_match) = super::dxf_spline::written_closure(&curve);
    if *periodic {
        let clamped = make_non_periodic(&curve);
        (out.closed, out.ends_match) = super::dxf_spline::written_closure(&clamped);
        out.knots = clamped.knots.clone();
        out.control_points = (0..clamped.stored.len())
            .map(|i| {
                let q = clamped.control_point(i);
                Point3::new(q[0], q[1], q[2])
            })
            .collect();
        out.weights = clamped.weights.clone();
        out.knot_tolerance = clamped.knot_tolerance;
        out.periodic = false;
        if let Some(f) = &mut out.fit {
            f.parameterization = 15;
        }
    }
    let hull = i16::from(*control_hull);
    let per = i16::from(*periodic);
    // The parameterization as the lists carry it (all four values fit a short).
    let kp16 = kp as i16;
    if fit.is_some() {
        let kinked = has_repeated_knot(&out.knots, out.knot_tolerance, *degree as usize, 2);
        if kinked {
            out.data = Some([0, hull, 15]);
            out.data2 = Some([per, kp16]);
        } else {
            if kp != 0 || *periodic {
                out.data = Some([0, hull, kp16]);
            }
            if *periodic {
                out.data2 = Some([per, kp16]);
            }
        }
    } else if *periodic {
        out.data = Some([1, hull, 15]);
        out.data2 = Some([per, 15]);
    }
    Some(out)
}

/// Extended data items of 16-bit integers.
fn short_items(keys_values: &[i16]) -> Vec<u8> {
    let mut b = Vec::with_capacity(keys_values.len() * 3);
    for &v in keys_values {
        b.push(70);
        b.extend_from_slice(&v.to_le_bytes());
    }
    b
}

/// A spline's own data, after the common entity data, as the reference writer puts it.
///
/// From release 2013 it opens with 1, a flag word (fit points kept 1, periodic 4, written
/// by its fit data 8) and the fit points' parameterization (15, custom, without any). The
/// spline is written by its fit data when it keeps fit points, has no knot repeated from
/// twice to its degree times, and its fit points are parameterized as release 2013 and
/// later can say (anything but custom) or, before that, by chord: then come (before
/// release 2013 after 2) its degree, fit tolerance, start and end tangents, and fit points.
/// Otherwise come (before release 2013 after 1) its degree, its rational, closed and
/// periodic bits, its knot tolerance and the control-point tolerance (1e-10), and its
/// knots and control points, each point followed by its weight when rational; a periodic
/// curve in the compact form it is kept in. From release 2013 both periodic marks are the
/// curve's stored flag; before it the periodic bit is also set for a closed curve whose
/// ends meet smoothly.
fn spline_data(d: &mut BitWriter, ver: CadVersion, s: &SplineData) {
    let r2013 = at_least(ver, CadVersion::R2013);
    let fit = s.fit.filter(|f| !f.points.is_empty());
    let parameterization = fit.map_or(15, |f| f.parameterization);
    let kinked = has_repeated_knot(s.knots, s.knot_tolerance, s.degree as usize, 2);
    let by_fit = fit.is_some()
        && !kinked
        && if r2013 {
            parameterization != 15
        } else {
            parameterization == 0
        };
    if r2013 {
        d.bl(1);
        d.bl(i32::from(fit.is_some())
            | i32::from(s.hull) << 1
            | i32::from(s.periodic) << 2
            | i32::from(by_fit) << 3);
        d.bl(parameterization);
    }
    if let (true, Some(f)) = (by_fit, fit) {
        if !r2013 {
            d.bl(2);
        }
        d.bl(s.degree as i32);
        d.bd(f.tolerance);
        d.bd3(v3(f.start_tangent));
        d.bd3(v3(f.end_tangent));
        d.blu(f.points.len());
        for q in &f.points {
            d.bd3(p3(*q));
        }
        return;
    }
    if !r2013 {
        d.bl(1);
    }
    d.bl(s.degree as i32);
    let rational = s.rational;
    d.bit(rational);
    d.bit(s.closed);
    d.bit(s.periodic || (s.ends_match && !r2013));
    d.bd(s.knot_tolerance);
    d.bd(1e-10); // control-point tolerance
    d.blu(s.knots.len());
    d.blu(s.control_points.len());
    d.bit(rational);
    for &k in s.knots {
        d.bd(k);
    }
    for (i, c) in s.control_points.iter().enumerate() {
        d.bd3(p3(*c));
        if rational {
            d.bd(s.weights[i]);
        }
    }
}

fn emit_entity(p: &Plan, out: &mut Vec<Rec>, e: &CadEntity, h: &EntH, space: Space) {
    let (mode, owner) = match space {
        Space::Model => (2, 0),
        Space::Paper(r) => (1, r),
        Space::Block(r) => (0, r),
    };
    let layer = p.layers[e.layer];
    let style = EntStyle::of(p, e);
    let begin = |code: u16| {
        entity(
            p,
            code,
            h.main,
            mode,
            owner,
            layer,
            e.color,
            e.invisible,
            style,
        )
    };
    // A sub-entity of a polyline: owned by it, on its layer, in its colour and style.
    let sub =
        |code: u16, handle: u64| entity(p, code, handle, 0, h.main, layer, e.color, false, style);
    match &e.kind {
        CadKind::Text {
            position,
            height,
            rotation,
            text,
            halign,
            align,
        } => {
            let mut s = begin(ty::TEXT);
            // Data flags: a set bit leaves the value out (at its default).
            let mut flags = 0x04 | 0x10 | 0x20 | 0x80; // oblique, width, generation, vertical
            if position.z == 0.0 {
                flags |= 0x01;
            }
            if *halign == 0 {
                flags |= 0x02 | 0x40;
            }
            if *rotation == 0.0 {
                flags |= 0x08;
            }
            s.d.rc(flags);
            if flags & 0x01 == 0 {
                s.d.rd(position.z);
            }
            s.d.rd2(position.x, position.y);
            if flags & 0x02 == 0 {
                s.d.dd(align.x, position.x);
                s.d.dd(align.y, position.y);
            }
            s.d.be([0.0, 0.0, 1.0]);
            s.d.bt(0.0);
            if flags & 0x08 == 0 {
                s.d.rd(*rotation);
            }
            s.d.rd(*height);
            s.tv(text);
            if flags & 0x40 == 0 {
                s.d.bs(*halign);
            }
            s.hd(5, p.style);
            out.push(rec(h.main, ty::TEXT, s));
        }
        CadKind::Solid { corners } => {
            let mut s = begin(ty::SOLID);
            s.d.bt(0.0);
            s.d.bd(corners[0].z);
            for c in corners {
                s.d.rd2(c.x, c.y);
            }
            s.d.be([0.0, 0.0, 1.0]);
            out.push(rec(h.main, ty::SOLID, s));
        }
        CadKind::Image {
            definition,
            origin,
            u,
            v,
        } => {
            let size = p.db.images[*definition].size;
            let transparent = p.db.images[*definition].transparent;
            let mut s = begin(ty::IMAGE);
            s.d.bl(0); // class version
            s.d.bd3(p3(*origin));
            s.d.bd3(v3(*u));
            s.d.bd3(v3(*v));
            s.d.rd2(size[0], size[1]);
            // shown, shown unaligned, clipped, and transparency on when the image asks
            s.d.bs(if transparent { 15 } else { 7 });
            s.d.bit(false); // clipping off
            s.d.rc(50); // brightness
            s.d.rc(50); // contrast
            s.d.rc(0); // fade
            if at_least(p.ver, CadVersion::R2010) {
                s.d.bit(false); // clip mode: outside
            }
            s.d.bs(1); // rectangular boundary
            s.d.rd2(-0.5, -0.5);
            s.d.rd2(size[0] - 0.5, size[1] - 0.5);
            s.hd(5, p.image_defs[*definition]);
            s.hd(3, h.subs[0]);
            out.push(rec(h.main, ty::IMAGE, s));
            // The reactor that ties the image to its definition.
            let mut r = object(p, ty::IMAGEDEF_REACTOR, h.subs[0], h.main, &[]);
            r.d.bl(2);
            out.push(rec(h.subs[0], ty::IMAGEDEF_REACTOR, r));
        }
        CadKind::Line { start, end } => {
            let mut s = begin(ty::LINE);
            let flat = start.z == 0.0 && end.z == 0.0;
            s.d.bit(flat);
            s.d.rd(start.x);
            s.d.dd(end.x, start.x);
            s.d.rd(start.y);
            s.d.dd(end.y, start.y);
            if !flat {
                s.d.rd(start.z);
                s.d.dd(end.z, start.z);
            }
            s.d.bt(0.0);
            s.d.be([0.0, 0.0, 1.0]);
            out.push(rec(h.main, ty::LINE, s));
        }
        CadKind::Circle {
            center,
            radius,
            normal,
        } => {
            let mut s = begin(ty::CIRCLE);
            s.d.bd3(p3(*center));
            s.d.bd(*radius);
            s.d.bt(0.0);
            s.d.be(v3(*normal));
            out.push(rec(h.main, ty::CIRCLE, s));
        }
        CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal,
        } => {
            let mut s = begin(ty::ARC);
            s.d.bd3(p3(*center));
            s.d.bd(*radius);
            s.d.bt(0.0);
            s.d.be(v3(*normal));
            s.d.bd(*start_angle);
            s.d.bd(*end_angle);
            out.push(rec(h.main, ty::ARC, s));
        }
        CadKind::Ellipse {
            center,
            major_axis,
            normal,
            ratio,
            start,
            end,
        } => {
            let mut s = begin(ty::ELLIPSE);
            s.d.bd3(p3(*center));
            s.d.bd3(v3(*major_axis));
            s.d.bd3(v3(*normal));
            s.d.bd(*ratio);
            s.d.bd(*start);
            s.d.bd(*end);
            out.push(rec(h.main, ty::ELLIPSE, s));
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
            if at_least(p.ver, CadVersion::R2013) {
                // The closed bit is that of the curve itself.
                let (closed, _) = super::dxf_spline::written_closure(&super::dxf::spline_curve(
                    *degree,
                    knots,
                    control_points,
                    weighted_points,
                    weights,
                    *rational,
                    *knot_tolerance,
                    *periodic,
                ));
                let mut s = begin(ty::SPLINE);
                spline_data(
                    &mut s.d,
                    p.ver,
                    &SplineData {
                        degree: *degree,
                        knots,
                        control_points,
                        weights,
                        rational: *rational,
                        knot_tolerance: *knot_tolerance,
                        closed,
                        periodic: *periodic,
                        ends_match: false,
                        fit: fit.as_ref(),
                        hull: *control_hull,
                    },
                );
                out.push(rec(h.main, ty::SPLINE, s));
            } else {
                let l = legacy_spline(&e.kind).expect("a spline");
                let data = l
                    .data
                    .map(|[f, hl, kp]| short_items(&[100, f, 101, hl, 102, kp]));
                let data2 = l.data2.map(|[per, kp]| short_items(&[103, per, 104, kp]));
                let mut eed: Vec<(u64, &[u8])> = Vec::new();
                if let Some(d) = &data {
                    eed.push((p.appid_spline_data, d));
                }
                if let Some(d) = &data2 {
                    eed.push((p.appid_spline_data2, d));
                }
                let mut s = entity_with_eed(
                    p,
                    ty::SPLINE,
                    h.main,
                    mode,
                    owner,
                    layer,
                    e.color,
                    e.invisible,
                    style,
                    &eed,
                );
                spline_data(
                    &mut s.d,
                    p.ver,
                    &SplineData {
                        degree: *degree,
                        knots: &l.knots,
                        control_points: &l.control_points,
                        weights: &l.weights,
                        rational: *rational,
                        knot_tolerance: l.knot_tolerance,
                        closed: l.closed,
                        periodic: l.periodic,
                        ends_match: l.ends_match,
                        fit: l.fit.as_ref(),
                        hull: *control_hull,
                    },
                );
                out.push(rec(h.main, ty::SPLINE, s));
            }
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            closed,
        } => {
            let mut s = begin(ty::LWPOLYLINE);
            let n = v3(*normal);
            let bulges = vertices.iter().any(|v| v.bulge != 0.0);
            let mut flag = 0i16;
            if n != [0.0, 0.0, 1.0] {
                flag |= 1;
            }
            if *elevation != 0.0 {
                flag |= 8;
            }
            if bulges {
                flag |= 16;
            }
            if *closed {
                flag |= 512;
            }
            s.d.bs(flag);
            if flag & 8 != 0 {
                s.d.bd(*elevation);
            }
            if flag & 1 != 0 {
                s.d.bd3(n);
            }
            s.d.blu(vertices.len());
            if bulges {
                s.d.blu(vertices.len());
            }
            if let Some(first) = vertices.first() {
                s.d.rd2(first.x, first.y);
                for w in vertices.windows(2) {
                    s.d.dd(w[1].x, w[0].x);
                    s.d.dd(w[1].y, w[0].y);
                }
            }
            if bulges {
                for v in vertices {
                    s.d.bd(v.bulge);
                }
            }
            out.push(rec(h.main, ty::LWPOLYLINE, s));
        }
        CadKind::Polyline3d { points, closed } => {
            let mut s = begin(ty::POLYLINE_3D);
            s.d.rc(0);
            s.d.rc(u8::from(*closed));
            s.d.blu(h.subs.len());
            for &v in &h.subs {
                s.hd(3, v);
            }
            s.hd(3, h.seqend);
            out.push(rec(h.main, ty::POLYLINE_3D, s));
            for (pt, &vh) in points.iter().zip(&h.subs) {
                let mut s = sub(ty::VERTEX_3D, vh);
                s.d.rc(32);
                s.d.bd3(p3(*pt));
                out.push(rec(vh, ty::VERTEX_3D, s));
            }
            out.push(rec(h.seqend, ty::SEQEND, sub(ty::SEQEND, h.seqend)));
        }
        CadKind::PolyfaceMesh { vertices, faces } => {
            let mut s = begin(ty::POLYLINE_PFACE);
            s.d.bs(vertices.len() as i16);
            s.d.bs(faces.len() as i16);
            s.d.blu(h.subs.len());
            for &v in &h.subs {
                s.hd(4, v);
            }
            s.hd(3, h.seqend);
            out.push(rec(h.main, ty::POLYLINE_PFACE, s));
            let (vh, fh) = h.subs.split_at(vertices.len());
            for (pt, &hh) in vertices.iter().zip(vh) {
                let mut s = sub(ty::VERTEX_PFACE, hh);
                s.d.rc(192);
                s.d.bd3(p3(*pt));
                out.push(rec(hh, ty::VERTEX_PFACE, s));
            }
            for (f, &hh) in faces.iter().zip(fh) {
                let mut s = sub(ty::VERTEX_PFACE_FACE, hh);
                for &i in f {
                    s.d.bs(i as i16);
                }
                out.push(rec(hh, ty::VERTEX_PFACE_FACE, s));
            }
            out.push(rec(h.seqend, ty::SEQEND, sub(ty::SEQEND, h.seqend)));
        }
        CadKind::Point(pt) => {
            let mut s = begin(ty::POINT);
            s.d.bd3(p3(*pt));
            s.d.bt(0.0);
            s.d.be([0.0, 0.0, 1.0]);
            s.d.bd(0.0);
            out.push(rec(h.main, ty::POINT, s));
        }
        CadKind::Insert {
            block,
            position,
            scale,
            rotation,
            normal,
        } => {
            let mut s = begin(ty::INSERT);
            s.d.bd3(p3(*position));
            let [x, y, z] = *scale;
            if x == 1.0 && y == 1.0 && z == 1.0 {
                s.d.bb(3);
            } else if x == 1.0 {
                s.d.bb(1);
                s.d.dd(y, 1.0);
                s.d.dd(z, 1.0);
            } else if x == y && x == z {
                s.d.bb(2);
                s.d.rd(x);
            } else {
                s.d.bb(0);
                s.d.rd(x);
                s.d.dd(y, x);
                s.d.dd(z, x);
            }
            s.d.bd(*rotation);
            s.d.bd3(v3(*normal));
            s.d.bit(false); // no attributes
            s.hd(5, p.blocks[*block].record);
            out.push(rec(h.main, ty::INSERT, s));
        }
    }
}

/// The dimension style values of a metric or an imperial drawing.
struct DimValues {
    asz: f64,
    exo: f64,
    dli: f64,
    exe: f64,
    tad: i16,
    zin: i16,
    txt: f64,
    cen: f64,
    altf: f64,
    gap: f64,
    altd: i16,
    tofl: bool,
    tih: bool,
    dec: i16,
    dsep: i16,
    tolj: i16,
    tzin: i16,
}

fn dim_values(metric: bool) -> DimValues {
    if metric {
        DimValues {
            asz: 2.5,
            exo: 0.625,
            dli: 3.75,
            exe: 1.25,
            tad: 1,
            zin: 8,
            txt: 2.5,
            cen: 2.5,
            altf: 0.039_370_078_740_157_5,
            gap: 0.625,
            altd: 3,
            tofl: true,
            tih: false,
            dec: 2,
            dsep: 44,
            tolj: 0,
            tzin: 8,
        }
    } else {
        DimValues {
            asz: 0.18,
            exo: 0.0625,
            dli: 0.38,
            exe: 0.18,
            tad: 0,
            zin: 0,
            txt: 0.18,
            cen: 0.09,
            altf: 25.4,
            gap: 0.09,
            altd: 2,
            tofl: false,
            tih: true,
            dec: 4,
            dsep: 46,
            tolj: 1,
            tzin: 0,
        }
    }
}

/// The extended data that marks a style annotative: the item "AnnotativeData" and, in
/// braces, two 16-bit integers 1 (the data version and the annotative flag).
fn annotative_eed() -> Vec<u8> {
    let name: Vec<u16> = "AnnotativeData".encode_utf16().collect();
    let mut b = vec![0u8];
    b.extend_from_slice(&(name.len() as u16).to_le_bytes());
    for u in name {
        b.extend_from_slice(&u.to_le_bytes());
    }
    b.extend_from_slice(&[2, 0, 70, 1, 0, 70, 1, 0, 2, 1]);
    b
}

/// A dimension style: "Standard", or its annotative copy.
fn dimstyle_record(p: &Plan, annotative: bool) -> Rec {
    let dv = dim_values(p.metric());
    let v = p.ver;
    let marked = annotative_eed();
    let (h, name, eed): (u64, &str, &[(u64, &[u8])]) = if annotative {
        (
            p.dimstyle_annotative,
            "Annotative",
            &[(p.appid_annotative, &marked)],
        )
    } else {
        (p.dimstyle, "Standard", &[])
    };
    let mut s = record_with_eed(p, ty::DIMSTYLE, h, p.dimstyle_control, name, eed);
    s.tv(""); // DIMPOST
    s.tv(""); // DIMAPOST
    s.d.bd(1.0); // DIMSCALE
    s.d.bd(dv.asz);
    s.d.bd(dv.exo);
    s.d.bd(dv.dli);
    s.d.bd(dv.exe);
    s.d.bd(0.0); // DIMRND
    s.d.bd(0.0); // DIMDLE
    s.d.bd(0.0); // DIMTP
    s.d.bd(0.0); // DIMTM
    s.d.bd(1.0); // DIMFXL
    s.d.bd(std::f64::consts::FRAC_PI_4); // DIMJOGANG
    s.d.bs(0); // DIMTFILL
    s.d.cmc(BY_BLOCK_COLOR); // DIMTFILLCLR
    s.d.bit(false); // DIMTOL
    s.d.bit(false); // DIMLIM
    s.d.bit(dv.tih); // DIMTIH
    s.d.bit(dv.tih); // DIMTOH
    s.d.bit(false); // DIMSE1
    s.d.bit(false); // DIMSE2
    s.d.bs(dv.tad);
    s.d.bs(dv.zin);
    s.d.bs(0); // DIMAZIN
    s.d.bs(0); // DIMARCSYM
    s.d.bd(dv.txt);
    s.d.bd(dv.cen);
    s.d.bd(0.0); // DIMTSZ
    s.d.bd(dv.altf);
    s.d.bd(1.0); // DIMLFAC
    s.d.bd(0.0); // DIMTVP
    s.d.bd(1.0); // DIMTFAC
    s.d.bd(dv.gap);
    s.d.bd(0.0); // DIMALTRND
    s.d.bit(false); // DIMALT
    s.d.bs(dv.altd);
    s.d.bit(dv.tofl);
    s.d.bit(false); // DIMSAH
    s.d.bit(false); // DIMTIX
    s.d.bit(false); // DIMSOXD
    s.d.cmc(BY_BLOCK_COLOR); // DIMCLRD
    s.d.cmc(BY_BLOCK_COLOR); // DIMCLRE
    s.d.cmc(BY_BLOCK_COLOR); // DIMCLRT
    s.d.bs(0); // DIMADEC
    s.d.bs(dv.dec); // DIMDEC
    s.d.bs(dv.dec); // DIMTDEC
    s.d.bs(2); // DIMALTU
    s.d.bs(dv.dec); // DIMALTTD
    s.d.bs(0); // DIMAUNIT
    s.d.bs(0); // DIMFRAC
    s.d.bs(2); // DIMLUNIT
    s.d.bs(dv.dsep);
    s.d.bs(0); // DIMTMOVE
    s.d.bs(0); // DIMJUST
    s.d.bit(false); // DIMSD1
    s.d.bit(false); // DIMSD2
    s.d.bs(dv.tolj);
    s.d.bs(dv.tzin);
    s.d.bs(0); // DIMALTZ
    s.d.bs(0); // DIMALTTZ
    s.d.bit(false); // DIMUPT
    s.d.bs(3); // DIMATFIT
    s.d.bit(false); // DIMFXLON
    if at_least(v, CadVersion::R2010) {
        s.d.bit(false); // DIMTXTDIRECTION
        s.d.bd(100.0); // DIMALTMZF
        s.tv(""); // DIMALTMZS
        s.d.bd(100.0); // DIMMZF
        s.tv(""); // DIMMZS
    }
    s.d.bs(-2); // DIMLWD
    s.d.bs(-2); // DIMLWE
    s.d.bit(false);
    s.hd(5, 0); // xref block
    s.hd(5, p.style); // DIMTXSTY
    for _ in 0..4 {
        s.hd(5, 0); // DIMLDRBLK, DIMBLK, DIMBLK1, DIMBLK2
    }
    for _ in 0..3 {
        s.hd(5, 0); // DIMLTYPE, DIMLTEX1, DIMLTEX2
    }
    rec(h, ty::DIMSTYLE, s)
}

/// The view of the model extents: centre and height.
fn model_view(p: &Plan) -> ([f64; 2], f64) {
    let e = p.extents;
    if e.is_empty() {
        return ([0.0, 0.0], if p.metric() { 297.0 } else { 9.0 });
    }
    let w = e.max[0] - e.min[0];
    let h = e.max[1] - e.min[1];
    let height = (h.max(w / 1.5) * 1.1).max(1e-6);
    (
        [(e.min[0] + e.max[0]) / 2.0, (e.min[1] + e.max[1]) / 2.0],
        height,
    )
}

fn vport_record(p: &Plan) -> Rec {
    let metric = p.metric();
    let (center, height) = model_view(p);
    let grid = if metric { 10.0 } else { 0.5 };
    let mut s = record(p, ty::VPORT, p.vport, p.vport_control, "*Active");
    s.d.bd(height);
    s.d.bd(height * 1.5);
    s.d.rd2(center[0], center[1]);
    s.d.bd3([0.0; 3]);
    s.d.bd3([0.0, 0.0, 1.0]);
    s.d.bd(0.0); // twist
    s.d.bd(50.0); // lens length
    s.d.bd(0.0); // front clip
    s.d.bd(0.0); // back clip
    // View mode bits 0, 1, 2 and the opposite of bit 4.
    s.d.bit(false);
    s.d.bit(false);
    s.d.bit(false);
    s.d.bit(true);
    s.d.rc(0); // render mode
    s.d.bit(true); // default lights
    s.d.rc(1); // default lighting type
    s.d.bd(0.0); // brightness
    s.d.bd(0.0); // contrast
    s.d.cmc(index_color(250)); // ambient colour
    s.d.rd2(0.0, 0.0);
    s.d.rd2(1.0, 1.0);
    s.d.bit(false); // UCSFOLLOW
    s.d.bs(1000); // circle zoom
    s.d.bit(true); // fast zoom
    s.d.bit(true); // UCSICON bit 0
    s.d.bit(true); // UCSICON bit 1
    s.d.bit(false); // grid
    s.d.rd2(grid, grid);
    s.d.bit(false); // snap
    s.d.bit(false); // snap style
    s.d.bs(0); // snap isopair
    s.d.bd(0.0); // snap rotation
    s.d.rd2(0.0, 0.0);
    s.d.rd2(grid, grid);
    s.d.bit(false);
    s.d.bit(true); // UCS per viewport
    s.d.bd3([0.0; 3]);
    s.d.bd3([1.0, 0.0, 0.0]);
    s.d.bd3([0.0, 1.0, 0.0]);
    s.d.bd(0.0); // UCS elevation
    s.d.bs(0); // orthographic type
    s.d.bs(3); // grid flags
    s.d.bs(5); // grid major
    s.hd(5, 0); // xref block
    s.hd(4, 0); // background
    s.hd(5, 0); // visual style
    s.hd(3, 0); // sun
    s.hd(5, 0); // named UCS
    s.hd(5, 0); // base UCS
    rec(p.vport, ty::VPORT, s)
}

fn mlinestyle_object(p: &Plan) -> Rec {
    let mut s = object(
        p,
        ty::MLINESTYLE,
        p.mlinestyle,
        p.mlinestyle_dict,
        &[p.mlinestyle_dict],
    );
    s.tv("Standard");
    s.tv("");
    s.d.bs(0);
    s.d.cmc(BY_LAYER_COLOR);
    s.d.bd(std::f64::consts::FRAC_PI_2);
    s.d.bd(std::f64::consts::FRAC_PI_2);
    s.d.rc(2);
    for offset in [0.5, -0.5] {
        s.d.bd(offset);
        s.d.cmc(BY_LAYER_COLOR);
        if at_least(p.ver, CadVersion::R2018) {
            s.hd(5, p.ltype_bylayer);
        } else {
            // The ByLayer linetype index.
            s.d.bs(0x7fff);
        }
    }
    rec(p.mlinestyle, ty::MLINESTYLE, s)
}

/// A material: ambient and specular colours from the object, the diffuse colour given,
/// and every map a file map without a file.
fn material_object(p: &Plan, h: u64, name: &str) -> Rec {
    let m = DEFAULT_MATERIAL;
    // A map: blend factor, planar projection, tiling, automatic transform, the identity
    // transform (row by row), a file as the source and no file name.
    let map = |s: &mut Streams| {
        s.d.bd(m.map_blend);
        s.d.rc(1);
        s.d.rc(1);
        s.d.rc(1);
        for i in 0..16 {
            s.d.bd(if i % 5 == 0 { 1.0 } else { 0.0 });
        }
        s.d.rc(1);
        s.tv("");
    };
    let mut s = object(p, ty::MATERIAL, h, p.material_dict, &[p.material_dict]);
    s.tv(name);
    s.tv(""); // description
    s.d.rc(0); // ambient colour: the object's
    s.d.bd(m.ambient_factor);
    s.d.rc(1); // diffuse colour: given
    s.d.bd(m.diffuse_factor);
    s.d.bl(m.diffuse_color as i32);
    map(&mut s);
    s.d.rc(0); // specular colour: the object's
    s.d.bd(m.specular_factor);
    map(&mut s);
    s.d.bd(m.gloss);
    map(&mut s); // reflection
    s.d.bd(m.opacity);
    map(&mut s);
    map(&mut s); // bump
    s.d.bd(m.refraction_index);
    map(&mut s);
    s.d.bd(0.0); // translucence
    s.d.bd(0.0); // self-illumination
    s.d.bd(0.0); // reflectivity
    s.d.bl(0); // illumination model
    s.d.bl(m.channel_flags as i32);
    s.d.bl(0); // mode
    rec(h, ty::MATERIAL, s)
}

/// A visual style. Release 2007 writes its face, edge and display properties in groups
/// (opacity and specular amount negative when their face modifier bit is clear); later
/// releases write the lighting model, the internal-use flag and then each recorded
/// property followed by its operation: the first 28 for 2010, 58 from 2013.
fn visual_style_object(p: &Plan, h: u64, v: &VisualStyleDef) -> Rec {
    let mut s = object(
        p,
        ty::VISUALSTYLE,
        h,
        p.visualstyle_dict,
        &[p.visualstyle_dict],
    );
    s.tv(v.name);
    s.d.bl(v.style_type);
    let pr = &v.props;
    if p.ver == CadVersion::R2007 {
        let modifiers = pr[3].int();
        let sign = |bit: i32| if modifiers & bit == 0 { -1.0 } else { 1.0 };
        s.d.bl(pr[0].int());
        s.d.bl(pr[1].int().min(2));
        s.d.bl(pr[2].int());
        s.d.bd(sign(1) * pr[4].real());
        s.d.bd(sign(2) * pr[5].real());
        s.d.cmc(pr[6].color().value());
        s.d.bl(modifiers);
        s.d.bl(pr[7].int());
        s.d.bl(pr[8].int());
        s.d.cmc(pr[9].color().value());
        s.d.cmc(pr[10].color().value());
        s.d.bl(pr[11].int());
        s.d.bd(pr[13].real());
        s.d.bl(pr[14].int() & 0xff);
        s.d.cmc(pr[15].color().value());
        s.d.bd(pr[16].real());
        s.d.bs(pr[17].int() as i16);
        s.d.bs(pr[18].int() as i16);
        s.d.bl(pr[19].int());
        s.d.cmc(pr[20].color().value());
        s.d.bs(pr[21].int() as i16);
        s.d.rc(pr[22].int() as u8);
        s.d.bs(pr[23].int() as i16);
        s.d.bit(pr[24].flag());
        s.d.bs(0);
        s.d.bs(pr[12].int() as i16);
        s.d.bl(pr[25].int());
        s.d.bl(pr[26].real() as i32);
        s.d.bl(pr[27].int());
        s.d.bd(0.0);
        s.d.bit(v.internal_use);
        return rec(h, ty::VISUALSTYLE, s);
    }
    s.d.bs(2); // lighting model
    s.d.bit(v.internal_use);
    let count = if p.ver == CadVersion::R2010 {
        PROPERTIES_2010
    } else {
        RECORDED_PROPERTIES
    };
    for (i, value) in pr.iter().take(count).enumerate() {
        match *value {
            StyleValue::Bool(b) => s.d.bit(b),
            StyleValue::Int(n) => {
                s.d.bl(if i == 14 && p.ver == CadVersion::R2010 {
                    n & 0xff
                } else {
                    n
                });
            }
            StyleValue::Real(x) => s.d.bd(x),
            StyleValue::Color(c) => s.d.cmc(c.value()),
            StyleValue::Text(t) => s.tv(t),
        }
        s.d.bs(v.ops[i]);
    }
    rec(h, ty::VISUALSTYLE, s)
}

/// The table style "Standard". Release 2007 writes the margins and three row styles
/// (data, title, header); 2010 and later write the table's cell style and the three cell
/// styles (data, title, header), each with its identifier, class and name.
fn table_style_object(p: &Plan) -> Rec {
    let t = standard_table_style(p.metric());
    let mut s = object(
        p,
        ty::TABLESTYLE,
        p.tablestyle,
        p.tablestyle_dict,
        &[p.tablestyle_dict],
    );
    // (identifier, class, name, text height, alignment) of the data, title and header
    // cells.
    let rows = [
        (3, 1, "_Data", t.data_height, t.data_alignment),
        (1, 2, "_Title", t.title_height, t.label_alignment),
        (2, 2, "_Header", t.data_height, t.label_alignment),
    ];
    if p.ver == CadVersion::R2007 {
        s.tv(t.name);
        s.d.bs(0); // flow downwards
        s.d.bs(0);
        s.d.bd(t.horizontal_margin);
        s.d.bd(t.vertical_margin);
        s.d.bit(false); // title shown
        s.d.bit(false); // header shown
        for &(_, _, _, height, align) in &rows {
            s.hd(5, p.style);
            s.d.bd(height);
            s.d.bs(align);
            s.d.cmc(BY_BLOCK_COLOR); // text
            s.d.cmc(index_color(7)); // fill
            s.d.bit(false); // no fill
            for _ in 0..6 {
                s.d.bs(-2); // border line weight ByBlock
                s.d.bit(true);
                s.d.cmc(BY_BLOCK_COLOR);
            }
            s.d.bl(512); // general data
            s.d.bl(0);
            s.tv("");
        }
        return rec(p.tablestyle, ty::TABLESTYLE, s);
    }
    // A cell style: its type, the data flag, no overrides or merges, no fill, flowing
    // content, the content format (general data, no rotation, unit block scale, the
    // alignment, colour ByBlock, the text style and height), the margins when given and
    // no borders of its own.
    let cell_style = |s: &mut Streams, kind: i32, height: f64, align: i32, margins: bool| {
        s.d.bl(kind);
        s.d.bs(1);
        s.d.bl(0);
        s.d.bl(0);
        s.d.cmc(BY_BLOCK_COLOR);
        s.d.bl(1);
        s.d.bl(0);
        s.d.bl(0);
        s.d.bl(512);
        s.d.bl(0);
        s.tv("");
        s.d.bd(0.0);
        s.d.bd(1.0);
        s.d.bl(align);
        s.d.cmc(BY_BLOCK_COLOR);
        s.hd(5, p.style);
        s.d.bd(height);
        s.d.bs(i16::from(margins));
        if margins {
            for m in [
                t.vertical_margin,
                t.horizontal_margin,
                t.vertical_margin,
                t.horizontal_margin,
                0.0,
                0.0,
            ] {
                s.d.bd(m);
            }
        }
        s.d.bl(0);
    };
    s.d.rc(0);
    s.tv(t.name);
    s.d.bl(0);
    s.d.bl(0);
    s.hd(3, 0); // no cell style map
    cell_style(&mut s, 5, t.data_height, i32::from(t.label_alignment), true);
    s.d.bl(4);
    s.d.bl(2);
    s.tv("Table");
    s.d.bl(rows.len() as i32);
    for &(id, class, name, height, align) in &rows {
        s.d.bl(id);
        cell_style(&mut s, 1, height, i32::from(align), false);
        s.d.bl(id);
        s.d.bl(class);
        s.tv(name);
    }
    rec(p.tablestyle, ty::TABLESTYLE, s)
}

/// The multileader style "Standard". Release 2007 has no format version field; the
/// object then carries the version as extended data of its own application.
fn mleader_style_object(p: &Plan) -> Rec {
    let m = STANDARD_MLEADER_STYLE;
    // Extended data: a 16-bit integer item (code 70) holding the format version 2.
    let version = [70u8, 2, 0];
    let eed: &[(u64, &[u8])] = if p.appid_mleaderver != 0 {
        &[(p.appid_mleaderver, &version)]
    } else {
        &[]
    };
    let mut s = object_with_eed(
        p,
        ty::MLEADERSTYLE,
        p.mleaderstyle,
        p.mleaderstyle_dict,
        &[p.mleaderstyle_dict],
        eed,
    );
    if at_least(p.ver, CadVersion::R2010) {
        s.d.bs(2);
    }
    s.d.bs(m.content_type);
    s.d.bs(m.mleader_order);
    s.d.bs(m.leader_order);
    s.d.bl(m.max_points);
    s.d.bd(0.0); // first segment angle
    s.d.bd(0.0); // second segment angle
    s.d.bs(m.leader_type);
    s.d.cmc(BY_BLOCK_COLOR); // leader line colour
    s.hd(5, p.ltype_byblock);
    s.d.bl(m.line_weight);
    s.d.bit(m.landing);
    s.d.bd(m.landing_gap);
    s.d.bit(m.dogleg);
    s.d.bd(m.landing_distance);
    s.tv(m.name); // description
    s.hd(5, 0); // arrow head: the default
    s.d.bd(m.arrow_size);
    s.tv(""); // default text
    s.hd(5, p.style);
    s.d.bs(m.attachment); // left
    s.d.bs(m.attachment); // right
    s.d.bs(m.text_angle_type);
    s.d.bs(0); // text alignment left
    s.d.cmc(BY_BLOCK_COLOR); // text colour
    s.d.bd(m.text_height);
    s.d.bit(false); // no text frame
    s.d.bit(false); // text not always left
    s.d.bd(m.align_space);
    s.hd(5, 0); // no block
    s.d.cmc(BY_BLOCK_COLOR); // block colour
    s.d.bd3([1.0; 3]); // block scale
    s.d.bit(false); // block scale off
    s.d.bd(0.0); // block rotation
    s.d.bit(true); // block rotation on
    s.d.bs(0); // connected to the block extents
    s.d.bd(m.scale);
    s.d.bit(false); // unchanged
    s.d.bit(false); // not annotative
    s.d.bd(m.break_size);
    if at_least(p.ver, CadVersion::R2010) {
        s.d.bs(0); // horizontal attachment
        s.d.bs(m.vertical_attachment); // top
        s.d.bs(m.vertical_attachment); // bottom
    }
    if at_least(p.ver, CadVersion::R2013) {
        s.d.bit(false); // no extended text
    }
    rec(p.mleaderstyle, ty::MLEADERSTYLE, s)
}

/// The fields every view style starts with: its class version, description and the flag
/// that it changed since its views were last updated; from 2018 its display name and
/// flags.
fn view_style_start(p: &Plan, s: &mut Streams, name: &str) {
    s.d.bs(0);
    s.tv(name);
    s.d.bit(true);
    if at_least(p.ver, CadVersion::R2018) {
        s.tv(name);
        s.d.bl(0);
    }
}

/// A text of a view style: its text style, colour and height.
fn view_text(p: &Plan, s: &mut Streams, t: ViewText) {
    s.hd(5, p.style);
    s.d.cmc(t.color.value());
    s.d.bd(t.height);
}

/// A line of a view style: its linetype, weight and colour.
fn view_line(p: &Plan, s: &mut Streams, l: ViewLine) {
    s.hd(5, p.ltype_continuous);
    s.d.bl(l.weight);
    s.d.cmc(l.color.value());
}

fn section_view_style_object(p: &Plan) -> Rec {
    let v = section_view_style(p.metric());
    let h = p.sectionviewstyle;
    let dict = p.sectionviewstyle_dict;
    let mut s = object(p, ty::SECTIONVIEWSTYLE, h, dict, &[dict]);
    view_style_start(p, &mut s, v.name);
    s.d.bs(0);
    s.d.bl(v.flags as i32);
    view_text(p, &mut s, v.identifier);
    s.hd(5, 0); // start arrow: the default
    s.hd(5, 0); // end arrow: the default
    s.d.cmc(v.arrow_color.value());
    s.d.bd(v.arrow_size);
    s.tv(v.excluded_letters);
    s.d.bd(v.arrow_extension);
    view_line(p, &mut s, v.plane_line);
    view_line(p, &mut s, v.bend_line);
    s.d.bd(v.end_line_overshoot);
    s.d.bd(v.bend_line_length);
    view_text(p, &mut s, v.label);
    s.d.bl(v.label_attachment);
    s.d.bd(v.label_offset);
    s.d.bl(v.label_alignment);
    s.tv(v.label_pattern);
    s.d.cmc(v.hatch_color.value());
    s.d.cmc(v.hatch_background.value());
    s.tv(v.hatch_pattern);
    s.d.bd(v.hatch_scale);
    s.d.bl(v.hatch_transparency);
    s.d.bit(v.switches[0]);
    s.d.bit(v.switches[1]);
    s.d.bl(v.identifier_position);
    s.d.bd(v.identifier_offset);
    s.d.bl(v.arrow_position);
    s.d.bd(v.end_line_length);
    s.d.bl(v.hatch_angles.len() as i32);
    for a in v.hatch_angles {
        s.d.bd(a);
    }
    rec(h, ty::SECTIONVIEWSTYLE, s)
}

fn detail_view_style_object(p: &Plan) -> Rec {
    let v = detail_view_style(p.metric());
    let h = p.detailviewstyle;
    let dict = p.detailviewstyle_dict;
    let mut s = object(p, ty::DETAILVIEWSTYLE, h, dict, &[dict]);
    view_style_start(p, &mut s, v.name);
    s.d.bs(0);
    s.d.bl(v.flags as i32);
    view_text(p, &mut s, v.identifier);
    s.tv(v.identifier_suffix);
    s.d.bd(v.identifier_offset);
    s.d.rc(v.identifier_placement);
    s.hd(5, 0); // arrow: the default
    s.d.cmc(v.arrow_color.value());
    s.d.bd(v.arrow_size);
    view_line(p, &mut s, v.boundary_line);
    view_text(p, &mut s, v.label);
    s.d.bl(v.label_attachment);
    s.d.bd(v.label_offset);
    s.d.bl(v.label_alignment);
    s.tv(v.label_pattern);
    view_line(p, &mut s, v.connection_line);
    view_line(p, &mut s, v.border_line);
    s.d.rc(v.model_edge);
    rec(h, ty::DETAILVIEWSTYLE, s)
}

/// The layout dictionary's entries: `Model` and each layout (or the empty `Layout1`),
/// sorted by name.
fn layout_entries<'a>(p: &'a Plan) -> Vec<(&'a str, u64)> {
    let mut out = vec![("Model", p.ms.layout)];
    if p.db.layouts.is_empty() {
        out.push(("Layout1", p.ps.layout));
    } else {
        for (l, b) in p.db.layouts.iter().zip(&p.layout_blocks) {
            out.push((l.name.as_str(), b.layout));
        }
    }
    out.sort_by_key(|(n, _)| n.to_lowercase());
    out
}

/// What distinguishes one layout object from another.
struct LayoutSpec<'a> {
    handle: u64,
    block: u64,
    name: &'a str,
    tab: i32,
    model: bool,
    /// The paper (width, height) in drawing units, `None` for the default A3 or 12 x 9.
    paper: Option<[f64; 2]>,
    extents: Bbox,
}

/// The media name of a paper size in millimetres: the ISO A or ANSI size it matches, or
/// the size itself.
pub(crate) fn media_name(w_mm: f64, h_mm: f64) -> String {
    let (short, long) = if w_mm <= h_mm {
        (w_mm, h_mm)
    } else {
        (h_mm, w_mm)
    };
    let near = |a: f64, b: f64| (a - b).abs() < 0.05;
    const ISO: [(&str, f64, f64); 5] = [
        ("A4", 210.0, 297.0),
        ("A3", 297.0, 420.0),
        ("A2", 420.0, 594.0),
        ("A1", 594.0, 841.0),
        ("A0", 841.0, 1189.0),
    ];
    const ANSI: [(&str, f64, f64); 5] = [
        ("A", 8.5, 11.0),
        ("B", 11.0, 17.0),
        ("C", 17.0, 22.0),
        ("D", 22.0, 34.0),
        ("E", 34.0, 44.0),
    ];
    for (n, s, l) in ISO {
        if near(short, s) && near(long, l) {
            return format!("ISO_{n}_({w_mm:.2}_x_{h_mm:.2}_MM)");
        }
    }
    for (n, s, l) in ANSI {
        if near(short, s * 25.4) && near(long, l * 25.4) {
            return format!("ANSI_{n}_({:.2}_x_{:.2}_Inches)", w_mm / 25.4, h_mm / 25.4);
        }
    }
    format!("User_({w_mm:.2}_x_{h_mm:.2}_MM)")
}

fn layout_object(p: &Plan, spec: &LayoutSpec) -> Rec {
    let metric = p.metric();
    let model = spec.model;
    let (h, block, name, tab) = (spec.handle, spec.block, spec.name, spec.tab);
    let default_limits = if metric { [420.0, 297.0] } else { [12.0, 9.0] };
    let limits = spec.paper.unwrap_or(default_limits);
    // The paper in millimetres: drawing units are millimetres in a metric drawing and
    // inches otherwise.
    let paper_mm = spec.paper.map_or([420.0, 297.0], |[w, h]| {
        if metric { [w, h] } else { [w * 25.4, h * 25.4] }
    });
    let mut s = object(p, ty::LAYOUT, h, p.layout_dict, &[p.layout_dict]);
    s.tv(""); // page setup name
    s.tv("none_device");
    s.d.bs(if model { 1712 } else { 688 });
    for m in [7.5, 20.0, 7.5, 20.0] {
        s.d.bd(m);
    }
    s.d.bd(paper_mm[0]);
    s.d.bd(paper_mm[1]);
    s.tv(&media_name(paper_mm[0], paper_mm[1]));
    s.d.bd2(0.0, 0.0); // origin
    s.d.bs(1); // millimetres
    s.d.bs(0); // rotation
    s.d.bs(if model { 0 } else { 5 }); // plot the display or the layout
    s.d.bd2(0.0, 0.0);
    s.d.bd2(0.0, 0.0);
    s.d.bd(1.0); // real world units
    s.d.bd(1.0); // drawing units
    s.tv(""); // style sheet
    s.d.bs(if model { 0 } else { 16 }); // scaled to fit, or 1:1
    s.d.bd(1.0);
    s.d.bd2(0.0, 0.0);
    s.d.bs(0); // shade plot mode
    s.d.bs(2); // shade plot resolution
    s.d.bs(300); // shade plot dpi
    s.tv(name);
    s.d.bl(tab);
    s.d.bs(1); // PSLTSCALE
    s.d.bd3([0.0; 3]); // UCS origin
    s.d.rd2(0.0, 0.0);
    s.d.rd2(limits[0], limits[1]);
    s.d.bd3([0.0; 3]); // insertion base
    s.d.bd3([1.0, 0.0, 0.0]);
    s.d.bd3([0.0, 1.0, 0.0]);
    s.d.bd(0.0); // elevation
    s.d.bs(0); // orthographic view type
    let (emin, emax) = extents_values(spec.extents);
    s.d.bd3(emin);
    s.d.bd3(emax);
    s.d.bl(0); // viewports
    s.hd(5, 0); // plot view
    s.hd(4, 0); // visual style
    s.hd(4, block);
    s.hd(4, 0); // last active viewport
    s.hd(5, 0); // base UCS
    s.hd(5, 0); // named UCS
    rec(h, ty::LAYOUT, s)
}

/// Extents as the header records them: ±1e20 when there is nothing.
fn extents_values(b: Bbox) -> ([f64; 3], [f64; 3]) {
    if b.is_empty() {
        ([1e20; 3], [-1e20; 3])
    } else {
        (b.min, b.max)
    }
}

// ---------------------------------------------------------------------------------------
// Sections.

const HEADER_SENTINEL: [u8; 16] = [
    0xcf, 0x7b, 0x1f, 0x23, 0xfd, 0xde, 0x38, 0xa9, 0x5f, 0x7c, 0x68, 0xb8, 0x4e, 0x6d, 0x33, 0x5f,
];
const HEADER_END_SENTINEL: [u8; 16] = [
    0x30, 0x84, 0xe0, 0xdc, 0x02, 0x21, 0xc7, 0x56, 0xa0, 0x83, 0x97, 0x47, 0xb1, 0x92, 0xcc, 0xa0,
];
const CLASSES_SENTINEL: [u8; 16] = [
    0x8d, 0xa1, 0xc4, 0xb8, 0xc4, 0xa9, 0xf8, 0xc5, 0xc0, 0xdc, 0xf4, 0x5f, 0xe7, 0xcf, 0xb6, 0x8a,
];
const CLASSES_END_SENTINEL: [u8; 16] = [
    0x72, 0x5e, 0x3b, 0x47, 0x3b, 0x56, 0x07, 0x3a, 0x3f, 0x23, 0x0b, 0xa0, 0x18, 0x30, 0x49, 0x75,
];
const PREVIEW_SENTINEL: [u8; 16] = [
    0x1f, 0x25, 0x6d, 0x07, 0xd4, 0x36, 0x28, 0x28, 0x9d, 0x57, 0xca, 0x3f, 0x9d, 0x44, 0x10, 0x2b,
];
const PREVIEW_END_SENTINEL: [u8; 16] = [
    0xe0, 0xda, 0x92, 0xf8, 0x2b, 0xc9, 0xd7, 0xd7, 0x62, 0xa8, 0x35, 0xc0, 0x62, 0xbb, 0xef, 0xd4,
];

/// A data section as the containers store it.
#[derive(Debug)]
struct Section {
    name: &'static str,
    data: Vec<u8>,
    /// The page size (decompressed) of release 2004-style files.
    page_size: usize,
    /// The maximum page size of release 2007 files.
    max_size_21: usize,
    compressed: bool,
    /// The encryption value of the section map (2 marks the file dependency list; its
    /// meaning is not documented).
    encrypted: u32,
    /// The release 2007 hash code.
    hash: u32,
    /// The release 2007 encoding: 1 plain, 4 interleaved Reed–Solomon.
    encoding: u32,
}

/// The sections in the order of the release 2004 section map, and their stream order.
#[derive(Debug)]
struct Sections {
    map: Vec<Section>,
    stream: Vec<&'static str>,
}

/// A section's place in the containers: page sizes (2004 style, 2007), compression,
/// encryption value and 2007 encoding.
struct Layout(usize, usize, bool, u32, u32);

/// The release 2007 hash code of a section name: an Adler-32 style sum over the name's
/// UTF-16 bytes with its terminator, started with the character count plus one as the
/// first sum and taking each eight-byte block's 16-bit units last to first. A zero sum
/// becomes 1.
fn section_hash(name: &str) -> u32 {
    let mut bytes: Vec<u8> = name.encode_utf16().flat_map(u16::to_le_bytes).collect();
    bytes.extend_from_slice(&[0, 0]);
    let (mut a, mut b) = (((bytes.len() >> 1) as u32) & 0xffff, 0u32);
    let mut add = |x: u8| {
        a = (a + u32::from(x)) % 65521;
        b = (b + a) % 65521;
    };
    let (blocks, tail) = bytes.as_chunks::<8>();
    for block in blocks {
        for k in [6, 7, 4, 5, 2, 3, 0, 1] {
            add(block[k]);
        }
    }
    let order: &[usize] = match tail.len() {
        4 => &[2, 3, 0, 1],
        5 => &[2, 3, 0, 1, 4],
        6 => &[2, 3, 0, 1, 4, 5],
        7 => &[2, 3, 0, 1, 4, 5, 6],
        n => &[0, 1, 2][..n],
    };
    for &k in order {
        add(tail[k]);
    }
    match (b << 16) | a {
        0 => 1,
        h => h,
    }
}

/// The 2004-style page size of a section whose size is given when it is opened: the
/// size rounded up to a multiple of 0x80.
fn sized_page(len: usize) -> usize {
    (len + 0x7f) & !0x7f
}

fn build_sections(p: &Plan, objects: &[Rec]) -> Sections {
    let (objects_data, map) = objects_section(objects);
    let s = |name, data, l: Layout| Section {
        name,
        data,
        page_size: l.0,
        max_size_21: l.1,
        compressed: l.2,
        encrypted: l.3,
        hash: if name.is_empty() {
            0
        } else {
            section_hash(name)
        },
        encoding: l.4,
    };
    let app_info = app_info_section();
    let app_history = app_info_history_section();
    Sections {
        map: vec![
            s("", Vec::new(), Layout(0x7400, 0x7400, true, 0, 4)),
            s(
                "AcDb:AppInfoHistory",
                app_history.clone(),
                Layout(sized_page(app_history.len()), 0x300, false, 0, 1),
            ),
            s(
                "AcDb:AppInfo",
                app_info.clone(),
                Layout(sized_page(app_info.len()), 0x300, false, 0, 1),
            ),
            s(
                "AcDb:Preview",
                preview_section(),
                Layout(0x400, 0x400, false, 0, 1),
            ),
            s(
                "AcDb:SummaryInfo",
                summary_section(p),
                Layout(0x100, 0x80, false, 0, 1),
            ),
            s(
                "AcDb:RevHistory",
                rev_history_section(),
                Layout(0x7400, 0x1000, true, 0, 4),
            ),
            s(
                "AcDb:AcDbObjects",
                objects_data,
                Layout(0x7400, 0xf800, true, 0, 4),
            ),
            s(
                "AcDb:ObjFreeSpace",
                free_space_section(p, objects.len()),
                Layout(0x7400, 0xf800, true, 0, 4),
            ),
            s(
                "AcDb:Template",
                template_section(p),
                Layout(0x7400, 0x400, true, 0, 4),
            ),
            s(
                "AcDb:Handles",
                object_map_section(&map),
                Layout(0x7400, 0xf800, true, 0, 4),
            ),
            s(
                "AcDb:Classes",
                classes_section(p, objects),
                Layout(0x7400, 0xf800, true, 0, 4),
            ),
            s(
                "AcDb:AuxHeader",
                aux_header_section(p),
                Layout(0x7400, 0x800, true, 0, 4),
            ),
            s(
                "AcDb:Header",
                header_section(p),
                Layout(0x7400, 0x800, true, 0, 4),
            ),
        ],
        stream: vec![
            "AcDb:SummaryInfo",
            "AcDb:Preview",
            "AcDb:AppInfo",
            "AcDb:AppInfoHistory",
            "AcDb:RevHistory",
            "AcDb:AcDbObjects",
            "AcDb:ObjFreeSpace",
            "AcDb:Template",
            "AcDb:Handles",
            "AcDb:Classes",
            "AcDb:AuxHeader",
            "AcDb:Header",
        ],
    }
}

/// A text of the application information: its length in UTF-16 units counting the
/// terminator, the units and the terminator.
fn wide_text(out: &mut Vec<u8>, text: &str) {
    let units: Vec<u16> = text.encode_utf16().collect();
    out.extend_from_slice(&(units.len() as u16 + 1).to_le_bytes());
    for u in units {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out.extend_from_slice(&[0, 0]);
}

/// The writer's own application-information key.
const APP_INFO_GUID: [u8; 16] = guid_bytes(
    0x7c3e_1a52,
    0x9d4b,
    0x4f61,
    [0xa8, 0xe2, 0x3b, 0x5c, 0x0d, 0x9f, 0x6a, 0x14],
);

/// A GUID in its stored byte order: the first three groups little-endian, the last eight
/// bytes as they are.
const fn guid_bytes(a: u32, b: u16, c: u16, d: [u8; 8]) -> [u8; 16] {
    let a = a.to_le_bytes();
    let b = b.to_le_bytes();
    let c = c.to_le_bytes();
    [
        a[0], a[1], a[2], a[3], b[0], b[1], c[0], c[1], d[0], d[1], d[2], d[3], d[4], d[5], d[6],
        d[7],
    ]
}

/// The application information of release 2007 and later: class version 3, the list name,
/// one entry keyed by the writer's GUID holding its name and version. It is kept within
/// one Reed–Solomon block of 251 bytes, where a page without interleaving reads the same
/// as an interleaved one.
fn app_info_section() -> Vec<u8> {
    let mut out = 3u32.to_le_bytes().to_vec();
    wide_text(&mut out, "AppInfoDataList");
    out.extend_from_slice(&1u32.to_le_bytes());
    out.extend_from_slice(&APP_INFO_GUID);
    wide_text(
        &mut out,
        &format!("caddywompus {}", env!("CARGO_PKG_VERSION")),
    );
    out
}

/// The fixed block a reader looks for to find the application-information history.
const APP_INFO_HISTORY_MARKER: [u8; 32] = [
    0x53, 0xde, 0x38, 0x1d, 0xec, 0x43, 0x21, 0xca, 0x96, 0x19, 0xe1, 0xe2, 0x17, 0x1a, 0x2a, 0x67,
    0x3b, 0xd9, 0x7f, 0xf7, 0x3c, 0xbb, 0xce, 0x08, 0xa0, 0x53, 0xd8, 0xed, 0xd2, 0x8d, 0xc5, 0xc7,
];

/// The application-information history: the marker block, class version 0, the list
/// name and the same single entry as the application information, since a new drawing
/// adds its entry to both lists.
fn app_info_history_section() -> Vec<u8> {
    let mut out = APP_INFO_HISTORY_MARKER.to_vec();
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&app_info_section()[4..]);
    out
}

/// The revision history of release 2007 and later: no revisions recorded.
fn rev_history_section() -> Vec<u8> {
    [0u32, 0, 1, 0]
        .iter()
        .flat_map(|v| v.to_le_bytes())
        .collect()
}

/// The free-space record: the object count, the update time, the objects' offset in their
/// section, and four pairs of 32-bit limits.
fn free_space_section(p: &Plan, objects: usize) -> Vec<u8> {
    let mut out = 0u32.to_le_bytes().to_vec();
    out.extend_from_slice(&(objects as u32).to_le_bytes());
    out.extend_from_slice(&p.stamp.day.to_le_bytes());
    out.extend_from_slice(&p.stamp.ms.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.push(4);
    for v in [0x32u32, 0, 0x64, 0, 0x200, 0, 0xffff_ffff, 0] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

/// The objects section (a leading 0x0dca, then the objects) and each object's handle and
/// offset in it.
fn objects_section(objects: &[Rec]) -> (Vec<u8>, Vec<(u64, u32)>) {
    let mut data = 0x0dcau32.to_le_bytes().to_vec();
    let mut map = Vec::with_capacity(objects.len());
    for o in objects {
        map.push((o.handle, data.len() as u32));
        data.extend_from_slice(&o.bytes);
    }
    (data, map)
}

/// The object map: runs of at most 2032 bytes, each a big-endian size, handle and offset
/// deltas as modular chars and a big-endian CRC, closed by an empty run.
fn object_map_section(map: &[(u64, u32)]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        let start = out.len();
        out.extend_from_slice(&[0, 0]);
        let (mut last_h, mut last_loc) = (0u64, 0i64);
        while i < map.len() {
            let (h, loc) = map[i];
            let mut pair = modular_char_signed((h - last_h) as i64);
            pair.extend(modular_char_signed(i64::from(loc) - last_loc));
            if out.len() - start + pair.len() > 2032 {
                break;
            }
            out.extend(pair);
            last_h = h;
            last_loc = i64::from(loc);
            i += 1;
        }
        let size = out.len() - start;
        out[start..start + 2].copy_from_slice(&(size as u16).to_be_bytes());
        let crc = crc16(0xc0c1, &out[start..]);
        out.extend_from_slice(&crc.to_be_bytes());
        if size == 2 {
            return out;
        }
    }
}

fn classes_section(p: &Plan, objects: &[Rec]) -> Vec<u8> {
    let mut st = Streams::new(p.ver);
    st.d.rl(0);
    let classes = classes_of(p.db);
    st.d.bs(ty::DICTIONARYWDFLT as i16 + classes.len() as i16 - 1);
    st.d.rc(0);
    st.d.rc(0);
    st.d.bit(true);
    for (i, c) in classes.iter().enumerate() {
        let code = ty::DICTIONARYWDFLT + i as u16;
        st.d.bs(code as i16);
        st.d.bs(c.proxy_flags);
        st.tv(c.app);
        st.tv(c.cpp);
        st.tv(c.dxf);
        st.d.bit(false);
        st.d.bs(if c.entity { 0x1f2 } else { 0x1f3 });
        st.d.blu(objects.iter().filter(|o| o.type_code == code).count());
        st.d.blu(c.dwg_version as usize);
        st.d.blu(c.maint_version as usize);
        st.d.bl(0);
        st.d.bl(0);
    }
    framed(p.ver, &CLASSES_SENTINEL, &CLASSES_END_SENTINEL, st)
}

/// A header or class section: sentinel, size, (2010 and later) the high size, the
/// streams with their bit size in front, the CRC and the closing sentinel.
fn framed(v: CadVersion, start: &[u8; 16], end: &[u8; 16], mut st: Streams) -> Vec<u8> {
    let endbit = st.close_data();
    st.d.patch_rl(0, endbit as u32);
    let h = std::mem::take(&mut st.h);
    st.d.append(&h);
    st.d.pad_to_byte();
    let body = st.d.buf;
    let mut out = start.to_vec();
    let hi = has_size_hi(v);
    let size = body.len() + if hi { 4 } else { 0 };
    out.extend_from_slice(&(size as u32).to_le_bytes());
    if hi {
        out.extend_from_slice(&0u32.to_le_bytes());
    }
    out.extend_from_slice(&body);
    let crc = crc16(0xc0c1, &out[16..]);
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(end);
    out
}

fn template_section(p: &Plan) -> Vec<u8> {
    let mut out = 0u16.to_le_bytes().to_vec();
    out.extend_from_slice(&(p.db.measurement as u16).to_le_bytes());
    out
}

fn preview_section() -> Vec<u8> {
    let mut out = PREVIEW_SENTINEL.to_vec();
    out.extend_from_slice(&1u32.to_le_bytes());
    out.push(0);
    out.extend_from_slice(&PREVIEW_END_SENTINEL);
    out
}

/// The summary information: eight empty texts, the editing time and the creation and
/// update dates, no properties.
fn summary_section(p: &Plan) -> Vec<u8> {
    let mut out = Vec::new();
    for _ in 0..8 {
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out.extend_from_slice(&[0; 8]);
    for _ in 0..2 {
        out.extend_from_slice(&p.stamp.day.to_le_bytes());
        out.extend_from_slice(&p.stamp.ms.to_le_bytes());
    }
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&[0; 8]);
    out
}

/// The release code of the auxiliary header.
fn aux_version(v: CadVersion) -> u16 {
    match v {
        CadVersion::R2007 => 27,
        CadVersion::R2010 => 29,
        CadVersion::R2013 => 31,
        CadVersion::R2018 => 33,
    }
}

/// The maintenance number of a release as the auxiliary header records it.
fn release_maintenance(v: CadVersion) -> u32 {
    match v {
        CadVersion::R2018 => WRITER_MAINTENANCE,
        _ => u32::from(file_maint_byte(v)),
    }
}

/// The platform code the auxiliary header records for the writing system, and its slot
/// in the per-platform save counters.
const AUX_PLATFORM: u16 = 1;

/// The auxiliary header of a drawing saved for the first time: the marker and save flags
/// (a full save), the writing release and maintenance number, the save count, the
/// per-kind save counters, the release the drawing was first saved as and the writing
/// release (maintenance numbers as 32-bit values in 2018, 16-bit before), the platform,
/// the last-save flags, creation and update times, the handle seed, and the per-platform
/// save counters.
fn aux_header_section(p: &Plan) -> Vec<u8> {
    let wide = at_least(p.ver, CadVersion::R2018);
    let mut o = vec![0xff, 0x77, 0x01];
    let rs = |o: &mut Vec<u8>, x: u16| o.extend_from_slice(&x.to_le_bytes());
    let rl = |o: &mut Vec<u8>, x: u32| o.extend_from_slice(&x.to_le_bytes());
    let maint = |o: &mut Vec<u8>, x: u32| {
        if wide {
            rl(o, x);
        } else {
            rs(o, x.min(0x7fff) as u16);
        }
    };
    let release = u16::from(WRITER_RELEASE);
    rs(&mut o, release);
    maint(&mut o, WRITER_MAINTENANCE);
    rl(&mut o, 1); // saves
    rl(&mut o, u32::MAX);
    // Full saves, other saves, saves of the two further kinds.
    for x in [1, 0, 0, 0] {
        rs(&mut o, x);
    }
    rs(&mut o, aux_version(p.ver));
    maint(&mut o, release_maintenance(p.ver));
    rs(&mut o, release);
    maint(&mut o, WRITER_MAINTENANCE);
    rl(&mut o, 0);
    rl(&mut o, 0);
    rs(&mut o, 0);
    rs(&mut o, AUX_PLATFORM);
    for _ in 0..3 {
        rl(&mut o, 0);
    }
    // Last-save flags, platform slot, previous flags and slot, saves under these flags,
    // and the incremental save counter.
    o.extend_from_slice(&[0, AUX_PLATFORM as u8, 0, 0]);
    rs(&mut o, 1);
    rs(&mut o, 1);
    for _ in 0..2 {
        rl(&mut o, p.stamp.day);
        rl(&mut o, p.stamp.ms);
    }
    rl(
        &mut o,
        if p.seed < 0x7fff_ffff {
            p.seed as u32
        } else {
            u32::MAX
        },
    );
    rl(&mut o, 0);
    for i in 0..6 {
        rs(&mut o, u16::from(i == AUX_PLATFORM));
    }
    for i in 0..6 {
        rl(&mut o, u32::from(i == AUX_PLATFORM));
    }
    o
}

/// The header variables.
#[allow(clippy::too_many_lines)]
fn header_section(p: &Plan) -> Vec<u8> {
    let v = p.ver;
    let metric = p.metric();
    let db = p.db;
    let dv = dim_values(metric);
    let mut st = Streams::new(v);
    st.d.rl(0); // the bit size, patched
    if at_least(v, CadVersion::R2013) {
        st.d.bll_zero(); // REQUIREDVERSIONS
    }
    st.d.bd(412_148_564_080.0);
    st.d.bd(1.0);
    st.d.bd(1.0);
    st.d.bd(1.0);
    for _ in 0..4 {
        st.tv("");
    }
    st.d.bl(24);
    st.d.bl(0);
    let bits = [
        true,                    // DIMASO
        true,                    // DIMSHO
        false,                   // PLINEGEN
        false,                   // ORTHOMODE
        true,                    // REGENMODE
        true,                    // FILLMODE
        false,                   // QTEXTMODE
        true,                    // PSLTSCALE
        false,                   // LIMCHECK
        false,                   // (undocumented)
        true,                    // USRTIMER
        false,                   // SKPOLY
        false,                   // ANGDIR
        false,                   // SPLFRAME
        false,                   // MIRRTEXT
        true,                    // WORLDVIEW
        p.db.layouts.is_empty(), // TILEMODE
        false,                   // PLIMCHECK
        true,                    // VISRETAIN
        false,                   // DISPSILH
        false,                   // PELLIPSE
    ];
    for b in bits {
        st.d.bit(b);
    }
    st.d.bs(1); // PROXYGRAPHICS
    st.d.bs(3020); // TREEDEPTH
    st.d.bs(2); // LUNITS
    st.d.bs(4); // LUPREC
    st.d.bs(0); // AUNITS
    st.d.bs(0); // AUPREC
    st.d.bs(1); // ATTMODE
    st.d.bs(0); // PDMODE
    for _ in 0..3 {
        st.d.bl(0);
    }
    for _ in 0..5 {
        st.d.bs(0); // USERI1-5
    }
    st.d.bs(8); // SPLINESEGS
    st.d.bs(db.surfu);
    st.d.bs(db.surfv);
    st.d.bs(6); // SURFTYPE
    st.d.bs(6); // SURFTAB1
    st.d.bs(6); // SURFTAB2
    st.d.bs(6); // SPLINETYPE
    st.d.bs(3); // SHADEDGE
    st.d.bs(70); // SHADEDIF
    st.d.bs(0); // UNITMODE
    st.d.bs(64); // MAXACTVP
    st.d.bs(4); // ISOLINES
    st.d.bs(0); // CMLJUST
    st.d.bs(50); // TEXTQLTY
    st.d.bd(p.db.ltscale); // LTSCALE
    st.d.bd(if metric { 2.5 } else { 0.2 }); // TEXTSIZE
    st.d.bd(if metric { 1.0 } else { 0.05 }); // TRACEWID
    st.d.bd(if metric { 1.0 } else { 0.1 }); // SKETCHINC
    st.d.bd(0.0); // FILLETRAD
    st.d.bd(0.0); // THICKNESS
    st.d.bd(0.0); // ANGBASE
    st.d.bd(0.0); // PDSIZE
    st.d.bd(0.0); // PLINEWID
    for _ in 0..5 {
        st.d.bd(0.0); // USERR1-5
    }
    for _ in 0..4 {
        st.d.bd(0.0); // CHAMFERA-D
    }
    st.d.bd(0.5); // FACETRES
    st.d.bd(if metric { 20.0 } else { 1.0 }); // CMLSCALE
    st.d.bd(1.0); // CELTSCALE
    st.tv("."); // MENUNAME
    for _ in 0..2 {
        st.d.bl(p.stamp.day as i32); // TDCREATE, TDUPDATE
        st.d.bl(p.stamp.ms as i32);
    }
    for _ in 0..3 {
        st.d.bl(0);
    }
    for _ in 0..4 {
        st.d.bl(0); // TDINDWG, TDUSRTIMER
    }
    st.d.cmc(BY_LAYER_COLOR); // CECOLOR
    st.d.handle(0, p.seed); // HANDSEED
    st.hd(5, p.layers[0]); // CLAYER
    st.hd(5, p.style); // TEXTSTYLE
    st.hd(5, p.ltype_bylayer); // CELTYPE
    st.hd(5, p.materials[1]); // CMATERIAL: ByLayer
    st.hd(5, p.dimstyle); // DIMSTYLE
    st.hd(5, p.mlinestyle); // CMLSTYLE
    st.d.bd(0.0); // PSVPSCALE
    let model_limits = if metric { [420.0, 297.0] } else { [12.0, 9.0] };
    let paper_limits =
        p.db.layouts
            .get(p.db.active_layout)
            .map_or(model_limits, |l| l.paper);
    let ucs_block = |st: &mut Streams, ext: Bbox, limits: [f64; 2]| {
        let (emin, emax) = extents_values(ext);
        st.d.bd3([0.0; 3]); // INSBASE
        st.d.bd3(emin);
        st.d.bd3(emax);
        st.d.rd2(0.0, 0.0); // LIMMIN
        st.d.rd2(limits[0], limits[1]); // LIMMAX
        st.d.bd(0.0); // ELEVATION
        st.d.bd3([0.0; 3]); // UCSORG
        st.d.bd3([1.0, 0.0, 0.0]); // UCSXDIR
        st.d.bd3([0.0, 1.0, 0.0]); // UCSYDIR
        st.hd(5, 0); // UCSNAME
        st.hd(5, 0); // UCSORTHOREF
        st.d.bs(0); // UCSORTHOVIEW
        st.hd(5, 0); // UCSBASE
        for _ in 0..6 {
            st.d.bd3([0.0; 3]); // UCSORGTOP .. UCSORGBACK
        }
    };
    ucs_block(&mut st, p.paper_extents, paper_limits);
    ucs_block(&mut st, p.extents, model_limits);
    st.tv(""); // DIMPOST
    st.tv(""); // DIMAPOST
    st.d.bd(1.0); // DIMSCALE
    st.d.bd(dv.asz);
    st.d.bd(dv.exo);
    st.d.bd(dv.dli);
    st.d.bd(dv.exe);
    st.d.bd(0.0); // DIMRND
    st.d.bd(0.0); // DIMDLE
    st.d.bd(0.0); // DIMTP
    st.d.bd(0.0); // DIMTM
    st.d.bd(1.0); // DIMFXL
    st.d.bd(std::f64::consts::FRAC_PI_4); // DIMJOGANG
    st.d.bs(0); // DIMTFILL
    st.d.cmc(BY_BLOCK_COLOR); // DIMTFILLCLR
    st.d.bit(false); // DIMTOL
    st.d.bit(false); // DIMLIM
    st.d.bit(dv.tih); // DIMTIH
    st.d.bit(dv.tih); // DIMTOH
    st.d.bit(false); // DIMSE1
    st.d.bit(false); // DIMSE2
    st.d.bs(dv.tad);
    st.d.bs(dv.zin);
    st.d.bs(0); // DIMAZIN
    st.d.bs(0); // DIMARCSYM
    st.d.bd(dv.txt);
    st.d.bd(dv.cen);
    st.d.bd(0.0); // DIMTSZ
    st.d.bd(dv.altf);
    st.d.bd(1.0); // DIMLFAC
    st.d.bd(0.0); // DIMTVP
    st.d.bd(1.0); // DIMTFAC
    st.d.bd(dv.gap);
    st.d.bd(0.0); // DIMALTRND
    st.d.bit(false); // DIMALT
    st.d.bs(dv.altd);
    st.d.bit(dv.tofl);
    st.d.bit(false); // DIMSAH
    st.d.bit(false); // DIMTIX
    st.d.bit(false); // DIMSOXD
    st.d.cmc(BY_BLOCK_COLOR); // DIMCLRD
    st.d.cmc(BY_BLOCK_COLOR); // DIMCLRE
    st.d.cmc(BY_BLOCK_COLOR); // DIMCLRT
    st.d.bs(0); // DIMADEC
    st.d.bs(dv.dec); // DIMDEC
    st.d.bs(dv.dec); // DIMTDEC
    st.d.bs(2); // DIMALTU
    st.d.bs(dv.dec); // DIMALTTD
    st.d.bs(0); // DIMAUNIT
    st.d.bs(0); // DIMFRAC
    st.d.bs(2); // DIMLUNIT
    st.d.bs(dv.dsep);
    st.d.bs(0); // DIMTMOVE
    st.d.bs(0); // DIMJUST
    st.d.bit(false); // DIMSD1
    st.d.bit(false); // DIMSD2
    st.d.bs(dv.tolj);
    st.d.bs(dv.tzin);
    st.d.bs(0); // DIMALTZ
    st.d.bs(0); // DIMALTTZ
    st.d.bit(false); // DIMUPT
    st.d.bs(3); // DIMATFIT
    st.d.bit(false); // DIMFXLON
    if at_least(v, CadVersion::R2010) {
        st.d.bit(false); // DIMTXTDIRECTION
        st.d.bd(100.0); // DIMALTMZF
        st.tv(""); // DIMALTMZS
        st.d.bd(100.0); // DIMMZF
        st.tv(""); // DIMMZS
    }
    st.hd(5, p.style); // DIMTXSTY
    for _ in 0..4 {
        st.hd(5, 0); // DIMLDRBLK, DIMBLK, DIMBLK1, DIMBLK2
    }
    for _ in 0..3 {
        st.hd(5, 0); // DIMLTYPE, DIMLTEX1, DIMLTEX2
    }
    st.d.bs(-2); // DIMLWD
    st.d.bs(-2); // DIMLWE
    for h in [
        p.block_control,
        p.layer_control,
        p.style_control,
        p.ltype_control,
        p.view_control,
        p.ucs_control,
        p.vport_control,
        p.appid_control,
        p.dimstyle_control,
    ] {
        st.hd(3, h);
    }
    st.hd(5, p.group_dict);
    st.hd(5, p.mlinestyle_dict);
    st.hd(3, p.nod);
    st.d.bs(1); // TSTACKALIGN
    st.d.bs(70); // TSTACKSIZE
    st.tv(""); // HYPERLINKBASE
    st.tv(""); // STYLESHEET
    st.hd(5, p.layout_dict);
    st.hd(5, p.plotsettings_dict);
    st.hd(5, p.plotstyle_dict);
    st.hd(5, p.material_dict);
    st.hd(5, p.color_dict);
    st.hd(5, p.visualstyle_dict);
    if at_least(v, CadVersion::R2013) {
        st.hd(5, 0);
    }
    // CELWEIGHT ByLayer (29), LWDISPLAY off, XEDIT on, EXTNAMES, colour-dependent plot
    // styles.
    st.d.bl(29 | 0x200 | 0x800 | 0x2000);
    st.d.bs(db.insunits);
    st.d.bs(0); // CEPSNTYPE
    st.tv(&guid(p.stamp.seed)); // FINGERPRINTGUID
    st.tv(&guid(p.stamp.seed ^ 0x5555)); // VERSIONGUID
    st.d.rc(127); // SORTENTS
    st.d.rc(0); // INDEXCTL
    st.d.rc(1); // HIDETEXT
    st.d.rc(0); // XCLIPFRAME
    st.d.rc(2); // DIMASSOC
    st.d.rc(0); // HALOGAP
    st.d.bs(257); // OBSCUREDCOLOR
    st.d.bs(257); // INTERSECTIONCOLOR
    st.d.rc(0); // OBSCUREDLTYPE
    st.d.rc(0); // INTERSECTIONDISPLAY
    st.tv(""); // PROJECTNAME
    st.hd(5, p.ps.record);
    st.hd(5, p.ms.record);
    st.hd(5, p.ltype_bylayer);
    st.hd(5, p.ltype_byblock);
    st.hd(5, p.ltype_continuous);
    st.d.bit(false); // CAMERADISPLAY
    st.d.bl(0);
    st.d.bl(0);
    st.d.bd(0.0);
    st.d.bd(2.0); // STEPSPERSEC
    st.d.bd(if metric { 50.0 } else { 6.0 }); // STEPSIZE
    st.d.bd(2.0); // 3DDWFPREC
    st.d.bd(50.0); // LENSLENGTH
    st.d.bd(0.0); // CAMERAHEIGHT
    st.d.rc(0); // SOLIDHIST
    st.d.rc(1); // SHOWHIST
    st.d.bd(if metric { 5.0 } else { 0.25 }); // PSOLWIDTH
    st.d.bd(if metric { 80.0 } else { 4.0 }); // PSOLHEIGHT
    st.d.bd(std::f64::consts::FRAC_PI_2); // LOFTANG1
    st.d.bd(std::f64::consts::FRAC_PI_2); // LOFTANG2
    st.d.bd(0.0); // LOFTMAG1
    st.d.bd(0.0); // LOFTMAG2
    st.d.bs(7); // LOFTPARAM
    st.d.rc(1); // LOFTNORMALS
    st.d.bd(37.795); // LATITUDE
    st.d.bd(-122.394); // LONGITUDE
    st.d.bd(0.0); // NORTHDIRECTION
    st.d.bl(-8000); // TIMEZONE
    st.d.rc(1); // LIGHTGLYPHDISPLAY
    st.d.rc(1); // TILEMODELIGHTSYNCH
    st.d.rc(2); // DWFFRAME
    st.d.rc(2); // DGNFRAME
    st.d.bit(true);
    st.d.cmc(index_color(1)); // INTERFERECOLOR
    st.hd(5, 0); // INTERFEREOBJVS
    st.hd(5, 0); // INTERFEREVPVS
    st.hd(5, 0); // DRAGVS
    st.d.rc(0); // CSHADOW
    st.d.bd(0.0); // shadow plane location
    for _ in 0..4 {
        st.d.bs(0);
    }
    framed(v, &HEADER_SENTINEL, &HEADER_END_SENTINEL, st)
}

/// The byte sequence release 2004 masks its file header with and fills gaps from.
pub(super) fn magic_sequence(n: usize) -> Vec<u8> {
    let mut seed: u32 = 1;
    (0..n)
        .map(|_| {
            seed = seed.wrapping_mul(0x343fd).wrapping_add(0x269ec3);
            (seed >> 16) as u8
        })
        .collect()
}

/// The first 0x80 bytes of a file: version, maintenance release, preview and summary
/// addresses, release and code page.
fn file_metadata(v: CadVersion, preview: u32, summary: u32) -> Vec<u8> {
    let mut m = vec![0u8; 0x80];
    m[..6].copy_from_slice(v.acadver().as_bytes());
    let before_2018 = v != CadVersion::R2018;
    m[0x0b] = file_maint_byte(v);
    m[0x0c] = 3;
    m[0x0d..0x11].copy_from_slice(&preview.to_le_bytes());
    // The writing application's release and, before 2018, its maintenance marker; the
    // same pair once more after the code page.
    m[0x11] = WRITER_RELEASE;
    m[0x12] = if before_2018 { 0xff } else { 0 };
    m[0x13..0x15].copy_from_slice(&30u16.to_le_bytes());
    if before_2018 {
        m[0x16] = WRITER_RELEASE;
        m[0x17] = 0xff;
    }
    m[0x20..0x24].copy_from_slice(&summary.to_le_bytes());
    m[0x28..0x2c].copy_from_slice(&0x80u32.to_le_bytes());
    m[0x38..0x3c].copy_from_slice(&471u32.to_le_bytes());
    if !before_2018 {
        // The file's and the writing application's full maintenance numbers.
        m[0x3c..0x40].copy_from_slice(&WRITER_MAINTENANCE.to_le_bytes());
        m[0x40..0x44].copy_from_slice(&WRITER_MAINTENANCE.to_le_bytes());
    }
    m
}

/// The release code of the writing application (the 2018 format).
const WRITER_RELEASE: u8 = 0x21;

/// The full maintenance number of the 2018 format.
const WRITER_MAINTENANCE: u32 = 421;

/// The maintenance byte of the file header: the release's maintenance number for 2007
/// to 2013 (50, 226, 125); 2018 files carry 0 there and the full number further on.
fn file_maint_byte(v: CadVersion) -> u8 {
    match v {
        CadVersion::R2007 => 50,
        CadVersion::R2010 => 226,
        CadVersion::R2013 => 125,
        CadVersion::R2018 => 0,
    }
}

fn round_up(n: usize, to: usize) -> usize {
    n.div_ceil(to) * to
}

// ---------------------------------------------------------------------------------------
// Release 2004 compression.

/// The 2004 LZ77 variant: a first literal run, then matches each followed by its
/// literal run, closed by 0x11. Matches reach back at most 0x4000 bytes. The input must
/// be empty or at least four bytes long.
fn compress18(src: &[u8]) -> Vec<u8> {
    const MIN_MATCH: usize = 3;
    const WINDOW: usize = 0x4000;
    let n = src.len();
    let mut out = Vec::with_capacity(n / 2 + 16);
    let mut head = vec![usize::MAX; 1 << 15];
    let hash = |i: usize| {
        ((usize::from(src[i]) << 10) ^ (usize::from(src[i + 1]) << 5) ^ usize::from(src[i + 2]))
            & 0x7fff
    };
    let mut pending: Option<(usize, usize)> = None;
    let mut lit_start = 0;
    let mut i = 0;
    while i + MIN_MATCH <= n {
        let k = hash(i);
        let cand = head[k];
        head[k] = i;
        // The first literal run cannot be 1 to 3 bytes long.
        let allowed = pending.is_some() || i >= 4;
        let mut found = None;
        if allowed && cand != usize::MAX && i - cand <= WINDOW {
            let mut l = 0;
            while i + l < n && src[cand + l] == src[i + l] {
                l += 1;
            }
            if l >= MIN_MATCH {
                found = Some((l, i - cand));
            }
        }
        if let Some((l, d)) = found {
            emit_run(&mut out, pending, &src[lit_start..i]);
            pending = Some((l, d));
            for j in i + 1..(i + l).min(n.saturating_sub(MIN_MATCH - 1)) {
                head[hash(j)] = j;
            }
            i += l;
            lit_start = i;
        } else {
            i += 1;
        }
    }
    emit_run(&mut out, pending, &src[lit_start..]);
    out.push(0x11);
    out
}

/// The 2004 format without matches: one literal run.
fn compress18_literal(src: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(src.len() + 8);
    emit_run(&mut out, None, src);
    out.push(0x11);
    out
}

/// A match (or the start of the stream) and the literal run after it.
fn emit_run(out: &mut Vec<u8>, m: Option<(usize, usize)>, lits: &[u8]) {
    let n = lits.len();
    match m {
        None => {
            if n > 0 {
                literal_length(out, n);
            }
        }
        Some((len, dist)) => {
            let bits = if (1..=3).contains(&n) { n } else { 0 };
            let t = dist - 1;
            if len <= 14 && dist <= 0x400 {
                out.push((((len + 1) << 4) | ((t & 3) << 2) | bits) as u8);
                out.push((t >> 2) as u8);
            } else {
                if len <= 0x21 {
                    out.push((0x1e + len) as u8);
                } else {
                    out.push(0x20);
                    long_length(out, len - 0x21);
                }
                out.push((((t & 0x3f) << 2) | bits) as u8);
                out.push((t >> 6) as u8);
            }
            if bits == 0 && n > 0 {
                literal_length(out, n);
            }
        }
    }
    out.extend_from_slice(lits);
}

/// A literal run length of four or more.
fn literal_length(out: &mut Vec<u8>, n: usize) {
    if n <= 0x12 {
        out.push((n - 3) as u8);
    } else {
        out.push(0);
        let mut m = n - 0x12;
        while m > 0xff {
            out.push(0);
            m -= 0xff;
        }
        out.push(m as u8);
    }
}

/// A match length of one or more in the long form.
fn long_length(out: &mut Vec<u8>, v: usize) {
    if v <= 0xff {
        out.push(v as u8);
    } else {
        out.push(0);
        let mut m = v - 0xff;
        while m > 0xff {
            out.push(0);
            m -= 0xff;
        }
        out.push(m as u8);
    }
}

// ---------------------------------------------------------------------------------------
// The release 2004 container (2010, 2013, 2018).

mod r2004 {
    use super::{
        Plan, Sections, compress18, compress18_literal, file_metadata, magic_sequence,
        page_checksum, round_up,
    };

    const DATA_PAGE: u32 = 0x4163_043b;
    const SECTION_MAP: u32 = 0x4163_003b;
    const PAGE_MAP: u32 = 0x4163_0e3b;

    /// A page of a data section: its page number, stored data size and start offset.
    struct PageRef {
        id: u32,
        size: u32,
        start: u64,
    }

    pub(super) fn write_file(p: &Plan, sections: Sections) -> Vec<u8> {
        let magic = magic_sequence(0x100);
        let mut file = vec![0u8; 0x100];
        let count = sections.map.len();
        // Section ids: the empty section 0, the others descending in map order.
        let id_of = |i: usize| if i == 0 { 0 } else { (count - i) as u32 };
        let mut pages: Vec<(u32, u32)> = Vec::new();
        let mut refs: Vec<Vec<PageRef>> = (0..count).map(|_| Vec::new()).collect();
        let mut addr_of_first: Vec<u64> = vec![0; count];
        for name in &sections.stream {
            let i = sections
                .map
                .iter()
                .position(|s| s.name == *name)
                .unwrap_or(0);
            let sec = &sections.map[i];
            for (k, chunk) in sec.data.chunks(sec.page_size).enumerate() {
                let mut page = chunk.to_vec();
                page.resize(sec.page_size, 0);
                let payload = if sec.compressed {
                    compress18(&page)
                } else {
                    page
                };
                let addr = file.len();
                if k == 0 {
                    addr_of_first[i] = addr as u64;
                }
                let size = round_up(32 + payload.len(), 0x20);
                let start = (k * sec.page_size) as u64;
                let data_ck = page_checksum(0, &payload);
                let mut hdr = [0u8; 32];
                hdr[0..4].copy_from_slice(&DATA_PAGE.to_le_bytes());
                hdr[4..8].copy_from_slice(&id_of(i).to_le_bytes());
                hdr[8..12].copy_from_slice(&(payload.len() as u32).to_le_bytes());
                hdr[12..16].copy_from_slice(&(size as u32).to_le_bytes());
                hdr[16..24].copy_from_slice(&start.to_le_bytes());
                hdr[28..32].copy_from_slice(&data_ck.to_le_bytes());
                let hdr_ck = page_checksum(data_ck, &hdr);
                hdr[24..28].copy_from_slice(&hdr_ck.to_le_bytes());
                let mask = 0x4164_536b ^ addr as u32;
                for w in hdr.chunks_mut(4) {
                    let x = u32::from_le_bytes([w[0], w[1], w[2], w[3]]) ^ mask;
                    w.copy_from_slice(&x.to_le_bytes());
                }
                file.extend_from_slice(&hdr);
                file.extend_from_slice(&payload);
                fill(&mut file, addr + size, &magic);
                let id = pages.len() as u32 + 1;
                pages.push((id, size as u32));
                refs[i].push(PageRef {
                    id,
                    size: payload.len() as u32,
                    start,
                });
            }
        }

        // The section map.
        let mut sm = Vec::new();
        let put = |v: &mut Vec<u8>, x: u32| v.extend_from_slice(&x.to_le_bytes());
        put(&mut sm, count as u32);
        put(&mut sm, 2);
        put(&mut sm, 0x7400);
        put(&mut sm, 0);
        put(&mut sm, count as u32);
        for (i, sec) in sections.map.iter().enumerate() {
            sm.extend_from_slice(&(sec.data.len() as u64).to_le_bytes());
            put(&mut sm, refs[i].len() as u32);
            put(&mut sm, sec.page_size as u32);
            put(&mut sm, 1);
            put(&mut sm, if sec.compressed { 2 } else { 1 });
            put(&mut sm, id_of(i));
            put(&mut sm, sec.encrypted);
            let mut name = [0u8; 64];
            name[..sec.name.len()].copy_from_slice(sec.name.as_bytes());
            sm.extend_from_slice(&name);
            for r in &refs[i] {
                put(&mut sm, r.id);
                put(&mut sm, r.size);
                sm.extend_from_slice(&r.start.to_le_bytes());
            }
        }
        let section_map_id = pages.len() as u32 + 1;
        let sm_size = system_page(&mut file, SECTION_MAP, &sm, compress18(&sm), &magic);
        pages.push((section_map_id, sm_size));

        // The page map lists every page, itself included; its literal-only encoding has a
        // size that does not depend on its content.
        let page_map_id = pages.len() as u32 + 1;
        let entries = pages.len() + 1;
        let pm_len = entries * 8;
        let pm_comp_len = compress18_literal(&vec![0u8; pm_len]).len();
        let pm_size = round_up(0x14 + pm_comp_len + 0x14, 0x20) as u32;
        pages.push((page_map_id, pm_size));
        let mut pm = Vec::with_capacity(pm_len);
        for &(id, size) in &pages {
            put(&mut pm, id);
            put(&mut pm, size);
        }
        let page_map_addr = file.len();
        let written = system_page(&mut file, PAGE_MAP, &pm, compress18_literal(&pm), &magic);
        debug_assert_eq!(written, pm_size);

        // The file header, at 0x80 and again at the end.
        let second = file.len() as u64;
        let mut h = [0u8; 0x6c];
        h[..12].copy_from_slice(b"AcFssFcAJMB\0");
        h[0x10..0x14].copy_from_slice(&0x6cu32.to_le_bytes());
        h[0x14..0x18].copy_from_slice(&4u32.to_le_bytes());
        h[0x24..0x28].copy_from_slice(&1u32.to_le_bytes());
        h[0x28..0x2c].copy_from_slice(&page_map_id.to_le_bytes());
        // The end of the last page, counted like the page map address from 0x100.
        h[0x2c..0x34].copy_from_slice(&(second - 0x100).to_le_bytes());
        h[0x34..0x3c].copy_from_slice(&second.to_le_bytes());
        h[0x40..0x44].copy_from_slice(&(pages.len() as u32).to_le_bytes());
        h[0x44..0x48].copy_from_slice(&0x20u32.to_le_bytes());
        h[0x48..0x4c].copy_from_slice(&0x80u32.to_le_bytes());
        h[0x4c..0x50].copy_from_slice(&0x40u32.to_le_bytes());
        h[0x50..0x54].copy_from_slice(&page_map_id.to_le_bytes());
        h[0x54..0x5c].copy_from_slice(&(page_map_addr as u64 - 0x100).to_le_bytes());
        h[0x5c..0x60].copy_from_slice(&section_map_id.to_le_bytes());
        h[0x60..0x64].copy_from_slice(&(pages.len() as u32).to_le_bytes());
        let crc = crc32fast::hash(&h);
        h[0x68..0x6c].copy_from_slice(&crc.to_le_bytes());
        for (b, m) in h.iter_mut().zip(&magic) {
            *b ^= m;
        }
        let index = |name: &str| sections.map.iter().position(|s| s.name == name);
        let first = |name: &str| index(name).map_or(0, |i| addr_of_first[i] as u32 + 0x20);
        let meta = file_metadata(p.ver, first("AcDb:Preview"), first("AcDb:SummaryInfo"));
        file[..0x80].copy_from_slice(&meta);
        file[0x80..0xec].copy_from_slice(&h);
        file[0xec..0x100].copy_from_slice(&magic[0xec..0x100]);
        file.extend_from_slice(&h);
        file
    }

    /// A system page: its 0x14-byte header, the compressed data, a closing header with the
    /// sizes and checksum zeroed, padding to 0x20. Returns the page size.
    fn system_page(file: &mut Vec<u8>, kind: u32, data: &[u8], comp: Vec<u8>, magic: &[u8]) -> u32 {
        let addr = file.len();
        let mut hdr = [0u8; 0x14];
        hdr[0..4].copy_from_slice(&kind.to_le_bytes());
        hdr[4..8].copy_from_slice(&(data.len() as u32).to_le_bytes());
        hdr[8..12].copy_from_slice(&(comp.len() as u32).to_le_bytes());
        hdr[12..16].copy_from_slice(&2u32.to_le_bytes());
        let ck = page_checksum(page_checksum(0, &hdr), &comp);
        hdr[16..20].copy_from_slice(&ck.to_le_bytes());
        file.extend_from_slice(&hdr);
        file.extend_from_slice(&comp);
        let mut tail = [0u8; 0x14];
        tail[0..4].copy_from_slice(&kind.to_le_bytes());
        tail[12..16].copy_from_slice(&2u32.to_le_bytes());
        file.extend_from_slice(&tail);
        let size = round_up(file.len() - addr, 0x20);
        fill(file, addr + size, magic);
        size as u32
    }

    /// Pads the file to a length with bytes of the magic sequence.
    fn fill(file: &mut Vec<u8>, to: usize, magic: &[u8]) {
        let mut k = 0;
        while file.len() < to {
            file.push(magic[k % magic.len()]);
            k += 1;
        }
    }
}

// ---------------------------------------------------------------------------------------
// Reed–Solomon coding and the random encoder of release 2007.

/// A Reed–Solomon (255, k) code over GF(256) with a primitive polynomial, generator roots
/// α¹ … α^(255−k). A block is its k data bytes followed by its parity bytes.
#[derive(Debug)]
struct Rs {
    k: usize,
    alpha_to: [u8; 256],
    index_of: [i16; 256],
    /// The generator polynomial in index form (−1 for a zero coefficient).
    gen_poly: Vec<i16>,
}

/// Recover the data bytes only when every codeword has valid parity.
pub(super) fn checked_codewords(
    coded: &[u8],
    blocks: usize,
    system: bool,
    interleave: bool,
) -> Option<Vec<u8>> {
    let coded = coded.get(..blocks.checked_mul(255)?)?;
    let rs = if system { Rs::system() } else { Rs::data() };
    let mut out = Vec::with_capacity(blocks * rs.k);
    for b in 0..blocks {
        let read = |j: usize| {
            if interleave {
                coded[j * blocks + b]
            } else if j < rs.k {
                coded[b * rs.k + j]
            } else {
                coded[blocks * rs.k + b * rs.parity_len() + j - rs.k]
            }
        };
        let start = out.len();
        out.extend((0..rs.k).map(read));
        if !rs
            .parity(&out[start..])
            .into_iter()
            .eq((rs.k..255).map(read))
        {
            return None;
        }
    }
    Some(out)
}

impl Rs {
    /// The code of data pages: (255, 251) over x⁸ + x⁴ + x³ + x² + 1.
    fn data() -> Self {
        Self::new(0x11d, 251)
    }

    /// The code of system pages: (255, 239) over x⁸ + x⁶ + x⁵ + x³ + 1.
    fn system() -> Self {
        Self::new(0x169, 239)
    }

    fn new(poly: u16, k: usize) -> Self {
        let mut alpha_to = [0u8; 256];
        let mut index_of = [-1i16; 256];
        let mut x: u16 = 1;
        for (i, slot) in alpha_to.iter_mut().enumerate().take(255) {
            *slot = x as u8;
            index_of[x as usize] = i as i16;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= poly;
            }
        }
        let r = 255 - k;
        // g(x) = Π (x − α^i), i = 1..=r, coefficients in polynomial form, lowest first.
        let mut g = vec![0u8; r + 1];
        g[0] = 1;
        for i in 1..=r {
            let root = alpha_to[i % 255];
            for j in (1..=i).rev() {
                g[j] = g[j - 1] ^ gf_mul(&alpha_to, &index_of, g[j], root);
            }
            g[0] = gf_mul(&alpha_to, &index_of, g[0], root);
        }
        let gen_poly = g.iter().map(|&c| index_of[c as usize]).collect();
        Self {
            k,
            alpha_to,
            index_of,
            gen_poly,
        }
    }

    fn parity_len(&self) -> usize {
        255 - self.k
    }

    /// The parity of k data bytes: the remainder of x^(255−k)·d(x) by g(x), where data
    /// byte i is the coefficient of x^i.
    fn parity(&self, data: &[u8]) -> Vec<u8> {
        let r = self.parity_len();
        let mut bb = vec![0u8; r];
        for i in (0..self.k).rev() {
            let feedback = self.index_of[(data[i] ^ bb[r - 1]) as usize];
            if feedback >= 0 {
                for j in (1..r).rev() {
                    bb[j] = if self.gen_poly[j] >= 0 {
                        bb[j - 1] ^ self.alpha_to[((self.gen_poly[j] + feedback) % 255) as usize]
                    } else {
                        bb[j - 1]
                    };
                }
                bb[0] = self.alpha_to[((self.gen_poly[0] + feedback) % 255) as usize];
            } else {
                for j in (1..r).rev() {
                    bb[j] = bb[j - 1];
                }
                bb[0] = 0;
            }
        }
        bb
    }

    /// Encodes data in blocks of k bytes (the last filled with padding), each followed by
    /// its parity; interleaved, byte j of block b goes to position j·blocks + b, otherwise
    /// all data blocks come first and the parity blocks after them.
    fn encode(&self, data: &[u8], interleave: bool, rnd: &mut Rnd) -> Vec<u8> {
        let blocks = data.len().div_ceil(self.k).max(1);
        let r = self.parity_len();
        let mut words: Vec<Vec<u8>> = Vec::with_capacity(blocks);
        for b in 0..blocks {
            let mut d: Vec<u8> =
                data[(b * self.k).min(data.len())..((b + 1) * self.k).min(data.len())].to_vec();
            while d.len() < self.k {
                d.push(rnd.pad_byte());
            }
            let par = self.parity(&d);
            d.extend(par);
            words.push(d);
        }
        let mut out = vec![0u8; blocks * 255];
        if interleave {
            for (b, w) in words.iter().enumerate() {
                for (j, &x) in w.iter().enumerate() {
                    out[j * blocks + b] = x;
                }
            }
        } else {
            for (b, w) in words.iter().enumerate() {
                out[b * self.k..(b + 1) * self.k].copy_from_slice(&w[..self.k]);
                let base = blocks * self.k + b * r;
                out[base..base + r].copy_from_slice(&w[self.k..]);
            }
        }
        out
    }
}

fn gf_mul(alpha_to: &[u8; 256], index_of: &[i16; 256], a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        return 0;
    }
    let s = (index_of[a as usize] + index_of[b as usize]) % 255;
    alpha_to[s as usize]
}

/// The pseudo-random encoder release 2007 draws CRC seed encodings, check values and
/// padding from.
#[derive(Debug)]
struct Rnd {
    table: Vec<u32>,
    index: usize,
    padding: Vec<u8>,
    pad_pos: usize,
}

impl Rnd {
    fn new(seed: u64) -> Self {
        let mut table = vec![0u32; 0x270];
        table[0] = (seed as u32).wrapping_mul(0x343fd).wrapping_add(0x269ec3);
        table[1] = ((seed >> 32) as u32)
            .wrapping_mul(0x343fd)
            .wrapping_add(0x269ec3);
        let mut value = table[1];
        for (i, t) in table.iter_mut().enumerate().skip(2) {
            value = ((value >> 0x1e) ^ value)
                .wrapping_mul(0x6c07_8965)
                .wrapping_add(i as u32);
            *t = value;
        }
        let mut index = 0;
        let mut padding = Vec::with_capacity(0x200);
        for _ in 0..0x80 {
            if index >= 0x270 {
                index = 0;
            }
            padding.extend_from_slice(&table[index].to_le_bytes());
            index += 1;
        }
        Self {
            table,
            index,
            padding,
            pad_pos: 0,
        }
    }

    fn next_u64(&mut self) -> u64 {
        self.index += 2;
        if self.index >= 0x270 {
            self.index = 0;
        }
        u64::from(self.table[self.index]) | (u64::from(self.table[self.index + 1]) << 32)
    }

    /// Ten bits of a value spread over 64 random bits.
    fn encode(&mut self, value: u32) -> u64 {
        let random = self.next_u64();
        let mut lo = (random & 0xdf7d_f7df) as u32;
        let mut hi = ((random >> 32) & 0xf7df_7df7) as u32;
        let set = |v: u32, bit: u32| v & bit != 0;
        for (vb, mask) in [
            (0x200, 0x20),
            (0x100, 0x800),
            (0x80, 0x2_0000),
            (0x40, 0x80_0000),
            (0x20, 0x2000_0000),
        ] {
            if set(value, vb) {
                lo |= mask;
            }
        }
        for (vb, mask) in [
            (0x10, 0x08),
            (0x8, 0x200),
            (0x4, 0x8000),
            (0x2, 0x20_0000),
            (0x1, 0x800_0000),
        ] {
            if set(value, vb) {
                hi |= mask;
            }
        }
        u64::from(lo) | (u64::from(hi) << 32)
    }

    fn pad_byte(&mut self) -> u8 {
        let b = self.padding[self.pad_pos % self.padding.len()];
        self.pad_pos += 1;
        b
    }
}

/// The rotation release 2007 builds its check data with.
fn rotate_encode(value: u64, control: u64) -> u64 {
    value.rotate_left((control & 0x1f) as u32)
}

// ---------------------------------------------------------------------------------------
// The release 2007 container.

mod r2007 {
    use super::{
        Plan, Rnd, Rs, Sections, crc64_mirrored, crc64_normal, file_metadata, r21_checksum,
        rotate_encode, round_up, update_seed1, update_seed2,
    };

    /// Where the page map's offsets count from.
    pub(super) const BASE: usize = 0x480;

    /// A page of a data section as the section map lists it.
    struct PageInfo {
        offset: u64,
        size: u64,
        id: u64,
        len: u64,
        checksum: u64,
        crc: u64,
    }

    /// An encoded system page and the values the file header records for it.
    struct SystemPage {
        bytes: Vec<u8>,
        crc_uncompressed: u64,
        crc_compressed: u64,
        factor: u64,
        len: u64,
    }

    /// The page size of a system page holding `len` bytes: the coded data must fit at least
    /// twice, and at least 0x400 bytes.
    pub(super) fn system_page_size(len: usize) -> usize {
        let aligned = round_up(len, 8);
        let size = (aligned * 2).div_ceil(239) * 255;
        if size < 0x400 {
            0x400
        } else {
            round_up(size, 0x20)
        }
    }

    /// A system page: CRCs of the data, the data (stored uncompressed) padded to 8 bytes and
    /// repeated as often as the page allows, Reed–Solomon coded and interleaved, padded.
    fn system_page(data: &[u8], crc_seed: u64, rs: &Rs, rnd: &mut Rnd) -> SystemPage {
        let crc = crc64_mirrored(update_seed1(crc_seed, data.len()), data);
        let mut padded = data.to_vec();
        padded.resize(round_up(data.len(), 8), 0);
        let size = system_page_size(data.len());
        let factor = (size / 255 * 239) / padded.len();
        let buf: Vec<u8> = padded.repeat(factor);
        let mut bytes = rs.encode(&buf, true, rnd);
        while bytes.len() < size {
            bytes.push(rnd.pad_byte());
        }
        SystemPage {
            bytes,
            crc_uncompressed: crc,
            crc_compressed: crc,
            factor: factor as u64,
            len: data.len() as u64,
        }
    }

    pub(super) fn write_file(p: &Plan, sections: Sections) -> Vec<u8> {
        let crc_seed = 0u64;
        let random_seed = super::mix(p.stamp.seed) & 0xffff_ffff;
        let mut rnd = Rnd::new(random_seed);
        let data_rs = Rs::data();
        let sys_rs = Rs::system();
        let mut body: Vec<u8> = Vec::new();
        let mut pages: Vec<(u64, u64)> = Vec::new();
        let mut infos: Vec<Vec<PageInfo>> = sections.map.iter().map(|_| Vec::new()).collect();
        // Where the first page of each section ends, counted from the start of the pages.
        let mut first_page_end: Vec<u64> = vec![0; sections.map.len()];
        for name in &sections.stream {
            let i = sections
                .map
                .iter()
                .position(|s| s.name == *name)
                .unwrap_or(0);
            let sec = &sections.map[i];
            for (k, chunk) in sec.data.chunks(sec.max_size_21).enumerate() {
                let checksum = r21_checksum(crc_seed, chunk);
                let crc = crc64_mirrored(update_seed1(crc_seed, chunk.len()), chunk);
                let mut padded = chunk.to_vec();
                padded.resize(round_up(chunk.len(), 8), 0);
                let coded = data_rs.encode(&padded, sec.encoding == 4, &mut rnd);
                let size = round_up(coded.len(), 0x20);
                let offset = body.len() as u64;
                if k == 0 {
                    first_page_end[i] = offset + size as u64;
                }
                body.extend_from_slice(&coded);
                body.resize(offset as usize + size, 0);
                let id = pages.len() as u64 + 1;
                pages.push((size as u64, id));
                infos[i].push(PageInfo {
                    offset: (k * sec.max_size_21) as u64,
                    size: size as u64,
                    id,
                    len: chunk.len() as u64,
                    checksum: u64::from(checksum),
                    crc,
                });
            }
        }

        // The section map.
        let mut sm: Vec<u8> = Vec::new();
        let put = |v: &mut Vec<u8>, x: u64| v.extend_from_slice(&x.to_le_bytes());
        for (i, sec) in sections.map.iter().enumerate().skip(1) {
            let name: Vec<u16> = sec.name.encode_utf16().collect();
            put(&mut sm, sec.data.len() as u64);
            put(&mut sm, sec.max_size_21 as u64);
            put(&mut sm, u64::from(sec.encrypted));
            put(&mut sm, u64::from(sec.hash));
            put(&mut sm, (name.len() as u64 + 1) * 2);
            put(&mut sm, 0);
            put(&mut sm, u64::from(sec.encoding));
            put(&mut sm, infos[i].len() as u64);
            for u in name {
                sm.extend_from_slice(&u.to_le_bytes());
            }
            sm.extend_from_slice(&[0, 0]);
            for pg in &infos[i] {
                put(&mut sm, pg.offset);
                put(&mut sm, pg.size);
                put(&mut sm, pg.id);
                put(&mut sm, pg.len);
                put(&mut sm, pg.len);
                put(&mut sm, pg.checksum);
                put(&mut sm, pg.crc);
            }
        }
        let section_map = system_page(&sm, crc_seed, &sys_rs, &mut rnd);
        let sm_id = pages.len() as u64 + 1;
        body.extend_from_slice(&section_map.bytes);
        pages.push((section_map.bytes.len() as u64, sm_id));
        let sm2_id = pages.len() as u64 + 1;
        body.extend_from_slice(&section_map.bytes);
        pages.push((section_map.bytes.len() as u64, sm2_id));

        // The page map lists every page, its own two copies included.
        let entries = pages.len() + 2;
        let pm_size = system_page_size(entries * 16) as u64;
        let pm_id = pages.len() as u64 + 1;
        pages.push((pm_size, pm_id));
        let pm2_id = pages.len() as u64 + 1;
        pages.push((pm_size, pm2_id));
        let mut pm = Vec::with_capacity(entries * 16);
        for &(size, id) in &pages {
            put(&mut pm, size);
            put(&mut pm, id);
        }
        let page_map = system_page(&pm, crc_seed, &sys_rs, &mut rnd);
        debug_assert_eq!(page_map.bytes.len() as u64, pm_size);
        let pm_offset = body.len() as u64;
        body.extend_from_slice(&page_map.bytes);
        let pm2_offset = body.len() as u64;
        body.extend_from_slice(&page_map.bytes);
        let header2_offset = body.len() as u64;
        let file_size = (BASE + body.len() + 0x400) as u64;

        // The file header.
        let mut h = [0u8; 0x110];
        let mut set = |at: usize, v: u64| h[at..at + 8].copy_from_slice(&v.to_le_bytes());
        set(0x00, 0x70);
        set(0x08, file_size);
        set(0x10, page_map.crc_compressed);
        set(0x18, page_map.factor);
        set(0x28, pm2_offset);
        set(0x30, pm2_id);
        set(0x38, pm_offset);
        set(0x40, pm_id);
        set(0x48, header2_offset);
        set(0x50, page_map.len);
        set(0x58, page_map.len);
        set(0x60, pages.len() as u64);
        set(0x68, pages.len() as u64);
        set(0x70, 0x20);
        set(0x78, 0x40);
        set(0x80, page_map.crc_uncompressed);
        set(0x88, 0xf800);
        set(0x90, 4);
        set(0x98, 1);
        set(0xa0, sections.map.len() as u64);
        set(0xa8, section_map.crc_uncompressed);
        set(0xb0, section_map.len);
        set(0xb8, sm2_id);
        set(0xc0, sm_id);
        set(0xc8, section_map.len);
        set(0xd0, section_map.crc_compressed);
        set(0xd8, section_map.factor);
        set(0xe8, 0x60100);
        set(0xf0, crc_seed);
        set(0x100, random_seed);
        let sections_seed = rnd.encode(crc_seed as u32);
        let pages_seed = rnd.encode(crc_seed as u32);
        let random1 = rnd.next_u64();
        let random2 = rnd.next_u64();
        let seed_check = rnd.encode(crc_seed as u32);
        let normal = check_normal(random1, random2);
        let mirrored = check_mirrored(random1, random2, normal);
        let seed_encoded = rnd.encode(crc_seed as u32);
        let mut set = |at: usize, v: u64| h[at..at + 8].copy_from_slice(&v.to_le_bytes());
        set(0xe0, sections_seed);
        set(0x20, pages_seed);
        set(0xf8, seed_encoded);
        let header_crc = crc64_normal(update_seed2(0, h.len()), &h);
        h[0x108..0x110].copy_from_slice(&header_crc.to_le_bytes());

        // The header is stored uncompressed: its size negated.
        let data_crc = crc64_normal(update_seed2(0, h.len()), &h);
        let seq1 = rnd.next_u64();
        let seq2 = rotate_encode(seq1, seq1);
        let mut seq = seq1.to_le_bytes().to_vec();
        seq.extend_from_slice(&seq2.to_le_bytes());
        let seq_crc = crc64_normal(update_seed1(0, 16), &seq);
        let mut block = Vec::with_capacity(32 + h.len());
        block.extend_from_slice(&seq_crc.to_le_bytes());
        block.extend_from_slice(&seq1.to_le_bytes());
        block.extend_from_slice(&data_crc.to_le_bytes());
        // The stored length (negative: not compressed) and a second length of 0.
        block.extend_from_slice(&(-(h.len() as i32)).to_le_bytes());
        block.extend_from_slice(&0i32.to_le_bytes());
        block.extend_from_slice(&h);
        while block.len() % 8 != 0 {
            block.push(rnd.pad_byte());
        }
        let mut pre = Vec::with_capacity(3 * 239);
        while pre.len() + block.len() <= 3 * 239 {
            pre.extend_from_slice(&block);
        }
        while pre.len() < 3 * 239 {
            pre.push(rnd.pad_byte());
        }
        let mut page = sys_rs.encode(&pre, true, &mut rnd);
        while page.len() < 0x400 {
            page.push(rnd.pad_byte());
        }
        for (k, v) in [normal, mirrored, random1, random2, seed_check]
            .into_iter()
            .enumerate()
        {
            page[0x3d8 + k * 8..0x3e0 + k * 8].copy_from_slice(&v.to_le_bytes());
        }

        let index = |name: &str| sections.map.iter().position(|s| s.name == name);
        // The preview and summary addresses of release 2007 point past the section's first
        // page (readers check them against that position).
        let first =
            |name: &str| index(name).map_or(0, |i| (BASE as u64 + first_page_end[i]) as u32);
        let mut file = file_metadata(p.ver, first("AcDb:Preview"), first("AcDb:SummaryInfo"));
        file.extend_from_slice(&page);
        debug_assert_eq!(file.len(), BASE);
        file.extend_from_slice(&body);
        file.extend_from_slice(&page);
        file
    }

    /// The first check value: a normal CRC over eight rotations of the random values.
    pub(super) fn check_normal(r1: u64, r2: u64) -> u64 {
        let mut b = [0u64; 8];
        b[0] = rotate_encode(r1, r2);
        b[1] = rotate_encode(b[0], b[0]);
        b[2] = rotate_encode(r2, b[1]);
        b[3] = rotate_encode(b[2], b[2]);
        b[4] = rotate_encode(r1, b[3]);
        b[5] = rotate_encode(b[4], b[4]);
        b[6] = rotate_encode(b[5], b[5]);
        b[7] = rotate_encode(b[6], b[6]);
        let bytes: Vec<u8> = b.iter().flat_map(|v| v.to_le_bytes()).collect();
        crc64_normal(!r2, &bytes)
    }

    /// The second check value: a mirrored CRC mixing in the first.
    pub(super) fn check_mirrored(r1: u64, r2: u64, normal: u64) -> u64 {
        let mut b = [0u64; 8];
        b[0] = rotate_encode(r1, r2);
        b[1] = rotate_encode(normal, b[0]);
        b[2] = rotate_encode(r2, b[1]);
        b[3] = rotate_encode(normal, b[2]);
        b[4] = rotate_encode(r1, b[3]);
        b[5] = rotate_encode(normal, b[4]);
        b[6] = rotate_encode(r2, b[5]);
        b[7] = rotate_encode(b[6], b[6]);
        let bytes: Vec<u8> = b.iter().flat_map(|v| v.to_le_bytes()).collect();
        crc64_mirrored(!r1, &bytes)
    }
}

#[cfg(test)]
mod tests {

    #[test]
    fn layout_names_are_unique_as_the_layout_dictionary_compares_them() {
        // capital sharp s (U+1E9E) keeps its case in the dictionary's comparison, so it and
        // ß are two layouts; names differing only in ASCII case are one
        assert!(
            super::check_layout_names(["Model", "\u{1e9e}-Detail", "\u{df}-Detail"].into_iter())
                .is_ok()
        );
        assert!(super::check_layout_names(["Model", "Detail", "DETAIL"].into_iter()).is_err());
        assert!(super::check_layout_names(["Model", "model"].into_iter()).is_err());
    }

    #[test]
    fn a_negative_zero_bit_double_is_written_as_zero() {
        // the zero test ignores the sign bit, so -0.0 reads back as 0.0
        for v in [0.0, -0.0] {
            let mut w = super::BitWriter {
                buf: Vec::new(),
                len: 0,
            };
            w.bd(v);
            assert_eq!((w.len, w.get(0), w.get(1)), (2, true, false));
        }
        let mut w = super::BitWriter {
            buf: Vec::new(),
            len: 0,
        };
        w.bd(-1.0);
        assert_eq!(w.len, 66);
    }
    use super::*;
    use crate::formats::cad::{CadLayer, DRAWING_CLASSES, LwVertex, drawing_sample};

    const ALL: [CadVersion; 4] = [
        CadVersion::R2007,
        CadVersion::R2010,
        CadVersion::R2013,
        CadVersion::R2018,
    ];

    fn stamp() -> Stamp {
        Stamp {
            day: 2_461_000,
            ms: 43_200_000,
            seed: 0x1234_5678_9abc_def0,
        }
    }

    /// A database with every entity kind, a block and its insert, an off layer, a frozen
    /// layer, an extra linetype and a true-colour entity.
    fn sample() -> CadDatabase {
        let mut db = CadDatabase::new();
        db.insunits = 4;
        db.surfu = 9;
        db.surfv = 11;
        let mut off = CadLayer::new("Hidden");
        off.on = false;
        off.color = 3;
        off.linetype = "DASHED".into();
        db.layers.push(off);
        let mut frozen = CadLayer::new("Frozen");
        frozen.frozen = true;
        frozen.plot = false;
        frozen.true_color = Some([10, 200, 30]);
        frozen.line_weight = 50;
        db.layers.push(frozen);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let p = Point3::new;
        db.blocks.push(CadBlock {
            name: "Bolt".into(),
            base: p(1.0, 1.0, 0.0),
            entities: vec![
                CadEntity::new(
                    0,
                    CadKind::Circle {
                        center: p(1.0, 1.0, 0.0),
                        radius: 0.5,
                        normal: z,
                    },
                ),
                CadEntity::new(
                    0,
                    CadKind::Line {
                        start: p(0.0, 1.0, 0.0),
                        end: p(2.0, 1.0, 0.0),
                    },
                ),
            ],
        });
        let mut ents = vec![
            CadEntity::new(
                0,
                CadKind::Line {
                    start: p(0.0, 0.0, 0.0),
                    end: p(10.0, 5.0, 0.0),
                },
            ),
            CadEntity::new(
                0,
                CadKind::Line {
                    start: p(1.0, 2.0, 3.0),
                    end: p(4.0, 5.0, 6.5),
                },
            ),
            CadEntity::new(
                1,
                CadKind::Circle {
                    center: p(5.0, 5.0, 0.0),
                    radius: 2.5,
                    normal: z,
                },
            ),
            CadEntity::new(
                0,
                CadKind::Arc {
                    center: p(0.0, 0.0, 1.0),
                    radius: 3.0,
                    start_angle: 0.25,
                    end_angle: 2.0,
                    normal: Vector3::new(0.0, 0.6, 0.8),
                },
            ),
            CadEntity::new(
                0,
                CadKind::Ellipse {
                    center: p(20.0, 0.0, 0.0),
                    major_axis: Vector3::new(4.0, 0.0, 0.0),
                    normal: z,
                    ratio: 0.5,
                    start: 0.0,
                    end: std::f64::consts::TAU,
                },
            ),
            CadEntity::new(
                0,
                CadKind::Spline {
                    degree: 3,
                    knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    control_points: vec![
                        p(0.0, 10.0, 0.0),
                        p(1.0, 12.0, 0.0),
                        p(3.0, 12.0, 0.0),
                        p(4.0, 10.0, 0.0),
                    ],
                    weighted_points: Vec::new(),
                    weights: vec![1.0, 0.7, 0.7, 1.0],
                    rational: true,
                    knot_tolerance: 1e-9,
                    closed: false,
                    periodic: false,
                    ends_match: false,
                    fit: None,
                    control_hull: false,
                },
            ),
            CadEntity::new(
                0,
                CadKind::Spline {
                    degree: 2,
                    knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
                    control_points: vec![
                        p(10.0, 10.0, 0.0),
                        p(11.0, 12.0, 0.0),
                        p(13.0, 12.0, 0.0),
                        p(14.0, 10.0, 1.0),
                    ],
                    weighted_points: Vec::new(),
                    weights: Vec::new(),
                    rational: false,
                    knot_tolerance: 1e-9,
                    closed: false,
                    periodic: false,
                    ends_match: false,
                    fit: None,
                    control_hull: false,
                },
            ),
            CadEntity::new(
                0,
                CadKind::LwPolyline {
                    vertices: vec![
                        LwVertex {
                            x: 0.0,
                            y: 0.0,
                            bulge: 0.0,
                        },
                        LwVertex {
                            x: 5.0,
                            y: 0.0,
                            bulge: 0.5,
                        },
                        LwVertex {
                            x: 5.0,
                            y: 5.0,
                            bulge: 0.0,
                        },
                    ],
                    elevation: 2.0,
                    normal: z,
                    closed: true,
                },
            ),
            CadEntity::new(
                0,
                CadKind::LwPolyline {
                    vertices: vec![
                        LwVertex {
                            x: 1.0,
                            y: 1.0,
                            bulge: 0.0,
                        },
                        LwVertex {
                            x: 2.0,
                            y: 3.0,
                            bulge: 0.0,
                        },
                    ],
                    elevation: 0.0,
                    normal: Vector3::new(1.0, 0.0, 0.0),
                    closed: false,
                },
            ),
            CadEntity::new(
                0,
                CadKind::Polyline3d {
                    points: vec![p(0.0, 0.0, 0.0), p(1.0, 0.0, 1.0), p(1.0, 1.0, 2.0)],
                    closed: true,
                },
            ),
            CadEntity::new(
                0,
                CadKind::PolyfaceMesh {
                    vertices: vec![
                        p(0.0, 0.0, 0.0),
                        p(1.0, 0.0, 0.0),
                        p(1.0, 1.0, 0.0),
                        p(0.0, 1.0, 0.0),
                        p(0.5, 0.5, 1.0),
                    ],
                    faces: vec![[1, 2, 3, 4], [1, 2, 5, 0], [2, 3, 5, 0]],
                },
            ),
            CadEntity::new(0, CadKind::Point(p(7.0, 8.0, 9.0))),
            CadEntity::new(
                0,
                CadKind::Insert {
                    block: 0,
                    position: p(30.0, 30.0, 0.0),
                    scale: [2.0, 2.0, 2.0],
                    rotation: 0.5,
                    normal: z,
                },
            ),
            CadEntity::new(
                2,
                CadKind::Insert {
                    block: 0,
                    position: p(40.0, 30.0, 0.0),
                    scale: [1.0, 1.5, 1.0],
                    rotation: 0.0,
                    normal: z,
                },
            ),
        ];
        ents[0].color = CadColor::Rgb([255, 128, 0]);
        ents[1].color = CadColor::Index(1);
        ents[3].color = CadColor::ByBlock;
        ents[11].invisible = true;
        db.entities = ents;
        db
    }

    /// An entity as the reader gives it back: a rational spline's control points kept
    /// multiplied by their weights, and given back divided by them.
    fn as_read(kind: &CadKind) -> CadKind {
        let mut kind = kind.clone();
        if let CadKind::Spline {
            control_points,
            weighted_points,
            weights,
            ..
        } = &mut kind
            && !weights.is_empty()
            && weighted_points.is_empty()
        {
            *weighted_points = control_points
                .iter()
                .zip(weights.iter())
                .map(|(q, &w)| Point3::new(q.x * w, q.y * w, q.z * w))
                .collect();
            *control_points = weighted_points
                .iter()
                .zip(weights.iter())
                .map(|(q, &w)| Point3::new(q.x / w, q.y / w, q.z / w))
                .collect();
        }
        kind
    }

    #[test]
    fn paged_dwg_entity_roundtrip() {
        use crate::formats::dwg_read::{Space, read_dwg};
        for db in [sample(), drawing_sample()] {
            for v in ALL {
                let file = write_dwg(&db, v).unwrap();
                let doc = read_dwg(&file).unwrap();
                if !db.blocks.is_empty() {
                    let drawing = doc.to_drawing().unwrap();
                    let symbol = drawing.sketch_symbol_by_name("Bolt").unwrap().unwrap();
                    assert_eq!(symbol.entities().len(), 2);
                    assert_eq!(
                        doc.block_base(doc.block_handles().next().unwrap()),
                        Some(db.blocks[0].base)
                    );
                }
                let mut model = Vec::new();
                let mut block = Vec::new();
                for &h in doc.objects.keys() {
                    if let Some(e) = doc.entity(h) {
                        match e.space {
                            Space::Model => model.push(e),
                            Space::Block(owner) => {
                                assert_eq!(
                                    doc.objects[&owner].symbol_name().as_deref(),
                                    Some("Bolt")
                                );
                                block.push(e.kind);
                            }
                            Space::Paper => panic!("model-only drawing"),
                        }
                    }
                }
                let expected = &db.entities;
                assert_eq!(model.len(), expected.len());
                for (e, src) in model.iter().zip(expected) {
                    assert_eq!(e.kind, as_read(&src.kind));
                    assert_eq!(e.color, src.color);
                    assert_eq!(e.invisible, src.invisible);
                    assert_eq!(
                        doc.objects[&e.layer].symbol_name().unwrap(),
                        db.layers[src.layer].name
                    );
                }
                assert_eq!(
                    block,
                    db.blocks
                        .iter()
                        .flat_map(|b| b.entities.iter().map(|e| e.kind.clone()))
                        .collect::<Vec<_>>()
                );
            }
        }
    }

    #[test]
    fn a_transparent_image_is_written_with_transparency_on() {
        let opaque = drawing_sample();
        let mut clear = opaque.clone();
        clear.images[1].transparent = true;
        for v in ALL {
            let (a, _) = write_indexed(&opaque, v, stamp()).unwrap();
            let (b, index) = write_indexed(&clear, v, stamp()).unwrap();
            let _ = check_file(&b, v, &index);
            // only the image's display flags change: 7, then 15
            assert_ne!(a, b, "{v:?}");
        }
        let (a, _) = write_indexed(&opaque, CadVersion::R2018, stamp()).unwrap();
        let (b, _) = write_indexed(&opaque, CadVersion::R2018, stamp()).unwrap();
        assert_eq!(a, b, "the writer is deterministic for a fixed stamp");
    }

    #[test]
    fn dwg_drawing_sample_reads_back_for_every_release() {
        let db = drawing_sample();
        assert_eq!(db.image_names(), ["logo", "logo_1"]);
        for v in ALL {
            let (file, index) = write_indexed(&db, v, stamp()).unwrap();
            let _ = check_file(&file, v, &index);
            let count = |t: u16| index.iter().filter(|o| o.1 == t).count();
            assert_eq!(count(ty::TEXT), 3);
            assert_eq!(count(ty::SOLID), 2);
            assert_eq!(count(ty::IMAGE), 3);
            assert_eq!(count(ty::IMAGEDEF), 2);
            assert_eq!(count(ty::IMAGEDEF_REACTOR), 3);
            assert_eq!(count(ty::RASTERVARIABLES), 1);
            assert_eq!(count(ty::LTYPE), 4);
            assert_eq!(count(ty::DICTIONARY), 15, "the image dictionary is added");
        }
        // Without images there are no image classes or objects.
        let mut plain = db.clone();
        plain
            .entities
            .retain(|e| !matches!(e.kind, CadKind::Image { .. }));
        assert_eq!(classes_of(&plain).len(), DRAWING_CLASSES.len());
        let (_, index) = write_indexed(&plain, CadVersion::R2018, stamp()).unwrap();
        assert!(index.iter().all(|o| o.1 < ty::IMAGE));
    }

    /// The drawing sample with its entities spread over three sheets, the second active.
    fn layouts_sample() -> CadDatabase {
        use crate::formats::cad::CadLayout;
        let mut db = drawing_sample();
        let mut ents = std::mem::take(&mut db.entities);
        let third = ents.split_off(7); // the images
        let second = ents.split_off(2);
        db.layouts = vec![
            CadLayout {
                name: "Sheet1".into(),
                paper: [420.0, 297.0],
                entities: ents,
            },
            CadLayout {
                name: "Details".into(),
                paper: [297.0, 210.0],
                entities: second,
            },
            CadLayout {
                name: "Sheet3".into(),
                paper: [841.0, 594.0],
                entities: third,
            },
        ];
        db.active_layout = 1;
        db
    }

    #[test]
    fn dwg_sheet_archives_keep_tab_order_dimensions_and_editable_content() {
        use crate::formats::drawing_read::read_drawing_archive;
        use cw_drawing::{drawing::Drawing, persistence::FileKind};
        let mut db = layouts_sample();
        db.measurement = 1;
        let file = write_dwg(&db, CadVersion::R2018).unwrap();
        for (member, kind) in [
            ("Document1.dwg", FileKind::Drawing),
            ("Document1.dwt", FileKind::Template),
        ] {
            let mut zip = cw_zip::ArchiveBuilder::new();
            zip.add_file(member, &file).unwrap();
            let bytes = zip.to_vec(cw_zip::WriterOptions::default()).unwrap();
            let imported = read_drawing_archive(&bytes).unwrap();
            assert_eq!(imported.kind, kind);
            let saved = imported.drawing.to_bytes(kind).unwrap();
            let (d, k) = Drawing::from_bytes(&saved).unwrap();
            assert_eq!(k, kind);
            assert_eq!(d.sheet_count(), 3);
            assert_eq!(d.active_sheet(), d.sheet_item(1).unwrap());
            for (i, l) in db.layouts.iter().enumerate() {
                let id = d.sheet_item(i).unwrap();
                let s = d.sheet(id).unwrap();
                assert_eq!(s.name(), l.name);
                assert!(!s.is_bordered());
                assert_eq!(
                    [d.sheet_width(id).unwrap(), d.sheet_height(id).unwrap()],
                    l.paper
                );
            }
            let first = d.sheet_item(0).unwrap();
            assert_eq!(d.sketch_count(first).unwrap(), 1);
            assert_eq!(d.sketches(first).unwrap()[0].entities().len(), 2);
            assert_eq!(d.text_count(d.active_sheet()).unwrap(), 3);
            assert_eq!(imported.database.image_handles().count(), 2);
        }
    }

    /// A visible spline on a sheet opens as a sketch spline: the drawing keeps the curve,
    /// draws it and writes it back when the drawing is exported.
    #[test]
    fn a_sheet_spline_opens_as_a_sketch_spline() {
        use crate::formats::drawing_cad::drawing_database;
        use crate::formats::drawing_read::read_drawing_archive;
        use cw_drawing::{dxf::DxfUnits, geometry2d::ViewGeometry, sketch::SketchEntity};
        let p = Point3::new;
        let cubic = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            control_points: vec![
                p(10.0, 10.0, 0.0),
                p(40.0, 60.0, 0.0),
                p(80.0, 20.0, 0.0),
                p(120.0, 70.0, 0.0),
                p(150.0, 30.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        let mut db = layouts_sample();
        db.measurement = 1;
        db.layouts[0].entities = vec![CadEntity::new(0, cubic.clone())];
        let file = write_dwg(&db, CadVersion::R2018).unwrap();
        let mut zip = cw_zip::ArchiveBuilder::new();
        zip.add_file("Document1.dwg", &file).unwrap();
        let bytes = zip.to_vec(cw_zip::WriterOptions::default()).unwrap();
        let d = read_drawing_archive(&bytes).unwrap().drawing;
        let first = d.sheet_item(0).unwrap();
        let sketches = d.sketches(first).unwrap();
        let [SketchEntity::Spline { nurbs }] = sketches[0].entities() else {
            panic!("{:?}", sketches[0].entities());
        };
        let CadKind::Spline {
            knots,
            control_points,
            ..
        } = &cubic
        else {
            unreachable!()
        };
        assert_eq!(nurbs.degree, 3);
        assert_eq!(&nurbs.knots, knots);
        assert_eq!(
            nurbs.control_points,
            control_points
                .iter()
                .map(|q| cw_math::Point2::new(q.x, q.y))
                .collect::<Vec<_>>()
        );
        assert!(!nurbs.periodic);
        // drawn through points on the curve, from its first control point to its last
        let pic = d.render_sheet(first).unwrap();
        let drawn = pic
            .layers
            .iter()
            .flat_map(|l| &l.primitives)
            .find_map(|q| match q {
                cw_drawing::render::Primitive::Shape {
                    geometry: ViewGeometry::Spline { points, nurbs, .. },
                    ..
                } => Some((points.clone(), nurbs.clone())),
                _ => None,
            })
            .expect("the spline is drawn");
        let near = |a: Option<&cw_math::Point2>, x: f64, y: f64| {
            a.is_some_and(|a| a.distance_to(cw_math::Point2::new(x, y)) < 1e-9)
        };
        assert_eq!(drawn.0.len(), 65);
        assert!(near(drawn.0.first(), 10.0, 10.0), "{:?}", drawn.0.first());
        assert!(near(drawn.0.last(), 150.0, 30.0), "{:?}", drawn.0.last());
        assert!(drawn.1.is_some());
        // and written back as a spline with the same definition
        let out = drawing_database(&[pic], 0, DxfUnits::Millimeters, 1.0);
        let written: Vec<_> = out.layouts[0]
            .entities
            .iter()
            .filter_map(|e| match &e.kind {
                CadKind::Spline {
                    degree,
                    knots,
                    control_points,
                    ..
                } => Some((*degree, knots.clone(), control_points.clone())),
                _ => None,
            })
            .collect();
        assert_eq!(written, [(3, knots.clone(), control_points.clone())]);
    }

    /// A sheet spline keeps its fit data, knot tolerance and control-hull flag through
    /// opening the drawing and exporting it again, as far as the DWG layout it is written
    /// in keeps them.
    #[test]
    fn a_sheet_spline_keeps_its_fit_data_and_hull_through_export() {
        use crate::formats::cad::SplineFit;
        use crate::formats::drawing_cad::drawing_database;
        use crate::formats::drawing_read::read_drawing_archive;
        use cw_drawing::{dxf::DxfUnits, sketch::SketchEntity};
        let p = Point3::new;
        let fit = SplineFit {
            points: vec![
                p(10.0, 10.0, 0.0),
                p(50.0, 40.0, 0.0),
                p(90.0, 15.0, 0.0),
                p(150.0, 30.0, 0.0),
            ],
            start_tangent: Vector3::new(1.0, 2.0, 0.0),
            end_tangent: Vector3::ZERO,
            tolerance: 0.0,
            parameterization: 0,
        };
        let cubic = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            control_points: vec![
                p(10.0, 10.0, 0.0),
                p(40.0, 60.0, 0.0),
                p(80.0, 20.0, 0.0),
                p(120.0, 70.0, 0.0),
                p(150.0, 30.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 2e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: Some(fit),
            control_hull: true,
        };
        let open = |db: &CadDatabase| {
            let file = write_dwg(db, CadVersion::R2018).unwrap();
            let mut zip = cw_zip::ArchiveBuilder::new();
            zip.add_file("Document1.dwg", &file).unwrap();
            let bytes = zip.to_vec(cw_zip::WriterOptions::default()).unwrap();
            read_drawing_archive(&bytes).unwrap().drawing
        };
        let entity = |d: &cw_drawing::drawing::Drawing| {
            let first = d.sheet_item(0).unwrap();
            let sketches = d.sketches(first).unwrap();
            let [SketchEntity::Spline { nurbs }] = sketches[0].entities() else {
                panic!("{:?}", sketches[0].entities());
            };
            *nurbs.entity.clone().expect("the entity's data")
        };
        let mut db = layouts_sample();
        db.measurement = 1;
        // chord-parameterized fit data goes out as the fit layout: its fit points and
        // tangents read back, the hull off. Custom parameterization goes out as the control
        // layout flagged as having fit data: the reader rebuilds fit data from the curve
        // (a point at each distinct knot), and the hull and knot tolerance read back
        for parameterization in [0, 15] {
            let mut kind = cubic.clone();
            if let CadKind::Spline { fit: Some(f), .. } = &mut kind {
                f.parameterization = parameterization;
            }
            db.layouts[0].entities = vec![CadEntity::new(0, kind)];
            let d = open(&db);
            let read = entity(&d);
            let kept = read.fit.clone().expect("fit data");
            assert_eq!(kept.parameterization, parameterization);
            if parameterization == 0 {
                assert_eq!(kept.points.len(), 4);
                assert_eq!(kept.start_tangent, cw_math::Vector2::new(1.0, 2.0));
                assert!(!read.control_hull);
            } else {
                assert_eq!(kept.points.len(), 3);
                assert_eq!(kept.points[1], cw_math::Point2::new(80.0, 42.5));
                assert!(read.control_hull);
                assert_eq!(read.knot_tolerance, 2e-9);
            }
            // exported again and reopened, the drawing's spline is the one it read
            let pic = d.render_sheet(d.sheet_item(0).unwrap()).unwrap();
            let mut out = drawing_database(&[pic], 0, DxfUnits::Millimeters, 1.0);
            out.measurement = 1;
            let again = entity(&open(&out));
            assert_eq!(again, read, "{parameterization}");
        }
    }

    /// A sheet spline off the sheet's plane keeps its heights through opening the drawing
    /// and exporting it to DWG again: the control points, fit points and tangents come back
    /// with the heights the file gave them.
    #[test]
    fn a_sheet_spline_keeps_its_heights_through_export() {
        use crate::formats::cad::SplineFit;
        use crate::formats::drawing_cad::drawing_database;
        use crate::formats::drawing_read::read_drawing_archive;
        use cw_drawing::{dxf::DxfUnits, sketch::SketchEntity};
        let p = Point3::new;
        let open = |db: &CadDatabase| {
            let file = write_dwg(db, CadVersion::R2018).unwrap();
            let mut zip = cw_zip::ArchiveBuilder::new();
            zip.add_file("Document1.dwg", &file).unwrap();
            let bytes = zip.to_vec(cw_zip::WriterOptions::default()).unwrap();
            read_drawing_archive(&bytes).unwrap().drawing
        };
        let spline = |db: &CadDatabase| {
            let file = write_dwg(db, CadVersion::R2018).unwrap();
            let doc = crate::formats::dwg_read::read_dwg(&file).unwrap();
            doc.objects
                .keys()
                .filter_map(|&h| doc.entity(h))
                .find_map(|e| match e.kind {
                    k @ CadKind::Spline { .. } => Some(k),
                    _ => None,
                })
                .expect("a spline")
        };
        let control = vec![
            p(10.0, 10.0, 0.0),
            p(40.0, 60.0, 5.0),
            p(80.0, 20.0, -7.5),
            p(120.0, 70.0, 12.0),
            p(150.0, 30.0, 0.0),
        ];
        let fit = SplineFit {
            points: vec![
                p(10.0, 10.0, 0.0),
                p(50.0, 40.0, 3.0),
                p(90.0, 15.0, -2.0),
                p(150.0, 30.0, 0.0),
            ],
            start_tangent: Vector3::new(1.0, 2.0, 0.5),
            end_tangent: Vector3::new(0.0, 1.0, -0.25),
            tolerance: 0.0,
            parameterization: 15,
        };
        let cubic = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            control_points: control.clone(),
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 2e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: Some(fit),
            control_hull: false,
        };
        let mut db = layouts_sample();
        db.measurement = 1;
        db.layouts[0].entities = vec![CadEntity::new(0, cubic)];
        let first = spline(&db);
        let d = open(&db);
        let first_sheet = d.sheet_item(0).unwrap();
        let sketches = d.sketches(first_sheet).unwrap();
        let [SketchEntity::Spline { nurbs }] = sketches[0].entities() else {
            panic!("{:?}", sketches[0].entities());
        };
        let heights = nurbs.entity.as_ref().and_then(|e| e.heights.clone());
        let heights = heights.expect("the spline keeps its heights");
        assert_eq!(heights.control, vec![0.0, 5.0, -7.5, 12.0, 0.0]);
        let pic = d.render_sheet(first_sheet).unwrap();
        let mut out = drawing_database(&[pic], 0, DxfUnits::Millimeters, 1.0);
        out.measurement = 1;
        // exported again, the spline is the one the first file held, heights included
        assert_eq!(spline(&out), first);
        let CadKind::Spline { control_points, .. } = spline(&out) else {
            unreachable!()
        };
        assert_eq!(control_points, control);
        // chord-parameterized, the spline goes out in the fit layout: its fit points and
        // tangents read back with their heights
        let CadKind::Spline { fit: Some(f), .. } = &mut db.layouts[0].entities[0].kind else {
            unreachable!()
        };
        f.parameterization = 0;
        let expected = f.clone();
        let d = open(&db);
        let pic = d.render_sheet(d.sheet_item(0).unwrap()).unwrap();
        let mut out = drawing_database(&[pic], 0, DxfUnits::Millimeters, 1.0);
        out.measurement = 1;
        let CadKind::Spline { fit: Some(f), .. } = spline(&out) else {
            panic!("fit data")
        };
        assert_eq!(f.points, expected.points);
        assert_eq!(f.start_tangent, expected.start_tangent);
        assert_eq!(f.end_tangent, expected.end_tangent);
    }

    #[test]
    fn dwg_layouts_read_back_for_every_release() {
        let db = layouts_sample();
        for v in ALL {
            let (file, index) = write_indexed(&db, v, stamp()).unwrap();
            {
                let read = crate::formats::dwg_read::read_dwg(&file).unwrap();
                let layouts = read.layouts();
                assert_eq!(layouts.len(), db.layouts.len());
                for (i, (layout, source)) in layouts.iter().zip(&db.layouts).enumerate() {
                    assert_eq!(layout.name, source.name);
                    assert_eq!(layout.active, i == db.active_layout);
                    let mm = if db.measurement == 0 { 25.4 } else { 1. };
                    assert_eq!(layout.paper_mm, source.paper.map(|x| x * mm));
                    assert_eq!(layout.scale, 1. / mm);
                }
            }
            let _ = check_file(&file, v, &index);
            let count = |t: u16| index.iter().filter(|o| o.1 == t).count();
            assert_eq!(count(ty::BLOCK_HEADER), 4, "model and three sheets");
            assert_eq!(count(ty::LAYOUT), 4);
            assert_eq!(count(ty::IMAGE), 3);
            assert_eq!(count(ty::TEXT), 3);
        }
        let mut bad = db.clone();
        bad.active_layout = 3;
        assert!(write_dwg(&bad, CadVersion::R2018).is_err());
        let mut bad = db.clone();
        bad.layouts[2].name = "model".into();
        assert!(write_dwg(&bad, CadVersion::R2018).is_err());
        let mut bad = db;
        bad.layouts[0].paper = [0.0, 1.0];
        assert!(write_dwg(&bad, CadVersion::R2018).is_err());
        assert_eq!(media_name(420.0, 297.0), "ISO_A3_(420.00_x_297.00_MM)");
        assert_eq!(media_name(279.4, 215.9), "ANSI_A_(11.00_x_8.50_Inches)");
        assert_eq!(media_name(100.0, 50.0), "User_(100.00_x_50.00_MM)");
    }

    /// Writes the sample for every release into the directory `CW_DWG_SAMPLE_DIR` names,
    /// for checking with other readers; does nothing when it is unset.
    #[test]
    fn dwg_dump_samples_when_asked() {
        let Some(dir) = std::env::var_os("CW_DWG_SAMPLE_DIR") else {
            return;
        };
        let dir = std::path::PathBuf::from(dir);
        let mut empty = CadDatabase::new();
        empty.measurement = 0;
        for v in ALL {
            let bytes = write_indexed(&layouts_sample(), v, stamp()).unwrap().0;
            std::fs::write(dir.join(format!("layouts_{}.dwg", v.acadver())), bytes).unwrap();
            let bytes = write_indexed(&drawing_sample(), v, stamp()).unwrap().0;
            std::fs::write(dir.join(format!("drawing_{}.dwg", v.acadver())), bytes).unwrap();
            let bytes = write_indexed(&sample(), v, stamp()).unwrap().0;
            std::fs::write(dir.join(format!("sample_{}.dwg", v.acadver())), bytes).unwrap();
            let bytes = write_indexed(&empty, v, stamp()).unwrap().0;
            std::fs::write(dir.join(format!("empty_{}.dwg", v.acadver())), bytes).unwrap();
        }
    }

    // -----------------------------------------------------------------------------------
    // A reader of the files this module writes, for checking their structure.

    fn le32(b: &[u8], at: usize) -> u32 {
        u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    fn le64(b: &[u8], at: usize) -> u64 {
        u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
    }

    /// The 2004 LZ77 variant, decompressed.
    fn decompress18(src: &[u8]) -> Vec<u8> {
        let mut out: Vec<u8> = Vec::new();
        let mut pos = 0;
        let mut next = || {
            let b = src[pos];
            pos += 1;
            b
        };
        // A literal length, or 0 with the byte handed back as the next opcode.
        fn lit_len(first: u8, next: &mut dyn FnMut() -> u8) -> (usize, Option<u8>) {
            match first {
                0 => {
                    let mut total = 0x0f;
                    loop {
                        let b = next();
                        if b == 0 {
                            total += 0xff;
                        } else {
                            return (total + usize::from(b) + 3, None);
                        }
                    }
                }
                1..=0x0f => (usize::from(first) + 3, None),
                _ => (0, Some(first)),
            }
        }
        fn long_len(next: &mut dyn FnMut() -> u8) -> usize {
            let b = next();
            if b != 0 {
                return usize::from(b);
            }
            let mut total = 0xff;
            loop {
                let b = next();
                if b == 0 {
                    total += 0xff;
                } else {
                    return total + usize::from(b);
                }
            }
        }
        let first = next();
        let (n, mut op) = lit_len(first, &mut next);
        for _ in 0..n {
            out.push(next());
        }
        loop {
            let op1 = match op.take() {
                Some(o) => o,
                None => next(),
            };
            if op1 == 0x11 {
                return out;
            }
            let (len, offset, lits) = match op1 {
                0x10 | 0x12..=0x1f | 0x20..=0x3f => {
                    let len = match op1 {
                        0x10 => long_len(&mut next) + 9,
                        0x20 => long_len(&mut next) + 0x21,
                        0x12..=0x1f => usize::from(op1 & 0x0f) + 2,
                        _ => usize::from(op1) - 0x1e,
                    };
                    let a = next();
                    let b = next();
                    let mut offset = usize::from(a >> 2) | (usize::from(b) << 6);
                    if op1 < 0x20 {
                        offset += 0x3fff;
                    }
                    (len, offset, a & 3)
                }
                0x40..=0xff => {
                    let b = next();
                    let len = usize::from(op1 >> 4) - 1;
                    let offset = (usize::from(b) << 2) | usize::from((op1 & 0x0c) >> 2);
                    (len, offset, op1 & 3)
                }
                _ => panic!("opcode {op1:#x} where a match was expected"),
            };
            let start = out.len() - offset - 1;
            for k in 0..len {
                out.push(out[start + k]);
            }
            let n = if lits == 0 {
                let b = next();
                let (n, back) = lit_len(b, &mut next);
                op = back;
                n
            } else {
                usize::from(lits)
            };
            for _ in 0..n {
                out.push(next());
            }
        }
    }

    /// A bit reader for objects.
    struct Bits<'a> {
        b: &'a [u8],
        pos: usize,
    }

    impl Bits<'_> {
        fn bit(&mut self) -> bool {
            let v = self.b[self.pos / 8] & (0x80 >> (self.pos % 8)) != 0;
            self.pos += 1;
            v
        }
        fn bits(&mut self, n: u32) -> u64 {
            (0..n).fold(0, |acc, _| (acc << 1) | u64::from(self.bit()))
        }
        fn rc(&mut self) -> u8 {
            self.bits(8) as u8
        }
        fn rs(&mut self) -> u16 {
            u16::from(self.rc()) | (u16::from(self.rc()) << 8)
        }
        fn rl(&mut self) -> u32 {
            u32::from(self.rs()) | (u32::from(self.rs()) << 16)
        }
        fn bs(&mut self) -> u16 {
            match self.bits(2) {
                0 => self.rs(),
                1 => u16::from(self.rc()),
                2 => 0,
                _ => 256,
            }
        }
        fn ot(&mut self) -> u16 {
            match self.bits(2) {
                0 => u16::from(self.rc()),
                1 => u16::from(self.rc()) + 0x1f0,
                _ => self.rs(),
            }
        }
        fn handle(&mut self) -> (u8, u64) {
            let head = self.rc();
            let v = (0..head & 0x0f).fold(0u64, |acc, _| (acc << 8) | u64::from(self.rc()));
            (head >> 4, v)
        }
        fn bl(&mut self) -> u32 {
            match self.bits(2) {
                0 => self.rl(),
                1 => u32::from(self.rc()),
                _ => 0,
            }
        }
        fn bd(&mut self) -> f64 {
            match self.bits(2) {
                0 => {
                    let lo = u64::from(self.rl());
                    let hi = u64::from(self.rl());
                    f64::from_bits(lo | (hi << 32))
                }
                1 => 1.0,
                _ => 0.0,
            }
        }
        /// A text of the string stream.
        fn tv(&mut self) -> String {
            let n = usize::from(self.bs());
            let units: Vec<u16> = (0..n).map(|_| self.rs()).collect();
            if let Some((&0, text)) = units.split_last() {
                String::from_utf16(text).unwrap()
            } else {
                assert!(units.is_empty(), "text without its terminator");
                String::new()
            }
        }
        /// A colour of releases 2004 and later: its value with the method byte.
        fn cmc(&mut self) -> u32 {
            assert_eq!(self.bs(), 0, "colour index");
            let rgb = self.bl();
            assert_eq!(self.rc(), 0, "colour without a name");
            rgb
        }
    }

    /// A modular short at a position: its value and length in bytes.
    fn read_modular_short(b: &[u8], at: usize) -> (usize, usize) {
        let (mut v, mut shift, mut i) = (0usize, 0, at);
        loop {
            let w = u16::from_le_bytes([b[i], b[i + 1]]);
            i += 2;
            v |= usize::from(w & 0x7fff) << shift;
            if w & 0x8000 == 0 {
                return (v, i - at);
            }
            shift += 15;
        }
    }

    /// A modular char at a position: its value (signed or not) and length in bytes.
    fn read_modular_char(b: &[u8], at: usize, signed: bool) -> (i64, usize) {
        let (mut v, mut shift, mut i) = (0i64, 0, at);
        loop {
            let c = b[i];
            i += 1;
            if c & 0x80 != 0 {
                v |= i64::from(c & 0x7f) << shift;
                shift += 7;
                continue;
            }
            if signed {
                v |= i64::from(c & 0x3f) << shift;
                if c & 0x40 != 0 {
                    v = -v;
                }
            } else {
                v |= i64::from(c) << shift;
            }
            return (v, i - at);
        }
    }

    /// The data sections of a file by name, after checking every page and map on the way.
    type SectionData = Vec<(String, Vec<u8>)>;

    fn read_r2004(file: &[u8]) -> SectionData {
        let magic = magic_sequence(0x6c);
        let mut h: Vec<u8> = file[0x80..0xec]
            .iter()
            .zip(&magic)
            .map(|(a, b)| a ^ b)
            .collect();
        assert_eq!(&h[..11], b"AcFssFcAJMB");
        let crc = le32(&h, 0x68);
        h[0x68..0x6c].fill(0);
        assert_eq!(crc32fast::hash(&h), crc, "file header CRC");
        assert_eq!(
            &file[file.len() - 0x6c..],
            &file[0x80..0xec],
            "second file header"
        );
        assert_eq!(le64(&h, 0x34) as usize, file.len() - 0x6c);
        assert_eq!(le64(&h, 0x2c) as usize, file.len() - 0x6c - 0x100);

        // A system page: its header checksum, then the decompressed data.
        let system_page = |addr: usize, kind: u32| -> Vec<u8> {
            let mut hdr = file[addr..addr + 0x14].to_vec();
            assert_eq!(le32(&hdr, 0), kind, "system page type at {addr:#x}");
            let size = le32(&hdr, 4) as usize;
            let comp = le32(&hdr, 8) as usize;
            assert_eq!(le32(&hdr, 12), 2);
            let ck = le32(&hdr, 16);
            hdr[16..20].fill(0);
            let payload = &file[addr + 0x14..addr + 0x14 + comp];
            assert_eq!(page_checksum(page_checksum(0, &hdr), payload), ck);
            let data = decompress18(payload);
            assert_eq!(data.len(), size);
            data
        };
        let pm_id = le32(&h, 0x50);
        let pm = system_page(le64(&h, 0x54) as usize + 0x100, 0x4163_0e3b);
        let mut addr = 0x100usize;
        let mut pages = std::collections::HashMap::new();
        for e in pm.chunks(8) {
            let (id, size) = (le32(e, 0), le32(e, 4) as usize);
            pages.insert(id, (addr, size));
            addr += size;
        }
        assert_eq!(addr, file.len() - 0x6c, "pages run up to the second header");
        assert_eq!(pages[&pm_id].0, le64(&h, 0x54) as usize + 0x100);
        let sm = system_page(pages[&le32(&h, 0x5c)].0, 0x4163_003b);
        let count = le32(&sm, 0) as usize;
        assert_eq!(le32(&sm, 8), 0x7400);
        let mut at = 20;
        let mut out = Vec::new();
        for _ in 0..count {
            let size = le64(&sm, at) as usize;
            let npages = le32(&sm, at + 8) as usize;
            let page_size = le32(&sm, at + 12) as usize;
            let compressed = le32(&sm, at + 20) == 2;
            let id = le32(&sm, at + 24);
            let name_bytes = &sm[at + 32..at + 96];
            let name: String = name_bytes
                .iter()
                .take_while(|&&c| c != 0)
                .map(|&c| char::from(c))
                .collect();
            at += 96;
            let mut data = Vec::new();
            for _ in 0..npages {
                let (pid, psize, start) = (le32(&sm, at), le32(&sm, at + 4), le64(&sm, at + 8));
                at += 16;
                let (paddr, _) = pages[&pid];
                let mask = 0x4164_536b ^ paddr as u32;
                let mut hdr: Vec<u8> = file[paddr..paddr + 32]
                    .chunks(4)
                    .flat_map(|w| (u32::from_le_bytes(w.try_into().unwrap()) ^ mask).to_le_bytes())
                    .collect();
                assert_eq!(le32(&hdr, 0), 0x4163_043b, "data page type");
                assert_eq!(le32(&hdr, 4), id, "data page section id");
                assert_eq!(le32(&hdr, 8), psize);
                assert_eq!(le64(&hdr, 16), start);
                let payload = &file[paddr + 32..paddr + 32 + psize as usize];
                let data_ck = le32(&hdr, 28);
                assert_eq!(page_checksum(0, payload), data_ck, "data page checksum");
                let hdr_ck = le32(&hdr, 24);
                hdr[24..28].fill(0);
                assert_eq!(
                    page_checksum(data_ck, &hdr),
                    hdr_ck,
                    "data page header checksum"
                );
                let mut page = if compressed {
                    decompress18(payload)
                } else {
                    payload.to_vec()
                };
                assert_eq!(page.len(), page_size);
                assert_eq!(data.len() as u64, start);
                page.truncate(size - data.len().min(size));
                data.extend(page);
            }
            assert_eq!(data.len(), size, "section {name} size");
            out.push((name, data));
        }
        out
    }

    /// Reed–Solomon coded data: blocks of 255 bytes, interleaved or not; checks every
    /// block's parity and returns the data bytes.
    fn rs_decode(coded: &[u8], blocks: usize, rs: &Rs, interleave: bool) -> Vec<u8> {
        let (k, r) = (rs.k, rs.parity_len());
        let mut data = Vec::with_capacity(blocks * k);
        for b in 0..blocks {
            let word: Vec<u8> = if interleave {
                (0..255).map(|j| coded[j * blocks + b]).collect()
            } else {
                let mut w = coded[b * k..(b + 1) * k].to_vec();
                let base = blocks * k + b * r;
                w.extend_from_slice(&coded[base..base + r]);
                w
            };
            assert_eq!(
                rs.parity(&word[..k]),
                &word[k..],
                "Reed–Solomon parity of block {b}"
            );
            data.extend_from_slice(&word[..k]);
        }
        data
    }

    fn read_r2007(file: &[u8]) -> SectionData {
        let base = r2007::BASE;
        let sys = Rs::system();
        let head = rs_decode(&file[0x80..0x80 + 3 * 255], 3, &sys, true);
        assert_eq!(
            &file[file.len() - 0x400..],
            &file[0x80..base],
            "second file header"
        );
        let check = &file[0x80 + 0x3d8..0x80 + 0x400];
        let (normal, mirrored, r1, r2) = (
            le64(check, 0),
            le64(check, 8),
            le64(check, 16),
            le64(check, 24),
        );
        assert_eq!(r2007::check_normal(r1, r2), normal, "check data");
        assert_eq!(
            r2007::check_mirrored(r1, r2, normal),
            mirrored,
            "check data"
        );
        let key = le64(&head, 8);
        let mut seq = key.to_le_bytes().to_vec();
        seq.extend_from_slice(&rotate_encode(key, key).to_le_bytes());
        assert_eq!(
            crc64_normal(update_seed1(0, 16), &seq),
            le64(&head, 0),
            "sequence CRC"
        );
        assert_eq!(
            le32(&head, 0x18) as i32,
            -0x110,
            "the file header is stored uncompressed"
        );
        let mut h = head[0x20..0x130].to_vec();
        assert_eq!(
            crc64_normal(update_seed2(0, 0x110), &h),
            le64(&head, 0x10),
            "data CRC"
        );
        let stored = le64(&h, 0x108);
        h[0x108..0x110].fill(0);
        assert_eq!(
            crc64_normal(update_seed2(0, 0x110), &h),
            stored,
            "file header CRC"
        );
        assert_eq!(le64(&h, 0x08) as usize, file.len());

        // A system page: Reed–Solomon parity, the repeated copies and the CRC.
        let system_page = |at: usize, len: usize, factor: usize, crc: u64| -> Vec<u8> {
            let aligned = round_up(len, 8);
            let blocks = (aligned * factor).div_ceil(239);
            let data = rs_decode(&file[at..at + blocks * 255], blocks, &sys, true);
            for c in 0..factor {
                assert_eq!(
                    &data[c * aligned..c * aligned + len],
                    &data[..len],
                    "copy {c}"
                );
            }
            let data = data[..len].to_vec();
            assert_eq!(
                crc64_mirrored(update_seed1(0, len), &data),
                crc,
                "system page CRC"
            );
            data
        };
        let pm = system_page(
            base + le64(&h, 0x38) as usize,
            le64(&h, 0x50) as usize,
            le64(&h, 0x18) as usize,
            le64(&h, 0x80),
        );
        let mut addr = base;
        let mut pages = std::collections::HashMap::new();
        for e in pm.chunks(16) {
            pages.insert(le64(e, 8), addr);
            addr += le64(e, 0) as usize;
        }
        assert_eq!(
            addr,
            base + le64(&h, 0x48) as usize,
            "pages run up to the second header"
        );
        assert_eq!(pages[&le64(&h, 0x40)], base + le64(&h, 0x38) as usize);
        let sm = system_page(
            pages[&le64(&h, 0xc0)],
            le64(&h, 0xb0) as usize,
            le64(&h, 0xd8) as usize,
            le64(&h, 0xa8),
        );
        let data_rs = Rs::data();
        let mut out = Vec::new();
        let mut at = 0;
        while at < sm.len() {
            let size = le64(&sm, at) as usize;
            let encoding = le64(&sm, at + 48);
            let npages = le64(&sm, at + 56) as usize;
            let name_len = le64(&sm, at + 32) as usize;
            at += 64;
            let units: Vec<u16> = sm[at..at + name_len - 2]
                .chunks(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .collect();
            let name = String::from_utf16(&units).unwrap();
            at += name_len;
            let mut data = Vec::new();
            for _ in 0..npages {
                let offset = le64(&sm, at);
                let psize = le64(&sm, at + 8) as usize;
                let id = le64(&sm, at + 16);
                let len = le64(&sm, at + 24) as usize;
                assert_eq!(
                    le64(&sm, at + 32) as usize,
                    len,
                    "pages are stored uncompressed"
                );
                let (ck, crc) = (le64(&sm, at + 40), le64(&sm, at + 48));
                at += 56;
                let paddr = pages[&id];
                let blocks = round_up(len, 8).div_ceil(251);
                assert!(blocks * 255 <= psize);
                let page = rs_decode(
                    &file[paddr..paddr + blocks * 255],
                    blocks,
                    &data_rs,
                    encoding == 4,
                );
                let page = &page[..len];
                assert_eq!(u64::from(r21_checksum(0, page)), ck, "{name} page checksum");
                assert_eq!(
                    crc64_mirrored(update_seed1(0, len), page),
                    crc,
                    "{name} page CRC"
                );
                assert_eq!(data.len() as u64, offset);
                data.extend_from_slice(page);
            }
            assert_eq!(data.len(), size, "section {name} size");
            out.push((name, data));
        }
        out
    }

    fn section<'a>(sections: &'a SectionData, name: &str) -> &'a [u8] {
        &sections
            .iter()
            .find(|(n, _)| n == name)
            .unwrap_or_else(|| panic!("section {name} missing"))
            .1
    }

    /// A sentinel-framed section (header, classes): sentinels, size and CRC.
    fn check_framed(data: &[u8], start: &[u8; 16], end: &[u8; 16]) {
        assert_eq!(&data[..16], start);
        let size = le32(data, 16) as usize;
        let crc_at = 20 + size;
        let crc = u16::from_le_bytes([data[crc_at], data[crc_at + 1]]);
        assert_eq!(crc16(0xc0c1, &data[16..crc_at]), crc, "section CRC");
        assert_eq!(&data[crc_at + 2..crc_at + 18], end);
    }

    /// An object read back: its type, its body (from the type on, without size and CRC)
    /// and the bit where its data stream ends and its handle stream starts.
    struct Found {
        ty: u16,
        body: Vec<u8>,
        end: usize,
    }

    /// Reads a file back and checks its whole structure against the objects written.
    /// Returns the objects by handle.
    fn check_file(
        file: &[u8],
        v: CadVersion,
        index: &[(u64, u16)],
    ) -> std::collections::BTreeMap<u64, Found> {
        {
            let doc = crate::formats::dwg_read::read_dwg(file).unwrap();
            assert_eq!(doc.version, v);
            let read: Vec<_> = doc.objects.iter().map(|(&h, o)| (h, o.type_code)).collect();
            assert_eq!(read, index);
        }
        assert_eq!(&file[..6], v.acadver().as_bytes());
        assert_eq!(file[0x11], 0x21);
        let sections = if v == CadVersion::R2007 {
            read_r2007(file)
        } else {
            read_r2004(file)
        };
        let mut names: Vec<&str> = sections.iter().map(|(n, _)| n.as_str()).collect();
        names.retain(|n| !n.is_empty());
        names.sort_unstable();
        assert_eq!(
            names,
            [
                "AcDb:AcDbObjects",
                "AcDb:AppInfo",
                "AcDb:AppInfoHistory",
                "AcDb:AuxHeader",
                "AcDb:Classes",
                "AcDb:Handles",
                "AcDb:Header",
                "AcDb:ObjFreeSpace",
                "AcDb:Preview",
                "AcDb:RevHistory",
                "AcDb:SummaryInfo",
                "AcDb:Template",
            ]
        );
        check_framed(
            section(&sections, "AcDb:Header"),
            &HEADER_SENTINEL,
            &HEADER_END_SENTINEL,
        );
        check_framed(
            section(&sections, "AcDb:Classes"),
            &CLASSES_SENTINEL,
            &CLASSES_END_SENTINEL,
        );
        assert!(app_info_section().len() <= 251);

        // The object map, run by run.
        let map = section(&sections, "AcDb:Handles");
        let objects = section(&sections, "AcDb:AcDbObjects");
        assert_eq!(le32(objects, 0), 0x0dca);
        let mut at = 0;
        let mut found: Vec<(u64, usize)> = Vec::new();
        loop {
            let size = usize::from(u16::from_be_bytes([map[at], map[at + 1]]));
            let crc = u16::from_be_bytes([map[at + size], map[at + size + 1]]);
            assert_eq!(
                crc16(0xc0c1, &map[at..at + size]),
                crc,
                "object map run CRC"
            );
            assert!(size <= 2032);
            let (mut h, mut loc) = (0i64, 0i64);
            let mut i = at + 2;
            while i < at + size {
                let (dh, n) = read_modular_char(map, i, true);
                i += n;
                let (dl, n) = read_modular_char(map, i, true);
                i += n;
                h += dh;
                loc += dl;
                found.push((h as u64, loc as usize));
            }
            at += size + 2;
            if size == 2 {
                break;
            }
        }
        assert_eq!(at, map.len());
        let handles: Vec<u64> = found.iter().map(|f| f.0).collect();
        let written: Vec<u64> = index.iter().map(|o| o.0).collect();
        assert_eq!(handles, written, "the object map lists every object once");

        // Every object at its offset: size, CRC, type and handle.
        let mut out = std::collections::BTreeMap::new();
        for (&(h, loc), &(ih, ty_code)) in found.iter().zip(index) {
            assert_eq!(h, ih);
            let (size, n1) = read_modular_short(objects, loc);
            let mut start = loc + n1;
            let mut handle_bits = 0;
            if v != CadVersion::R2007 {
                let (hb, n2) = read_modular_char(objects, start, false);
                handle_bits = hb as usize;
                start += n2;
            }
            let body = &objects[start..start + size];
            let crc = u16::from_le_bytes([objects[start + size], objects[start + size + 1]]);
            assert_eq!(
                crc16(0xc0c1, &objects[loc..start + size]),
                crc,
                "CRC of object {h:#x}"
            );
            let mut bits = Bits { b: body, pos: 0 };
            let (t, end) = if v == CadVersion::R2007 {
                let t = bits.bs();
                let bitsize = bits.rl() as usize;
                assert!(bitsize <= size * 8);
                (t, bitsize)
            } else {
                (bits.ot(), size * 8 - handle_bits)
            };
            assert_eq!(t, ty_code, "type of object {h:#x}");
            assert_eq!(bits.handle(), (0, h), "handle of object {h:#x}");
            out.insert(
                h,
                Found {
                    ty: t,
                    body: body.to_vec(),
                    end,
                },
            );
        }
        out
    }

    /// A non-entity object decoded: its data stream after the common object data, its
    /// string stream, its handle stream after the owner and reactors, its owner and
    /// extended data, and the bit where its string stream (or the data end) starts.
    struct Obj<'a> {
        d: Bits<'a>,
        s: Bits<'a>,
        h: Bits<'a>,
        owner: u64,
        eed: Vec<(u64, Vec<u8>)>,
        data_end: usize,
    }

    impl Obj<'_> {
        /// Checks that the data stream was read to its end.
        fn done(&self) {
            assert_eq!(self.d.pos, self.data_end, "every data bit read");
        }
    }

    fn read_object(f: &Found, v: CadVersion) -> Obj<'_> {
        let b = &f.body;
        let mut d = Bits { b, pos: 0 };
        if v == CadVersion::R2007 {
            d.bs();
            d.rl();
        } else {
            d.ot();
        }
        d.handle();
        let mut eed = Vec::new();
        loop {
            let size = usize::from(d.bs());
            if size == 0 {
                break;
            }
            let (code, app) = d.handle();
            assert_eq!(code, 5, "extended data application reference");
            eed.push((app, (0..size).map(|_| d.rc()).collect()));
        }
        let reactors = d.bl();
        let xdic_missing = d.bit();
        assert!(xdic_missing, "no extension dictionary");
        if at_least(v, CadVersion::R2013) {
            assert!(!d.bit(), "no data store");
        }
        // The string stream: its flag on the last data bit, its size in the 16 (or 32)
        // bits before.
        let flag_at = f.end - 1;
        let mut data_end = flag_at;
        let mut s = Bits { b, pos: 0 };
        if (Bits { b, pos: flag_at }).bit() {
            let mut at = flag_at - 16;
            let mut size = usize::from(Bits { b, pos: at }.rs());
            if size & 0x8000 != 0 {
                at -= 16;
                let hi = usize::from(Bits { b, pos: at }.rs());
                size = (size & 0x7fff) | (hi << 15);
            }
            data_end = at - size;
            s.pos = data_end;
        }
        let mut h = Bits { b, pos: f.end };
        let owner = h.handle().1;
        for _ in 0..reactors {
            h.handle();
        }
        Obj {
            d,
            s,
            h,
            owner,
            eed,
            data_end,
        }
    }

    /// A dictionary's entries (a dictionary with a default reads the same up to them).
    fn dictionary_entries(o: &mut Obj) -> Vec<(String, u64)> {
        let n = o.d.bl();
        assert_eq!(o.d.bs(), 1, "cloning");
        assert_eq!(o.d.rc(), 0, "hard owner flag");
        let names: Vec<String> = (0..n).map(|_| o.s.tv()).collect();
        names
            .into_iter()
            .map(|name| {
                let (code, h) = o.h.handle();
                assert_eq!(code, 2, "entry {name} is soft owned");
                (name, h)
            })
            .collect()
    }

    #[test]
    fn a_spline_flags_periodic_from_its_periodicity_not_its_closure() {
        // a closed square with a corner at its seam is closed and not periodic: its flag
        // word carries no periodic bit; a closed smooth curve's does
        let knots = [0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0];
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
        ];
        for (closed, periodic, word) in [(true, false, 0), (true, true, 4), (false, false, 0)] {
            let mut d = BitWriter::default();
            spline_data(
                &mut d,
                CadVersion::R2018,
                &SplineData {
                    degree: 1,
                    knots: &knots,
                    control_points: &points,
                    weights: &[],
                    rational: false,
                    knot_tolerance: 1e-9,
                    closed,
                    periodic,
                    ends_match: false,
                    fit: None,
                    hull: false,
                },
            );
            let mut r = Bits { b: &d.buf, pos: 0 };
            assert_eq!(r.bl(), 1, "control points and knots");
            assert_eq!(r.bl(), word, "flag word");
            assert_eq!(r.bl(), 15, "knot parameterisation");
            assert_eq!(r.bl(), 1, "degree");
            assert!(!r.bit(), "rational");
            assert_eq!(r.bit(), closed);
            assert_eq!(r.bit(), periodic);
            assert_eq!(r.bd(), 1e-9, "knot tolerance");
            assert_eq!(r.bd(), 1e-10, "control-point tolerance");
            assert_eq!(r.bl(), 7);
            assert_eq!(r.bl(), 5);
        }
    }

    #[test]
    fn a_closed_spline_with_matching_end_derivatives_is_periodic_only_before_release_2013() {
        // stored nonperiodic, ends meeting smoothly: release 2013 and later write the stored
        // flag in both places; earlier releases, which store no flag word, set the bit
        let knots = [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
        ];
        for (ver, bit) in [
            (CadVersion::R2018, false),
            (CadVersion::R2013, false),
            (CadVersion::R2010, true),
        ] {
            let mut d = BitWriter::default();
            spline_data(
                &mut d,
                ver,
                &SplineData {
                    degree: 3,
                    knots: &knots,
                    control_points: &points,
                    weights: &[],
                    rational: false,
                    knot_tolerance: 1e-9,
                    closed: true,
                    periodic: false,
                    ends_match: true,
                    fit: None,
                    hull: false,
                },
            );
            let mut r = Bits { b: &d.buf, pos: 0 };
            assert_eq!(r.bl(), 1, "control points and knots");
            if at_least(ver, CadVersion::R2013) {
                assert_eq!(r.bl(), 0, "flag word: not periodic");
                assert_eq!(r.bl(), 15, "knot parameterisation");
            }
            assert_eq!(r.bl(), 3, "degree");
            assert!(!r.bit(), "rational");
            assert!(r.bit(), "closed");
            assert_eq!(r.bit(), bit, "periodic bit for {ver:?}");
        }
    }

    /// A cubic through three points, by chord, with its fit data.
    fn fitted_spline() -> CadKind {
        let (_, kinds) = super::super::dxf::read_dxf(
            "  0\nSECTION\n  2\nENTITIES\n  0\nSPLINE\n  8\n0\n100\nAcDbEntity\n\
             100\nAcDbSpline\n 71\n3\n 12\n1\n 22\n0\n 32\n0\n\
              11\n0\n 21\n0\n 31\n0\n 11\n1\n 21\n2\n 31\n0\n 11\n3\n 21\n1\n 31\n0\n\
               0\nENDSEC\n  0\nEOF\n"
                .as_bytes(),
        )
        .map(|(db, r)| {
            (
                r,
                db.entities.into_iter().map(|e| e.kind).collect::<Vec<_>>(),
            )
        })
        .unwrap();
        kinds.into_iter().next().unwrap()
    }

    fn spline_bits(kind: &CadKind, ver: CadVersion) -> BitWriter {
        let CadKind::Spline {
            degree,
            knots,
            control_points,
            weights,
            rational,
            knot_tolerance,
            closed,
            periodic,
            ends_match,
            fit,
            control_hull,
            ..
        } = kind
        else {
            panic!("{kind:?}")
        };
        let mut d = BitWriter::default();
        spline_data(
            &mut d,
            ver,
            &SplineData {
                degree: *degree,
                knots,
                control_points,
                weights,
                rational: *rational,
                knot_tolerance: *knot_tolerance,
                closed: *closed,
                periodic: *periodic,
                ends_match: *ends_match,
                fit: fit.as_ref(),
                hull: *control_hull,
            },
        );
        d
    }

    /// A spline keeping chord parameterized fit points is written by them: after the flag
    /// word (fit points kept 1, written by them 8) from release 2013, after 2 before it.
    #[test]
    fn a_spline_with_fit_points_is_written_by_them() {
        let kind = fitted_spline();
        let CadKind::Spline { fit: Some(fit), .. } = &kind else {
            panic!("{kind:?}")
        };
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            let d = spline_bits(&kind, ver);
            let mut r = Bits { b: &d.buf, pos: 0 };
            if at_least(ver, CadVersion::R2013) {
                assert_eq!(r.bl(), 1);
                assert_eq!(r.bl(), 9, "flag word");
                assert_eq!(r.bl(), 0, "chord");
            } else {
                assert_eq!(r.bl(), 2, "by fit points");
            }
            assert_eq!(r.bl(), 3, "degree");
            assert_eq!(r.bd(), fit.tolerance);
            let v = |r: &mut Bits| [r.bd(), r.bd(), r.bd()];
            assert_eq!(v(&mut r), [1.0, 0.0, 0.0], "start tangent");
            assert_eq!(v(&mut r), [0.0, 0.0, 0.0], "end tangent");
            assert_eq!(r.bl(), 3);
            for q in &fit.points {
                assert_eq!(v(&mut r), [q.x, q.y, q.z]);
            }
            // Read back, the spline is built through its fit points again.
            let mut db = CadDatabase::new();
            db.entities.push(CadEntity::new(0, kind.clone()));
            let file = write_dwg(&db, ver).unwrap();
            let doc = crate::formats::dwg_read::read_dwg(&file).unwrap();
            let kinds: Vec<CadKind> = doc
                .objects
                .keys()
                .filter_map(|&h| doc.entity(h))
                .map(|e| e.kind)
                .collect();
            assert_eq!(kinds, std::slice::from_ref(&kind), "{ver:?}");
        }
    }

    /// Fit points parameterized otherwise than by chord are written by them only from
    /// release 2013, and custom ones never; a knot repeated twice to the degree times
    /// keeps a spline on its control points. The flag word still marks the fit points.
    #[test]
    fn a_spline_is_written_by_control_points_unless_its_fit_points_can_say_it() {
        let base = fitted_spline();
        let with = |kp: i32, kink: bool| {
            let mut k = base.clone();
            if let CadKind::Spline { fit, knots, .. } = &mut k {
                fit.as_mut().unwrap().parameterization = kp;
                if kink {
                    knots[3] = knots[4];
                }
            }
            k
        };
        for (kp, kink, ver, scenario, word) in [
            (2, false, CadVersion::R2018, 2, 9),
            (2, false, CadVersion::R2010, 1, 0),
            (15, false, CadVersion::R2018, 1, 1),
            (0, true, CadVersion::R2018, 1, 1),
            (0, true, CadVersion::R2010, 1, 0),
        ] {
            let d = spline_bits(&with(kp, kink), ver);
            let mut r = Bits { b: &d.buf, pos: 0 };
            if at_least(ver, CadVersion::R2013) {
                assert_eq!(r.bl(), 1);
                assert_eq!(r.bl(), word, "flag word, {kp} {kink}");
                assert_eq!(r.bl() as i32, kp, "parameterization");
                if scenario == 2 {
                    assert_eq!(r.bl(), 3);
                    continue;
                }
            } else {
                assert_eq!(r.bl(), scenario, "{kp} {kink}");
            }
            assert_eq!(r.bl(), 3, "degree");
            r.bit();
            r.bit();
            r.bit();
            assert_eq!(r.bd(), 1e-9, "the curve's knot tolerance");
        }
    }

    /// A periodic curve is written in the compact form it is kept in, with its own knot
    /// tolerance, and read back as it was. Before release 2013 it is written clamped with
    /// its periodicity in extended data, and read back periodic as the reference reader
    /// makes it, to the last bit (one coordinate moves by 6e-16).
    #[test]
    fn a_periodic_spline_is_written_in_its_compact_form() {
        let p = Point3::new;
        let kind = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 2e-9,
            closed: true,
            periodic: true,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        let d = spline_bits(&kind, CadVersion::R2018);
        let mut r = Bits { b: &d.buf, pos: 0 };
        assert_eq!((r.bl(), r.bl(), r.bl(), r.bl()), (1, 4, 15, 3));
        assert_eq!((r.bit(), r.bit(), r.bit()), (false, true, true));
        assert_eq!((r.bd(), r.bd()), (2e-9, 1e-10));
        assert_eq!((r.bl(), r.bl()), (5, 4));
        assert_eq!(
            spline_read_back(&kind, CadVersion::R2018),
            std::slice::from_ref(&kind)
        );
        let mut legacy = kind.clone();
        if let CadKind::Spline { control_points, .. } = &mut legacy {
            control_points[3].y = f64::from_bits(0x3fef_ffff_ffff_fffb);
        }
        assert_eq!(
            spline_read_back(&kind, CadVersion::R2010),
            std::slice::from_ref(&legacy)
        );
    }

    /// One spline read from DXF text holding only its own groups.
    fn dxf_spline(groups: &str) -> CadKind {
        let text = format!(
            "  0\nSECTION\n  2\nENTITIES\n  0\nSPLINE\n  8\n0\n100\nAcDbEntity\n\
             100\nAcDbSpline\n{groups}  0\nENDSEC\n  0\nEOF\n"
        );
        let (db, _) = super::super::dxf::read_dxf(text.as_bytes()).unwrap();
        db.entities.into_iter().next().unwrap().kind
    }

    /// The splines a file written with one spline gives back.
    fn spline_read_back(kind: &CadKind, ver: CadVersion) -> Vec<CadKind> {
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kind.clone()));
        let file = write_dwg(&db, ver).unwrap();
        let doc = crate::formats::dwg_read::read_dwg(&file).unwrap();
        doc.objects
            .keys()
            .filter_map(|&h| doc.entity(h))
            .map(|e| e.kind)
            .collect()
    }

    /// Fit points parameterized uniformly are written by them from release 2013 and read
    /// back through them with the same parameterization: knots 0, 1, 2 and the control
    /// points the reference reader built from this record.
    #[test]
    fn uniform_fit_points_read_back_through_themselves() {
        let mut kind = fitted_spline();
        if let CadKind::Spline { fit, .. } = &mut kind {
            fit.as_mut().unwrap().parameterization = 2;
        }
        let back = spline_read_back(&kind, CadVersion::R2018);
        let [
            CadKind::Spline {
                knots,
                control_points,
                fit: Some(fit),
                ..
            },
        ] = back.as_slice()
        else {
            panic!("{back:?}")
        };
        assert_eq!(knots, &[0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0]);
        let bits: Vec<[u64; 3]> = control_points
            .iter()
            .map(|q| [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()])
            .collect();
        assert_eq!(
            bits,
            [
                [0, 0, 0],
                [0x3fd5555555555555, 0, 0],
                [0x3fe6db6db6db6db6, 0x4009249249249249, 0],
                [0x4001e79e79e79e7a, 0x3ffb6db6db6db6db, 0],
                [0x4008000000000000, 0x3ff0000000000000, 0],
            ]
        );
        assert_eq!(fit.parameterization, 2);
        let CadKind::Spline { fit: Some(was), .. } = &kind else {
            unreachable!()
        };
        assert_eq!(fit.points, was.points);
    }

    /// A spline written by control points with its fit data flagged gets its fit points
    /// back at its distinct knots, with its end tangents, as the reference reader gives
    /// them for this record.
    #[test]
    fn control_points_flagged_with_fit_data_read_back_with_it() {
        let kind = dxf_spline(
            " 70\n1024\n 71\n3\n\
              40\n0\n 40\n0\n 40\n0\n 40\n0\n 40\n2\n 40\n2\n\
              40\n4\n 40\n4\n 40\n4\n 40\n4\n\
              10\n0\n 20\n0\n 30\n0\n 10\n1\n 20\n2\n 30\n0\n 10\n3\n 20\n3\n 30\n0\n\
              10\n5\n 20\n3\n 30\n0\n 10\n7\n 20\n2\n 30\n0\n 10\n8\n 20\n0\n 30\n0\n",
        );
        let back = spline_read_back(&kind, CadVersion::R2018);
        assert_eq!(back, std::slice::from_ref(&kind));
        let CadKind::Spline { fit: Some(fit), .. } = &back[0] else {
            panic!("{back:?}")
        };
        let p = Point3::new;
        assert_eq!(
            fit.points,
            [
                p(0.0, 0.0, 0.0),
                p(4.0, 3.0, 0.0),
                p(8.0, f64::from_bits(0x3c959e05e0000000), 0.0)
            ]
        );
        assert_eq!(fit.start_tangent, Vector3::new(1.5, 3.0, 0.0));
        assert_eq!(fit.end_tangent, Vector3::new(1.5, -3.0, 0.0));
        assert_eq!(fit.parameterization, 0);
    }

    /// A cubic on four control points whose knots run backwards.
    fn backwards_cubic() -> CadKind {
        let p = Point3::new;
        CadKind::Spline {
            degree: 3,
            knots: vec![1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: None,
            control_hull: false,
        }
    }

    /// Knots that decrease are refused when the curve is built, so such a curve is not
    /// written, in every release.
    #[test]
    fn decreasing_knots_are_refused() {
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, backwards_cubic()));
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            assert!(write_dwg(&db, ver).is_err(), "{ver:?}");
        }
    }

    /// A curve the spline constructor refuses, such as a periodic one whose knots
    /// decrease, cannot be in a drawing: it is refused rather than written (and its
    /// evaluation never reached).
    #[test]
    fn a_spline_the_constructor_refuses_is_refused() {
        let p = Point3::new;
        let kind = CadKind::Spline {
            degree: 3,
            knots: vec![4.0, 3.0, 2.0, 1.0, 0.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: true,
            periodic: true,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kind));
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            assert!(write_dwg(&db, ver).is_err(), "{ver:?}");
        }
        // the periodic square with increasing knots is written
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, periodic_square(false)));
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            assert!(write_dwg(&db, ver).is_ok(), "{ver:?}");
        }
    }

    /// A curve marked rational must carry one weight per control point, as the curve
    /// constructor demands; one with none is refused rather than written.
    #[test]
    fn a_rational_spline_without_weights_is_refused() {
        let p = Point3::new;
        let mut kind = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: true,
            knot_tolerance: 1e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        let write = |kind: &CadKind, ver| {
            let mut db = CadDatabase::new();
            db.entities.push(CadEntity::new(0, kind.clone()));
            write_dwg(&db, ver)
        };
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            assert!(write(&kind, ver).is_err(), "{ver:?}");
        }
        if let CadKind::Spline { weights, .. } = &mut kind {
            *weights = vec![1.0, 2.0, 2.0, 1.0];
        }
        for ver in [CadVersion::R2018, CadVersion::R2010] {
            assert!(write(&kind, ver).is_ok(), "{ver:?}");
        }
    }

    /// Before release 2013 a clamped cubic closing smoothly is written with the periodic
    /// bit; with no periodic xdata it is read back as the clamped curve it was, not
    /// periodic.
    #[test]
    fn a_legacy_smooth_seam_is_not_read_as_periodic() {
        let p = Point3::new;
        let kind = CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(0.0, 1.0, 0.0),
                p(-1.0, 0.0, 0.0),
                p(0.0, 0.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: true,
            periodic: false,
            ends_match: true,
            fit: None,
            control_hull: false,
        };
        assert_eq!(
            spline_read_back(&kind, CadVersion::R2010),
            std::slice::from_ref(&kind)
        );
    }

    /// The closed and periodic bits of the one spline a file written with `kind` holds.
    fn written_spline_bits(kind: &CadKind, ver: CadVersion) -> (bool, bool) {
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kind.clone()));
        let file = write_dwg(&db, ver).unwrap();
        let doc = crate::formats::dwg_read::read_dwg(&file).unwrap();
        let spline = doc
            .objects
            .iter()
            .find(|(_, o)| o.type_code == ty::SPLINE)
            .map(|(&h, _)| h)
            .expect("a spline");
        doc.spline_bits(spline).expect("spline bits")
    }

    /// The writer takes closure from the curve it writes, not from the entity's flags: the
    /// closed bit from its end points, and before release 2013 the periodic bit also from
    /// agreeing end derivatives of the curve as written, clamped first when periodic.
    #[test]
    fn written_spline_bits_follow_the_curve_written() {
        let p = Point3::new;
        let with = |mut k: CadKind, c: bool, e: bool| {
            if let CadKind::Spline {
                closed, ends_match, ..
            } = &mut k
            {
                *closed = c;
                *ends_match = e;
            }
            k
        };
        let spline = |degree: u32, knots: Vec<f64>, control_points: Vec<Point3>| CadKind::Spline {
            degree,
            knots,
            control_points,
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        let smooth = spline(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
            vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(0.0, 1.0, 0.0),
                p(-1.0, 0.0, 0.0),
                p(0.0, 0.0, 0.0),
            ],
        );
        let corner = spline(
            1,
            vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0],
            vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
                p(0.0, 0.0, 0.0),
            ],
        );
        let open = spline(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
        );
        for (kind, modern, legacy) in [
            // the reviewer's periodic square: clamped, its seam is smooth
            (periodic_square(false), (true, true), (true, true)),
            (with(smooth, false, false), (true, false), (true, true)),
            (with(corner, false, true), (true, false), (true, false)),
            (with(open, true, true), (false, false), (false, false)),
        ] {
            assert_eq!(
                written_spline_bits(&kind, CadVersion::R2018),
                modern,
                "{kind:?}"
            );
            assert_eq!(
                written_spline_bits(&kind, CadVersion::R2010),
                legacy,
                "{kind:?}"
            );
        }
    }

    /// The periodic square of `a_periodic_spline_is_written_in_its_compact_form`.
    fn periodic_square(hull: bool) -> CadKind {
        let p = Point3::new;
        CadKind::Spline {
            degree: 3,
            knots: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            control_points: vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 2e-9,
            closed: true,
            periodic: true,
            ends_match: false,
            fit: None,
            control_hull: hull,
        }
    }

    /// Before release 2013 a periodic curve is written as the reference writer leaves it:
    /// clamped, to the bit, with both lists saying periodic, no fit data and custom.
    #[test]
    fn a_legacy_periodic_spline_is_written_clamped_with_its_lists() {
        let l = legacy_spline(&periodic_square(true)).unwrap();
        assert_eq!(
            l.knots,
            [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0]
        );
        let b = |q: &Point3| [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()];
        let bits: Vec<[u64; 3]> = l.control_points.iter().map(b).collect();
        assert_eq!(
            bits,
            [
                [0x3fea_aaaa_aaaa_aaab, 0x3fea_aaaa_aaaa_aaaa, 0],
                [0x3fe5_5555_5555_5556, 0x3ff0_0000_0000_0000, 0],
                [0, 0x3ff0_0000_0000_0000, 0],
                [0, 0, 0],
                [0x3ff0_0000_0000_0000, 0, 0],
                [0x3ff0_0000_0000_0000, 0x3fe5_5555_5555_5555, 0],
                [0x3fea_aaaa_aaaa_aaab, 0x3fea_aaaa_aaaa_aaaa, 0],
            ]
        );
        assert_eq!(l.knot_tolerance, 2e-9);
        assert!(!l.periodic);
        assert_eq!((l.data, l.data2), (Some([1, 1, 15]), Some([1, 15])));
    }

    /// The lists the reference writer gives fit data before release 2013: none for chord
    /// parameterized points it writes by themselves; the first alone for other points; both
    /// for a knot repeated to the degree, the first saying custom; both for a periodic curve,
    /// whose clamped form's fit points then report custom.
    #[test]
    fn legacy_spline_lists_follow_the_fit_data() {
        let lists = |kp: i32, kink: bool, periodic: bool, hull: bool| {
            let mut k = if periodic {
                let mut k = periodic_square(hull);
                let CadKind::Spline { fit, .. } = &mut k else {
                    unreachable!()
                };
                let CadKind::Spline { fit: f, .. } = fitted_spline() else {
                    unreachable!()
                };
                *fit = f;
                k
            } else {
                fitted_spline()
            };
            if let CadKind::Spline {
                fit,
                knots,
                control_hull,
                ..
            } = &mut k
            {
                fit.as_mut().unwrap().parameterization = kp;
                *control_hull = hull;
                if kink {
                    knots[3] = knots[4];
                }
            }
            let l = legacy_spline(&k).unwrap();
            (l.data, l.data2, l.fit.unwrap().parameterization)
        };
        assert_eq!(lists(0, false, false, true), (None, None, 0));
        assert_eq!(lists(2, false, false, true), (Some([0, 1, 2]), None, 2));
        assert_eq!(lists(15, false, false, false), (Some([0, 0, 15]), None, 15));
        assert_eq!(
            lists(1, true, false, false),
            (Some([0, 0, 15]), Some([0, 1]), 1)
        );
        assert_eq!(
            lists(0, false, true, false),
            (Some([0, 0, 0]), Some([1, 0]), 15)
        );
        assert_eq!(
            lists(2, false, true, true),
            (Some([0, 1, 2]), Some([1, 2]), 15)
        );
    }

    /// The control hull: kept through release 2018, before release 2013 only where the
    /// spline's lists are written, and written to DXF as flag 512 that DXF reads as off.
    #[test]
    fn the_control_hull_goes_where_the_reference_writer_takes_it() {
        let with_hull = |mut k: CadKind| {
            if let CadKind::Spline { control_hull, .. } = &mut k {
                *control_hull = true;
            }
            k
        };
        let open = with_hull(backwards_cubic_fixed());
        assert_eq!(
            spline_read_back(&open, CadVersion::R2018),
            std::slice::from_ref(&open)
        );
        let back = spline_read_back(&open, CadVersion::R2010);
        assert!(
            matches!(
                back[..],
                [CadKind::Spline {
                    control_hull: false,
                    ..
                }]
            ),
            "{back:?}"
        );
        let square = periodic_square(true);
        let back = spline_read_back(&square, CadVersion::R2010);
        assert!(
            matches!(
                back[..],
                [CadKind::Spline {
                    control_hull: true,
                    periodic: true,
                    ..
                }]
            ),
            "{back:?}"
        );
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, open.clone()));
        let text = super::super::dxf::write_dxf(&db, CadVersion::R2018);
        let pairs = super::super::dxf::parse_pairs(text.as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 100 && p.value == "AcDbSpline")
            .unwrap();
        let flags: i32 = pairs[at + 1..]
            .iter()
            .find(|p| p.code == 70)
            .unwrap()
            .value
            .trim()
            .parse()
            .unwrap();
        assert_eq!(flags & 512, 512);
        let (read, _) = super::super::dxf::read_dxf(text.as_bytes()).unwrap();
        assert!(matches!(
            read.entities[0].kind,
            CadKind::Spline {
                control_hull: false,
                ..
            }
        ));
    }

    /// A clamped cubic on four control points.
    fn backwards_cubic_fixed() -> CadKind {
        let mut k = backwards_cubic();
        if let CadKind::Spline { knots, .. } = &mut k {
            *knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        }
        k
    }

    /// The lists are carried by applications registered for them, only when a spline
    /// needs them, and a kinked spline's fit data and a periodic curve come back through
    /// them (review 49's scenarios).
    #[test]
    fn legacy_spline_lists_round_trip_through_their_applications() {
        let apps = |db: &CadDatabase, ver| {
            let file = write_dwg(db, ver).unwrap();
            let doc = crate::formats::dwg_read::read_dwg(&file).unwrap();
            let mut names: Vec<String> = doc
                .objects
                .values()
                .filter(|o| o.type_code == ty::APPID)
                .filter_map(crate::formats::dwg_read::DwgObject::first_string)
                .filter(|n| n.starts_with("ACAD_SPLINE"))
                .collect();
            names.sort();
            names
        };
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, backwards_cubic_fixed()));
        assert!(apps(&db, CadVersion::R2010).is_empty());
        db.entities.push(CadEntity::new(0, periodic_square(false)));
        assert_eq!(
            apps(&db, CadVersion::R2010),
            ["ACAD_SPLINE_DATA", "ACAD_SPLINE_DATA2"]
        );
        assert!(apps(&db, CadVersion::R2018).is_empty());
        let kinked = dxf_spline(
            " 70\n1024\n 71\n3\n\
              40\n0\n 40\n0\n 40\n0\n 40\n0\n 40\n2\n 40\n2\n\
              40\n4\n 40\n4\n 40\n4\n 40\n4\n\
              10\n0\n 20\n0\n 30\n0\n 10\n1\n 20\n2\n 30\n0\n 10\n3\n 20\n3\n 30\n0\n\
              10\n5\n 20\n3\n 30\n0\n 10\n7\n 20\n2\n 30\n0\n 10\n8\n 20\n0\n 30\n0\n",
        );
        assert_eq!(
            spline_read_back(&kinked, CadVersion::R2010),
            std::slice::from_ref(&kinked)
        );
    }

    #[test]
    fn dwg_files_read_back_for_every_release() {
        let mut empty = CadDatabase::new();
        empty.measurement = 0;
        for v in ALL {
            for db in [sample(), empty.clone()] {
                let (file, index) = write_indexed(&db, v, stamp()).unwrap();
                let _ = check_file(&file, v, &index);
                let count = |t: u16| index.iter().filter(|o| o.1 == t).count();
                assert_eq!(count(ty::LAYER), db.layers.len());
                assert_eq!(count(ty::BLOCK_HEADER), db.blocks.len() + 2);
                assert_eq!(count(ty::BLOCK), db.blocks.len() + 2);
                assert_eq!(count(ty::ENDBLK), db.blocks.len() + 2);
                assert_eq!(count(ty::LAYOUT), 2);
                for t in [
                    ty::BLOCK_CONTROL,
                    ty::LAYER_CONTROL,
                    ty::STYLE_CONTROL,
                    ty::LTYPE_CONTROL,
                    ty::VIEW_CONTROL,
                    ty::UCS_CONTROL,
                    ty::VPORT_CONTROL,
                    ty::APPID_CONTROL,
                    ty::DIMSTYLE_CONTROL,
                    ty::VPORT,
                    ty::MLINESTYLE,
                    ty::PLACEHOLDER,
                    ty::DICTIONARYWDFLT,
                    ty::TABLESTYLE,
                    ty::MLEADERSTYLE,
                    ty::DETAILVIEWSTYLE,
                    ty::SECTIONVIEWSTYLE,
                ] {
                    assert_eq!(count(t), 1, "objects of type {t:#x}");
                }
                assert_eq!(count(ty::STYLE), 2, "Standard and Annotative text styles");
                assert_eq!(
                    count(ty::DIMSTYLE),
                    2,
                    "Standard and Annotative dimension styles"
                );
                assert_eq!(count(ty::LTYPE), 3 + db.extra_linetypes().len());
                assert_eq!(count(ty::DICTIONARY), 14);
                assert_eq!(count(ty::MATERIAL), DEFAULT_MATERIALS.len());
                assert_eq!(count(ty::VISUALSTYLE), DEFAULT_VISUAL_STYLES.len());
                assert_eq!(count(ty::SCALE), default_scales(db.measurement != 0).len());
                assert_eq!(count(ty::DICTIONARYVAR), DEFAULT_VARIABLE_COUNT);
                // ACAD and the annotative marks; release 2007 adds the application marking the
                // multileader style format.
                let apps = if v == CadVersion::R2007 { 3 } else { 2 };
                assert_eq!(count(ty::APPID), apps);
            }
        }
    }

    /// Finds the entry of a dictionary, checks the object it names has the type and owner
    /// expected, and returns its handle.
    fn entry(
        objs: &std::collections::BTreeMap<u64, Found>,
        v: CadVersion,
        dict: u64,
        name: &str,
        ty_code: u16,
    ) -> u64 {
        let mut o = read_object(&objs[&dict], v);
        let entries = dictionary_entries(&mut o);
        let h = entries
            .iter()
            .find(|(n, _)| n == name)
            .unwrap_or_else(|| panic!("no entry {name} in {entries:?}"))
            .1;
        let target = &objs[&h];
        assert_eq!(target.ty, ty_code, "type of {name}");
        assert_eq!(read_object(target, v).owner, dict, "owner of {name}");
        h
    }

    fn names(objs: &std::collections::BTreeMap<u64, Found>, v: CadVersion, h: u64) -> Vec<String> {
        let mut o = read_object(&objs[&h], v);
        dictionary_entries(&mut o)
            .into_iter()
            .map(|(n, _)| n)
            .collect()
    }

    /// The named-object dictionary and every dictionary under it, after a read-back: the
    /// entries a new drawing has, each naming an object of the right type it owns.
    #[test]
    fn dwg_named_dictionaries_read_back_for_every_release() {
        for v in ALL {
            let (file, index) = write_indexed(&sample(), v, stamp()).unwrap();
            let objs = check_file(&file, v, &index);
            let nod = *objs
                .iter()
                .find(|(_, f)| f.ty == ty::DICTIONARY && read_object(f, v).owner == 0)
                .unwrap()
                .0;
            assert_eq!(
                names(&objs, v, nod),
                [
                    "ACAD_COLOR",
                    "ACAD_DETAILVIEWSTYLE",
                    "ACAD_GROUP",
                    "ACAD_LAYOUT",
                    "ACAD_MATERIAL",
                    "ACAD_MLEADERSTYLE",
                    "ACAD_MLINESTYLE",
                    "ACAD_PLOTSETTINGS",
                    "ACAD_PLOTSTYLENAME",
                    "ACAD_SCALELIST",
                    "ACAD_SECTIONVIEWSTYLE",
                    "ACAD_TABLESTYLE",
                    "ACAD_VISUALSTYLE",
                    "AcDbVariableDictionary",
                ]
            );
            let view = crate::formats::view_styles::view_style_name(sample().measurement != 0);
            let details = entry(&objs, v, nod, "ACAD_DETAILVIEWSTYLE", ty::DICTIONARY);
            assert_eq!(names(&objs, v, details), [view]);
            entry(&objs, v, details, view, ty::DETAILVIEWSTYLE);
            let sections = entry(&objs, v, nod, "ACAD_SECTIONVIEWSTYLE", ty::DICTIONARY);
            assert_eq!(names(&objs, v, sections), [view]);
            entry(&objs, v, sections, view, ty::SECTIONVIEWSTYLE);
            for empty in ["ACAD_COLOR", "ACAD_GROUP", "ACAD_PLOTSETTINGS"] {
                let h = entry(&objs, v, nod, empty, ty::DICTIONARY);
                assert!(names(&objs, v, h).is_empty(), "{empty} is empty");
            }
            let layouts = entry(&objs, v, nod, "ACAD_LAYOUT", ty::DICTIONARY);
            assert_eq!(names(&objs, v, layouts), ["Layout1", "Model"]);
            for n in ["Layout1", "Model"] {
                entry(&objs, v, layouts, n, ty::LAYOUT);
            }
            let materials = entry(&objs, v, nod, "ACAD_MATERIAL", ty::DICTIONARY);
            assert_eq!(names(&objs, v, materials), DEFAULT_MATERIALS);
            for n in DEFAULT_MATERIALS {
                entry(&objs, v, materials, n, ty::MATERIAL);
            }
            let mleader = entry(&objs, v, nod, "ACAD_MLEADERSTYLE", ty::DICTIONARY);
            assert_eq!(names(&objs, v, mleader), ["Standard"]);
            entry(&objs, v, mleader, "Standard", ty::MLEADERSTYLE);
            let mline = entry(&objs, v, nod, "ACAD_MLINESTYLE", ty::DICTIONARY);
            assert_eq!(names(&objs, v, mline), ["Standard"]);
            entry(&objs, v, mline, "Standard", ty::MLINESTYLE);
            let plot = entry(&objs, v, nod, "ACAD_PLOTSTYLENAME", ty::DICTIONARYWDFLT);
            assert_eq!(names(&objs, v, plot), ["Normal"]);
            entry(&objs, v, plot, "Normal", ty::PLACEHOLDER);
            let scales = entry(&objs, v, nod, "ACAD_SCALELIST", ty::DICTIONARY);
            let mut keys: Vec<String> = (0..default_scales(sample().measurement != 0).len())
                .map(|i| format!("A{i}"))
                .collect();
            // listed in the dictionary's key order
            keys.sort_by(|a, b| cw_drawing::image::dictionary_key_order(a, b));
            assert_eq!(names(&objs, v, scales), keys);
            assert_eq!(keys[2], "A10");
            for k in &keys {
                entry(&objs, v, scales, k, ty::SCALE);
            }
            let tables = entry(&objs, v, nod, "ACAD_TABLESTYLE", ty::DICTIONARY);
            assert_eq!(names(&objs, v, tables), ["Standard"]);
            entry(&objs, v, tables, "Standard", ty::TABLESTYLE);
            let visual = entry(&objs, v, nod, "ACAD_VISUALSTYLE", ty::DICTIONARY);
            assert_eq!(
                names(&objs, v, visual),
                crate::formats::visual_styles::SORTED_KEYS
            );
            entry(&objs, v, visual, "2dWireframe", ty::VISUALSTYLE);
            let vars = entry(&objs, v, nod, "AcDbVariableDictionary", ty::DICTIONARY);
            assert_eq!(
                names(&objs, v, vars),
                [
                    "CANNOSCALE",
                    "CMLEADERSTYLE",
                    "CTABLESTYLE",
                    "CVIEWDETAILSTYLE",
                    "CVIEWSECTIONSTYLE"
                ]
            );
            for (n, _) in default_variables(sample().measurement != 0) {
                entry(&objs, v, vars, n, ty::DICTIONARYVAR);
            }
        }
    }

    /// The style objects read back field by field, each data stream to its end.
    #[test]
    fn dwg_style_objects_read_back_for_every_release() {
        // The header's current material is the second of the list.
        assert_eq!(DEFAULT_MATERIALS[1], "ByLayer");
        for v in ALL {
            let (file, index) = write_indexed(&sample(), v, stamp()).unwrap();
            let objs = check_file(&file, v, &index);
            let of = |t: u16| objs.values().filter(move |f| f.ty == t);

            // Materials: names, colours, every map, the 2007 properties.
            let mut seen = Vec::new();
            for f in of(ty::MATERIAL) {
                let mut o = read_object(f, v);
                seen.push(o.s.tv());
                assert_eq!(o.s.tv(), "");
                assert_eq!((o.d.rc(), o.d.bd()), (0, 1.0), "ambient");
                assert_eq!(
                    (o.d.rc(), o.d.bd(), o.d.bl()),
                    (1, 1.0, 0xc2ff_ffff),
                    "diffuse"
                );
                let map = |o: &mut Obj| {
                    assert_eq!(o.d.bd(), 1.0, "blend");
                    assert_eq!((o.d.rc(), o.d.rc(), o.d.rc()), (1, 1, 1));
                    let m: Vec<f64> = (0..16).map(|_| o.d.bd()).collect();
                    for (i, x) in m.iter().enumerate() {
                        assert_eq!(*x, if i % 5 == 0 { 1.0 } else { 0.0 });
                    }
                    assert_eq!(o.d.rc(), 1, "file source");
                    assert_eq!(o.s.tv(), "", "no file");
                };
                map(&mut o);
                assert_eq!((o.d.rc(), o.d.bd()), (0, 1.0), "specular");
                map(&mut o);
                assert_eq!(o.d.bd(), 0.5, "gloss");
                map(&mut o);
                assert_eq!(o.d.bd(), 1.0, "opacity");
                map(&mut o);
                map(&mut o);
                assert_eq!(o.d.bd(), 1.0, "refraction index");
                map(&mut o);
                assert_eq!((o.d.bd(), o.d.bd(), o.d.bd()), (0.0, 0.0, 0.0));
                assert_eq!((o.d.bl(), o.d.bl(), o.d.bl()), (0, 63, 0));
                o.done();
            }
            assert_eq!(seen, DEFAULT_MATERIALS);

            // Scales.
            let scales: Vec<_> = of(ty::SCALE).collect();
            assert_eq!(
                scales.len(),
                default_scales(sample().measurement != 0).len()
            );
            for (f, sc) in scales
                .into_iter()
                .zip(default_scales(sample().measurement != 0))
            {
                let mut o = read_object(f, v);
                assert_eq!(o.d.bs(), 0);
                assert_eq!(o.s.tv(), sc.name);
                assert_eq!((o.d.bd(), o.d.bd()), (sc.paper_units, sc.drawing_units));
                assert_eq!(o.d.bit(), sc.unit_scale);
                o.done();
            }

            // Drawing variables.
            let vars: Vec<(u8, String)> = of(ty::DICTIONARYVAR)
                .map(|f| {
                    let mut o = read_object(f, v);
                    let var = (o.d.rc(), o.s.tv());
                    o.done();
                    var
                })
                .collect();
            let want: Vec<(u8, String)> = default_variables(sample().measurement != 0)
                .iter()
                .map(|(_, val)| (0, (*val).to_string()))
                .collect();
            assert_eq!(vars, want);

            // View styles: the shared start, then every field of each style.
            let metric = sample().measurement != 0;
            let style = |o: &mut Obj| {
                assert_eq!(o.d.bs(), 0);
                let name = o.s.tv();
                assert!(o.d.bit(), "changed since its views were updated");
                if at_least(v, CadVersion::R2018) {
                    assert_eq!(o.s.tv(), name);
                    assert_eq!(o.d.bl(), 0);
                }
                assert_eq!(o.d.bs(), 0);
                name
            };
            let text = |o: &mut Obj, t: ViewText| {
                let style_h = o.h.handle().1;
                assert_eq!(objs[&style_h].ty, ty::STYLE);
                assert_eq!(o.d.cmc(), t.color.value());
                assert_eq!(o.d.bd(), t.height);
            };
            let line = |o: &mut Obj, l: ViewLine| {
                let lt = o.h.handle().1;
                assert_eq!(objs[&lt].ty, ty::LTYPE);
                assert_eq!(o.d.bl() as i32, l.weight);
                assert_eq!(o.d.cmc(), l.color.value());
            };
            let sv = section_view_style(metric);
            let mut o = read_object(of(ty::SECTIONVIEWSTYLE).next().unwrap(), v);
            assert_eq!(style(&mut o), sv.name);
            assert_eq!(o.d.bl(), sv.flags);
            text(&mut o, sv.identifier);
            assert_eq!((o.h.handle().1, o.h.handle().1), (0, 0));
            assert_eq!(o.d.cmc(), sv.arrow_color.value());
            assert_eq!(o.d.bd(), sv.arrow_size);
            assert_eq!(o.s.tv(), sv.excluded_letters);
            assert_eq!(o.d.bd(), sv.arrow_extension);
            line(&mut o, sv.plane_line);
            line(&mut o, sv.bend_line);
            assert_eq!(o.d.bd(), sv.end_line_overshoot);
            assert_eq!(o.d.bd(), sv.bend_line_length);
            text(&mut o, sv.label);
            assert_eq!(o.d.bl() as i32, sv.label_attachment);
            assert_eq!(o.d.bd(), sv.label_offset);
            assert_eq!(o.d.bl() as i32, sv.label_alignment);
            assert_eq!(o.s.tv(), sv.label_pattern);
            assert_eq!(o.d.cmc(), sv.hatch_color.value());
            assert_eq!(o.d.cmc(), sv.hatch_background.value());
            assert_eq!(o.s.tv(), "ANSI31");
            assert_eq!(o.d.bd(), 1.0);
            assert_eq!(o.d.bl(), 0);
            assert!(!o.d.bit() && !o.d.bit());
            assert_eq!(o.d.bl() as i32, sv.identifier_position);
            assert_eq!(o.d.bd(), sv.identifier_offset);
            assert_eq!(o.d.bl() as i32, sv.arrow_position);
            assert_eq!(o.d.bd(), sv.end_line_length);
            assert_eq!(o.d.bl(), 6);
            for a in sv.hatch_angles {
                assert_eq!(o.d.bd(), a);
            }
            o.done();

            let dv = detail_view_style(metric);
            let mut o = read_object(of(ty::DETAILVIEWSTYLE).next().unwrap(), v);
            assert_eq!(style(&mut o), dv.name);
            assert_eq!(o.d.bl(), 3);
            text(&mut o, dv.identifier);
            assert_eq!(o.s.tv(), "");
            assert_eq!(o.d.bd(), dv.identifier_offset);
            assert_eq!(o.d.rc(), dv.identifier_placement);
            assert_eq!(o.h.handle().1, 0);
            assert_eq!(o.d.cmc(), dv.arrow_color.value());
            assert_eq!(o.d.bd(), dv.arrow_size);
            line(&mut o, dv.boundary_line);
            text(&mut o, dv.label);
            assert_eq!(o.d.bl() as i32, dv.label_attachment);
            assert_eq!(o.d.bd(), dv.label_offset);
            assert_eq!(o.d.bl() as i32, dv.label_alignment);
            assert_eq!(o.s.tv(), dv.label_pattern);
            line(&mut o, dv.connection_line);
            line(&mut o, dv.border_line);
            assert_eq!(o.d.rc(), 0);
            o.done();

            // Multileader style: the format version in the object (2010 and later) or as
            // extended data of the marking application (2007), and its leading fields.
            let f = of(ty::MLEADERSTYLE).next().unwrap();
            let mut o = read_object(f, v);
            if v == CadVersion::R2007 {
                assert_eq!(o.eed.len(), 1);
                let (app, data) = &o.eed[0];
                assert_eq!(objs[app].ty, ty::APPID);
                let mut a = read_object(&objs[app], v);
                assert_eq!(a.s.tv(), "ACAD_MLEADERVER");
                assert_eq!(data, &[70, 2, 0]);
            } else {
                assert!(o.eed.is_empty());
                assert_eq!(o.d.bs(), 2, "format version");
            }
            let m = STANDARD_MLEADER_STYLE;
            assert_eq!(o.d.bs(), m.content_type as u16);
            assert_eq!(o.d.bs(), m.mleader_order as u16);
            assert_eq!(o.d.bs(), m.leader_order as u16);
            assert_eq!(o.d.bl(), m.max_points as u32);
            assert_eq!((o.d.bd(), o.d.bd()), (0.0, 0.0));
            assert_eq!(o.d.bs(), m.leader_type as u16);
            assert_eq!(o.d.cmc(), BY_BLOCK_COLOR);
            assert_eq!(o.h.handle().0, 5, "leader linetype");

            // Visual style and table style: name and leading fields.
            let f = of(ty::VISUALSTYLE).next().unwrap();
            let mut o = read_object(f, v);
            assert_eq!(o.s.tv(), DEFAULT_VISUAL_STYLES[0].name);
            assert_eq!(o.d.bl(), DEFAULT_VISUAL_STYLES[0].style_type as u32);
            let f = of(ty::TABLESTYLE).next().unwrap();
            let mut o = read_object(f, v);
            if v != CadVersion::R2007 {
                assert_eq!(o.d.rc(), 0);
            }
            assert_eq!(o.s.tv(), "Standard");
        }
    }

    /// The application information and revision history sections as written, and as the
    /// file holds them.
    #[test]
    fn dwg_app_info_and_rev_history_sections() {
        let app = app_info_section();
        let u32_at = |at: usize| u32::from_le_bytes(app[at..at + 4].try_into().unwrap());
        let wide = |at: &mut usize| -> String {
            let n = usize::from(u16::from_le_bytes([app[*at], app[*at + 1]]));
            let units: Vec<u16> = (0..n)
                .map(|i| u16::from_le_bytes([app[*at + 2 + 2 * i], app[*at + 3 + 2 * i]]))
                .collect();
            *at += 2 + 2 * n;
            assert_eq!(units.last(), Some(&0), "terminated");
            String::from_utf16(&units[..n - 1]).unwrap()
        };
        let version = env!("CARGO_PKG_VERSION");
        assert_eq!(u32_at(0), 3, "class version");
        let mut at = 4;
        assert_eq!(wide(&mut at), "AppInfoDataList");
        assert_eq!(u32_at(at), 1, "one entry");
        at += 4;
        assert_eq!(&app[at..at + 16], &APP_INFO_GUID);
        at += 16;
        assert_eq!(wide(&mut at), format!("caddywompus {version}"));
        assert_eq!(at, app.len());
        assert!(app.len() <= 251, "within one Reed-Solomon block");

        let rev = rev_history_section();
        assert_eq!(rev, [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]);

        for v in ALL {
            let file = write_indexed(&sample(), v, stamp()).unwrap().0;
            let sections = if v == CadVersion::R2007 {
                read_r2007(&file)
            } else {
                read_r2004(&file)
            };
            assert!(section(&sections, "AcDb:AppInfo").starts_with(&app));
            let history = section(&sections, "AcDb:AppInfoHistory");
            assert_eq!(&history[..32], &APP_INFO_HISTORY_MARKER);
            assert_eq!(&history[32..36], &[0, 0, 0, 0], "class version 0");
            assert!(history[36..].starts_with(&app[4..]), "the same entry");
            assert!(section(&sections, "AcDb:RevHistory").starts_with(&rev));
        }
    }

    #[test]
    fn section_hashes_follow_the_names() {
        for (name, hash) in [
            ("AcDb:Header", 0x32b8_03d9),
            ("AcDb:AuxHeader", 0x54f0_050a),
            ("AcDb:Classes", 0x3f54_045f),
            ("AcDb:Handles", 0x3f6e_0450),
            ("AcDb:Template", 0x4a14_04ce),
            ("AcDb:ObjFreeSpace", 0x77e2_061f),
            ("AcDb:AcDbObjects", 0x674c_05a9),
            ("AcDb:RevHistory", 0x60a2_05b3),
            ("AcDb:SummaryInfo", 0x717a_060f),
            ("AcDb:Preview", 0x40aa_0473),
            ("AcDb:AppInfo", 0x3fa0_043e),
            ("AcDb:AppInfoHistory", 0x96de_0737),
        ] {
            assert_eq!(section_hash(name), hash, "{name}");
        }
        assert_eq!(sized_page(96), 0x80);
        assert_eq!(sized_page(0x81), 0x100);
    }

    #[test]
    fn dwg_sample_has_every_entity_kind() {
        let (_, index) = write_indexed(&sample(), CadVersion::R2018, stamp()).unwrap();
        let count = |t: u16| index.iter().filter(|o| o.1 == t).count();
        assert_eq!(count(ty::LINE), 3);
        assert_eq!(count(ty::CIRCLE), 2);
        assert_eq!(count(ty::ARC), 1);
        assert_eq!(count(ty::ELLIPSE), 1);
        assert_eq!(count(ty::SPLINE), 2);
        assert_eq!(count(ty::LWPOLYLINE), 2);
        assert_eq!(count(ty::POLYLINE_3D), 1);
        assert_eq!(count(ty::VERTEX_3D), 3);
        assert_eq!(count(ty::POLYLINE_PFACE), 1);
        assert_eq!(count(ty::VERTEX_PFACE), 5);
        assert_eq!(count(ty::VERTEX_PFACE_FACE), 3);
        assert_eq!(count(ty::SEQEND), 2);
        assert_eq!(count(ty::POINT), 1);
        assert_eq!(count(ty::INSERT), 2);
    }

    #[test]
    fn dwg_writes_are_deterministic_for_a_moment() {
        for v in ALL {
            let a = write_indexed(&sample(), v, stamp()).unwrap().0;
            let b = write_indexed(&sample(), v, stamp()).unwrap().0;
            assert_eq!(a, b);
        }
        assert!(write_dwg(&sample(), CadVersion::R2013).is_ok());
    }

    #[test]
    fn dwg_compression_round_trips() {
        let mut texts: Vec<Vec<u8>> = vec![
            Vec::new(),
            b"abcd".to_vec(),
            vec![0; 0x7400],
            (0..5000u32).map(|i| (i * 7 % 251) as u8).collect(),
            (0..20000u32)
                .map(|i| (mix(u64::from(i / 3)) & 0xff) as u8)
                .collect(),
        ];
        // Long literal runs between long matches far back.
        let mut mixed = Vec::new();
        for k in 0..40u64 {
            mixed.extend((0..300).map(|i| (mix(k * 1000 + i) & 0xff) as u8));
            mixed.extend_from_within(..200.min(mixed.len()));
        }
        texts.push(mixed);
        for t in &texts {
            assert_eq!(&decompress18(&compress18(t)), t);
            assert_eq!(&decompress18(&compress18_literal(t)), t);
        }
        assert!(compress18(&vec![0; 0x7400]).len() < 0x200);
    }

    #[test]
    fn dwg_object_map_runs_are_bounded() {
        let map: Vec<(u64, u32)> = (1..3000u64).map(|h| (h, h as u32 * 40)).collect();
        let data = object_map_section(&map);
        let (mut at, mut runs) = (0, 0);
        loop {
            let size = usize::from(u16::from_be_bytes([data[at], data[at + 1]]));
            assert!(size <= 2032);
            at += size + 2;
            runs += 1;
            if size == 2 {
                break;
            }
        }
        assert_eq!(at, data.len());
        assert!(runs > 2);
    }

    #[test]
    fn dwg_rejects_databases_it_cannot_write() {
        let bad = |db: &CadDatabase| write_dwg(db, CadVersion::R2018).is_err();
        let mut db = sample();
        db.entities[0].layer = 99;
        assert!(bad(&db));
        let mut db = sample();
        db.blocks[0].entities.push(CadEntity::new(
            0,
            CadKind::Insert {
                block: 0,
                position: Point3::ORIGIN,
                scale: [1.0; 3],
                rotation: 0.0,
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
        ));
        assert!(bad(&db), "a block inserting itself");
        let mut db = sample();
        db.layers[2].name = "HIDDEN".into();
        assert!(bad(&db), "layer names differing only in case");
        let mut db = sample();
        if let CadKind::Spline { knots, .. } = &mut db.entities[5].kind {
            knots.pop();
        }
        assert!(bad(&db), "a spline with a knot missing");
        let mut db = sample();
        if let CadKind::PolyfaceMesh { faces, .. } = &mut db.entities[10].kind {
            faces.push([1, 2, 9, 0]);
        }
        assert!(bad(&db), "a face naming a missing vertex");
        let mut db = sample();
        db.entities.push(CadEntity::new(
            0,
            CadKind::Point(Point3::new(f64::NAN, 0.0, 0.0)),
        ));
        assert!(bad(&db), "a coordinate that is not finite");
        let mut db = sample();
        db.layers.clear();
        assert!(bad(&db));
    }
}

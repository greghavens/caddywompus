//! Nest sheet export from the outlines stored at generation time.
//!
//! Each sheet is written as the nest DXF writer writes a result: an R12 (`AC1009`) file built
//! as text with LF line endings, group codes without padding and every real in fixed notation
//! with four decimals. The header holds the output units and the extents of the segments;
//! the tables hold the continuous line type and one layer for each mapped result layer; the
//! entities are the result's segments, each on its own result layer and with its own pen (a
//! segment without a pen is given pen 1): a line as a `LINE`; an arc whose ends are equal (each coordinate
//! within 0.001) as a `CIRCLE` about its centre; any other arc as an `ARC` about its centre.
//! A circle's or arc's radius is the distance from the centre to its start. An arc's angles
//! are those of its start and end about the centre (`atan2`), a negative start angle and an
//! end angle no greater than zero moved up a whole turn, in degrees (times 180, over pi); a
//! clockwise arc is written from its end angle to its start angle, any other from its start
//! to its end. The extents are those of every segment's ends. Lengths are stored in
//! millimetres and written in the output units, which follow the document's unit system;
//! angles are not scaled. A stored result of point loops (an earlier form) is each loop's
//! edges as lines. The writer uses the export options only for their layer map.
use super::{
    dxf::{NestDxfExportOptions, layer_name, sheet_file_names},
    model::{NestSegment, ResultSheet, StudyRecord},
};
use crate::error::{CamError, CamResult};
use cw_units::UnitSystem;
use std::{
    fmt::Write as _,
    fs,
    io::{self, Write},
    path::{Path, PathBuf},
};

/// The result layer of a stored outline's edges.
const OUTLINE_LAYER: i16 = 1;

/// The pen of a stored outline's edges (a segment without a pen is written with pen 1).
const OUTLINE_PEN: i16 = 1;

/// The DXF units code (`$INSUNITS`) the writer uses for a document's unit system: its length
/// unit, millimetres for a custom system.
#[must_use]
pub fn dxf_units(system: UnitSystem) -> i32 {
    match system {
        UnitSystem::CentimeterGram => 5,
        UnitSystem::MeterKilogram => 6,
        UnitSystem::InchOunce => 1,
        UnitSystem::FootPound => 2,
        UnitSystem::MillimeterGram | UnitSystem::Custom => 4,
    }
}

/// The factor from millimetres to a DXF units code, as the writer has it (micro-inches share
/// the mils factor; a code it does not know is unscaled).
fn units_factor(units: i32) -> f64 {
    match units {
        1 => 0.039_370_078_740_157_48,
        2 => 0.003_280_839_895_013_123_3,
        3 => 6.213_711_922_373_34e-7,
        5 => 0.1,
        6 => 0.001,
        7 => 1e-6,
        8 | 9 => 39.370_078_740_157_48,
        10 => 0.001_093_613_298_337_707_8,
        11 => 10_000_000.0,
        12 => 1_000_000.0,
        13 => 1000.0,
        14 => 0.01,
        15 => 0.0001,
        16 => 1e-5,
        17 => 1e-12,
        18 => 6.684_587_122_268_446e-15,
        19 => 1.057_000_834_024_615_4e-19,
        20 => 3.240_779_289_469_757_6e-20,
        _ => 1.0,
    }
}

/// A real in fixed notation with four decimals, as the writer's string formatting gives it:
/// correctly rounded, an exact tie rounded away from zero, a minus sign on any negative value
/// (also one that rounds to zero) but not on negative zero, and `inf`, `-inf` and `nan`.
#[must_use]
pub fn fixed4(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v == 0.0 {
        return "0.0000".into();
    }
    // a tie at the fifth decimal is a value whose 32-fold is an odd integer: 10^4·v is then
    // an odd multiple of 312.5
    let m = v.abs() * 32.0;
    if m.is_finite() && m.fract() == 0.0 && m % 2.0 == 1.0 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = (m as u128) * 3125 / 10 + 1;
        let sign = if v < 0.0 { "-" } else { "" };
        return format!("{sign}{}.{:04}", n / 10_000, n % 10_000);
    }
    format!("{v:.4}")
}

/// What a segment of a result is.
#[derive(Clone)]
enum Kind {
    /// A line.
    Line,
    /// An arc about a centre, clockwise or not.
    Arc { center: [f64; 3], clockwise: bool },
    /// Straight runs through the points between the ends.
    Polyline { points: Vec<[f64; 3]> },
}

/// A segment of a result: its ends (millimetres) and kind on a result layer.
struct Segment {
    start: [f64; 3],
    end: [f64; 3],
    kind: Kind,
    layer: i16,
    pen: i16,
}

/// Whether two points are the same to the writer: each coordinate within 0.001.
fn same(a: [f64; 3], b: [f64; 3]) -> bool {
    (a[0] - b[0]).abs() < 0.001 && (a[1] - b[1]).abs() < 0.001 && (a[2] - b[2]).abs() < 0.001
}

/// The distance from `a` to `b`, summed as the writer sums it.
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let (dz, dy, dx) = (b[2] - a[2], b[1] - a[1], b[0] - a[0]);
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// An arc's DXF angles (degrees): its start and end angles about `c`, the start moved up a
/// turn when negative and the end when no greater than zero, in the order the arc is written
/// counter-clockwise.
fn arc_angles(start: [f64; 3], end: [f64; 3], c: [f64; 3], clockwise: bool) -> (f64, f64) {
    let turn = std::f64::consts::TAU;
    let mut a = cw_math::libm::atan2(start[1] - c[1], start[0] - c[0]);
    let mut b = cw_math::libm::atan2(end[1] - c[1], end[0] - c[0]);
    if 0.0 > a {
        a += turn;
    }
    if b <= 0.0 {
        b += turn;
    }
    let a = a * 180.0 / std::f64::consts::PI;
    let b = b * 180.0 / std::f64::consts::PI;
    if clockwise { (b, a) } else { (a, b) }
}

/// The writer's text for the segments of one result.
fn write_result(segments: &[Segment], units: i32, layer_map: &[(i32, String)]) -> String {
    let k = units_factor(units);
    let f = |v: f64| fixed4(v * k);
    // the extents of the segments' ends, from the smallest positive and the largest real
    let (mut max_x, mut max_y) = (f64::MIN_POSITIVE, f64::MIN_POSITIVE);
    let (mut min_x, mut min_y) = (f64::MAX, f64::MAX);
    let most = |a: f64, b: f64, c: f64| {
        let mut r = a;
        for x in [b, c] {
            if r < x {
                r = x;
            }
        }
        r
    };
    let least = |a: f64, b: f64, c: f64| {
        let mut r = a;
        for x in [b, c] {
            if x < r {
                r = x;
            }
        }
        r
    };
    let mut layers: Vec<i16> = Vec::new();
    for s in segments {
        max_x = most(max_x, s.start[0], s.end[0]);
        max_y = most(max_y, s.start[1], s.end[1]);
        min_x = least(min_x, s.start[0], s.end[0]);
        min_y = least(min_y, s.start[1], s.end[1]);
        if !layers.contains(&s.layer) {
            layers.push(s.layer);
        }
    }
    layers.sort_unstable();
    let mut out = String::new();
    out.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009");
    let _ = write!(out, "\n9\n$INSUNITS\n70\n{units}");
    let _ = write!(out, "\n9\n$EXTMAX\n10\n{}\n20\n{}", f(max_x), f(max_y));
    let _ = write!(out, "\n9\n$EXTMIN\n10\n{}\n20\n{}", f(min_x), f(min_y));
    let _ = write!(out, "\n9\n$LIMMAX\n10\n{}\n20\n{}", f(max_x), f(max_y));
    let _ = write!(out, "\n9\n$LIMMIN\n10\n{}\n20\n{}", f(min_x), f(min_y));
    out.push_str("\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n1\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n64\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str("0\nENDTAB\n");
    let _ = writeln!(out, "0\nTABLE\n2\nLAYER\n70\n{}", layers.len());
    // a layer is listed only when it is mapped; its colour is its id
    let mapped = |layer: i16| {
        layer_map
            .iter()
            .rev()
            .find(|(id, _)| {
                #[allow(clippy::cast_possible_truncation)]
                let id = *id as i16;
                id == layer
            })
            .map(|(_, n)| n.clone())
    };
    for layer in &layers {
        if let Some(name) = mapped(*layer) {
            let _ = write!(
                out,
                "0\nLAYER\n2\n{name}\n70\n0\n62\n{layer}\n6\nCONTINUOUS\n"
            );
        }
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nENTITIES\n");
    for s in segments {
        let name = layer_name(layer_map, i32::from(s.layer));
        let pen = if s.pen == 0 { 1 } else { s.pen };
        let mut entity = |kind: &str, groups: &[(i32, f64)]| {
            let _ = write!(out, "0\n{kind}\n8\n{name}\n62\n{pen}\n");
            for (code, v) in groups {
                let _ = write!(out, "{code}\n{}\n", f(*v));
            }
        };
        match &s.kind {
            Kind::Line => entity(
                "LINE",
                &[
                    (10, s.start[0]),
                    (20, s.start[1]),
                    (30, s.start[2]),
                    (11, s.end[0]),
                    (21, s.end[1]),
                    (31, s.end[2]),
                ],
            ),
            Kind::Arc { center, clockwise } => {
                let (center, clockwise) = (*center, *clockwise);
                let radius = distance(center, s.start);
                let circle = same(s.start, s.end);
                entity(
                    if circle { "CIRCLE" } else { "ARC" },
                    &[
                        (10, center[0]),
                        (20, center[1]),
                        (30, center[2]),
                        (40, radius),
                    ],
                );
                if !circle {
                    let (a, b) = arc_angles(s.start, s.end, center, clockwise);
                    let _ = write!(out, "50\n{}\n51\n{}\n", fixed4(a), fixed4(b));
                }
            }
            Kind::Polyline { points } => {
                // a polyline closed when its ends are the same, then a vertex at its start
                // and at the end of each run
                let header = format!("0\nPOLYLINE\n8\n{name}\n62\n{pen}\n");
                out.push_str(&header);
                out.push_str("10\n0.0\n20\n0.0\n30\n0.0\n66\n1\n70\n");
                out.push_str(if same(s.start, s.end) { "1\n" } else { "0\n" });
                for p in std::iter::once(&s.start).chain(points).chain([&s.end]) {
                    let _ = write!(out, "0\nVERTEX\n8\n{name}\n62\n{pen}\n");
                    for (code, v) in [(10, p[0]), (20, p[1]), (30, p[2])] {
                        let _ = write!(out, "{code}\n{}\n", f(v));
                    }
                }
                out.push_str("0\nSEQEND\n");
            }
        }
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    out
}

fn convert(sheet: &ResultSheet, units: i32, layer_map: &[(i32, String)]) -> Result<String, String> {
    let at = |(x, y): (f64, f64)| [x, y, 0.0];
    let mut segments = Vec::new();
    if let Ok(shapes) = serde_json::from_str::<Vec<Vec<NestSegment>>>(&sheet.result_file) {
        // the sheet itself, then its parts
        let marks = sheet.marks.iter().cloned();
        for g in marks.chain(shapes.into_iter().flatten()) {
            let (start, end, kind, layer, pen) = match g {
                NestSegment::Line {
                    start,
                    end,
                    layer,
                    pen,
                } => (start, end, Kind::Line, layer, pen),
                NestSegment::Arc {
                    start,
                    end,
                    center,
                    clockwise,
                    layer,
                    pen,
                } => (
                    start,
                    end,
                    Kind::Arc {
                        center: at(center),
                        clockwise,
                    },
                    layer,
                    pen,
                ),
                NestSegment::Spline {
                    start,
                    end,
                    points,
                    layer,
                    pen,
                } => (
                    start,
                    end,
                    Kind::Polyline {
                        points: points.into_iter().map(at).collect(),
                    },
                    layer,
                    pen,
                ),
            };
            segments.push(Segment {
                start: at(start),
                end: at(end),
                kind,
                layer,
                pen,
            });
        }
        return Ok(write_result(&segments, units, layer_map));
    }
    let outlines: Vec<Vec<[f64; 2]>> =
        serde_json::from_str(&sheet.result_file).map_err(|e| e.to_string())?;
    for mut contour in outlines {
        if contour.len() > 1 && contour.first() == contour.last() {
            contour.pop();
        }
        let n = contour.len();
        for i in 0..n {
            let ([ax, ay], [bx, by]) = (contour[i], contour[(i + 1) % n]);
            segments.push(Segment {
                start: [ax, ay, 0.0],
                end: [bx, by, 0.0],
                kind: Kind::Line,
                layer: OUTLINE_LAYER,
                pen: OUTLINE_PEN,
            });
        }
    }
    Ok(write_result(&segments, units, layer_map))
}

/// Writes the file as the export does: empty data is refused before the disk is touched; the
/// file is created or truncated; a failed write closes and deletes it.
fn write(path: &Path, data: &str) -> io::Result<()> {
    if path.as_os_str().is_empty() || data.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "nothing to write",
        ));
    }
    let mut file = fs::File::create(path)?;
    let result = file.write_all(data.as_bytes());
    drop(file);
    if result.is_err() {
        let _ = fs::remove_file(path);
    }
    result
}

impl ResultSheet {
    /// Writes the sheet to a DXF file with the default options, in the units of the
    /// document's unit system, as the desktop's export of a selected sheet does.
    ///
    /// # Errors
    /// The stored result cannot be read, or the file cannot be written.
    pub fn export_dxf(&self, path: &Path, unit_system: UnitSystem) -> CamResult<()> {
        let layer_map = NestDxfExportOptions::create().to_settings().layer_map;
        let text = convert(self, dxf_units(unit_system), &layer_map).map_err(CamError::bad_call)?;
        write(path, &text).map_err(|e| CamError::bad_call(e.to_string()))
    }
}

impl StudyRecord {
    /// Write one DXF for each stored layout. Retain earlier files if a later sheet fails.
    /// A missing legacy-export preference disables the synchronous exporter.
    pub fn export_dxf(
        &self,
        options: &NestDxfExportOptions,
        legacy_export: Option<bool>,
        unit_system: UnitSystem,
    ) -> CamResult<Vec<PathBuf>> {
        let units = dxf_units(unit_system);
        let layer_map = options.to_settings().layer_map;
        let folder = PathBuf::from(options.directory_path());
        if folder.as_os_str().is_empty() || self.sheet_count() == 0 {
            return Err(CamError::bad_call("missing output folder or result sheets"));
        }
        fs::create_dir_all(&folder).map_err(|e| CamError::bad_call(e.to_string()))?;
        let sheets: Vec<_> = self.nests.iter().flat_map(|n| &n.sheets).collect();
        let labels: Vec<_> = sheets.iter().map(|s| s.label.clone()).collect();
        let mut written = Vec::new();
        for (sheet, name) in sheets.into_iter().zip(sheet_file_names(&labels)) {
            let path = folder.join(name);
            let failed = |stage: &str, reason: &str| {
                CamError::bad_call(format!(
                    "{stage} failed for {} after {} files ({reason})",
                    path.display(),
                    written.len()
                ))
            };
            if legacy_export != Some(false) {
                return Err(failed("conversion", "synchronous export disabled"));
            }
            let text = convert(sheet, units, &layer_map).map_err(|e| failed("conversion", &e))?;
            write(&path, &text).map_err(|e| failed("write", &e.to_string()))?;
            written.push(path);
        }
        Ok(written)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reals_are_written_as_the_writer_formats_them() {
        let text = include_str!("fixed4_vectors.txt");
        let mut n = 0;
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let (bits, expected) = line.split_once(' ').unwrap();
            let v = f64::from_bits(u64::from_str_radix(bits, 16).unwrap());
            assert_eq!(fixed4(v), expected, "{bits}");
            n += 1;
        }
        assert_eq!(n, 1941);
        // ties round away from zero; negative zero has no sign, a negative value does
        assert_eq!(fixed4(0.03125), "0.0313");
        assert_eq!(fixed4(-0.03125), "-0.0313");
        assert_eq!(fixed4(-0.0), "0.0000");
        assert_eq!(fixed4(-1e-9), "-0.0000");
        assert_eq!(fixed4(f64::NAN), "nan");
    }

    fn square() -> Vec<Segment> {
        let p = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.5], [0.0, 5.5]];
        (0..4)
            .map(|i| Segment {
                start: [p[i][0], p[i][1], 0.0],
                end: [p[(i + 1) % 4][0], p[(i + 1) % 4][1], 0.0],
                kind: Kind::Line,
                layer: 1,
                pen: 1,
            })
            .collect()
    }

    fn arc(start: [f64; 2], end: [f64; 2], center: [f64; 2], clockwise: bool) -> Segment {
        Segment {
            start: [start[0], start[1], 0.0],
            end: [end[0], end[1], 0.0],
            kind: Kind::Arc {
                center: [center[0], center[1], 0.0],
                clockwise,
            },
            layer: 1,
            pen: 0,
        }
    }

    /// The entities section of a written result.
    fn entities(segments: &[Segment], units: i32) -> String {
        let text = write_result(segments, units, &[(1, "CUT".to_string())]);
        let at = text.find("ENTITIES\n").unwrap() + "ENTITIES\n".len();
        text[at..text.len() - "0\nENDSEC\n0\nEOF\n".len()].to_owned()
    }

    #[test]
    fn splines_are_written_as_polylines_closed_when_their_ends_meet() {
        let spline = |end: [f64; 2]| Segment {
            start: [10.0, 0.0, 0.0],
            end: [end[0], end[1], 0.0],
            kind: Kind::Polyline {
                points: vec![[0.0, 5.0, 0.0], [-10.0, 0.0, 0.0]],
            },
            layer: 1,
            pen: 0,
        };
        let vertex =
            |x: &str, y: &str| format!("0\nVERTEX\n8\nCUT\n62\n1\n10\n{x}\n20\n{y}\n30\n0.0000\n");
        let head = "0\nPOLYLINE\n8\nCUT\n62\n1\n10\n0.0\n20\n0.0\n30\n0.0\n66\n1\n70\n";
        let body = |end: (&str, &str)| {
            [
                vertex("10.0000", "0.0000"),
                vertex("0.0000", "5.0000"),
                vertex("-10.0000", "0.0000"),
                vertex(end.0, end.1),
            ]
            .concat()
        };
        assert_eq!(
            entities(&[spline([0.0, -5.0])], 4),
            format!("{head}0\n{}0\nSEQEND\n", body(("0.0000", "-5.0000")))
        );
        // ends within 0.001 in each coordinate: closed
        assert_eq!(
            entities(&[spline([10.0009, 0.0])], 4),
            format!("{head}1\n{}0\nSEQEND\n", body(("10.0009", "0.0000")))
        );
        // vertices follow the output units
        let text = entities(&[spline([0.0, -25.4])], 1);
        assert!(text.contains("10\n0.0000\n20\n-1.0000\n"), "{text}");
    }

    #[test]
    fn arcs_and_circles_are_written_about_their_centres() {
        // counter-clockwise quarter from (10, 0) to (0, 10) about the origin: 0 to 90, the
        // end angle of zero lifted a turn would not apply here
        assert_eq!(
            entities(&[arc([10.0, 0.0], [0.0, 10.0], [0.0, 0.0], false)], 4),
            "0\nARC\n8\nCUT\n62\n1\n10\n0.0000\n20\n0.0000\n30\n0.0000\n40\n10.0000\
             \n50\n0.0000\n51\n90.0000\n"
        );
        // clockwise from (0, 10) to (10, 0): written from the end angle to the start angle,
        // the end angle of zero lifted to a whole turn
        assert_eq!(
            entities(&[arc([0.0, 10.0], [10.0, 0.0], [0.0, 0.0], true)], 4),
            "0\nARC\n8\nCUT\n62\n1\n10\n0.0000\n20\n0.0000\n30\n0.0000\n40\n10.0000\
             \n50\n360.0000\n51\n90.0000\n"
        );
        // a start angle of zero is kept; negative angles are lifted a turn
        let text = entities(&[arc([10.0, 0.0], [0.0, -10.0], [0.0, 0.0], false)], 4);
        assert!(text.ends_with("50\n0.0000\n51\n270.0000\n"), "{text}");
        let text = entities(&[arc([0.0, -10.0], [-10.0, 0.0], [0.0, 0.0], false)], 4);
        assert!(text.ends_with("50\n270.0000\n51\n180.0000\n"), "{text}");
        // ends within 0.001 in each coordinate: a circle, its radius to the start
        assert_eq!(
            entities(&[arc([13.0, 4.0], [13.0009, 4.0009], [10.0, 0.0], true)], 4),
            "0\nCIRCLE\n8\nCUT\n62\n1\n10\n10.0000\n20\n0.0000\n30\n0.0000\n40\n5.0000\n"
        );
        let text = entities(&[arc([13.0, 4.0], [13.0011, 4.0], [10.0, 0.0], false)], 4);
        assert!(text.starts_with("0\nARC\n"), "{text}");
        // lengths follow the output units, angles do not
        let text = entities(&[arc([25.4, 0.0], [0.0, 25.4], [0.0, 0.0], false)], 1);
        assert!(
            text.contains("40\n1.0000\n50\n0.0000\n51\n90.0000\n"),
            "{text}"
        );
        // the extents are the arcs' ends
        let text = write_result(&[arc([10.0, 0.0], [0.0, 10.0], [0.0, 0.0], false)], 4, &[]);
        assert!(
            text.contains("$EXTMAX\n10\n10.0000\n20\n10.0000\n"),
            "{text}"
        );
        assert!(text.contains("$EXTMIN\n10\n0.0000\n20\n0.0000\n"), "{text}");
    }

    #[test]
    fn a_result_is_written_as_r12_text() {
        let map = vec![(1, "CUT".to_string())];
        let text = write_result(&square()[..1], 4, &map);
        assert_eq!(
            text,
            "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\
             \n9\n$EXTMAX\n10\n10.0000\n20\n0.0000\n9\n$EXTMIN\n10\n0.0000\n20\n0.0000\
             \n9\n$LIMMAX\n10\n10.0000\n20\n0.0000\n9\n$LIMMIN\n10\n0.0000\n20\n0.0000\
             \n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n1\
             \n0\nLTYPE\n2\nCONTINUOUS\n70\n64\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\
             \n0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n1\
             \n0\nLAYER\n2\nCUT\n70\n0\n62\n1\n6\nCONTINUOUS\n0\nENDTAB\n0\nENDSEC\
             \n0\nSECTION\n2\nENTITIES\
             \n0\nLINE\n8\nCUT\n62\n1\n10\n0.0000\n20\n0.0000\n30\n0.0000\
             \n11\n10.0000\n21\n0.0000\n31\n0.0000\n0\nENDSEC\n0\nEOF\n"
        );
    }

    #[test]
    fn unmapped_layers_are_named_by_id_and_left_out_of_the_table() {
        let mut segments = square();
        segments[1].layer = 7;
        segments[2].pen = 0;
        let text = write_result(&segments, 4, &[(1, "A".into()), (1, "B".into())]);
        // two layers counted, only the mapped one listed; the later mapping for an id wins
        assert!(
            text.contains("LAYER\n70\n2\n0\nLAYER\n2\nB\n70\n0\n62\n1\n6\nCONTINUOUS\n0\nENDTAB")
        );
        assert!(text.contains("0\nLINE\n8\n7\n62\n1\n"));
        assert_eq!(text.matches("0\nLINE\n8\nB\n62\n1\n").count(), 3);
    }

    #[test]
    fn an_empty_result_still_has_its_sections() {
        let text = write_result(&[], 4, &[]);
        // the extents keep their starting values: the smallest positive real and the largest
        assert!(text.contains("$EXTMAX\n10\n0.0000\n20\n0.0000\n"));
        assert!(text.contains(&format!("$EXTMIN\n10\n{}\n", fixed4(f64::MAX))));
        assert!(text.contains(
            "LAYER\n70\n0\n0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nENDSEC\n0\nEOF\n"
        ));
    }

    #[test]
    fn output_units_follow_the_unit_system() {
        assert_eq!(dxf_units(UnitSystem::Custom), 4);
        assert_eq!(dxf_units(UnitSystem::MillimeterGram), 4);
        assert_eq!(dxf_units(UnitSystem::CentimeterGram), 5);
        assert_eq!(dxf_units(UnitSystem::MeterKilogram), 6);
        assert_eq!(dxf_units(UnitSystem::InchOunce), 1);
        assert_eq!(dxf_units(UnitSystem::FootPound), 2);
        let text = write_result(&square(), 5, &[]);
        assert!(text.contains("$EXTMAX\n10\n1.0000\n20\n0.5500\n"), "{text}");
        assert_eq!(units_factor(8), units_factor(9));
        assert_eq!(units_factor(21), 1.0);
    }

    #[test]
    fn a_file_is_replaced_in_place_and_empty_data_is_refused() {
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.dxf");
        fs::write(&path, "an older and longer file").unwrap();
        write(&path, "new").unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), "new");
        assert!(write(&path, "").is_err());
        assert_eq!(fs::read_to_string(&path).unwrap(), "new");
        fs::remove_dir_all(dir).unwrap();
    }
}

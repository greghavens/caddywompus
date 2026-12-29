//! Nest sheet export from the outlines stored at generation time.
//!
//! Each sheet is written as the nest DXF writer writes a result: an R12 (`AC1009`) file built
//! as text with LF line endings, group codes without padding and every real in fixed notation
//! with four decimals. The header holds the output units and the extents of the segments;
//! the tables hold the continuous line type and one layer for each mapped result layer; the
//! entities are the result's segments. A stored outline is a closed polygon, so each of its
//! edges is a line segment on result layer 1 with pen 1 (a segment without a pen is given
//! pen 1). Lengths are stored in millimetres and written in the output units, which follow
//! the document's unit system. The writer uses the export options only for their layer map.
use super::{
    dxf::{NestDxfExportOptions, layer_name, sheet_file_names},
    model::{ResultSheet, StudyRecord},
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

/// A segment of a result: a line between two points (millimetres) on a result layer.
struct Segment {
    start: [f64; 3],
    end: [f64; 3],
    layer: i16,
    pen: i16,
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
        let _ = write!(out, "0\nLINE\n8\n{name}\n62\n{pen}\n");
        for (code, v) in [
            (10, s.start[0]),
            (20, s.start[1]),
            (30, s.start[2]),
            (11, s.end[0]),
            (21, s.end[1]),
            (31, s.end[2]),
        ] {
            let _ = write!(out, "{code}\n{}\n", f(v));
        }
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    out
}

fn convert(sheet: &ResultSheet, units: i32, layer_map: &[(i32, String)]) -> Result<String, String> {
    let outlines: Vec<Vec<[f64; 2]>> =
        serde_json::from_str(&sheet.result_file).map_err(|e| e.to_string())?;
    let mut segments = Vec::new();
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
                layer: 1,
                pen: 1,
            })
            .collect()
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

//! The host side of Insert DXF: translate the file to per-layer sketches and push them
//! into the engine's DXF loader as records.
//!
//! The file goes through the workspace's DXF translator with the units the engine
//! offers (inch, mm, cm, mil, micron), millimetres as the fallback and text exploded
//! into fragments. Its geometry is then in centimetres. One layer per sketch, in file
//! order: line segments, circular arcs, elliptical arcs and NURBS curves are sent,
//! other curve kinds are passed over, then the sketch's text fragments. Curves are sent
//! in the translator's order; the engine sorts each layer itself, so the order the
//! host uses does not reach the drawing.

use cw_translators::formats::fst::{self, Fst, FstCurve, FstText};

use super::records::{DxfRecord, Nurbs2, TextFragment, ellipse_angle, header_unit_code};

/// The `$INSUNITS` codes the engine offers for a DXF file.
pub const SUPPORTED_UNITS: [i32; 5] = [1, 4, 5, 9, 13];
/// The unit a file in an unsupported unit is read in (millimetre).
pub const FALLBACK_UNIT: i32 = 4;

/// Translates a DXF file into the loader record stream; `None` when the file cannot be
/// read.
#[must_use]
pub fn load_dxf(bytes: &[u8]) -> Option<Vec<DxfRecord>> {
    let fst = fst::translate(bytes, &SUPPORTED_UNITS, FALLBACK_UNIT, true).ok()?;
    Some(records_of(&fst))
}

/// The record stream of a translated file.
#[must_use]
pub fn records_of(fst: &Fst) -> Vec<DxfRecord> {
    let mut out = vec![DxfRecord::Header {
        unit: header_unit_code(fst.flags),
    }];
    for sketch in &fst.sketches {
        let mut transform = [0.0; 16];
        for (r, row) in sketch.transform.m.iter().enumerate() {
            transform[r * 4..r * 4 + 4].copy_from_slice(row);
        }
        out.push(DxfRecord::BeginLayer {
            name: sketch.name.clone(),
            transform,
        });
        out.extend(sketch.curves.iter().map(|(c, _)| curve_record(c)));
        out.extend(
            sketch
                .texts
                .iter()
                .map(|t| DxfRecord::MTextFragment(fragment(t))),
        );
        out.push(DxfRecord::EndLayer);
    }
    out
}

fn curve_record(c: &FstCurve) -> DxfRecord {
    match c {
        FstCurve::Line { start, end } => DxfRecord::LineSeg {
            start: [start.x, start.y],
            end: [end.x, end.y],
        },
        FstCurve::Arc {
            center,
            normal,
            reference,
            radius,
            start,
            end,
        } => DxfRecord::CircArc {
            center: [center.x, center.y],
            reference: [reference.x, reference.y],
            radius: *radius,
            start: *start,
            end: *end,
            clockwise: normal.z < 0.0,
        },
        FstCurve::EllipticalArc {
            center,
            major_axis,
            minor_axis,
            major_radius,
            minor_radius,
            start,
            end,
        } => {
            let ratio = minor_radius / major_radius;
            DxfRecord::EllipArc {
                center: [center.x, center.y],
                major_axis: [major_axis.x, major_axis.y],
                minor_axis: [minor_axis.x, minor_axis.y],
                major_radius: *major_radius,
                minor_radius: *minor_radius,
                start: ellipse_angle(ratio, *start),
                end: ellipse_angle(ratio, *end),
            }
        }
        FstCurve::Nurbs {
            degree,
            knots,
            weights,
            control_points,
        } => DxfRecord::NurbsCurve(Nurbs2 {
            degree: *degree,
            rational: !weights.is_empty(),
            periodic: false,
            knots: knots.clone(),
            control_points: control_points.iter().map(|p| [p.x, p.y]).collect(),
            weights: weights.clone(),
        }),
    }
}

fn fragment(t: &FstText) -> TextFragment {
    TextFragment {
        location: [t.position.x, t.position.y],
        direction: [t.direction.x, t.direction.y],
        text: t.text.clone(),
        font: t.font.clone(),
        big_font: t.big_font.clone(),
        cap_height: t.cap_height,
        width_factor: t.width_factor,
        oblique: t.oblique,
        tracking: t.tracking,
        stack_top: t.stack_top,
        stack_bottom: t.stack_bottom,
        underline: t.underline,
        overline: t.overline,
        strikethrough: t.strikethrough,
        font_name: t.font_name.clone(),
        bold: t.bold,
        italic: t.italic,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dxf(header_units: i32, entities: &str) -> Vec<u8> {
        format!(
            "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n{header_units}\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n"
        )
        .into_bytes()
    }

    #[test]
    fn a_line_and_an_arc_in_inches() {
        let e = "0\nLINE\n8\nOUTLINE\n10\n0\n20\n0\n30\n0\n11\n1\n21\n0\n31\n0\n\
                 0\nARC\n8\nOUTLINE\n10\n0\n20\n0\n30\n0\n40\n1\n50\n0\n51\n90\n";
        let recs = load_dxf(&dxf(1, e)).unwrap();
        assert_eq!(recs[0], DxfRecord::Header { unit: 1 });
        assert!(matches!(&recs[1], DxfRecord::BeginLayer { name, .. } if name == "OUTLINE"));
        assert_eq!(recs.last(), Some(&DxfRecord::EndLayer));
        let line = recs
            .iter()
            .find_map(|r| match r {
                DxfRecord::LineSeg { start, end } => Some((*start, *end)),
                _ => None,
            })
            .unwrap();
        assert_eq!(line.0, [0.0, 0.0]);
        assert!((line.1[0] - 2.54).abs() < 1e-12);
        let arc = recs
            .iter()
            .find(|r| matches!(r, DxfRecord::CircArc { .. }))
            .unwrap();
        if let DxfRecord::CircArc {
            radius, clockwise, ..
        } = arc
        {
            assert!((radius - 2.54).abs() < 1e-12);
            assert!(!clockwise);
        }
    }

    #[test]
    fn units_outside_the_set_and_no_units() {
        let e = "0\nLINE\n8\nA\n10\n0\n20\n0\n30\n0\n11\n1\n21\n0\n31\n0\n";
        assert_eq!(
            load_dxf(&dxf(0, e)).unwrap()[0],
            DxfRecord::Header { unit: 0 }
        );
        assert_eq!(
            load_dxf(&dxf(6, e)).unwrap()[0],
            DxfRecord::Header { unit: 0xFF }
        );
    }
}

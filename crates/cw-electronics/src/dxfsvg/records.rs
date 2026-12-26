//! The record streams the host pushes into the engine's DXF and SVG loaders.
//!
//! Both streams are flat: a header, then layers opened and closed by `BeginLayer` and
//! `EndLayer`, with geometry records in between. Coordinates are 2-D (the host drops z)
//! and lengths are centimetres for DXF (the translator scales the file to centimetres)
//! and SVG user units for SVG.

/// One record of the DXF loader stream.
#[derive(Clone, Debug, PartialEq)]
pub enum DxfRecord {
    /// The unit the file declares: 0 when it declares none, 0xFF when the unit is not
    /// one the engine offers, else 1 (inch), 2 (foot), 4 (mm), 5 (cm), 6 (m), 9 (mil)
    /// or 13 (micron).
    Header {
        /// Declared insertion unit code.
        unit: u8,
    },
    /// Opens a layer: its name and its 4×4 transform, row-major. The engine keeps the
    /// transform but does not apply it.
    BeginLayer {
        /// Source layer name.
        name: String,
        /// Row-major layer transform.
        transform: [f64; 16],
    },
    /// Closes the layer opened last.
    EndLayer,
    /// A line segment.
    LineSeg {
        /// Start point.
        start: [f64; 2],
        /// End point.
        end: [f64; 2],
    },
    /// A circular arc: angles are measured from `reference` in the arc's own sense,
    /// counter-clockwise unless `clockwise`.
    CircArc {
        /// Arc centre.
        center: [f64; 2],
        /// Unit direction at zero angle.
        reference: [f64; 2],
        /// Circle radius.
        radius: f64,
        /// Start angle in radians.
        start: f64,
        /// End angle in radians.
        end: f64,
        /// Measure angles clockwise.
        clockwise: bool,
    },
    /// An elliptical arc with start and end angles (see [`ellipse_angle`]).
    EllipArc {
        /// Arc centre.
        center: [f64; 2],
        /// Unit major direction.
        major_axis: [f64; 2],
        /// Unit minor direction.
        minor_axis: [f64; 2],
        /// Semi-major length.
        major_radius: f64,
        /// Semi-minor length.
        minor_radius: f64,
        /// Start angle in radians.
        start: f64,
        /// End angle in radians.
        end: f64,
    },
    /// A NURBS curve; `weights` is empty when it is not rational.
    NurbsCurve(Nurbs2),
    /// One fragment of exploded text.
    MTextFragment(TextFragment),
}

/// A planar NURBS curve as the loaders receive it.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs2 {
    /// Polynomial degree.
    pub degree: u32,
    /// Whether control points carry weights.
    pub rational: bool,
    /// Whether the spline wraps.
    pub periodic: bool,
    /// Full knot sequence.
    pub knots: Vec<f64>,
    /// Planar control polygon.
    pub control_points: Vec<[f64; 2]>,
    /// Weights in control point order.
    pub weights: Vec<f64>,
}

/// One text fragment, in the field order the engine keeps it.
#[derive(Clone, Debug, PartialEq)]
pub struct TextFragment {
    /// Baseline start.
    pub location: [f64; 2],
    /// Baseline direction.
    pub direction: [f64; 2],
    /// Fragment contents.
    pub text: String,
    /// Font file.
    pub font: String,
    /// Large character font file.
    pub big_font: String,
    /// Capital letter height.
    pub cap_height: f64,
    /// Horizontal stretch.
    pub width_factor: f64,
    /// Slant angle.
    pub oblique: f64,
    /// Letter spacing factor.
    pub tracking: f64,
    /// Upper part of a stack.
    pub stack_top: bool,
    /// Lower part of a stack.
    pub stack_bottom: bool,
    /// Draw a line below the text.
    pub underline: bool,
    /// Draw a line above the text.
    pub overline: bool,
    /// Strike through the text.
    pub strikethrough: bool,
    /// Typeface name.
    pub font_name: String,
    /// Use a bold face.
    pub bold: bool,
    /// Use an italic face.
    pub italic: bool,
}

/// One record of the SVG loader stream.
#[derive(Clone, Debug, PartialEq)]
pub enum SvgRecord {
    /// The file path and the drawing's bounding box (minimum corner, width, height;
    /// width and height −1 when the file gave no proper box).
    Header {
        /// Source file name.
        path: String,
        /// Lower corner of the bounds.
        min: [f64; 2],
        /// Horizontal extent.
        width: f64,
        /// Vertical extent.
        height: f64,
    },
    /// Opens a layer (the host opens one, named `0`, with a y mirror).
    BeginLayer {
        /// Source layer name.
        name: String,
        /// Row-major layer transform.
        transform: [f64; 16],
    },
    /// Closes a layer (the host sends one per node).
    EndLayer,
    /// The style the following stroke records carry: two specification strings and
    /// the stroke width.
    SetStyle {
        /// Stroke paint.
        first: String,
        /// Fill paint.
        second: String,
        /// Stroke width.
        width: f64,
    },
    /// Line segment.
    LineSeg {
        /// Start point.
        start: [f64; 2],
        /// End point.
        end: [f64; 2],
    },
    /// Circular arc.
    CircArc {
        /// Arc centre.
        center: [f64; 2],
        /// Unit direction at zero angle.
        reference: [f64; 2],
        /// Circle radius.
        radius: f64,
        /// Start angle in radians.
        start: f64,
        /// End angle in radians.
        end: f64,
        /// Measure angles clockwise.
        clockwise: bool,
    },
    /// Elliptic arc.
    EllipArc {
        /// Arc centre.
        center: [f64; 2],
        /// Unit major direction.
        major_axis: [f64; 2],
        /// Unit minor direction.
        minor_axis: [f64; 2],
        /// Semi-major length.
        major_radius: f64,
        /// Semi-minor length.
        minor_radius: f64,
        /// Start angle in radians.
        start: f64,
        /// End angle in radians.
        end: f64,
    },
    /// Spline stroke.
    NurbsCurve(Nurbs2),
    /// A filled outline (`solid` is always set by the host).
    PolyShapePoints {
        /// Planar vertices in drawing order.
        points: Vec<[f64; 2]>,
        /// Fill the shape.
        solid: bool,
    },
    /// A set of filled triangles, three points each.
    TriangleShapePoints {
        /// Planar vertices in drawing order.
        points: Vec<[f64; 2]>,
        /// Fill the shape.
        solid: bool,
    },
}

/// The header unit code of a DXF translator flags word: 0 when the file declares no
/// unit (bit 0x2 clear), 0xFF when its unit is not in the supported set (bit 0x4
/// clear), else the first unit bit set in the order inch, foot, mm, cm, m, mil,
/// micron, and 0xFF when none is.
#[must_use]
pub fn header_unit_code(flags: u64) -> u8 {
    if flags & 0x2 == 0 {
        return 0;
    }
    if flags & 0x4 == 0 {
        return 0xFF;
    }
    const ORDER: [(u64, u8); 7] = [
        (0x8, 1),
        (0x10, 2),
        (0x20, 4),
        (0x40, 5),
        (0x80, 6),
        (0x100, 9),
        (0x200, 13),
    ];
    ORDER
        .iter()
        .find(|(bit, _)| flags & bit != 0)
        .map_or(0xFF, |&(_, code)| code)
}

/// The angle the host sends for an elliptical-arc parameter `theta`:
/// atan2(sin θ, r·cos θ) with `ratio` r = minor / major radius, moved by whole turns
/// into [θ − π, θ + π] (a value exactly on either bound is kept).
#[must_use]
pub fn ellipse_angle(ratio: f64, theta: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let mut a = theta.sin().atan2(ratio * theta.cos());
    while theta + PI < a {
        a -= TAU;
    }
    while a < theta - PI {
        a += TAU;
    }
    a
}

/// The 4×4 identity, row-major.
pub const IDENTITY: [f64; 16] = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

/// The y-mirror transform of the SVG layer: x kept, y negated, z kept.
pub const Y_MIRROR: [f64; 16] = [
    1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_unit_follows_the_flag_bits() {
        assert_eq!(header_unit_code(0), 0);
        assert_eq!(header_unit_code(0x1 | 0x20), 0);
        assert_eq!(header_unit_code(0x2 | 0x20), 0xFF);
        assert_eq!(header_unit_code(0x6 | 0x8), 1);
        assert_eq!(header_unit_code(0x6 | 0x20 | 0x8), 1);
        assert_eq!(header_unit_code(0x6 | 0x20), 4);
        assert_eq!(header_unit_code(0x6 | 0x40), 5);
        assert_eq!(header_unit_code(0x6 | 0x100), 9);
        assert_eq!(header_unit_code(0x6 | 0x200), 13);
        assert_eq!(header_unit_code(0x6 | 0x800), 0xFF);
    }

    #[test]
    fn ellipse_angle_matches_the_circle_and_stays_in_range() {
        use std::f64::consts::PI;
        for t in [-3.0, -1.0, 0.0, 0.5, 2.0, 7.0] {
            let a = ellipse_angle(1.0, t);
            assert!((a.sin() - t.sin()).abs() < 1e-12 && (a.cos() - t.cos()).abs() < 1e-12);
            assert!(a >= t - PI && a <= t + PI);
        }
        let a = ellipse_angle(0.5, PI / 4.0);
        assert!((a - 1.0_f64.atan2(0.5)).abs() < 1e-12);
        let a = ellipse_angle(0.5, 4.0 * PI + 0.1);
        assert!((a - (4.0 * PI + 0.1_f64.sin().atan2(0.5 * 0.1_f64.cos()))).abs() < 1e-9);
    }
}

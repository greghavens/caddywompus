//! The Copper Width check: which objects it measures and how.
//!
//! A rule's minimum is its main value (0 when unset). Only four kinds of object
//! are measured; every other object (pads, vias, circles, polygons, pours, holes)
//! passes:
//!
//! - **Wire.** A straight wire fails when its width plus one is below the minimum.
//!   A curved wire with round end caps is measured the same way. A curved wire
//!   with any other end cap is measured across its band: with `h` half its width
//!   (toward zero) and `r` its radius, the band runs from `max(0, r - h)` to
//!   `r + h`; when it sweeps less than half a turn, the chord across its outer
//!   edge, `2 (r + h) sin(sweep / 2)`, is used instead when that is smaller. It
//!   fails when that measure plus one is below the minimum.
//! - **SMD.** An SMD with both sides non-zero fails when either side plus one is
//!   below the minimum.
//! - **Rectangle.** Fails unless both its width and its height reach the minimum.
//! - **Text.** A text with no characters passes. A vector-font text fails when its
//!   stroke, `ratio * size / 100` truncated, is below the minimum; it is measured
//!   that way when the design's text mode forces vector fonts, or when its font
//!   is the vector font. A text in another font is measured from its drawn
//!   outline only when the rule applies to TrueType text too; otherwise it passes.

use crate::outline::{WireShape, arc_centre, polar_angle};
use std::f64::consts::{PI, TAU};

/// An object as the Copper Width check measures it.
#[derive(Clone, Debug, PartialEq)]
pub enum WidthObject {
    /// A wire, straight or curved.
    Wire(WireShape),
    /// An SMD's two sides.
    Smd {
        /// Width.
        dx: i32,
        /// Height.
        dy: i32,
    },
    /// A rectangle by two corners.
    Rectangle {
        /// First corner.
        a: (i32, i32),
        /// Second corner.
        b: (i32, i32),
    },
    /// A text.
    Text {
        /// Whether it has characters.
        empty: bool,
        /// Its size.
        size: i32,
        /// Its stroke ratio in percent.
        ratio: u8,
        /// Whether its font is the vector font (after the drawing's always-vector
        /// setting is applied).
        vector_font: bool,
    },
    /// Anything the check does not measure.
    Other,
}

/// What the check makes of an object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WidthVerdict {
    /// Wide enough, or not measured.
    Pass,
    /// Too narrow.
    Fail,
    /// A text in another font, to be measured from its drawn outline.
    MeasureOutline,
}

/// A curved wire's start and end angles and radius as the original takes them:
/// the angles of its ends round its centre, the end angle advanced a full turn
/// when it equals the start, the two swapped for a clockwise curve, and the end
/// advanced a full turn when it is then below the start. The radius is half the
/// chord over the sine of half the curve.
#[must_use]
pub fn arc_angles(w: &WireShape) -> (f64, f64, f64) {
    let (cx, cy) = arc_centre(w);
    let ((x1, y1), (x2, y2)) = (w.start, w.end);
    let mut a = polar_angle(f64::from(x1) - cx, f64::from(y1) - cy);
    let mut b = polar_angle(f64::from(x2) - cx, f64::from(y2) - cy);
    if a == b {
        b += TAU;
    }
    if w.curve < 0 {
        std::mem::swap(&mut a, &mut b);
    }
    if b < a {
        b += TAU;
    }
    let dx = f64::from(x2.wrapping_sub(x1));
    let dy = f64::from(y2.wrapping_sub(y1));
    let d = (dx * dx + dy * dy).sqrt();
    let half = (f64::from(w.curve) * 1.745_329_251_994_329_5e-8 * 0.5).abs();
    (a, b, d * 0.5 / half.sin())
}

/// The width a curved wire with non-round caps is measured by.
#[must_use]
pub fn arc_measure(w: &WireShape) -> f64 {
    let (a, b, r) = arc_angles(w);
    let h = f64::from(w.width / 2);
    let outer = h + r;
    let inner = (r - h).max(0.0);
    let band = outer - inner;
    if b - a < PI {
        let chord = ((b - a) * 0.5).sin() * (outer + outer);
        if chord < band { chord } else { band }
    } else {
        band
    }
}

/// The Copper Width verdict on an object against a minimum; `truetype` is whether
/// the rule applies to TrueType text too.
#[must_use]
pub fn copper_width(min: i32, obj: &WidthObject, truetype: bool) -> WidthVerdict {
    let fail = |b: bool| {
        if b {
            WidthVerdict::Fail
        } else {
            WidthVerdict::Pass
        }
    };
    match obj {
        WidthObject::Wire(w) => {
            if w.curve == 0 || w.styles.end_cap == 1 {
                fail(w.width.wrapping_add(1) < min)
            } else {
                fail(arc_measure(w) + 1.0 < f64::from(min))
            }
        }
        WidthObject::Smd { dx, dy } => {
            fail(*dx != 0 && *dy != 0 && (dx.wrapping_add(1) < min || dy.wrapping_add(1) < min))
        }
        WidthObject::Rectangle { a, b } => {
            let w = b.0.wrapping_sub(a.0).wrapping_abs();
            let h = b.1.wrapping_sub(a.1).wrapping_abs();
            fail(!(min <= w && min <= h))
        }
        WidthObject::Text {
            empty,
            size,
            ratio,
            vector_font,
        } => {
            if *empty {
                WidthVerdict::Pass
            } else if *vector_font {
                #[allow(clippy::cast_possible_truncation)]
                let stroke = (f64::from(*ratio) * f64::from(*size) / 100.0) as i32;
                fail(stroke < min)
            } else if truetype {
                WidthVerdict::MeasureOutline
            } else {
                WidthVerdict::Pass
            }
        }
        WidthObject::Other => WidthVerdict::Pass,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::outline::CapStyles;

    fn wire(start: (i32, i32), end: (i32, i32), width: i32, curve: i32, cap: i32) -> WireShape {
        WireShape {
            start,
            end,
            width,
            curve,
            styles: CapStyles {
                end_cap: cap,
                ..CapStyles::default()
            },
        }
    }

    #[test]
    fn straight_wires_have_one_unit_of_slack() {
        let w = WidthObject::Wire(wire((0, 0), (1000, 0), 99, 0, 0));
        assert_eq!(copper_width(100, &w, false), WidthVerdict::Pass);
        let w = WidthObject::Wire(wire((0, 0), (1000, 0), 98, 0, 0));
        assert_eq!(copper_width(100, &w, false), WidthVerdict::Fail);
    }

    #[test]
    fn round_capped_arcs_are_measured_by_width() {
        let w = WidthObject::Wire(wire((1000, 0), (0, 1000), 98, 90_000_000, 1));
        assert_eq!(copper_width(100, &w, false), WidthVerdict::Fail);
        let w = WidthObject::Wire(wire((1000, 0), (0, 1000), 99, 90_000_000, 1));
        assert_eq!(copper_width(100, &w, false), WidthVerdict::Pass);
    }

    #[test]
    fn flat_capped_arcs_are_measured_across_the_band_or_the_chord() {
        // A quarter arc of radius 1000 and width 400: band 400, chord
        // 2 * 1200 * sin(pi/4) ~ 1697, so the band decides.
        let w = wire((1000, 0), (0, 1000), 400, 90_000_000, 0);
        let (a, b, r) = arc_angles(&w);
        assert!((r - 1000.0).abs() < 1e-6);
        assert!((b - a - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!((arc_measure(&w) - 400.0).abs() < 1e-6);
        assert_eq!(
            copper_width(400, &WidthObject::Wire(w), false),
            WidthVerdict::Pass
        );
        assert_eq!(
            copper_width(402, &WidthObject::Wire(w), false),
            WidthVerdict::Fail
        );
        // Width 4000 on radius 1000: inner edge clamps at 0, band 3000; a tiny
        // sweep makes the chord smaller.
        let w = wire((1000, 0), (999, 44), 4000, 5_000_000, 0);
        let m = arc_measure(&w);
        let (a, b, r) = arc_angles(&w);
        let chord = ((b - a) * 0.5).sin() * 2.0 * (2000.0 + r);
        assert!((m - chord).abs() < 1e-9);
        assert!(m < 3000.0);
    }

    #[test]
    fn a_clockwise_arc_swaps_its_angles() {
        let w = wire((0, 1000), (1000, 0), 10, -90_000_000, 0);
        let (a, b, _) = arc_angles(&w);
        assert!(a < b);
        assert!((b - a - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn smds_need_both_sides_set() {
        let s = |dx, dy| WidthObject::Smd { dx, dy };
        assert_eq!(copper_width(100, &s(0, 10), false), WidthVerdict::Pass);
        assert_eq!(copper_width(100, &s(98, 500), false), WidthVerdict::Fail);
        assert_eq!(copper_width(100, &s(500, 99), false), WidthVerdict::Pass);
    }

    #[test]
    fn rectangles_need_both_sides_at_the_minimum() {
        let r = |a, b| WidthObject::Rectangle { a, b };
        assert_eq!(
            copper_width(100, &r((0, 0), (100, -100)), false),
            WidthVerdict::Pass
        );
        assert_eq!(
            copper_width(100, &r((0, 0), (99, 500)), false),
            WidthVerdict::Fail
        );
    }

    #[test]
    fn texts_are_measured_by_stroke_or_left_to_their_outline() {
        let t = |empty, ratio, vector_font| WidthObject::Text {
            empty,
            size: 1000,
            ratio,
            vector_font,
        };
        // 8 % of 1000 = 80.
        assert_eq!(
            copper_width(80, &t(false, 8, true), false),
            WidthVerdict::Pass
        );
        assert_eq!(
            copper_width(81, &t(false, 8, true), false),
            WidthVerdict::Fail
        );
        assert_eq!(
            copper_width(81, &t(true, 8, true), false),
            WidthVerdict::Pass
        );
        assert_eq!(
            copper_width(81, &t(false, 8, false), false),
            WidthVerdict::Pass
        );
        assert_eq!(
            copper_width(81, &t(false, 8, false), true),
            WidthVerdict::MeasureOutline
        );
    }

    #[test]
    fn other_objects_pass() {
        assert_eq!(
            copper_width(i32::MAX, &WidthObject::Other, true),
            WidthVerdict::Pass
        );
    }
}

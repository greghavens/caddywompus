//! How a drawing sheet's NURBS curves are sampled for display, as the reference drawing
//! viewer samples them: to a deviation that follows the zoom.
//!
//! **Deviation.** The viewer asks for the curve deviation at a point: the size of a device
//! pixel there in sheet units, times one half, times the configured curve deviation (see
//! [`tessellation_deviation`]; 10 when the profile holds no setting), times 100 over the
//! viewport's circle zoom percent (1000 in the drawing template, so a tenth). The result is
//! held between ten-thousandth of the curve's size and its size (a deviation no smaller than
//! 1e-50), the curve's size being the diagonal of its extents.
//!
//! **Size.** The extents are the curve's orthogonal box ([`ortho_bound_block`]); their
//! diagonal is the distance between its corners. When the extents' device rectangle is only
//! partly inside the viewport, the size is scaled by three quarters of the visible share of
//! the rectangle's width plus height (whole pixels), but by no less than a tenth.
//!
//! **Sampling.** The curve is sampled over its whole domain to that deviation through its
//! own sample cache ([`SampleCache`]), which answers again when asked for up to a hundred
//! times its own deviation.

use cw_geom::bound_block::ortho_bound_block;
use cw_geom::span_eval::{Curve, Evaluator, Sample, SampleCache};

use crate::geometry2d::PlaneNurbs;

/// The curve deviation the viewer is configured with when its graphics profile holds no
/// curve tessellation setting: the setting at 0 percent, exactly 10.
pub const CONFIGURED_DEVIATION: f64 = 10.0;

/// The stored curve tessellation setting the viewer reads when its graphics profile has no
/// such value: the profile's own default for a missing unsigned value, all ones.
pub const MISSING_TESSELLATION_SETTING: u32 = u32::MAX;

/// The curve deviation the viewer configures from a stored tessellation setting `stored`
/// (a percent, 0 the coarsest and 100 the finest): `(100 - p) * 0.01 * 9.75 + 0.25`, the
/// stored value taken as a signed 32-bit percent `p` and the subtraction wrapping. A
/// setting outside 0..=100 is reported as invalid but used all the same.
#[must_use]
pub fn tessellation_deviation(stored: u32) -> f64 {
    #[allow(clippy::cast_possible_wrap)]
    let percent = stored as i32;
    f64::from(100_i32.wrapping_sub(percent)) * 0.01 * 9.75 + 0.25
}

/// The circle zoom percent of the drawing template's viewports.
pub const CIRCLE_ZOOM_PERCENT: f64 = 1000.0;

/// The knot tolerance the geometry library compares knots with by default.
const DEFAULT_KNOT_TOLERANCE: f64 = 1e-9;

/// A device rectangle in whole pixels: lowest x, lowest y, highest x, highest y.
pub type PixelRect = [i32; 4];

/// The curve as the geometry library keeps it: its control points multiplied by their
/// weights when rational, a periodic curve in its compact form.
#[must_use]
pub fn library_curve(n: &PlaneNurbs) -> Curve {
    library_curve_in(n, 1.0)
}

/// The curve as the geometry library keeps it in units `k` times the sheet's (a file's
/// units): each control point scaled, its height added (see
/// [`SplineHeights`](crate::geometry2d::SplineHeights)), then multiplied by its weight when
/// rational. A periodic curve saved by an earlier build in the ordinary layout is that
/// ordinary curve.
#[must_use]
pub fn library_curve_in(n: &PlaneNurbs, k: f64) -> Curve {
    let rational = !n.weights.is_empty() && n.weights.len() == n.control_points.len();
    let heights = n
        .entity
        .as_ref()
        .and_then(|e| e.heights.as_ref())
        .filter(|h| h.control.len() == n.control_points.len());
    let stored = n
        .control_points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let z = heights.map_or(0.0, |h| h.control[i]);
            let q = [p.x * k, p.y * k, z * k];
            if rational {
                let w = n.weights[i];
                [q[0] * w, q[1] * w, q[2] * w]
            } else {
                q
            }
        })
        .collect();
    Curve {
        degree: n.degree,
        knots: n.knots.clone(),
        knot_tolerance: n
            .entity
            .as_ref()
            .map_or(DEFAULT_KNOT_TOLERANCE, |e| e.knot_tolerance),
        stored,
        weights: if rational {
            n.weights.clone()
        } else {
            Vec::new()
        },
        rational,
        periodic: n.periodic && n.is_compact(),
    }
}

/// A device coordinate as the viewer keeps one in a rectangle: truncated toward zero and
/// held between -2^26 and 2^26 - 1.
fn whole_pixel(v: f64) -> i32 {
    if v < -67_108_864.0 {
        -0x400_0000
    } else if v > 67_108_863.0 {
        0x3ff_ffff
    } else {
        v as i32
    }
}

/// A map from sheet points to device pixels: each row gives one device coordinate as the
/// sheet point's x, y and z times its first three entries, plus its fourth.
pub type DeviceMap = [[f64; 4]; 2];

/// The device rectangle of the box from `lo` to `hi`, as the viewer transforms one: along each
/// device axis the smaller (and the larger) of each coordinate's products, z's added to y's,
/// then x's, then the translation.
fn device_rect(map: &DeviceMap, lo: [f64; 3], hi: [f64; 3]) -> PixelRect {
    let mut r = [0; 4];
    for (i, row) in map.iter().enumerate() {
        let (mut small, mut large) = ([0.0; 3], [0.0; 3]);
        for j in 0..3 {
            let (a, b) = (lo[j] * row[j], hi[j] * row[j]);
            (small[j], large[j]) = if a <= b { (a, b) } else { (b, a) };
        }
        r[i] = whole_pixel(small[2] + small[1] + small[0] + row[3]);
        r[i + 2] = whole_pixel(large[2] + large[1] + large[0] + row[3]);
    }
    r
}

/// The curve's size: the diagonal of its extents, scaled when their device rectangle under
/// `map` is only partly inside `viewport`.
#[must_use]
pub fn size(curve: &Curve, map: &DeviceMap, viewport: PixelRect) -> f64 {
    let (lo, hi) = ortho_bound_block(curve);
    let d = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    let diagonal = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt();
    let full = device_rect(map, lo, hi);
    let span = |r: PixelRect| (r[3].wrapping_sub(r[1])).wrapping_add(r[2].wrapping_sub(r[0]));
    let whole = span(full);
    if whole == 0 {
        return diagonal;
    }
    let shown = [
        full[0].max(viewport[0]),
        full[1].max(viewport[1]),
        full[2].min(viewport[2]),
        full[3].min(viewport[3]),
    ];
    if shown[2] < shown[0] || shown[3] < shown[1] || shown == full {
        return diagonal;
    }
    let ratio = f64::from(span(shown).wrapping_mul(3)) / f64::from(whole.wrapping_mul(4));
    if 0.1 > ratio {
        0.1 * diagonal
    } else {
        ratio * diagonal
    }
}

/// The size of a device pixel in sheet units under `map`, as the viewer measures it: one
/// over the mean of the map's x and y scales (times the mean length of the sheet axes,
/// which is 1).
#[must_use]
pub fn pixel_size(map: &DeviceMap) -> f64 {
    let scale = (map[0][0].abs() + map[1][1].abs()) * 0.5;
    1.0 / scale.abs()
}

/// The deviation a curve of `size` is sampled to where a device pixel measures `pixel`
/// sheet units, for a viewer configured with the curve deviation `configured` (see
/// [`tessellation_deviation`]).
#[must_use]
pub fn deviation(pixel: f64, size: f64, configured: f64) -> f64 {
    let mut d = pixel * 0.5 * configured;
    d *= 100.0 / CIRCLE_ZOOM_PERCENT;
    let (floor, ceiling) = if size > 0.0 {
        ((1e-4 * size).max(1e-50), size)
    } else {
        (1e-50, 0.0)
    };
    if floor <= d {
        if size > 0.0 && ceiling < d {
            d = ceiling;
        }
        d
    } else {
        floor
    }
}

/// A curve shown on a sheet, with the sampling the viewer keeps for it.
#[derive(Clone, Debug)]
pub struct DisplayedCurve {
    curve: Curve,
    cache: SampleCache,
}

impl DisplayedCurve {
    /// The curve of a sheet NURBS curve.
    #[must_use]
    pub fn new(n: &PlaneNurbs) -> Self {
        Self {
            curve: library_curve(n),
            cache: SampleCache::default(),
        }
    }

    /// The sampling kept for the curve (none before it is first sampled).
    #[must_use]
    pub fn kept(&self) -> &[Sample] {
        self.cache.kept()
    }

    /// The curve as the geometry library keeps it.
    #[must_use]
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The curve's points for a view that maps sheet points to device pixels by `map` and
    /// shows the device rectangle `viewport`, in a viewer configured with the curve
    /// deviation `configured` (see [`tessellation_deviation`]).
    pub fn samples(&mut self, map: &DeviceMap, viewport: PixelRect, configured: f64) -> &[Sample] {
        let tolerance = deviation(
            pixel_size(map),
            size(&self.curve, map, viewport),
            configured,
        );
        let ev = Evaluator::new(&self.curve);
        let (a, b) = (ev.start_param(), ev.end_param());
        self.cache.sample(&self.curve, a, b, tolerance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry2d::SplineEntityData;
    use cw_math::Point2;

    /// A map of `scale` device pixels per sheet unit, y down, the origin at `(ox, oy)`.
    fn map(scale: f64, ox: f64, oy: f64) -> DeviceMap {
        [[scale, 0.0, 0.0, ox], [0.0, -scale, 0.0, oy]]
    }

    /// A clamped cubic arch from (0, 0) to (30, 0).
    fn arch() -> PlaneNurbs {
        PlaneNurbs {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(0.0, 30.0),
                Point2::new(30.0, 30.0),
                Point2::new(30.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        }
    }

    #[test]
    fn half_a_pixel_between_a_ten_thousandth_of_the_size_and_the_size() {
        assert_eq!(deviation(1.0, 100.0, CONFIGURED_DEVIATION), 0.5);
        assert_eq!(deviation(0.25, 100.0, CONFIGURED_DEVIATION), 0.125);
        // Zoomed far in: no finer than a ten-thousandth of the curve's size.
        assert_eq!(deviation(1e-6, 100.0, CONFIGURED_DEVIATION), 1e-4 * 100.0);
        // Zoomed far out: no coarser than the curve's size.
        assert_eq!(deviation(1e6, 100.0, CONFIGURED_DEVIATION), 100.0);
        // A curve of no size: half a pixel, but no less than 1e-50.
        assert_eq!(deviation(2.0, 0.0, CONFIGURED_DEVIATION), 1.0);
        assert_eq!(deviation(1e-60, 0.0, CONFIGURED_DEVIATION), 1e-50);
        assert_eq!(deviation(1e-60, 1e-60, CONFIGURED_DEVIATION), 1e-50);
    }

    #[test]
    fn the_tessellation_setting_maps_percent_to_deviation() {
        assert_eq!(tessellation_deviation(0), CONFIGURED_DEVIATION);
        assert_eq!(tessellation_deviation(100), 0.25);
        // `(100 - 50) * 0.01` is 0.5 exactly; 0.5 * 9.75 + 0.25.
        assert_eq!(tessellation_deviation(50), 5.125);
        // `(100 - 28) * 0.01 * 9.75 + 0.25` in that order: 7.27, not 7.2700000000000005.
        assert_eq!(tessellation_deviation(28), 7.27);
        assert_ne!(7.27, 72.0 * (0.01 * 9.75) + 0.25);
        // Out of range values are used as stored, read as signed percents.
        assert_eq!(
            tessellation_deviation(MISSING_TESSELLATION_SETTING),
            101.0 * 0.01 * 9.75 + 0.25
        );
        assert_eq!(tessellation_deviation(150), -50.0 * 0.01 * 9.75 + 0.25);
        // `100 - i32::MIN` wraps.
        assert_eq!(
            tessellation_deviation(0x8000_0000),
            f64::from(100_i32.wrapping_sub(i32::MIN)) * 0.01 * 9.75 + 0.25
        );
    }

    #[test]
    fn a_finer_setting_samples_finer_where_the_bounds_do_not_bind() {
        // The reviewer's case: setting 100 gives 0.25, so where neither bound applies the
        // deviation is a fortieth of the default's.
        let d0 = deviation(1.0, 100.0, CONFIGURED_DEVIATION);
        let d100 = deviation(1.0, 100.0, tessellation_deviation(100));
        assert_eq!(d0, 0.5);
        assert_eq!(d100, 0.0125);
        let view = [0, 0, 100_000, 100_000];
        let coarse = DisplayedCurve::new(&arch())
            .samples(&map(1.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION)
            .len();
        let fine = DisplayedCurve::new(&arch())
            .samples(&map(1.0, 0.0, 50_000.0), view, tessellation_deviation(100))
            .len();
        assert!(fine > coarse, "{coarse} {fine}");
    }

    #[test]
    fn the_size_is_the_extents_diagonal_unless_partly_shown() {
        let c = library_curve(&arch());
        let (lo, hi) = ortho_bound_block(&c);
        let d = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        let diagonal = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt();
        // 10 pixels per unit: the extents cover about 300 by 225 pixels from (100, 400).
        let m = map(10.0, 100.0, 400.0);
        let rect = device_rect(&m, lo, hi);
        assert_eq!(size(&c, &m, [0, 0, 1000, 1000]), diagonal);
        // Not shown at all.
        assert_eq!(size(&c, &m, [2000, 2000, 3000, 3000]), diagonal);
        // Shown exactly.
        assert_eq!(size(&c, &m, rect), diagonal);
        // Half the width shown.
        let half = [rect[0], rect[1], (rect[0] + rect[2]) / 2, rect[3]];
        let whole = (rect[3] - rect[1]) + (rect[2] - rect[0]);
        let shown = (half[3] - half[1]) + (half[2] - half[0]);
        let ratio = f64::from(shown * 3) / f64::from(whole * 4);
        assert!(ratio > 0.1 && ratio < 0.75);
        assert_eq!(size(&c, &m, half), ratio * diagonal);
        // A corner shown, just over a tenth.
        let corner = [rect[0], rect[1], rect[0] + 40, rect[1] + 40];
        let ratio = f64::from(80 * 3) / f64::from(whole * 4);
        assert!(ratio > 0.1 && ratio < 0.2, "{ratio}");
        assert_eq!(size(&c, &m, corner), ratio * diagonal);
        // A sliver shown: no less than a tenth.
        let sliver = [rect[0], rect[1], rect[0] + 1, rect[1] + 1];
        assert_eq!(size(&c, &m, sliver), 0.1 * diagonal);
    }

    #[test]
    fn device_rectangles_are_truncated_and_held_to_the_device_range() {
        assert_eq!(whole_pixel(2.9), 2);
        assert_eq!(whole_pixel(-2.9), -2);
        assert_eq!(whole_pixel(1e12), 0x3ff_ffff);
        assert_eq!(whole_pixel(-1e12), -0x400_0000);
        let m = map(1.0, 0.5, 0.5);
        assert_eq!(
            device_rect(&m, [0.0, 0.0, 0.0], [2.0, 3.0, 0.0]),
            [0, -2, 2, 0]
        );
    }

    #[test]
    fn the_library_curve_weights_its_points_and_keeps_the_entity_tolerance() {
        let mut n = arch();
        n.weights = vec![1.0, 2.0, 0.5, 1.0];
        n.entity = Some(Box::new(SplineEntityData {
            fit: None,
            control_hull: false,
            knot_tolerance: 2e-9,
            heights: None,
        }));
        let c = library_curve(&n);
        assert!(c.rational);
        assert_eq!(c.stored[1], [0.0, 60.0, 0.0]);
        assert_eq!(c.stored[2], [15.0, 15.0, 0.0]);
        assert_eq!(c.knot_tolerance, 2e-9);
        let plain = library_curve(&arch());
        assert!(!plain.rational && plain.weights.is_empty());
        assert_eq!(plain.knot_tolerance, 1e-9);
    }

    #[test]
    fn zooming_in_samples_finer_and_the_kept_sampling_answers_nearby_zooms() {
        let mut shown = DisplayedCurve::new(&arch());
        let view = [0, 0, 100_000, 100_000];
        let coarse = shown
            .samples(&map(1.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION)
            .len();
        let fine = shown
            .samples(&map(100.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION)
            .len();
        assert!(fine > coarse, "{coarse} {fine}");
        // Zooming out by less than a hundred times keeps the finer sampling.
        let again = shown
            .samples(&map(2.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION)
            .len();
        assert_eq!(again, fine);
        // A fresh curve at that zoom samples coarser.
        let fresh = DisplayedCurve::new(&arch())
            .samples(&map(2.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION)
            .len();
        assert!(fresh < fine, "{fresh} {fine}");
        // Every sample lies on the curve's domain, its ends first and last.
        let s = shown.samples(&map(2.0, 0.0, 50_000.0), view, CONFIGURED_DEVIATION);
        assert_eq!(s[0].0, 0.0);
        assert_eq!(s[s.len() - 1].0, 1.0);
    }

    #[test]
    fn a_pixel_is_one_over_the_mean_scale() {
        assert_eq!(pixel_size(&map(4.0, 0.0, 0.0)), 0.25);
        assert_eq!(
            pixel_size(&[[2.0, 0.0, 0.0, 0.0], [0.0, 6.0, 0.0, 0.0]]),
            0.25
        );
    }
}

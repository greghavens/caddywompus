//! The design's snap ruler: the distance increment that dragged and starting values are
//! rounded to. With fixed increments it is the Set Increments value for the design's length
//! unit; with adaptive increments it follows the view, a step of about 110 pixels split into
//! good divisions, changing only when a zoom makes the current step too fine or too coarse.

use cw_units::DistanceUnits;

/// The pixel span an adaptive step aims for.
const STEP_PIXELS: i32 = 110;
/// The tolerance, as a fraction of [`STEP_PIXELS`], for keeping a rounded step.
const STEP_TOLERANCE: f64 = 0.05;
/// The smallest step, in display units.
const LOWER_BOUND: f64 = 0.001;

/// The good step values for each length unit, in that unit.
fn good_steps(unit: DistanceUnits) -> Option<&'static [f64]> {
    const METER: &[f64] = &[
        0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 25.0, 50.0, 100.0,
        500.0, 1000.0,
    ];
    const METRIC: &[f64] = &[
        0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 25.0, 50.0, 100.0, 500.0, 1000.0,
    ];
    const INCH: &[f64] = &[
        0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 20.0, 25.0, 100.0, 250.0,
    ];
    const FOOT: &[f64] = &[
        0.02, 0.1, 0.5, 1.0, 2.0, 3.0, 10.0, 20.0, 25.0, 50.0, 100.0, 500.0, 1000.0, 5280.0,
    ];
    const MIL: &[f64] = &[
        1.0, 5.0, 10.0, 50.0, 10.0, 500.0, 1000.0, 5000.0, 10000.0, 20000.0, 25000.0, 100_000.0,
        250_000.0,
    ];
    match unit {
        DistanceUnits::Meter => Some(METER),
        DistanceUnits::Centimeter | DistanceUnits::Millimeter => Some(METRIC),
        DistanceUnits::Inch => Some(INCH),
        DistanceUnits::Foot => Some(FOOT),
        DistanceUnits::Mil => Some(MIL),
        _ => None,
    }
}

/// The good steps either side of `v` (lower, upper) for `unit`; both `v` for a unit without
/// a table.
fn neighbours(unit: DistanceUnits, v: f64) -> (f64, f64) {
    let Some(t) = good_steps(unit) else {
        return (v, v);
    };
    let first = t[0];
    let last = t[t.len() - 1];
    if v > last {
        let mut hi = last;
        while hi < v {
            hi += hi;
        }
        let lo = (hi * 0.5).max(last);
        return (lo, hi);
    }
    if v < first {
        let mut lo = first;
        loop {
            lo *= 0.5;
            if lo <= v {
                break;
            }
        }
        return (lo, (lo + lo).min(first));
    }
    let hi = t.iter().copied().find(|x| *x >= v).unwrap_or(last);
    let index = t.iter().position(|x| *x == hi).unwrap_or(t.len());
    let lo = if index == 0 {
        let mut lo = hi;
        while v < lo {
            lo *= 0.5;
        }
        lo
    } else {
        t[index - 1]
    };
    (lo, hi)
}

/// Splits a span into good divisions: (span, count).
fn good_divisions(unit: DistanceUnits, span: f64) -> (f64, i32) {
    let (lo, hi) = neighbours(unit, span * 0.25);
    #[allow(clippy::cast_possible_truncation)]
    let n_lo = (span / lo).ceil() as i32;
    let total_lo = f64::from(n_lo) * lo;
    #[allow(clippy::cast_possible_truncation)]
    let n_hi = (span / hi).ceil() as i32;
    let total_hi = f64::from(n_hi) * hi;
    let lo_fits = (3..=14).contains(&n_lo);
    let (total, count) = if (3..=14).contains(&n_hi) {
        if !lo_fits || (span - total_hi).abs() <= (span - total_lo).abs() {
            (total_hi, n_hi)
        } else {
            (total_lo, n_lo)
        }
    } else if lo_fits || (span - total_hi).abs() > (span - total_lo).abs() {
        (total_lo, n_lo)
    } else {
        (total_hi, n_hi)
    };
    if count == 0 {
        (span, 1)
    } else {
        (total, count)
    }
}

/// Rounds a candidate step to a tidy value, kept only if it stays near the aimed pixel span.
fn round_step(v: f64, pixel: f64) -> f64 {
    let ceil_to = |digits: f64| {
        let k = 10f64.powf(digits);
        (k * v).ceil() / k
    };
    let r = if v < LOWER_BOUND {
        LOWER_BOUND
    } else if v < 0.01 {
        ceil_to(3.0)
    } else if v < 0.1 {
        ceil_to(2.0)
    } else if v < 1.0 {
        let m = v % 0.02;
        if m > 0.01 { 0.02 - m + v } else { v - m }
    } else if v < 3.0 {
        let m = v % 0.2;
        if m > 0.1 { 0.0 } else { v - m }
    } else if v < 99.0 {
        let m = v % 0.5;
        if m > 0.25 { 0.5 - m + v } else { v - m }
    } else {
        ceil_to(0.0)
    };
    if pixel <= 0.0 {
        return 0.0;
    }
    #[allow(clippy::cast_possible_truncation)]
    let slack = (f64::from(STEP_PIXELS) * STEP_TOLERANCE).ceil() as i32;
    #[allow(clippy::cast_possible_truncation)]
    let span = (r / pixel) as i32;
    if STEP_PIXELS - slack <= span && span <= slack + STEP_PIXELS {
        r
    } else {
        v
    }
}

/// The snap ruler of the active design.
#[derive(Debug, Clone, Copy)]
pub struct SnapRuler {
    /// The adaptive step, in display units.
    step: f64,
    /// The display-unit size of a pixel when the step was last chosen.
    pixel: f64,
}

impl Default for SnapRuler {
    fn default() -> Self {
        Self {
            step: f64::MAX,
            pixel: f64::MAX,
        }
    }
}

impl SnapRuler {
    /// Follows the view: `pixel` is the model size of a pixel (cm).
    pub fn view_changed(&mut self, unit: DistanceUnits, pixel: f64) {
        let shown = unit.unit().from_internal(pixel);
        let span = round_step(f64::from(STEP_PIXELS) * shown, pixel);
        let (span, count) = good_divisions(unit, span);
        let step = span / f64::from(count);
        let keep = if shown <= self.pixel {
            self.step < step
        } else {
            step < self.step
        };
        if !keep {
            self.step = step;
            self.pixel = shown;
        }
        self.step = self.step.max(LOWER_BOUND);
    }

    /// The distance increment in display units: the fixed one, or the adaptive step.
    #[must_use]
    pub fn increment(&self, fixed: Option<f64>) -> f64 {
        fixed.unwrap_or(self.step)
    }
}

/// Rounds a model length (cm) to the nearest whole increment (display units); a length
/// below half an increment keeps one to three decimals instead.
#[must_use]
pub fn round_off(unit: DistanceUnits, increment: f64, v: f64) -> f64 {
    let step = unit.unit().to_internal(increment);
    if step <= 0.0 {
        return v;
    }
    let a = v.abs();
    #[allow(clippy::cast_possible_truncation)]
    let down = f64::from((a / step) as i32);
    let up = down + 1.0;
    let n = if up * step - a < a - down * step {
        up
    } else {
        down
    };
    let mut r = step * n;
    if r == 0.0 {
        let digits: f64 = if a >= 0.1 {
            if a < 1.0 { 2.0 } else { 1.0 }
        } else {
            3.0
        };
        let k = 10f64.powf(digits);
        r = (k * a).ceil() / k;
    }
    if v < 0.0 { -r } else { r }
}

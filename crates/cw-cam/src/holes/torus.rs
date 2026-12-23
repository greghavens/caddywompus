//! The torus values of a segment (`TorusSegmentSignature`): a ring face around the hole axis,
//! given by its minor and major radii, the angle where its profile starts (the top angle) and
//! how far the profile turns (the sweep angle).
//!
//! Angles are in radians. The top angle lies in (-π/2, 3π/2) and the sweep in [-π, π]; a
//! negative sweep is a convex ring. The radii, height and width follow from the four values;
//! ranges of them give ranges of the results.
//!
//! Where the original asks its virtual minor radius (a fillet answers with its own fillet
//! radius), the functions here take that radius as `vm`.

// The original's literal constants and negated comparisons are kept as written so rounding and
// NaN handling match it exactly.
#![allow(clippy::approx_constant, clippy::neg_cmp_op_on_partial_ord)]

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::OnceLock;

use super::dimension::DimensionConstraint as Dc;
use super::segment::{
    RadialChange, SegmentError, TemplateError, passes_length_check, passes_non_negative_check,
};
use crate::additive::fea::format_f;
use crate::xml::Element;

const EPS: f64 = 1e-5;
const PI3_2: f64 = 4.712_388_980_384_69;
const TAU: f64 = 6.283_185_307_179_586;

fn within(x: f64, eps: f64) -> bool {
    -eps < x && x < eps
}

/// SSE `maxsd`: the first value when it is strictly larger, otherwise the second.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// SSE `minsd`: the first value when it is strictly smaller, otherwise the second.
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// `makeRange(-π/2, 3π/2)`, the range a top or bottom angle may take.
fn top_bottom_angle_range() -> Dc {
    Dc::range(-FRAC_PI_2, PI3_2)
}

/// A minimum-only constraint whose minimum is within 1e-5 of zero says nothing: Undefined.
fn undefined_if_zero_minimum(r: Dc) -> Dc {
    if r.is_minimum() && within(r.minimum, EPS) {
        Dc::undefined()
    } else {
        r
    }
}

/// `areAnglesCompatible`: a top angle past a right angle needs a sweep that is not negative
/// and ends by 3π/2; one before it needs a sweep that is not positive and ends by -π/2.
#[must_use]
pub fn angles_compatible(t: f64, s: f64) -> bool {
    if t - FRAC_PI_2 > EPS {
        !(s < -EPS) && !(t + s - PI3_2 > EPS)
    } else if t - FRAC_PI_2 < -EPS {
        !(s > EPS) && !(t + s + FRAC_PI_2 < -EPS)
    } else {
        true
    }
}

/// `getBoundaryPoints`: the (top, sweep) pairs at the corners of the two ranges, with a right
/// angle and no sweep added, and where the profile meets -π/2 or 3π/2.
fn boundary_points(a: &Dc, b: &Dc) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for x in [a.minimum, a.maximum, FRAC_PI_2] {
        for y in [b.minimum, b.maximum, 0.0] {
            out.push((x, y));
        }
    }
    out.push((PI3_2 - b.maximum, b.maximum));
    out.push((-FRAC_PI_2 - b.minimum, b.minimum));
    out.push((a.maximum, PI3_2 - a.maximum));
    out.push((a.minimum, -FRAC_PI_2 - a.minimum));
    out
}

/// The lowest and highest of `f` over the points that lie in both ranges and are compatible;
/// `floor` drops lower values below -1e-5 from the minimum.
fn extremes(
    points: &[(f64, f64)],
    t: &Dc,
    s: &Dc,
    floor: bool,
    f: impl Fn(f64, f64) -> f64,
) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::MAX, -f64::MAX);
    for &(a, b) in points {
        if t.is_within_range(a, EPS) && s.is_within_range(b, EPS) && angles_compatible(a, b) {
            let v = f(a, b);
            if !floor || !(v < -EPS) {
                lo = minsd(v, lo);
            }
            hi = maxsd(v, hi);
        }
    }
    (lo, hi)
}

/// `minor × [lo, hi]`: exact when the ends agree within 1e-5, a minimum when the minor radius
/// has no maximum.
fn scaled_extent(minor: &Dc, lo: f64, hi: f64) -> Dc {
    let a = minor.minimum * lo;
    if minor.has_maximum_value() {
        let b = minor.maximum * hi;
        if within(a - b, EPS) {
            Dc::exact((b + a) * 0.5)
        } else {
            Dc::range(a, b)
        }
    } else {
        Dc::minimum(a)
    }
}

/// The torus part of a segment.
#[derive(Debug, Clone, PartialEq)]
pub struct TorusData {
    pub radial_change: RadialChange,
    pub minor: Dc,
    pub major: Dc,
    pub top_angle: Dc,
    pub sweep: Dc,
    height_cache: OnceLock<Dc>,
    max_radius_cache: OnceLock<Dc>,
    min_radius_cache: OnceLock<Dc>,
    width_cache: OnceLock<Dc>,
}

impl Default for TorusData {
    fn default() -> Self {
        Self {
            radial_change: RadialChange::Undefined,
            minor: Dc::undefined(),
            major: Dc::undefined(),
            top_angle: Dc::undefined(),
            sweep: Dc::undefined(),
            height_cache: OnceLock::new(),
            max_radius_cache: OnceLock::new(),
            min_radius_cache: OnceLock::new(),
            width_cache: OnceLock::new(),
        }
    }
}

impl TorusData {
    /// A new torus (`TorusSegmentSignature(id)`): top angle a right angle, sweep any half turn
    /// with a nominal of minus a right angle, radii Undefined.
    #[must_use]
    pub fn new() -> Self {
        let mut t = Self::default();
        t.set_top_angle(&Dc::exact(FRAC_PI_2));
        t.set_sweep_angle(&Dc::range_nominal(-FRAC_PI_2, -PI, PI));
        t.update_radial_change();
        t
    }

    /// `invalidateTorusCache`.
    pub fn invalidate_cache(&mut self) {
        self.height_cache = OnceLock::new();
        self.max_radius_cache = OnceLock::new();
        self.min_radius_cache = OnceLock::new();
        self.width_cache = OnceLock::new();
    }

    /// `getSweepAngleRange`: [-π, π], narrowed so the profile stays within -π/2..3π/2 from a
    /// top angle clear of the right angle.
    #[must_use]
    pub fn sweep_angle_range(&self) -> Dc {
        let t = &self.top_angle;
        let mut r = Dc::range(-PI, PI);
        if t.has_minimum_value() && t.minimum - FRAC_PI_2 > EPS {
            r = r.intersect(&Dc::minimum(0.0), EPS);
            r = r.intersect(&Dc::maximum(PI3_2 - t.minimum), EPS);
        } else if t.has_maximum_value() && t.maximum - FRAC_PI_2 < -EPS {
            r = r.intersect(&Dc::maximum(0.0), EPS);
            r = r.intersect(&Dc::minimum(-FRAC_PI_2 - t.maximum), EPS);
        }
        r
    }

    /// `getBottomAngle`: the top angle plus the sweep, within -π/2..3π/2.
    #[must_use]
    pub fn bottom_angle(&self) -> Dc {
        let mut top = self.top_angle.intersect(&top_bottom_angle_range(), EPS);
        let sw = self.sweep.intersect(&self.sweep_angle_range(), EPS);
        if !top.is_valid() || !sw.is_valid() {
            return Dc::invalid();
        }
        if !(-EPS > sw.minimum) {
            top = top.intersect(&Dc::minimum(FRAC_PI_2), EPS);
        }
        if !(sw.maximum > EPS) {
            top = top.intersect(&Dc::maximum(FRAC_PI_2), EPS);
        }
        top.add(&sw).intersect(&top_bottom_angle_range(), EPS)
    }

    /// `getFullyBoundedTopAngle`: the top angle kept 2e-5 inside -π/2..3π/2 and on the side
    /// of the right angle the sweep needs.
    #[must_use]
    pub fn fully_bounded_top_angle(&self) -> Dc {
        let mut t = self.top_angle.intersect(
            &Dc::range(-1.570_776_326_794_896_6, 4.712_368_980_384_689_5),
            EPS,
        );
        let s = &self.sweep;
        if !t.is_valid() || !s.is_valid() {
            return Dc::invalid();
        }
        if s.has_maximum_value() && s.maximum < -EPS {
            t = t.intersect(&Dc::maximum(FRAC_PI_2), EPS);
            t = t.intersect(&Dc::minimum(-FRAC_PI_2 - s.maximum), EPS);
        }
        if s.has_minimum_value() && s.minimum > EPS {
            t = t.intersect(&Dc::minimum(FRAC_PI_2), EPS);
            t = t.intersect(&Dc::maximum(PI3_2 - s.minimum), EPS);
        }
        t
    }

    /// `getFullyBoundedSweepAngle`.
    #[must_use]
    pub fn fully_bounded_sweep_angle(&self) -> Dc {
        let mut s = self.sweep.intersect(&Dc::range(-PI, PI), EPS);
        let t = self.fully_bounded_top_angle();
        if !t.is_valid() {
            return Dc::invalid();
        }
        if t.has_maximum_value() && t.maximum - FRAC_PI_2 < -EPS {
            s = s.intersect(&Dc::maximum(-2e-5), EPS);
        }
        if t.has_minimum_value() && t.minimum - FRAC_PI_2 > EPS {
            s = s.intersect(&Dc::minimum(2e-5), EPS);
        }
        if !s.is_valid() {
            return Dc::invalid();
        }
        let a = t.minimum + s.maximum - PI3_2;
        let b = s.minimum + t.maximum;
        if a > EPS {
            s = s.intersect(&Dc::maximum(s.maximum - a), EPS);
        }
        if b + FRAC_PI_2 < -EPS {
            s = s.intersect(&Dc::minimum(s.minimum + (-FRAC_PI_2 - b)), EPS);
        }
        s
    }

    /// `getFullyBoundedBottomAngle`.
    #[must_use]
    pub fn fully_bounded_bottom_angle(&self) -> Dc {
        self.fully_bounded_top_angle()
            .add(&self.fully_bounded_sweep_angle())
            .intersect(&top_bottom_angle_range(), EPS)
    }

    /// `isConvex`: whether the sweep is negative, when the angles are known and consistent.
    #[must_use]
    pub fn is_convex(&self) -> Option<bool> {
        if self.sweep.has_nominal_value()
            && self.is_top_angle_valid()
            && self.bottom_angle().is_valid()
            && self.are_top_bottom_angle_valid()
        {
            Some(self.sweep.exact_or_nominal_value() < -EPS)
        } else {
            None
        }
    }

    /// `getFullyBoundedMajorRadius`: a convex ring's major radius is at least its minor one.
    #[must_use]
    pub fn fully_bounded_major_radius(&self) -> Dc {
        let m = self.minor.intersect(&Dc::minimum(2e-5), EPS);
        if !m.is_valid() {
            return Dc::invalid();
        }
        if self.is_convex() == Some(true) {
            let floor = if m.has_minimum_value() {
                m.minimum
            } else {
                2e-5
            };
            self.major.intersect(&Dc::minimum(floor), EPS)
        } else {
            self.major.intersect(&Dc::minimum(0.0), EPS)
        }
    }

    /// `getFullyBoundedMinorRadius`: a convex ring's minor radius is at most its major one.
    #[must_use]
    pub fn fully_bounded_minor_radius(&self) -> Dc {
        let mut m = self.minor.intersect(&Dc::minimum(2e-5), EPS);
        if self.is_convex() == Some(true) {
            let ma = self.fully_bounded_major_radius();
            if !ma.is_valid() {
                return Dc::invalid();
            }
            if ma.has_maximum_value() {
                m = m.intersect(&Dc::maximum(ma.maximum), EPS);
            }
        }
        m
    }

    /// `getCosineRange`: the cosines over an angle range, widened to 1 or -1 when 0 or π lies
    /// in it.
    #[must_use]
    pub fn cosine_range(ang: &Dc) -> Dc {
        if ang.is_exact() {
            return Dc::exact(ang.nominal.cos());
        }
        let c1 = ang.minimum.cos();
        let c2 = ang.maximum.cos();
        let hi = if ang.is_within_range(0.0, EPS) {
            1.0
        } else {
            maxsd(c2, c1)
        };
        let lo = if ang.is_within_range(PI, EPS) {
            -1.0
        } else {
            minsd(c2, c1)
        };
        if within(lo - hi, EPS) {
            Dc::exact((lo + hi) * 0.5)
        } else {
            Dc::range(lo, hi)
        }
    }

    /// The three-argument `getTopRadius`/`getBottomRadius`: major − minor·cos(angle), at
    /// least zero.
    #[must_use]
    pub fn radius_at(minor: &Dc, major: &Dc, ang: &Dc) -> Dc {
        if !major.is_valid() || !ang.is_valid() {
            return Dc::invalid();
        }
        if ang.is_exact() && within(ang.nominal.cos(), EPS) {
            return *major;
        }
        if !minor.is_valid() {
            return Dc::invalid();
        }
        if minor.is_exact() && major.is_exact() && ang.is_exact() {
            let v = major.nominal - minor.nominal * ang.nominal.cos();
            return if v < -EPS {
                Dc::invalid()
            } else {
                Dc::exact(v)
            };
        }
        let c = if ang.is_exact() {
            Dc::exact(ang.nominal.cos())
        } else {
            Self::cosine_range(ang)
        };
        let mut r = major
            .subtract(&minor.multiply(&c, EPS))
            .intersect(&Dc::minimum(0.0), EPS);
        if r.is_valid() && r.is_range_like() && ang.has_nominal_value() && major.has_nominal_value()
        {
            let cn = ang.exact_or_nominal_value().cos();
            if minor.has_nominal_value() || within(cn, EPS) {
                let off = if within(cn, EPS) {
                    0.0
                } else {
                    minor.exact_or_nominal_value() * cn
                };
                r.set_closest_possible_nominal_value(major.exact_or_nominal_value() - off);
            }
        }
        r
    }

    /// `getTopRadius`.
    #[must_use]
    pub fn top_radius(&self, vm: &Dc) -> Dc {
        let a = vm.intersect(&Dc::minimum(0.0), EPS);
        let b = self.major.intersect(&Dc::minimum(0.0), EPS);
        let ang = self.top_angle.intersect(&top_bottom_angle_range(), EPS);
        undefined_if_zero_minimum(Self::radius_at(&a, &b, &ang))
    }

    /// `getBottomRadius`.
    #[must_use]
    pub fn bottom_radius(&self, vm: &Dc) -> Dc {
        let a = vm.intersect(&Dc::minimum(0.0), EPS);
        let b = self.major.intersect(&Dc::minimum(0.0), EPS);
        undefined_if_zero_minimum(Self::radius_at(&a, &b, &self.bottom_angle()))
    }

    /// `getFullyBoundedTopRadius`.
    #[must_use]
    pub fn fully_bounded_top_radius(&self) -> Dc {
        Self::radius_at(
            &self.fully_bounded_minor_radius(),
            &self.fully_bounded_major_radius(),
            &self.fully_bounded_top_angle(),
        )
    }

    /// `getFullyBoundedBottomRadius`.
    #[must_use]
    pub fn fully_bounded_bottom_radius(&self) -> Dc {
        Self::radius_at(
            &self.fully_bounded_minor_radius(),
            &self.fully_bounded_major_radius(),
            &self.fully_bounded_bottom_angle(),
        )
    }

    /// `isTopAngleValid`: inside (-π/2, 3π/2) by more than 1e-5.
    #[must_use]
    pub fn is_top_angle_valid(&self) -> bool {
        let t = &self.top_angle;
        if !t.is_valid() || !t.has_nominal_value() {
            return false;
        }
        let n = t.exact_or_nominal_value();
        let mut ok = n + FRAC_PI_2 > EPS && n - PI3_2 < -EPS;
        if t.has_minimum_value() {
            ok = ok && !(t.minimum + FRAC_PI_2 < -EPS) && t.minimum - PI3_2 < -EPS;
        }
        if t.has_maximum_value() {
            ok = ok && t.maximum + FRAC_PI_2 > EPS && !(t.maximum - PI3_2 > EPS);
        }
        ok
    }

    /// `isSweepAngleValid`: within [-π, π], 1e-5 either way.
    #[must_use]
    pub fn is_sweep_angle_valid(&self) -> bool {
        let s = &self.sweep;
        if !s.is_valid() || !s.has_nominal_value() {
            return false;
        }
        let inside = |v: f64| !(v + PI < -EPS) && !(v - PI > EPS);
        let mut ok = inside(s.exact_or_nominal_value());
        if s.has_minimum_value() {
            ok = ok && inside(s.minimum);
        }
        if s.has_maximum_value() {
            ok = ok && inside(s.maximum);
        }
        ok
    }

    /// `isBottomAngleValid`.
    #[must_use]
    pub fn is_bottom_angle_valid(&self) -> bool {
        self.bottom_angle().is_valid()
    }

    /// `areTopBottomAngleValid`: the bottom angle lies past the top on the side away from
    /// the right angle; true when a nominal is missing or the top is the right angle.
    #[must_use]
    pub fn are_top_bottom_angle_valid(&self) -> bool {
        let bottom = self.bottom_angle();
        if !self.top_angle.has_nominal_value() || !bottom.has_nominal_value() {
            return true;
        }
        let t = self.top_angle.exact_or_nominal_value();
        let b = bottom.exact_or_nominal_value();
        if t - FRAC_PI_2 < -EPS {
            b - t < -EPS
        } else if t - FRAC_PI_2 > EPS {
            b - t > EPS
        } else {
            true
        }
    }

    /// `isConvexSelfIntersecting`: a convex ring whose minor radius reaches its major one.
    #[must_use]
    pub fn is_convex_self_intersecting(&self) -> bool {
        if self.minor.has_nominal_value()
            && self.major.has_nominal_value()
            && self.is_convex() == Some(true)
        {
            self.minor.exact_or_nominal_value() - self.major.exact_or_nominal_value() >= -EPS
        } else {
            false
        }
    }

    /// `areDimensionsValid`.
    #[must_use]
    pub fn are_dimensions_valid(&self) -> bool {
        self.is_top_angle_valid()
            && self.is_sweep_angle_valid()
            && passes_length_check(&self.minor)
            && passes_non_negative_check(&self.major)
            && self.is_bottom_angle_valid()
            && self.are_top_bottom_angle_valid()
            && !self.is_convex_self_intersecting()
    }

    /// `fitsBullNoseEndMill`: the profile runs from π to 3π/2.
    #[must_use]
    pub fn fits_bull_nose_end_mill(&self) -> bool {
        let bottom = self.bottom_angle();
        if !self.top_angle.is_exact() || !bottom.is_exact() {
            return false;
        }
        within(self.top_angle.nominal - PI, EPS) && within(bottom.nominal - PI3_2, EPS)
    }

    /// `calculateHeight`.
    fn calculate_height(&self, vm: &Dc) -> Dc {
        let mi = vm.intersect(&Dc::minimum(0.0), EPS);
        let t = self.top_angle.intersect(&top_bottom_angle_range(), EPS);
        let s = self.sweep.intersect(&self.sweep_angle_range(), EPS);
        if !mi.is_valid()
            || !t.is_valid()
            || !s.is_valid()
            || (s.is_exact() && within(s.nominal, EPS))
            || (mi.has_maximum_value() && mi.maximum < -EPS)
        {
            return Dc::invalid();
        }
        let mut h = if t.is_exact() && s.is_exact() {
            mi.scale(t.nominal.sin() - (s.nominal + t.nominal).sin())
        } else {
            let mut pts = boundary_points(&t, &s);
            for v in [s.minimum, s.maximum, 0.0] {
                pts.push((-v * 0.5, v));
                pts.push((PI - v * 0.5, v));
            }
            for v in [t.minimum, t.maximum, FRAC_PI_2] {
                pts.push((v, FRAC_PI_2 - v));
                pts.push((v, PI3_2 - v));
                pts.push((v, -FRAC_PI_2 - v));
            }
            pts.push((FRAC_PI_2, PI));
            pts.push((FRAC_PI_2, -PI));
            let (lo, hi) = extremes(&pts, &t, &s, false, |a, b| a.sin() - (b + a).sin());
            scaled_extent(&mi, lo, hi)
        };
        h = undefined_if_zero_minimum(h);
        if h.is_range_like()
            && self.minor.has_nominal_value()
            && self.top_angle.has_nominal_value()
            && self.sweep.has_nominal_value()
        {
            let tn = self.top_angle.exact_or_nominal_value();
            let sn = self.sweep.exact_or_nominal_value();
            h.set_closest_possible_nominal_value(
                self.minor.exact_or_nominal_value() * (tn.sin() - (sn + tn).sin()),
            );
        }
        h
    }

    /// `calculateWidth`.
    fn calculate_width(&self, vm: &Dc) -> Dc {
        let mi = vm.intersect(&Dc::minimum(0.0), EPS);
        let t = self.top_angle.intersect(&top_bottom_angle_range(), EPS);
        let s = self.sweep.intersect(&self.sweep_angle_range(), EPS);
        if !mi.is_valid() || !t.is_valid() || !s.is_valid() {
            return Dc::invalid();
        }
        match self.radial_change {
            RadialChange::Constant => return Dc::exact(0.0),
            RadialChange::Undefined => return Dc::undefined(),
            _ => {}
        }
        let w = if t.is_exact() && s.is_exact() {
            mi.scale(t.nominal.cos() - (s.nominal + t.nominal).cos())
        } else {
            let mut pts = boundary_points(&t, &s);
            for v in [s.minimum, s.maximum, 0.0] {
                let h = v * 0.5;
                pts.push((FRAC_PI_2 - h, v));
                pts.push((PI3_2 - h, v));
                pts.push((-FRAC_PI_2 - h, v));
            }
            for v in [t.minimum, t.maximum, FRAC_PI_2] {
                pts.push((v, -v));
                pts.push((v, PI - v));
            }
            pts.push((0.0, 0.0));
            pts.push((180.0, 0.0));
            for v in [s.minimum, s.maximum, 0.0] {
                pts.push((-v * 0.5, v));
                pts.push((PI - v * 0.5, v));
            }
            for v in [t.minimum, t.maximum, FRAC_PI_2] {
                pts.push((v, 0.0));
                pts.push((v, TAU - (v + v)));
            }
            let k = if self.radial_change == RadialChange::Decreasing {
                -1.0
            } else {
                1.0
            };
            let (mut lo, hi) = extremes(&pts, &t, &s, true, |a, b| (a.cos() - (b + a).cos()) * k);
            if within(lo, EPS) {
                lo = 0.0;
            }
            let mut w = scaled_extent(&mi, lo, hi);
            if w.is_valid()
                && w.is_range_like()
                && vm.has_nominal_value()
                && self.top_angle.has_nominal_value()
                && self.sweep.has_nominal_value()
            {
                let tn = self.top_angle.exact_or_nominal_value();
                let sn = self.sweep.exact_or_nominal_value();
                w.set_closest_possible_nominal_value(
                    vm.exact_or_nominal_value() * (tn.cos() - (sn + tn).cos()).abs(),
                );
            }
            w
        };
        undefined_if_zero_minimum(w)
    }

    /// The minor and major radii and the angles both radius calculations start from, or
    /// `None` when one is invalid or the sweep is zero.
    fn radius_inputs(&self, vm: &Dc) -> Option<(Dc, Dc, Dc, Dc)> {
        let t = self.fully_bounded_top_angle();
        let sw = self.sweep.intersect(&self.sweep_angle_range(), EPS);
        let mi = vm.intersect(&Dc::minimum(0.0), EPS);
        let ma = self.major.intersect(&Dc::minimum(0.0), EPS);
        if !mi.is_valid() || !ma.is_valid() || !t.is_valid() || !sw.is_valid() {
            return None;
        }
        if sw.is_exact() && within(sw.nominal, EPS) {
            return None;
        }
        Some((t, sw, mi, ma))
    }

    /// The angles the profile covers, within -π/2..3π/2.
    fn covered_angles(t: &Dc, sw: &Dc) -> Dc {
        let hi = maxsd(sw.maximum + t.maximum, t.maximum);
        let lo = minsd(sw.minimum + t.minimum, t.minimum);
        Dc::range(lo, hi).intersect(&top_bottom_angle_range(), EPS)
    }

    /// `calculateMaxRadius`.
    fn calculate_max_radius(&self, vm: &Dc) -> Dc {
        let Some((t, sw, mi, ma)) = self.radius_inputs(vm) else {
            return Dc::invalid();
        };
        let mut acc = Dc::minimum(0.0);
        let sum = ma.add(&mi);
        let x = Self::covered_angles(&t, &sw);
        let m = if !(sw.minimum < -EPS) {
            let a = sw.minimum;
            let b = maxsd(t.minimum, FRAC_PI_2);
            let c = minsd(PI3_2 - sw.minimum, t.maximum);
            let mut m1 = minsd((b + a).cos(), b.cos());
            if !(b - PI > EPS) && !(b + a - PI < -EPS) {
                m1 = -1.0;
            }
            let m2 = minsd((c + a).cos(), c.cos());
            let m2 = if c - PI > EPS || c + a - PI < -EPS {
                m2
            } else {
                -1.0
            };
            maxsd(m2, m1)
        } else {
            let w = minsd(sw.maximum, 0.0);
            let mut s = -(w * 0.5);
            if t.minimum > s + EPS {
                s = t.minimum;
            } else if s - t.maximum > EPS {
                s = maxsd(-PI - w, t.maximum);
            }
            minsd((w + s).cos(), s.cos())
        };
        let lb = if within(m, EPS) {
            ma.minimum
        } else if m < 0.0 {
            ma.minimum - mi.minimum * m
        } else if mi.has_maximum_value() {
            maxsd(ma.minimum - mi.maximum * m, 0.0)
        } else {
            0.0
        };
        acc = acc.intersect(&Dc::minimum(lb), EPS);
        if ma.has_maximum_value() {
            let ub = if x.is_within_range(PI, EPS) {
                sum.has_maximum_value().then_some(sum.maximum)
            } else {
                let c = minsd(x.maximum.cos(), x.minimum.cos());
                if within(c, EPS) {
                    Some(ma.maximum)
                } else if c < 0.0 {
                    mi.has_maximum_value()
                        .then_some(ma.maximum - mi.maximum * c)
                } else {
                    Some(ma.maximum - mi.minimum * c)
                }
            };
            if let Some(ub) = ub {
                acc = acc.intersect(&Dc::maximum(ub), EPS);
            }
        }
        undefined_if_zero_minimum(acc)
    }

    /// `calculateMinRadius`.
    fn calculate_min_radius(&self, vm: &Dc) -> Dc {
        let Some((t, sw, mi, ma)) = self.radius_inputs(vm) else {
            return Dc::invalid();
        };
        let mut acc = Dc::minimum(0.0);
        let mut diff = ma.subtract(&mi).intersect(&Dc::minimum(0.0), EPS);
        if !diff.is_valid() {
            diff = Dc::exact(0.0);
        }
        let x = Self::covered_angles(&t, &sw);
        let lb = if x.is_within_range(0.0, EPS) {
            diff.minimum
        } else {
            let c = maxsd(x.maximum.cos(), x.minimum.cos());
            if within(c, EPS) {
                ma.minimum
            } else if c < 0.0 {
                ma.minimum - mi.minimum * c
            } else if mi.has_maximum_value() {
                ma.minimum - mi.maximum * c
            } else {
                0.0
            }
        };
        acc = acc.intersect(&Dc::minimum(lb), EPS);
        if ma.has_maximum_value() {
            let m = if !(sw.maximum > EPS) {
                let s = sw.maximum;
                let b = minsd(t.maximum, FRAC_PI_2);
                let c = maxsd(-FRAC_PI_2 - s, t.minimum);
                let mut m1 = maxsd((b + s).cos(), b.cos());
                if !(b < -EPS) && !(b + s > EPS) {
                    m1 = 1.0;
                }
                let m2 = maxsd((c + s).cos(), c.cos());
                let m2 = if c < -EPS || c + s > EPS { m2 } else { 1.0 };
                minsd(m2, m1)
            } else {
                let w = maxsd(sw.minimum, 0.0);
                let mut a = PI - w * 0.5;
                if a - t.maximum > EPS {
                    a = t.maximum;
                } else if a - t.minimum < -EPS {
                    a = minsd(PI3_2 - w, t.minimum);
                }
                maxsd((w + a).cos(), a.cos())
            };
            let ub = if within(m, EPS) {
                ma.maximum
            } else if m < 0.0 {
                ma.maximum - mi.maximum * m
            } else {
                ma.maximum - mi.minimum * m
            };
            acc = acc.intersect(&Dc::maximum(ub), EPS);
        }
        undefined_if_zero_minimum(acc)
    }

    /// `getHeight` (cached until a value changes).
    #[must_use]
    pub fn height(&self, vm: &Dc) -> Dc {
        *self.height_cache.get_or_init(|| self.calculate_height(vm))
    }

    /// `getWidth` (cached).
    #[must_use]
    pub fn width(&self, vm: &Dc) -> Dc {
        *self.width_cache.get_or_init(|| self.calculate_width(vm))
    }

    /// `getMaxRadius` (cached).
    #[must_use]
    pub fn max_radius(&self, vm: &Dc) -> Dc {
        *self
            .max_radius_cache
            .get_or_init(|| self.calculate_max_radius(vm))
    }

    /// `getMinRadius` (cached).
    #[must_use]
    pub fn min_radius(&self, vm: &Dc) -> Dc {
        *self
            .min_radius_cache
            .get_or_init(|| self.calculate_min_radius(vm))
    }

    /// `updateRadialChange`: from the cosines at the two ends of the profile.
    pub fn update_radial_change(&mut self) {
        let t = self.top_angle.intersect(&top_bottom_angle_range(), EPS);
        let s = self.sweep.intersect(&self.sweep_angle_range(), EPS);
        self.radial_change = if !t.is_valid()
            || !self.top_angle.has_nominal_value()
            || !s.is_valid()
            || !self.sweep.has_nominal_value()
            || !self.are_top_bottom_angle_valid()
        {
            RadialChange::Undefined
        } else {
            let tn = t.exact_or_nominal_value();
            let c1 = tn.cos();
            let c2 = (tn + s.exact_or_nominal_value()).cos();
            if within(c1 - c2, EPS) {
                RadialChange::Constant
            } else if c2 > c1 {
                RadialChange::Decreasing
            } else {
                RadialChange::Increasing
            }
        };
    }

    /// `setMinorRadius`.
    pub fn set_minor_radius(&mut self, d: &Dc) {
        if !d.is_equal(&self.minor, EPS) {
            self.minor = *d;
            self.invalidate_cache();
        }
    }

    /// `setMajorRadius`.
    pub fn set_major_radius(&mut self, d: &Dc) {
        if !d.is_equal(&self.major, EPS) {
            self.major = *d;
            self.invalidate_cache();
        }
    }

    /// `setTopAngle`.
    pub fn set_top_angle(&mut self, d: &Dc) {
        if !d.is_equal(&self.top_angle, EPS) {
            self.top_angle = *d;
            self.invalidate_cache();
            self.update_radial_change();
        }
    }

    /// `setSweepAngle`.
    pub fn set_sweep_angle(&mut self, d: &Dc) {
        if !d.is_equal(&self.sweep, EPS) {
            self.sweep = *d;
            self.invalidate_cache();
            self.update_radial_change();
        }
    }

    /// `reverseSegment`: the radial change turns round and the profile starts from the old
    /// bottom angle, reversed; the cached values are kept.
    pub fn reverse(&mut self) {
        self.radial_change = self.radial_change.reversed();
        self.top_angle = self.bottom_angle().reverse_angle();
        let v = self.top_angle.nominal;
        if PI3_2 < v {
            self.top_angle.set_exact_value(self.top_angle.nominal - TAU);
        }
    }

    /// The torus part of `segmentErrors`, after the base errors.
    pub fn errors(&self, out: &mut Vec<SegmentError>) {
        let bottom = self.bottom_angle();
        if self.top_angle.is_valid() && self.top_angle.has_nominal_value() {
            if !self.is_top_angle_valid() {
                out.push(SegmentError::TopAngleRange);
            }
        } else {
            out.push(SegmentError::TopAngle);
        }
        if self.sweep.is_valid() && self.sweep.has_nominal_value() {
            if !self.is_sweep_angle_valid() {
                out.push(SegmentError::SweepAngleRange);
            }
        } else {
            out.push(SegmentError::SweepAngle);
        }
        if !self.minor.is_valid() || !passes_length_check(&self.minor) {
            out.push(SegmentError::MinorRadius);
        }
        if !self.major.is_valid() || !passes_non_negative_check(&self.major) {
            out.push(SegmentError::MajorRadius);
        }
        if !bottom.is_valid() {
            out.push(SegmentError::AxisAngle);
        }
        if !self.bottom_angle().is_valid() || !self.are_top_bottom_angle_valid() {
            out.push(SegmentError::TopBottomAngles);
        }
        if self.is_convex_self_intersecting() {
            out.push(SegmentError::ConvexSelfIntersecting);
        }
    }

    /// The torus part of `isFullyDefined`, given the segment's own top and bottom radii.
    #[must_use]
    pub fn is_fully_defined(&self, top: &Dc, bottom: &Dc) -> bool {
        !top.is_undefined()
            && !bottom.is_undefined()
            && self.radial_change != RadialChange::Undefined
            && !self.minor.is_undefined()
            && !self.major.is_undefined()
            && !self.top_angle.is_undefined()
            && !self.sweep.is_undefined()
    }

    /// `propertiesUsingRanges`.
    #[must_use]
    pub fn properties_using_ranges(&self) -> u64 {
        [self.minor, self.major, self.top_angle, self.sweep]
            .iter()
            .map(|d| u64::from(d.is_range_like()))
            .sum()
    }

    /// The torus part of `isEqual`: this segment's minor radius as it reports it, the other
    /// torus's stored one.
    #[must_use]
    pub fn is_equal(&self, vm: &Dc, o: &Self) -> bool {
        vm.is_equal(&o.minor, EPS)
            && self.major.is_equal(&o.major, EPS)
            && self.top_angle.is_equal(&o.top_angle, EPS)
            && self.sweep.is_equal(&o.sweep, EPS)
    }

    /// The torus part of `TorusSegmentSignature::dimensionsMatch` (after the face types
    /// agree): every value within the tolerance, the major radius within half of it.
    #[must_use]
    pub fn dimensions_match(&self, vm: &Dc, o: &Self, tol: f64) -> bool {
        vm.matches(&o.minor, tol)
            && self.major.matches(&o.major, tol * 0.5)
            && self.top_angle.matches(&o.top_angle, tol)
            && self.sweep.matches(&o.sweep, tol)
    }

    /// Reads the torus element of template `version` (after the base attributes).
    pub fn read_xml(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        if (2..11).contains(&version) {
            let v = e
                .get("isExpanding")
                .ok_or_else(|| TemplateError::AttributeMissing("isExpanding".into()))?;
            self.radial_change = RadialChange::from_name(v)?;
        }
        if version <= 2 {
            return Ok(());
        }
        if version <= 10 {
            if let Some(v) = e.get("topAngle") {
                self.top_angle = Dc::exact(super::dimension::stod(v)?);
            }
            if let Some(v) = e.get("sweepAngle") {
                self.sweep = Dc::exact(super::dimension::stod(v)?);
            }
            return Ok(());
        }
        if let Some(v) = e.get("radialChange") {
            self.radial_change = RadialChange::from_name(v)?;
        }
        for c in &e.children {
            match c.name.as_str() {
                "minorRadius" => self.minor = Dc::from_xml(c, "")?,
                "majorRadius" => self.major = Dc::from_xml(c, "")?,
                "topAngle" => self.top_angle = Dc::from_xml(c, "")?,
                "sweepAngle" => self.sweep = Dc::from_xml(c, "")?,
                _ => {}
            }
        }
        Ok(())
    }

    /// Writes the torus part of the segment element for template `version`.
    #[must_use]
    pub fn write_xml(&self, mut e: Element, version: i32) -> Element {
        if version < 11 {
            if let Some(s) = self.radial_change.legacy_str() {
                e.set_attr("isExpanding", s);
            }
        } else if self.radial_change != RadialChange::Undefined {
            e.set_attr("radialChange", self.radial_change.as_str());
        }
        if version >= 10 {
            return e
                .child(self.minor.to_xml("minorRadius", ""))
                .child(self.major.to_xml("majorRadius", ""))
                .child(self.top_angle.to_xml("topAngle", ""))
                .child(self.sweep.to_xml("sweepAngle", ""));
        }
        if let Some(convex) = self.is_convex() {
            e.set_attr("isConvex", if convex { "1" } else { "0" });
        }
        if self.top_angle.is_exact() {
            e.set_attr("topAngle", format_f(self.top_angle.nominal));
        }
        let bottom = self.bottom_angle();
        if bottom.is_exact() {
            e.set_attr("bottomAngle", format_f(bottom.nominal));
        }
        e
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quarter_fillet() -> TorusData {
        // A concave quarter round from π to 3π/2 (a bull-nose corner) of radius 2 on a
        // 10 mm major radius.
        let mut t = TorusData {
            minor: Dc::exact(2.0),
            major: Dc::exact(10.0),
            ..TorusData::default()
        };
        t.set_top_angle(&Dc::exact(PI));
        t.set_sweep_angle(&Dc::exact(FRAC_PI_2));
        t
    }

    #[test]
    fn exact_quarter_round_has_its_radii_height_and_width() {
        let t = quarter_fillet();
        let vm = t.minor;
        assert!(t.fits_bull_nose_end_mill());
        assert_eq!(t.radial_change, RadialChange::Decreasing);
        let top = t.top_radius(&vm);
        let bottom = t.bottom_radius(&vm);
        assert!(top.is_exact() && (top.nominal - 12.0).abs() < 1e-12);
        assert!(bottom.is_exact() && (bottom.nominal - 10.0).abs() < 1e-9);
        let h = t.height(&vm);
        assert!(h.is_exact() && (h.nominal - 2.0).abs() < 1e-12);
        let w = t.width(&vm);
        assert!(w.is_exact() && (w.nominal + 2.0).abs() < 1e-9);
        assert!(t.are_dimensions_valid());
        let mut errs = Vec::new();
        t.errors(&mut errs);
        assert!(errs.is_empty());
    }

    #[test]
    fn ranged_minor_radius_gives_a_ranged_height_with_its_nominal() {
        let mut t = quarter_fillet();
        t.set_minor_radius(&Dc::range_nominal(2.0, 1.0, 3.0));
        t.set_top_angle(&Dc::range_nominal(PI, 3.0, 3.2));
        let vm = t.minor;
        let h = t.height(&vm);
        assert!(h.is_range_like());
        assert!(h.has_nominal_value());
        assert!((h.nominal - 2.0).abs() < 1e-9);
    }

    #[test]
    fn convex_ring_reaching_its_major_radius_is_an_error() {
        let mut t = TorusData {
            minor: Dc::exact(5.0),
            major: Dc::exact(4.0),
            ..TorusData::default()
        };
        t.set_top_angle(&Dc::exact(0.0));
        t.set_sweep_angle(&Dc::exact(-1.0));
        assert_eq!(t.is_convex(), Some(true));
        assert!(t.is_convex_self_intersecting());
        let mut errs = Vec::new();
        t.errors(&mut errs);
        assert!(errs.contains(&SegmentError::ConvexSelfIntersecting));
    }

    #[test]
    fn legacy_xml_reads_exact_angles_and_writes_them_back() {
        let e = Element::new("segment")
            .attr("isExpanding", "Contracting")
            .attr("topAngle", "3.141593")
            .attr("sweepAngle", "1.570796");
        let mut t = TorusData::default();
        t.read_xml(&e, 9).unwrap();
        assert_eq!(t.radial_change, RadialChange::Decreasing);
        assert!(t.top_angle.is_exact());
        let out = t.write_xml(Element::new("segment"), 9);
        assert_eq!(out.get("topAngle"), Some("3.141593"));
        assert_eq!(out.get("isConvex"), Some("0"));
        assert!(out.get("bottomAngle").is_some());
    }
}

//! NURBS surfaces: construction, validation, data access and editing.

use cw_math::{Interval, Matrix4, Point3};

use crate::basis::{basis_functions, find_span, knot_vector_is_valid};
use crate::curve::{NurbsCurve3, range_slack, wrap};
use crate::error::{NurbsError, invalid};
use crate::point::{
    ControlPoint, Homogeneous, axpy, cache_is_exact, dehomogenize, homogeneous_points,
};
use crate::policy::{
    MAX_DEGREE, MIN_DEGREE, PERIODIC_REQUIRES_WRAPPED_POINTS, PROPERTIES_U_ERROR_NAME,
    closure_tolerance, output_properties, properties_input_valid, surface_point_index,
    weights_are_valid,
};
use crate::properties::NurbsSurfaceProperties;
use crate::spline::{Spline, periodic_parts};

/// A parameter direction of a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    /// The U direction (first parameter).
    U,
    /// The V direction (second parameter).
    V,
}

/// A NURBS surface (Fusion's `NurbsSurface`).
///
/// `count_u × count_v` control points stored U-major (see [`surface_point_index`]), a degree
/// and knot vector per direction (each following the curve rules), and optionally one weight
/// per control point. A direction is periodic when its input properties have the Periodic
/// flag; periodic directions use the wrapped encoding described on
/// [`NurbsCurve`](crate::NurbsCurve).
///
/// The control points, knots and weights are kept exactly as given.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurface {
    degree_u: usize,
    degree_v: usize,
    count_u: usize,
    count_v: usize,
    points: Vec<Point3>,
    weights: Option<Vec<f64>>,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    periodic_u: bool,
    periodic_v: bool,
    hw: Vec<Homogeneous>,
}

/// The full definition of a surface, as Fusion's `getData` returns it.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurfaceData {
    /// Degree in U.
    pub degree_u: usize,
    /// Degree in V.
    pub degree_v: usize,
    /// Control points along U.
    pub control_point_count_u: usize,
    /// Control points along V.
    pub control_point_count_v: usize,
    /// Control points, U-major.
    pub control_points: Vec<Point3>,
    /// U knots.
    pub knots_u: Vec<f64>,
    /// V knots.
    pub knots_v: Vec<f64>,
    /// Weights; empty for a non-rational surface.
    pub weights: Vec<f64>,
    /// U properties (see [`output_properties`]).
    pub properties_u: NurbsSurfaceProperties,
    /// V properties.
    pub properties_v: NurbsSurfaceProperties,
}

/// Validates a surface definition in Fusion's argument order.
#[allow(clippy::too_many_arguments)]
fn validate(
    degree_u: usize,
    degree_v: usize,
    count_u: usize,
    count_v: usize,
    points: &[Point3],
    knots_u: &[f64],
    knots_v: &[f64],
    weights: &[f64],
    properties_u: NurbsSurfaceProperties,
    properties_v: NurbsSurfaceProperties,
) -> Result<(), NurbsError> {
    if !(MIN_DEGREE..=MAX_DEGREE).contains(&degree_u) {
        return invalid("degreeU");
    }
    if !(MIN_DEGREE..=MAX_DEGREE).contains(&degree_v) {
        return invalid("degreeV");
    }
    if count_u <= degree_u {
        return invalid("controlPointCountU");
    }
    if count_v <= degree_v {
        return invalid("controlPointCountV");
    }
    if count_u.checked_mul(count_v) != Some(points.len())
        || points.iter().any(|p| !ControlPoint::is_finite(*p))
    {
        return invalid("controlPoints");
    }
    if !knot_vector_is_valid(knots_u, degree_u, count_u) {
        return invalid("knotsU");
    }
    if !knot_vector_is_valid(knots_v, degree_v, count_v) {
        return invalid("knotsV");
    }
    if !weights.is_empty() && (weights.len() != points.len() || !weights_are_valid(weights)) {
        return invalid("weights");
    }
    if !properties_input_valid(properties_u) {
        return invalid(PROPERTIES_U_ERROR_NAME);
    }
    if !properties_input_valid(properties_v) {
        return invalid("PropertiesV");
    }
    Ok(())
}

impl NurbsSurface {
    // ----- construction -----

    /// Fusion's `NurbsSurface.create`.
    ///
    /// `weights` is empty for a non-rational surface, otherwise one per control point. A
    /// direction is periodic when its properties contain
    /// [`NurbsSurfaceProperties::PERIODIC`]; the other flags are descriptive on input (the
    /// reported properties are computed, see [`properties_u`](Self::properties_u)).
    ///
    /// # Errors
    /// In argument order: `invalid argument degreeU` / `degreeV` (outside 1 to
    /// [`MAX_DEGREE`]), `controlPointCountU` / `controlPointCountV` (not above the degree),
    /// `controlPoints` (count not `count_u · count_v`, or a non-finite coordinate),
    /// `knotsU` / `knotsV` (see [`knot_vector_is_valid`]), `weights`, and `PropertiesV` (see
    /// [`properties_input_valid`]). `controlPoints` is also refused when no common scale of
    /// the weights keeps every `weight · coordinate` product finite and nonzero (see
    /// [`cache_is_exact`]).
    #[allow(clippy::too_many_arguments)]
    pub fn create(
        degree_u: usize,
        degree_v: usize,
        control_point_count_u: usize,
        control_point_count_v: usize,
        control_points: &[Point3],
        knots_u: &[f64],
        knots_v: &[f64],
        weights: &[f64],
        properties_u: NurbsSurfaceProperties,
        properties_v: NurbsSurfaceProperties,
    ) -> Result<Self, NurbsError> {
        validate(
            degree_u,
            degree_v,
            control_point_count_u,
            control_point_count_v,
            control_points,
            knots_u,
            knots_v,
            weights,
            properties_u,
            properties_v,
        )?;
        let s = Self::from_parts(
            [degree_u, degree_v],
            [control_point_count_u, control_point_count_v],
            control_points.to_vec(),
            (!weights.is_empty()).then(|| weights.to_vec()),
            [knots_u.to_vec(), knots_v.to_vec()],
            [
                properties_u.contains(NurbsSurfaceProperties::PERIODIC),
                properties_v.contains(NurbsSurfaceProperties::PERIODIC),
            ],
        );
        if !cache_is_exact(control_points, &s.hw) {
            return invalid("controlPoints");
        }
        if PERIODIC_REQUIRES_WRAPPED_POINTS {
            for dir in [Direction::U, Direction::V] {
                if s.periodic(dir)
                    && !s
                        .lines(dir)
                        .iter()
                        .all(|l| l.is_wrapped_periodic(closure_tolerance()))
                {
                    return invalid("controlPoints");
                }
            }
        }
        Ok(s)
    }

    fn from_parts(
        degree: [usize; 2],
        count: [usize; 2],
        points: Vec<Point3>,
        weights: Option<Vec<f64>>,
        knots: [Vec<f64>; 2],
        periodic: [bool; 2],
    ) -> Self {
        let hw = homogeneous_points(&points, weights.as_deref());
        let [knots_u, knots_v] = knots;
        Self {
            degree_u: degree[0],
            degree_v: degree[1],
            count_u: count[0],
            count_v: count[1],
            points,
            weights,
            knots_u,
            knots_v,
            periodic_u: periodic[0],
            periodic_v: periodic[1],
            hw,
        }
    }

    fn from_homogeneous(
        degree: [usize; 2],
        count: [usize; 2],
        hw: Vec<Homogeneous>,
        rational: bool,
        knots: [Vec<f64>; 2],
        periodic: [bool; 2],
    ) -> Self {
        let points = hw
            .iter()
            .map(|&h| Point3::from_xyz(dehomogenize(h, rational)))
            .collect();
        let weights = rational.then(|| hw.iter().map(|h| h[3]).collect());
        let hw = if rational {
            hw
        } else {
            hw.iter().map(|h| [h[0], h[1], h[2], 1.0]).collect()
        };
        let [knots_u, knots_v] = knots;
        Self {
            degree_u: degree[0],
            degree_v: degree[1],
            count_u: count[0],
            count_v: count[1],
            points,
            weights,
            knots_u,
            knots_v,
            periodic_u: periodic[0],
            periodic_v: periodic[1],
            hw,
        }
    }

    // ----- data access -----

    /// Fusion's `getData`.
    #[must_use]
    pub fn get_data(&self) -> NurbsSurfaceData {
        NurbsSurfaceData {
            degree_u: self.degree_u,
            degree_v: self.degree_v,
            control_point_count_u: self.count_u,
            control_point_count_v: self.count_v,
            control_points: self.points.clone(),
            knots_u: self.knots_u.clone(),
            knots_v: self.knots_v.clone(),
            weights: self.weights.clone().unwrap_or_default(),
            properties_u: self.properties_u(),
            properties_v: self.properties_v(),
        }
    }

    /// Fusion's `set`: replaces the whole definition (same arguments and rules as
    /// [`create`](Self::create)). On failure the surface is unchanged.
    ///
    /// # Errors
    /// As [`create`](Self::create).
    #[allow(clippy::too_many_arguments)]
    pub fn set(
        &mut self,
        degree_u: usize,
        degree_v: usize,
        control_point_count_u: usize,
        control_point_count_v: usize,
        control_points: &[Point3],
        knots_u: &[f64],
        knots_v: &[f64],
        weights: &[f64],
        properties_u: NurbsSurfaceProperties,
        properties_v: NurbsSurfaceProperties,
    ) -> Result<(), NurbsError> {
        *self = Self::create(
            degree_u,
            degree_v,
            control_point_count_u,
            control_point_count_v,
            control_points,
            knots_u,
            knots_v,
            weights,
            properties_u,
            properties_v,
        )?;
        Ok(())
    }

    /// Degree in U.
    #[inline]
    #[must_use]
    pub fn degree_u(&self) -> usize {
        self.degree_u
    }

    /// Degree in V.
    #[inline]
    #[must_use]
    pub fn degree_v(&self) -> usize {
        self.degree_v
    }

    /// Control points along U.
    #[inline]
    #[must_use]
    pub fn control_point_count_u(&self) -> usize {
        self.count_u
    }

    /// Control points along V.
    #[inline]
    #[must_use]
    pub fn control_point_count_v(&self) -> usize {
        self.count_v
    }

    /// Number of U knots.
    #[inline]
    #[must_use]
    pub fn knot_count_u(&self) -> usize {
        self.knots_u.len()
    }

    /// Number of V knots.
    #[inline]
    #[must_use]
    pub fn knot_count_v(&self) -> usize {
        self.knots_v.len()
    }

    /// Control points, U-major.
    #[inline]
    #[must_use]
    pub fn control_points(&self) -> &[Point3] {
        &self.points
    }

    /// Control point `(i, j)` (`i` along U, `j` along V).
    ///
    /// # Panics
    /// When the index is out of range.
    #[inline]
    #[must_use]
    pub fn control_point(&self, i: usize, j: usize) -> Point3 {
        assert!(i < self.count_u && j < self.count_v);
        self.points[surface_point_index(i, j, self.count_v)]
    }

    /// U knots.
    #[inline]
    #[must_use]
    pub fn knots_u(&self) -> &[f64] {
        &self.knots_u
    }

    /// V knots.
    #[inline]
    #[must_use]
    pub fn knots_v(&self) -> &[f64] {
        &self.knots_v
    }

    /// Weights, `None` for a non-rational surface.
    #[inline]
    #[must_use]
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// Homogeneous control points `(w·x, w·y, w·z, w)` used for evaluation, indexed like
    /// [`control_point`](Self::control_point) (`i` along U, `j` along V). The weights are the
    /// given ones, except that extreme weights are rescaled by an exact power of two (see
    /// [`weight_scale`](crate::policy::weight_scale)).
    #[inline]
    #[must_use]
    pub fn homogeneous_points(&self) -> &[Homogeneous] {
        &self.hw
    }

    /// True when the surface has weights.
    #[inline]
    #[must_use]
    pub fn is_rational(&self) -> bool {
        self.weights.is_some()
    }

    /// True when periodic in U.
    #[inline]
    #[must_use]
    pub fn is_periodic_u(&self) -> bool {
        self.periodic_u
    }

    /// True when periodic in V.
    #[inline]
    #[must_use]
    pub fn is_periodic_v(&self) -> bool {
        self.periodic_v
    }

    /// Reported U properties (see [`output_properties`]).
    #[must_use]
    pub fn properties_u(&self) -> NurbsSurfaceProperties {
        output_properties(self.periodic_u, self.is_closed_u(), self.is_rational())
    }

    /// Reported V properties (see [`output_properties`]).
    #[must_use]
    pub fn properties_v(&self) -> NurbsSurfaceProperties {
        output_properties(self.periodic_v, self.is_closed_v(), self.is_rational())
    }

    /// U parameter range `[knots_u[degree_u], knots_u[count_u]]`.
    #[inline]
    #[must_use]
    pub fn u_range(&self) -> Interval {
        Interval::new(self.knots_u[self.degree_u], self.knots_u[self.count_u])
    }

    /// V parameter range `[knots_v[degree_v], knots_v[count_v]]`.
    #[inline]
    #[must_use]
    pub fn v_range(&self) -> Interval {
        Interval::new(self.knots_v[self.degree_v], self.knots_v[self.count_v])
    }

    /// U period, `None` when not periodic in U.
    #[inline]
    #[must_use]
    pub fn period_u(&self) -> Option<f64> {
        self.periodic_u.then(|| self.u_range().length())
    }

    /// V period, `None` when not periodic in V.
    #[inline]
    #[must_use]
    pub fn period_v(&self) -> Option<f64> {
        self.periodic_v.then(|| self.v_range().length())
    }

    /// True when periodic in U, or the iso curves at the two ends of the U range coincide
    /// within [`closure_tolerance`] (compared knot span by knot span along V, see
    /// [`ends_coincide`](Self::ends_coincide)).
    #[must_use]
    pub fn is_closed_u(&self) -> bool {
        self.periodic_u || self.ends_coincide(Direction::U)
    }

    /// True when periodic in V, or the iso curves at the two ends of the V range coincide.
    #[must_use]
    pub fn is_closed_v(&self) -> bool {
        self.periodic_v || self.ends_coincide(Direction::V)
    }

    /// Whether the two boundary iso curves of `dir` coincide: they are compared at
    /// `2 · degree + 3` evenly spaced parameters in every knot span of the other direction.
    /// Inside one span the difference of the two curves is a polynomial (for rational
    /// surfaces, its numerator is one of degree `2 · degree`), so these samples bound it on
    /// the whole span, and a difference between samples cannot go unnoticed.
    fn ends_coincide(&self, dir: Direction) -> bool {
        let (ur, vr) = (self.u_range(), self.v_range());
        let (p_other, count_other, knots_other) = match dir {
            Direction::U => (self.degree_v, self.count_v, &self.knots_v),
            Direction::V => (self.degree_u, self.count_u, &self.knots_u),
        };
        let (fixed_count, fixed_deg, fixed_knots, fixed_range) = match dir {
            Direction::U => (self.count_u, self.degree_u, &self.knots_u, ur),
            Direction::V => (self.count_v, self.degree_v, &self.knots_v, vr),
        };
        let s0 = find_span(fixed_deg, fixed_knots, fixed_count, fixed_range.start);
        let s1 = find_span(fixed_deg, fixed_knots, fixed_count, fixed_range.end);
        let m = 2 * p_other + 2;
        let tol = closure_tolerance();
        (p_other..count_other)
            .filter(|&k| knots_other[k] < knots_other[k + 1])
            .all(|k| {
                let (a, b) = (knots_other[k], knots_other[k + 1]);
                (0..=m).all(|i| {
                    let t = if i == m {
                        b
                    } else {
                        a + (b - a) * (i as f64 / m as f64)
                    };
                    let (x, y) = match dir {
                        Direction::U => (
                            self.eval_spans_unchecked(s0, k, fixed_range.start, t, 0),
                            self.eval_spans_unchecked(s1, k, fixed_range.end, t, 0),
                        ),
                        Direction::V => (
                            self.eval_spans_unchecked(k, s0, t, fixed_range.start, 0),
                            self.eval_spans_unchecked(k, s1, t, fixed_range.end, 0),
                        ),
                    };
                    let d2: f64 = (0..3).map(|c| (x[0][0][c] - y[0][0][c]).powi(2)).sum();
                    d2 <= tol * tol
                })
            })
    }

    /// Parameter values in `dir` where the surface degenerates to a point: an end of the
    /// parameter range whose boundary iso curve collapses, i.e. all the control points of that
    /// iso curve coincide within [`closure_tolerance`]. For a clamped end those are the
    /// boundary row of control points; for an unclamped end they are blended from the rows
    /// of the boundary span. Collapsed iso curves inside the range are not reported (see the
    /// crate's `UNCERTAIN.md`).
    #[must_use]
    pub fn singular_parameters(&self, dir: Direction) -> ([f64; 2], usize) {
        let (p, count, knots, other_count) = match dir {
            Direction::U => (self.degree_u, self.count_u, &self.knots_u, self.count_v),
            Direction::V => (self.degree_v, self.count_v, &self.knots_v, self.count_u),
        };
        let tol = closure_tolerance();
        let collapsed = |t: f64| {
            let span = find_span(p, knots, count, t);
            let mut n = [0.0; MAX_DEGREE + 1];
            basis_functions(p, knots, span, t, &mut n);
            let iso_point = |k: usize| {
                let mut acc = [0.0; 4];
                for (r, &nr) in n.iter().enumerate().take(p + 1) {
                    let i = span - p + r;
                    let idx = match dir {
                        Direction::U => surface_point_index(i, k, self.count_v),
                        Direction::V => surface_point_index(k, i, self.count_v),
                    };
                    acc = axpy(acc, nr, self.hw[idx]);
                }
                [acc[0] / acc[3], acc[1] / acc[3], acc[2] / acc[3]]
            };
            let first = iso_point(0);
            (1..other_count).all(|k| {
                let q = iso_point(k);
                (0..3).map(|c| (q[c] - first[c]).powi(2)).sum::<f64>() <= tol * tol
            })
        };
        let (start, end) = (knots[p], knots[count]);
        let mut out = [0.0; 2];
        let mut n = 0;
        if collapsed(start) {
            out[n] = start;
            n += 1;
        }
        if collapsed(end) {
            out[n] = end;
            n += 1;
        }
        (out, n)
    }

    // ----- evaluation -----

    /// Maps parameters into the ranges (wrap periodic, clamp the slack).
    #[inline]
    pub fn map_uv(&self, u: f64, v: f64) -> (f64, f64) {
        let (ur, vr) = (self.u_range(), self.v_range());
        let u = if self.periodic_u {
            wrap(u, ur.start, ur.length())
        } else {
            ur.clamp(u)
        };
        let v = if self.periodic_v {
            wrap(v, vr.start, vr.length())
        } else {
            vr.clamp(v)
        };
        (u, v)
    }

    /// Knot spans of mapped parameters (see [`map_uv`](Self::map_uv)).
    #[inline]
    pub fn spans(&self, u: f64, v: f64) -> (usize, usize) {
        (
            find_span(self.degree_u, &self.knots_u, self.count_u, u),
            find_span(self.degree_v, &self.knots_v, self.count_v, v),
        )
    }

    /// Cartesian derivatives `S[k][l]` for `k + l <= order` at mapped parameters.
    #[inline]
    pub fn eval_mapped(&self, u: f64, v: f64, order: usize) -> [[[f64; 3]; 4]; 4] {
        let (su, sv) = self.spans(u, v);
        self.eval_spans_unchecked(su, sv, u, v, order)
    }

    /// As [`eval_mapped`](Self::eval_mapped) with known spans (see [`spans`](Self::spans)).
    /// At a knot of multiplicity above zero the derivatives are the one-sided ones of the span.
    ///
    /// # Errors
    /// `invalid argument span` when either span is outside its direction's active range
    /// (`[degree, count - 1]`) or covers a zero-width knot interval, and `invalid argument
    /// parameter` when `u` or `v` is outside the selected span's closed interval. Both sides
    /// of a knot stay evaluable at the knot itself, from their own span.
    #[inline]
    pub fn eval_spans(
        &self,
        su: usize,
        sv: usize,
        u: f64,
        v: f64,
        order: usize,
    ) -> Result<[[[f64; 3]; 4]; 4], NurbsError> {
        if su < self.degree_u
            || su >= self.count_u
            || self.knots_u[su] >= self.knots_u[su + 1]
            || sv < self.degree_v
            || sv >= self.count_v
            || self.knots_v[sv] >= self.knots_v[sv + 1]
        {
            return invalid("span");
        }
        let ok = u >= self.knots_u[su]
            && u <= self.knots_u[su + 1]
            && v >= self.knots_v[sv]
            && v <= self.knots_v[sv + 1];
        if !ok {
            return invalid("parameter");
        }
        Ok(self.eval_spans_unchecked(su, sv, u, v, order))
    }

    /// Unchecked explicit-span kernel. Internal callers derive the spans with
    /// [`find_span`](crate::basis::find_span) (or [`find_span_hinted`]) from parameters
    /// inside the range, which guarantees active, non-degenerate spans containing them.
    ///
    /// A cache rescued away from an underflow whose Cartesian quotient is finite while its
    /// homogeneous accumulation overflows is re-evaluated on a scaled copy (see
    /// [`with_eval_headroom`](crate::point::with_eval_headroom) and the note on
    /// [`eval_span_unchecked`](NurbsCurve::eval_span_unchecked)).
    #[inline]
    pub(crate) fn eval_spans_unchecked(
        &self,
        su: usize,
        sv: usize,
        u: f64,
        v: f64,
        order: usize,
    ) -> [[[f64; 3]; 4]; 4] {
        let rational = self.weights.is_some();
        crate::point::with_eval_headroom(
            rational,
            &self.hw,
            |cache| {
                let h = crate::eval::surface_hders(
                    self.degree_u,
                    self.degree_v,
                    &self.knots_u,
                    &self.knots_v,
                    cache,
                    self.count_v,
                    su,
                    sv,
                    u,
                    v,
                    order,
                );
                crate::eval::rational_surface_ders(&h, order, rational)
            },
            |s| s.iter().flatten().flatten().all(|c| c.is_finite()),
            |out, s| {
                for block in out.iter_mut() {
                    for row in block.iter_mut() {
                        for c in row.iter_mut() {
                            *c *= s;
                        }
                    }
                }
            },
        )
    }

    // ----- editing -----

    /// Splines along `dir`: one per control-point line in the other direction.
    fn lines(&self, dir: Direction) -> Vec<Spline> {
        match dir {
            Direction::U => (0..self.count_v)
                .map(|j| Spline {
                    degree: self.degree_u,
                    knots: self.knots_u.clone(),
                    cps: (0..self.count_u)
                        .map(|i| self.hw[surface_point_index(i, j, self.count_v)])
                        .collect(),
                })
                .collect(),
            Direction::V => (0..self.count_u)
                .map(|i| Spline {
                    degree: self.degree_v,
                    knots: self.knots_v.clone(),
                    cps: self.hw[i * self.count_v..(i + 1) * self.count_v].to_vec(),
                })
                .collect(),
        }
    }

    /// Rebuilds from lines along `dir` (all with the same knots), keeping the other direction.
    fn with_lines(&self, dir: Direction, lines: Vec<Spline>, periodic: bool) -> Self {
        let rational = self.is_rational();
        let first = &lines[0];
        let (deg, knots, n) = (first.degree, first.knots.clone(), first.cps.len());
        match dir {
            Direction::U => {
                let cv = self.count_v;
                let mut hw = vec![[0.0; 4]; n * cv];
                for (j, l) in lines.iter().enumerate() {
                    for (i, &h) in l.cps.iter().enumerate() {
                        hw[surface_point_index(i, j, cv)] = h;
                    }
                }
                Self::from_homogeneous(
                    [deg, self.degree_v],
                    [n, cv],
                    hw,
                    rational,
                    [knots, self.knots_v.clone()],
                    [periodic, self.periodic_v],
                )
            }
            Direction::V => {
                let cu = self.count_u;
                let mut hw = Vec::with_capacity(cu * n);
                for l in &lines {
                    hw.extend_from_slice(&l.cps);
                }
                Self::from_homogeneous(
                    [self.degree_u, deg],
                    [cu, n],
                    hw,
                    rational,
                    [self.knots_u.clone(), knots],
                    [self.periodic_u, periodic],
                )
            }
        }
    }

    fn range(&self, dir: Direction) -> Interval {
        match dir {
            Direction::U => self.u_range(),
            Direction::V => self.v_range(),
        }
    }

    fn periodic(&self, dir: Direction) -> bool {
        match dir {
            Direction::U => self.periodic_u,
            Direction::V => self.periodic_v,
        }
    }

    fn edit_parameter(&self, dir: Direction, t: f64) -> Result<f64, NurbsError> {
        if !t.is_finite() {
            return invalid("parameter");
        }
        let r = self.range(dir);
        if self.periodic(dir) {
            return Ok(wrap(t, r.start, r.length()));
        }
        let slack = range_slack(r.start, r.end);
        if t < r.start - slack || t > r.end + slack {
            return invalid("parameter");
        }
        Ok(r.clamp(t))
    }

    /// Inserts the knot `t` in direction `dir` up to `times` times (capped at the degree).
    /// The geometry is unchanged; that direction stops being periodic when a knot is
    /// inserted. Returns the number of insertions.
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite or out-of-range `t`.
    pub fn insert_knot(
        &mut self,
        dir: Direction,
        t: f64,
        times: usize,
    ) -> Result<usize, NurbsError> {
        let t = self.edit_parameter(dir, t)?;
        let mut lines = self.lines(dir);
        let mut n = 0;
        for l in &mut lines {
            n = l.insert_knot(t, times);
        }
        if n > 0 && !lines.iter().all(Spline::is_valid) {
            return invalid("parameter");
        }
        if n > 0 {
            *self = self.with_lines(dir, lines, false);
        }
        Ok(n)
    }

    /// Raises the degree in direction `dir` by `by` without changing the geometry. That
    /// direction is clamped first and stops being periodic.
    ///
    /// # Errors
    /// `invalid argument degreeU` / `degreeV` when the new degree would exceed
    /// [`MAX_DEGREE`].
    pub fn elevate_degree(&mut self, dir: Direction, by: usize) -> Result<(), NurbsError> {
        if by == 0 {
            return Ok(());
        }
        let (deg, name) = match dir {
            Direction::U => (self.degree_u, "degreeU"),
            Direction::V => (self.degree_v, "degreeV"),
        };
        if by > MAX_DEGREE - deg {
            return invalid(name);
        }
        let r = self.range(dir);
        let lines: Vec<Spline> = self
            .lines(dir)
            .into_iter()
            .map(|l| l.sub_spline(r.start, r.end).elevate_degree(by))
            .collect();
        if !lines.iter().all(Spline::is_valid) {
            return invalid(name);
        }
        *self = self.with_lines(dir, lines, false);
        Ok(())
    }

    /// The patch over `[u0, u1] × [v0, v1]`, clamped and keeping the original parameters. A
    /// periodic direction wraps (an end at or before its start runs through the seam).
    ///
    /// # Errors
    /// `invalid argument parameter` for non-finite or out-of-range parameters, or an empty
    /// range in a non-periodic direction.
    pub fn extract(&self, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<Self, NurbsError> {
        let mut s = self.clone();
        for (dir, a, b) in [(Direction::U, u0, u1), (Direction::V, v0, v1)] {
            let a = s.edit_parameter(dir, a)?;
            let b = s.edit_parameter(dir, b)?;
            let lines = if s.periodic(dir) {
                periodic_parts(&s.lines(dir), a, b, closure_tolerance())
            } else {
                if b <= a {
                    return invalid("parameter");
                }
                s.lines(dir)
                    .into_iter()
                    .map(|l| l.sub_spline(a, b))
                    .collect()
            };
            if !lines.iter().all(Spline::is_valid) {
                return invalid("parameter");
            }
            s = s.with_lines(dir, lines, false);
        }
        Ok(s)
    }

    /// Reverses direction `dir` in place (control-point order flipped, knots mirrored over
    /// the range), keeping the shape.
    ///
    /// Errors with `invalid argument knots` when the mirrored knot vector is not a valid knot
    /// vector (mirroring can carry an exterior knot out of the finite range or collapse
    /// distinct knots onto one another), or when mirroring collapses a nonzero-width active
    /// span to zero width, which would silently drop the polynomial piece that span carried,
    /// and leaves the surface unchanged.
    pub fn reverse(&mut self, dir: Direction) -> Result<(), NurbsError> {
        let r = self.range(dir);
        let periodic = self.periodic(dir);
        let lines: Vec<Spline> = self
            .lines(dir)
            .into_iter()
            .map(|l| l.reversed(|k| crate::policy::reversed_knot(r.start, r.end, k)))
            .collect();
        let first = &lines[0];
        if !knot_vector_is_valid(&first.knots, first.degree, first.cps.len()) {
            return invalid("knots");
        }
        // As in `NurbsCurve::reverse`: reject when mirroring collapses a nonzero-width
        // active span to zero width. All lines along `dir` share its knots, so the first
        // line's mirrored knots represent the whole direction.
        let old = match dir {
            Direction::U => self.knots_u(),
            Direction::V => self.knots_v(),
        };
        let m = first.knots.len();
        if (first.degree..first.cps.len())
            .any(|s| old[s] < old[s + 1] && !(first.knots[m - 2 - s] < first.knots[m - 1 - s]))
        {
            return invalid("knots");
        }
        *self = self.with_lines(dir, lines, periodic);
        Ok(())
    }

    /// The same surface with U and V swapped.
    #[must_use]
    pub fn transposed(&self) -> Self {
        let (cu, cv) = (self.count_u, self.count_v);
        let mut hw = Vec::with_capacity(cu * cv);
        for j in 0..cv {
            for i in 0..cu {
                hw.push(self.hw[surface_point_index(i, j, cv)]);
            }
        }
        let mut out = Self::from_homogeneous(
            [self.degree_v, self.degree_u],
            [cv, cu],
            hw,
            self.is_rational(),
            [self.knots_v.clone(), self.knots_u.clone()],
            [self.periodic_v, self.periodic_u],
        );
        // Keep the exact input points and weights.
        let mut pts = Vec::with_capacity(cu * cv);
        let mut ws = self.weights.as_ref().map(|_| Vec::with_capacity(cu * cv));
        for j in 0..cv {
            for i in 0..cu {
                let k = surface_point_index(i, j, cv);
                pts.push(self.points[k]);
                if let (Some(ws), Some(w)) = (&mut ws, &self.weights) {
                    ws.push(w[k]);
                }
            }
        }
        out.points = pts;
        out.weights = ws;
        out
    }

    /// The exact iso curve with the parameter of direction `fixed` held at `t`: `fixed = U`
    /// gives the curve running along V at `u = t`, and the reverse. The curve keeps the
    /// running direction's degree, knots and periodicity.
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite or out-of-range `t`.
    pub fn iso_curve(&self, fixed: Direction, t: f64) -> Result<NurbsCurve3, NurbsError> {
        let t = self.edit_parameter(fixed, t)?;
        let (p, count, knots) = match fixed {
            Direction::U => (self.degree_u, self.count_u, &self.knots_u),
            Direction::V => (self.degree_v, self.count_v, &self.knots_v),
        };
        let span = find_span(p, knots, count, t);
        let mut n = [0.0; MAX_DEGREE + 1];
        basis_functions(p, knots, span, t, &mut n);
        let (other_count, other_deg, other_knots, other_periodic) = match fixed {
            Direction::U => (self.count_v, self.degree_v, &self.knots_v, self.periodic_v),
            Direction::V => (self.count_u, self.degree_u, &self.knots_u, self.periodic_u),
        };
        let cps: Vec<Homogeneous> = (0..other_count)
            .map(|k| {
                let mut acc = [0.0; 4];
                for (r, &nr) in n.iter().enumerate().take(p + 1) {
                    let i = span - p + r;
                    let idx = match fixed {
                        Direction::U => surface_point_index(i, k, self.count_v),
                        Direction::V => surface_point_index(k, i, self.count_v),
                    };
                    acc = axpy(acc, nr, self.hw[idx]);
                }
                acc
            })
            .collect();
        Ok(NurbsCurve3::from_spline(
            Spline {
                degree: other_deg,
                knots: other_knots.clone(),
                cps,
            },
            self.is_rational(),
            other_periodic,
        ))
    }

    /// Fusion's `transformBy`: transforms the surface by `m` in place.
    ///
    /// An affine matrix (bottom row `0 0 0 1`) maps the control points and keeps the weights.
    /// Any other matrix is applied to the homogeneous control points, which is exact for
    /// projective maps; the surface then becomes rational.
    ///
    /// # Errors
    /// `invalid argument matrix` when the result is not a valid surface (a non-finite point or
    /// a weight that is not positive). The surface is then unchanged.
    pub fn transform_by(&mut self, m: &Matrix4) -> Result<(), NurbsError> {
        if Point3::matrix_is_affine(m) {
            let points: Vec<Point3> = self.points.iter().map(|p| m.transform_point(*p)).collect();
            if !points.iter().all(|p| ControlPoint::is_finite(*p)) {
                return invalid("matrix");
            }
            self.hw = homogeneous_points(&points, self.weights.as_deref());
            self.points = points;
            return Ok(());
        }
        let hw: Vec<Homogeneous> = self
            .hw
            .iter()
            .map(|&h| Point3::transform_homogeneous(h, m))
            .collect();
        let weights: Vec<f64> = hw.iter().map(|h| h[3]).collect();
        if !weights_are_valid(&weights) || !hw.iter().all(|h| h.iter().all(|x| x.is_finite())) {
            return invalid("matrix");
        }
        *self = Self::from_homogeneous(
            [self.degree_u, self.degree_v],
            [self.count_u, self.count_v],
            hw,
            true,
            [self.knots_u.clone(), self.knots_v.clone()],
            [self.periodic_u, self.periodic_v],
        );
        Ok(())
    }
}

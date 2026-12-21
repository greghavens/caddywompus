//! [`SurfaceEvaluator`] implementation for NURBS surfaces.

use cw_compute::{Compute, Target};
use cw_math::eval::{
    EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator, check_batch, check_uv,
};
use cw_math::{Interval, Point2, Point3, Vector3};

use crate::basis::find_span_hinted;
use crate::candidates::Candidates;
use crate::curve_eval::{
    COMPUTE_BATCH_MIN, PROJECTION_HIT_TOLERANCE, PROJECTION_MAX_LEVELS, PROJECTION_SAMPLE_BUDGET,
};
use crate::eval::MAX_DERIVATIVE_ORDER;
use crate::point::{Homogeneous, axpy};
use crate::surface::{Direction, NurbsSurface};

/// Samples per knot span and direction used to seed the closest-point search.
#[inline]
fn samples_per_span(degree: usize) -> usize {
    (degree + 2).max(3)
}

/// Number of sampled regions per knot-span patch refined by Newton iteration.
const PATCH_CANDIDATES: usize = 4;

/// Largest number of samples along V per patch row: the sampling of the highest degree after
/// every refinement level, plus one.
const ROW_CAPACITY: usize = (crate::policy::MAX_DEGREE + 2) * (1 << PROJECTION_MAX_LEVELS) + 1;

/// A projection result: `(distance², u, v, U span, V span)`.
type Projection = (f64, f64, f64, usize, usize);

/// Maximum Newton iterations of the surface projection.
const PROJECTION_MAX_ITERATIONS: usize = 50;

#[inline]
fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

impl NurbsSurface {
    #[inline]
    fn dist2(&self, su: usize, sv: usize, u: f64, v: f64, q: [f64; 3]) -> f64 {
        let s = self.eval_spans_unchecked(su, sv, u, v, 0)[0][0];
        (0..3).map(|i| (s[i] - q[i]).powi(2)).sum()
    }

    /// Projected Newton iteration on the closest-point conditions `(S − q)·Su = 0`,
    /// `(S − q)·Sv = 0` inside one knot-span patch (its own polynomial piece, box-constrained
    /// to the patch), with a gradient fallback and step halving so the distance never
    /// increases. Returns `(u, v, distance²)`.
    fn refine_projection(
        &self,
        q: [f64; 3],
        u0: f64,
        v0: f64,
        su_span: usize,
        sv_span: usize,
        max_step: (f64, f64),
    ) -> (f64, f64, f64) {
        let (ku, kv) = (self.knots_u(), self.knots_v());
        let ur = Interval::new(ku[su_span], ku[su_span + 1]);
        let vr = Interval::new(kv[sv_span], kv[sv_span + 1]);
        let (mut u, mut v) = (u0, v0);
        let mut d2 = self.dist2(su_span, sv_span, u, v, q);
        for _ in 0..PROJECTION_MAX_ITERATIONS {
            let s = self.eval_spans_unchecked(su_span, sv_span, u, v, 2);
            let r = v3(s[0][0]) - v3(q);
            let (su, sv) = (v3(s[1][0]), v3(s[0][1]));
            let (suu, suv, svv) = (v3(s[2][0]), v3(s[1][1]), v3(s[0][2]));
            let mut gu = r.dot(su);
            let mut gv = r.dot(sv);
            // Directions blocked by the patch boundary (descent would leave the box).
            let fix_u = (u <= ur.start && gu > 0.0) || (u >= ur.end && gu < 0.0);
            let fix_v = (v <= vr.start && gv > 0.0) || (v >= vr.end && gv < 0.0);
            if fix_u {
                gu = 0.0;
            }
            if fix_v {
                gv = 0.0;
            }
            if gu == 0.0 && gv == 0.0 {
                break;
            }
            let a = su.dot(su) + r.dot(suu);
            let b = if fix_u || fix_v {
                0.0
            } else {
                su.dot(sv) + r.dot(suv)
            };
            let c = sv.dot(sv) + r.dot(svv);
            let det = a * c - b * b;
            let newton_ok = (fix_u || a > 0.0) && (fix_v || c > 0.0) && det > 0.0
                || (fix_u && c > 0.0)
                || (fix_v && a > 0.0);
            let (mut du, mut dv) = if newton_ok && !(fix_u || fix_v) {
                ((-gu * c + gv * b) / det, (-gv * a + gu * b) / det)
            } else if newton_ok {
                (
                    if fix_u { 0.0 } else { -gu / a },
                    if fix_v { 0.0 } else { -gv / c },
                )
            } else {
                // Gradient step scaled by the first fundamental form's diagonal.
                let e = su.dot(su).max(f64::MIN_POSITIVE);
                let g = sv.dot(sv).max(f64::MIN_POSITIVE);
                (-gu / e, -gv / g)
            };
            // Trust region: at most one sampling cell per iteration, so the iteration stays in
            // the basin of the sample it started from.
            let scale = (max_step.0 / du.abs()).min(max_step.1 / dv.abs()).min(1.0);
            du *= scale;
            dv *= scale;
            let mut moved = false;
            for _ in 0..40 {
                let (nu, nv) = (ur.clamp(u + du), vr.clamp(v + dv));
                let nd2 = self.dist2(su_span, sv_span, nu, nv, q);
                if nd2 <= d2 {
                    moved = nu != u || nv != v;
                    u = nu;
                    v = nv;
                    d2 = nd2;
                    break;
                }
                du *= 0.5;
                dv *= 0.5;
            }
            let eps = 4.0 * f64::EPSILON;
            if !moved || (du.abs() <= eps * u.abs().max(1.0) && dv.abs() <= eps * v.abs().max(1.0))
            {
                break;
            }
        }
        (u, v, d2)
    }

    /// Fast path for points on the surface: starts Newton at the Greville abscissae of the
    /// nearest control point and returns `(distance², u, v, su, sv)` when it lands on the
    /// surface.
    fn greville_guess(&self, q: [f64; 3], mu: usize, mv: usize, hit: f64) -> Option<Projection> {
        let (pu, pv) = (self.degree_u(), self.degree_v());
        let (cu, cv) = (self.control_point_count_u(), self.control_point_count_v());
        let (ku, kv) = (self.knots_u(), self.knots_v());
        let mut nearest = (f64::INFINITY, 0);
        for (k, p) in self.control_points().iter().enumerate() {
            let d2 = (p.x - q[0]).powi(2) + (p.y - q[1]).powi(2) + (p.z - q[2]).powi(2);
            if d2 < nearest.0 {
                nearest = (d2, k);
            }
        }
        let (i, j) = (nearest.1 / cv, nearest.1 % cv);
        let u =
            NurbsSurface::u_range(self).clamp(ku[i + 1..=i + pu].iter().sum::<f64>() / pu as f64);
        let v =
            NurbsSurface::v_range(self).clamp(kv[j + 1..=j + pv].iter().sum::<f64>() / pv as f64);
        let si = crate::basis::find_span(pu, ku, cu, u);
        let sj = crate::basis::find_span(pv, kv, cv, v);
        let cell = (
            (ku[si + 1] - ku[si]) / mu as f64,
            (kv[sj + 1] - kv[sj]) / mv as f64,
        );
        let (ru, rv, d2) = self.refine_projection(q, u, v, si, sj, cell);
        (d2 <= hit).then_some((d2, ru, rv, si, sj))
    }

    /// Squared distance from `q` to the bounding box of the control points of patch
    /// `(si, sj)`: a lower bound of the distance to the patch (convex hull property), and the
    /// squared distance to the nearest of those control points (used to pick a first patch).
    fn patch_bound(&self, si: usize, sj: usize, q: [f64; 3]) -> (f64, f64) {
        let (pu, pv) = (self.degree_u(), self.degree_v());
        let cv = self.control_point_count_v();
        let pts = self.control_points();
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut near = f64::INFINITY;
        for i in si - pu..=si {
            for p in &pts[i * cv + sj - pv..=i * cv + sj] {
                let c = [p.x, p.y, p.z];
                near = near.min((0..3).map(|k| (c[k] - q[k]).powi(2)).sum());
                for k in 0..3 {
                    lo[k] = lo[k].min(c[k]);
                    hi[k] = hi[k].max(c[k]);
                }
            }
        }
        let bound = (0..3)
            .map(|k| {
                let d = (lo[k] - q[k]).max(q[k] - hi[k]).max(0.0);
                d * d
            })
            .sum();
        (bound, near)
    }

    /// Samples one patch on an `mu × mv` grid, refines the best local minima of the sampled
    /// distance (up to [`PATCH_CANDIDATES`]; a sample is a local minimum when it is not above
    /// any of its eight grid neighbours) by Newton iteration inside the patch and folds the
    /// results into `best`. Three grid rows are kept on the stack at a time.
    #[allow(clippy::too_many_arguments)]
    fn project_on_patch(
        &self,
        q: [f64; 3],
        si: usize,
        sj: usize,
        mu: usize,
        mv: usize,
        best: &mut Projection,
    ) {
        debug_assert!(mv < ROW_CAPACITY);
        let mv = mv.min(ROW_CAPACITY - 1);
        let (ku, kv) = (self.knots_u(), self.knots_v());
        let (ua, ub) = (ku[si], ku[si + 1]);
        let (va, vb) = (kv[sj], kv[sj + 1]);
        let at = |i: usize, m: usize, a: f64, b: f64| {
            if i == m {
                b
            } else {
                a + (b - a) * (i as f64 / m as f64)
            }
        };
        let mut rows = [[f64::INFINITY; ROW_CAPACITY]; 3];
        let sample_row = |i: usize, row: &mut [f64; ROW_CAPACITY]| {
            let u = at(i, mu, ua, ub);
            for (j, r) in row.iter_mut().enumerate().take(mv + 1) {
                *r = self.dist2(si, sj, u, at(j, mv, va, vb), q);
            }
        };
        let mut seeds: Candidates<(f64, f64), PATCH_CANDIDATES> = Candidates::new((0.0, 0.0));
        // rows[(i + 2) % 3] is row i − 1, rows[i % 3] row i, rows[(i + 1) % 3] row i + 1.
        sample_row(0, &mut rows[0]);
        for i in 0..=mu {
            if i < mu {
                sample_row(i + 1, &mut rows[(i + 1) % 3]);
            } else {
                rows[(i + 1) % 3] = [f64::INFINITY; ROW_CAPACITY];
            }
            if i == 0 {
                rows[2] = [f64::INFINITY; ROW_CAPACITY];
            }
            let (prev, cur, next) = (&rows[(i + 2) % 3], &rows[i % 3], &rows[(i + 1) % 3]);
            for j in 0..=mv {
                let d = cur[j];
                let lo = j.saturating_sub(1);
                let hi = (j + 1).min(mv);
                let is_min = (lo..=hi).all(|k| d <= prev[k] && d <= next[k] && d <= cur[k]);
                if is_min {
                    seeds.offer(d, (at(i, mu, ua, ub), at(j, mv, va, vb)), |_| false);
                }
            }
        }
        let cell = ((ub - ua) / mu as f64, (vb - va) / mv as f64);
        for &(_, (u, v)) in seeds.as_slice() {
            let (pu, pv, d2) = self.refine_projection(q, u, v, si, sj, cell);
            if d2 < best.0 || (d2 == best.0 && (pu, pv) < (best.1, best.2)) {
                *best = (d2, pu, pv, si, sj);
            }
        }
    }

    /// One projection pass with `mu × mv` samples per knot-span patch. Every patch whose
    /// control points may hold a point closer than the best found so far (starting from
    /// `best`) is sampled and its best regions refined. Returns the improved result.
    fn projection_pass(
        &self,
        q: [f64; 3],
        mu: usize,
        mv: usize,
        mut best: Projection,
    ) -> Projection {
        let (pu, pv) = (self.degree_u(), self.degree_v());
        let (cu, cv) = (self.control_point_count_u(), self.control_point_count_v());
        let (ku, kv) = (self.knots_u(), self.knots_v());
        // Start with the patch whose control points come closest, so pruning bites early.
        let mut first = ((f64::INFINITY, f64::INFINITY), pu, pv);
        for si in pu..cu {
            for sj in pv..cv {
                if ku[si] < ku[si + 1] && kv[sj] < kv[sj + 1] {
                    let lb = self.patch_bound(si, sj, q);
                    if lb.0 < first.0.0 || (lb.0 == first.0.0 && lb.1 < first.0.1) {
                        first = (lb, si, sj);
                    }
                }
            }
        }
        self.project_on_patch(q, first.1, first.2, mu, mv, &mut best);
        for si in pu..cu {
            if ku[si] >= ku[si + 1] {
                continue;
            }
            for sj in pv..cv {
                if kv[sj] >= kv[sj + 1] || (si, sj) == (first.1, first.2) {
                    continue;
                }
                if self.patch_bound(si, sj, q).0 > best.0 {
                    continue;
                }
                self.project_on_patch(q, si, sj, mu, mv, &mut best);
            }
        }
        best
    }

    /// Makes a projection result agree with the public evaluation convention: a point found
    /// on the upper edge of its patch in a direction where the public evaluation at that
    /// parameter gives a different point (a jump at a full-multiplicity knot, or the seam of
    /// periodic input that does not wrap) is reported at the parameter just below.
    fn settle_projection(&self, q: [f64; 3], (d2, u, v, su, sv): Projection) -> Point2 {
        let (ku, kv) = (self.knots_u(), self.knots_v());
        let public_d2 = |u: f64, v: f64| {
            let (mu, mv) = self.map_uv(u, v);
            let s = self.eval_mapped(mu, mv, 0)[0][0];
            (0..3).map(|i| (s[i] - q[i]).powi(2)).sum::<f64>()
        };
        let at_u_end = u >= ku[su + 1] && u > NurbsSurface::u_range(self).start;
        let at_v_end = v >= kv[sv + 1] && v > NurbsSurface::v_range(self).start;
        if !(at_u_end || at_v_end) {
            return Point2::new(u, v);
        }
        let pd2 = public_d2(u, v);
        if pd2 <= d2 + 1e-24 * (1.0 + d2) {
            return Point2::new(u, v);
        }
        let mut best = (pd2, u, v);
        let us = [u, if at_u_end { u.next_down() } else { u }];
        let vs = [v, if at_v_end { v.next_down() } else { v }];
        for &cu in &us {
            for &cv in &vs {
                let e = public_d2(cu, cv);
                if e < best.0 {
                    best = (e, cu, cv);
                }
            }
        }
        Point2::new(best.1, best.2)
    }

    /// Parameters of the surface point closest to `q`.
    ///
    /// Points on the surface are found directly by Newton iteration from the Greville
    /// abscissae of the nearest control point. Otherwise every knot-span patch whose
    /// control-point box may hold a closer point is sampled on a small grid (`degree + 2` per
    /// direction) and the best sample of each separate region is refined by projected Newton
    /// iteration inside the patch. Sampling is doubled (up to [`PROJECTION_MAX_LEVELS`]
    /// times, within [`PROJECTION_SAMPLE_BUDGET`]) until a pass finds the point on the
    /// surface. Allocation-free.
    #[must_use]
    pub fn closest_parameters(&self, q: Point3) -> Point2 {
        let q = [q.x, q.y, q.z];
        let qn = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
        let hit = (PROJECTION_HIT_TOLERANCE * (1.0 + qn)).powi(2);
        let (mut mu, mut mv) = (
            samples_per_span(self.degree_u()),
            samples_per_span(self.degree_v()),
        );
        if let Some(found) = self.greville_guess(q, mu, mv, hit) {
            return self.settle_projection(q, found);
        }
        let (pu, pv) = (self.degree_u(), self.degree_v());
        let start = (
            f64::INFINITY,
            self.knots_u()[pu],
            self.knots_v()[pv],
            pu,
            pv,
        );
        let mut best = self.projection_pass(q, mu, mv, start);
        let patches = (self.control_point_count_u() - pu) * (self.control_point_count_v() - pv);
        for _ in 0..PROJECTION_MAX_LEVELS {
            if best.0 <= hit || (2 * mu + 1) * (2 * mv + 1) * patches > PROJECTION_SAMPLE_BUDGET {
                break;
            }
            mu *= 2;
            mv *= 2;
            let next = self.projection_pass(q, mu, mv, best);
            best = next;
        }
        self.settle_projection(q, best)
    }

    fn to_derivatives(s: [[[f64; 3]; 4]; 4]) -> SurfaceDerivatives {
        SurfaceDerivatives {
            point: Point3::new(s[0][0][0], s[0][0][1], s[0][0][2]),
            du: v3(s[1][0]),
            dv: v3(s[0][1]),
            duu: v3(s[2][0]),
            duv: v3(s[1][1]),
            dvv: v3(s[0][2]),
            duuu: v3(s[3][0]),
            duuv: v3(s[2][1]),
            duvv: v3(s[1][2]),
            dvvv: v3(s[0][3]),
        }
    }

    /// Batch knot spans and zero-order basis functions through cw-compute (GPU backend when
    /// selected and available, CPU reference otherwise), then the tensor-product assembly of
    /// `surface_hders_k` at order 0 per element. The backend is selected once for the whole
    /// batch: every kernel call shares the one [`select`](cw_compute::select) result instead
    /// of probing again per call.
    ///
    /// The homogeneous control points are the stored ones
    /// ([`homogeneous_points`](NurbsSurface::homogeneous_points)) — exactly what
    /// `surface_hders_k` contracts — so the routed path is bit-identical to the serial one
    /// for every surface, including those built through `from_homogeneous` (projective
    /// `transform_by`, knot insertion, degree elevation, extraction). A rebuild from the
    /// Cartesian control points and weights would not be: the Cartesian points of a
    /// projectively transformed surface can be non-finite where the stored homogeneous
    /// values are not, and the rebuild would turn finite evaluations into infinities.
    fn compute_points(&self, uvs: &[Point2]) -> Result<Vec<Point3>, cw_compute::ComputeError> {
        let (du, dv) = (self.degree_u(), self.degree_v());
        let (cu, cv) = (self.control_point_count_u(), self.control_point_count_v());
        let hw = self.homogeneous_points();
        let count = uvs.len();
        let (ru, rv) = (du + 1, dv + 1);
        let mut us = vec![0.0; count];
        let mut vs = vec![0.0; count];
        for (i, &uv) in uvs.iter().enumerate() {
            let (u, v) = self.map_uv(uv.x, uv.y);
            us[i] = u;
            vs[i] = v;
        }
        let selected = cw_compute::select(Target::Auto)?;
        let mut spans_u = vec![0.0; count];
        let mut spans_v = vec![0.0; count];
        Compute::find_spans_selected(&selected, du, self.knots_u(), cu, &us, &mut spans_u)?;
        Compute::find_spans_selected(&selected, dv, self.knots_v(), cv, &vs, &mut spans_v)?;
        let mut ders_u = vec![0.0; count * ru];
        let mut ders_v = vec![0.0; count * rv];
        Compute::basis_derivatives_selected(
            &selected,
            du,
            self.knots_u(),
            &spans_u,
            &us,
            0,
            &mut ders_u,
        )?;
        Compute::basis_derivatives_selected(
            &selected,
            dv,
            self.knots_v(),
            &spans_v,
            &vs,
            0,
            &mut ders_v,
        )?;
        let rational = self.is_rational();
        let mut out = Vec::with_capacity(count);
        // One scratch buffer for the whole batch: every element writes all `rv` entries
        // before the next element reads them, so nothing carries over between elements.
        let mut temp = vec![[0.0; 4]; rv];
        // Contiguous copy of each element's (du + 1) × (dv + 1) control subgrid: the
        // storage is U-major with stride `cv`, and the headroom retry works on a slice.
        let mut sub: Vec<Homogeneous> = vec![[0.0; 4]; ru * rv];
        for i in 0..count {
            let bu = spans_u[i] as usize - du;
            let bv = spans_v[i] as usize - dv;
            for r in 0..=du {
                let row = (bu + r) * cv + bv;
                sub[r * rv..(r + 1) * rv].copy_from_slice(&hw[row..row + rv]);
            }
            // Same headroom retry as the serial kernel (see NurbsCurve::eval_span_unchecked).
            let acc = crate::point::with_eval_headroom(
                rational,
                &sub,
                |cache| {
                    // Mirror `surface_hders_k` at order 0: contract U over the control
                    // grid (`temp[s]`), then V over the result, each accumulated in index
                    // order with `axpy`.
                    for s in 0..=dv {
                        let mut acc = [0.0; 4];
                        for r in 0..=du {
                            acc = axpy(acc, ders_u[i * ru + r], cache[r * rv + s]);
                        }
                        temp[s] = acc;
                    }
                    let mut acc = [0.0; 4];
                    for s in 0..=dv {
                        acc = axpy(acc, ders_v[i * rv + s], temp[s]);
                    }
                    acc
                },
                |h| h.iter().all(|c| c.is_finite()),
                |h, s| {
                    for c in h.iter_mut() {
                        *c *= s;
                    }
                },
            );
            let mut h = [[[0.0; 4]; 4]; 4];
            h[0][0] = acc;
            let c = crate::eval::rational_surface_ders(&h, 0, rational);
            out.push(Point3::new(c[0][0][0], c[0][0][1], c[0][0][2]));
        }
        Ok(out)
    }

    /// Batch knot spans and basis derivatives through cw-compute for derivative order
    /// `order`, then the tensor-product assembly of `surface_hders_k` and the quotient rule
    /// per element. The backend is selected once for the whole batch.
    ///
    /// Mirrors the serial path operation for operation: the same row layout as the curve
    /// routed path, the same `k + l <= order` contraction with the same index order as
    /// `surface_hders_k` (U contracted first into `temp`, then V, both in index order with
    /// `axpy`), the same stored homogeneous control points, and
    /// [`rational_surface_ders`](crate::eval::rational_surface_ders) as the quotient rule.
    fn compute_derivatives(
        &self,
        uvs: &[Point2],
        order: usize,
    ) -> Result<Vec<[[[f64; 3]; 4]; 4]>, cw_compute::ComputeError> {
        let order = order.min(MAX_DERIVATIVE_ORDER);
        let (du, dv) = (self.degree_u(), self.degree_v());
        let (cu, cv) = (self.control_point_count_u(), self.control_point_count_v());
        let hw = self.homogeneous_points();
        let count = uvs.len();
        let (ru, rv) = ((order + 1) * (du + 1), (order + 1) * (dv + 1));
        let mut us = vec![0.0; count];
        let mut vs = vec![0.0; count];
        for (i, &uv) in uvs.iter().enumerate() {
            let (u, v) = self.map_uv(uv.x, uv.y);
            us[i] = u;
            vs[i] = v;
        }
        let selected = cw_compute::select(Target::Auto)?;
        let mut spans_u = vec![0.0; count];
        let mut spans_v = vec![0.0; count];
        Compute::find_spans_selected(&selected, du, self.knots_u(), cu, &us, &mut spans_u)?;
        Compute::find_spans_selected(&selected, dv, self.knots_v(), cv, &vs, &mut spans_v)?;
        let mut ders_u = vec![0.0; count * ru];
        let mut ders_v = vec![0.0; count * rv];
        Compute::basis_derivatives_selected(
            &selected,
            du,
            self.knots_u(),
            &spans_u,
            &us,
            order,
            &mut ders_u,
        )?;
        Compute::basis_derivatives_selected(
            &selected,
            dv,
            self.knots_v(),
            &spans_v,
            &vs,
            order,
            &mut ders_v,
        )?;
        let rational = self.is_rational();
        let mut out = Vec::with_capacity(count);
        let mut temp = vec![[0.0; 4]; dv + 1];
        // Contiguous copy of each element's (du + 1) × (dv + 1) control subgrid (see
        // `compute_points`): the storage is U-major with stride `cv`, and the headroom
        // retry works on a slice.
        let mut sub: Vec<Homogeneous> = vec![[0.0; 4]; (du + 1) * (dv + 1)];
        for i in 0..count {
            let bu = spans_u[i] as usize - du;
            let bv = spans_v[i] as usize - dv;
            for r in 0..=du {
                let row = (bu + r) * cv + bv;
                sub[r * (dv + 1)..(r + 1) * (dv + 1)].copy_from_slice(&hw[row..row + dv + 1]);
            }
            // Same headroom retry as the serial kernel (see NurbsCurve::eval_span_unchecked).
            let h = crate::point::with_eval_headroom(
                rational,
                &sub,
                |cache| {
                    // Mirror `surface_hders_k`: for each U derivative row `k`, contract U
                    // over the control grid (`temp[s]`), then contract V over the result
                    // for every V row `l` with `k + l <= order`, each accumulated in index
                    // order with `axpy`.
                    let mut h = [[[0.0; 4]; 4]; 4];
                    for k in 0..=order.min(du) {
                        for s in 0..=dv {
                            let mut acc = [0.0; 4];
                            for r in 0..=du {
                                acc = axpy(
                                    acc,
                                    ders_u[i * ru + k * (du + 1) + r],
                                    cache[r * (dv + 1) + s],
                                );
                            }
                            temp[s] = acc;
                        }
                        for l in 0..=(order - k).min(order.min(dv)) {
                            let mut acc = [0.0; 4];
                            for s in 0..=dv {
                                acc = axpy(acc, ders_v[i * rv + l * (dv + 1) + s], temp[s]);
                            }
                            h[k][l] = acc;
                        }
                    }
                    h
                },
                |h| h.iter().flatten().flatten().all(|c| c.is_finite()),
                |h, s| {
                    for block in h.iter_mut() {
                        for row in block.iter_mut() {
                            for c in row.iter_mut() {
                                *c *= s;
                            }
                        }
                    }
                },
            );
            out.push(crate::eval::rational_surface_ders(&h, order, rational));
        }
        Ok(out)
    }

    /// The routed compute attempt shared by the surface batch entry points: `Some(items)`
    /// when the batch is large, fully valid and cw-compute succeeded — the whole batch is
    /// computed before any output is written — otherwise `None`, meaning the serial loop
    /// must run. Any failure (an invalid pair or a compute error) falls through to the
    /// serial loop, which reproduces the historical per-element behaviour exactly.
    fn routed_compute<T>(
        &self,
        uvs: &[Point2],
        compute: impl FnOnce(&Self, &[Point2]) -> Result<Vec<T>, cw_compute::ComputeError>,
    ) -> Option<Vec<T>> {
        let (ur, vr) = (NurbsSurface::u_range(self), NurbsSurface::v_range(self));
        let (pu, pv) = (NurbsSurface::period_u(self), NurbsSurface::period_v(self));
        if uvs.len() >= COMPUTE_BATCH_MIN
            && uvs.iter().all(|&uv| check_uv(ur, vr, pu, pv, uv).is_ok())
            && let Ok(items) = compute(self, uvs)
        {
            crate::routing::note_routed_batch();
            return Some(items);
        }
        None
    }

    /// The serial loop shared by the surface batch entry points: validates every pair, maps
    /// it and evaluates it at hinted spans (the hints carry over between elements), in input
    /// order, writing `pick` per element. This is the historical per-element behaviour: the
    /// loop stops at the first failing pair, leaving that element and everything after it
    /// untouched.
    fn serial_batch(
        &self,
        uvs: &[Point2],
        order: usize,
        mut pick: impl FnMut(usize, &[[[f64; 3]; 4]; 4]),
    ) -> Result<(), EvalError> {
        let (ur, vr) = (NurbsSurface::u_range(self), NurbsSurface::v_range(self));
        let (pu, pv) = (NurbsSurface::period_u(self), NurbsSurface::period_v(self));
        let (mut hu, mut hv) = (self.degree_u(), self.degree_v());
        for (i, &uv) in uvs.iter().enumerate() {
            check_uv(ur, vr, pu, pv, uv)?;
            let (u, v) = self.map_uv(uv.x, uv.y);
            hu = find_span_hinted(
                self.degree_u(),
                self.knots_u(),
                self.control_point_count_u(),
                u,
                hu,
            );
            hv = find_span_hinted(
                self.degree_v(),
                self.knots_v(),
                self.control_point_count_v(),
                v,
                hv,
            );
            pick(i, &self.eval_spans_unchecked(hu, hv, u, v, order));
        }
        Ok(())
    }
}

impl SurfaceEvaluator for NurbsSurface {
    #[inline]
    fn u_range(&self) -> Interval {
        NurbsSurface::u_range(self)
    }

    #[inline]
    fn v_range(&self) -> Interval {
        NurbsSurface::v_range(self)
    }

    #[inline]
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        check_uv(
            NurbsSurface::u_range(self),
            NurbsSurface::v_range(self),
            NurbsSurface::period_u(self),
            NurbsSurface::period_v(self),
            uv,
        )?;
        let (u, v) = self.map_uv(uv.x, uv.y);
        Ok(Self::to_derivatives(self.eval_mapped(u, v, order)))
    }

    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        Ok(self.closest_parameters(point))
    }

    #[inline]
    fn period_u(&self) -> Option<f64> {
        NurbsSurface::period_u(self)
    }

    #[inline]
    fn period_v(&self) -> Option<f64> {
        NurbsSurface::period_v(self)
    }

    fn is_closed_in_u(&self) -> bool {
        self.is_closed_u()
    }

    fn is_closed_in_v(&self) -> bool {
        self.is_closed_v()
    }

    fn singularities_u(&self) -> Singularities {
        let (v, n) = self.singular_parameters(Direction::U);
        if n == 0 {
            Singularities::NONE
        } else {
            Singularities::new(&v[..n])
        }
    }

    fn singularities_v(&self) -> Singularities {
        let (v, n) = self.singular_parameters(Direction::V);
        if n == 0 {
            Singularities::NONE
        } else {
            Singularities::new(&v[..n])
        }
    }

    fn points_at(&self, uvs: &[Point2], out: &mut [Point3]) -> Result<(), EvalError> {
        check_batch(uvs.len(), out.len())?;
        // Large, fully valid batches route through cw-compute; validating every pair first
        // lets the routed path compute the whole batch before writing anything. Any failure —
        // an invalid pair or a compute error — falls through to the serial loop, which
        // reproduces the historical partial-write behaviour exactly.
        if let Some(points) = self.routed_compute(uvs, |s, uvs| s.compute_points(uvs)) {
            for (o, p) in out.iter_mut().zip(points) {
                *o = p;
            }
            return Ok(());
        }
        self.serial_batch(uvs, 0, |i, s| {
            out[i] = Point3::new(s[0][0][0], s[0][0][1], s[0][0][2])
        })
    }

    fn first_derivatives(
        &self,
        uvs: &[Point2],
        du: &mut [Vector3],
        dv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), du.len())?;
        check_batch(uvs.len(), dv.len())?;
        if let Some(ders) = self.routed_compute(uvs, |s, uvs| s.compute_derivatives(uvs, 1)) {
            for ((d, e), c) in du.iter_mut().zip(dv.iter_mut()).zip(ders) {
                *d = Vector3::from(c[1][0]);
                *e = Vector3::from(c[0][1]);
            }
            return Ok(());
        }
        self.serial_batch(uvs, 1, |i, s| {
            du[i] = Vector3::from(s[1][0]);
            dv[i] = Vector3::from(s[0][1]);
        })
    }

    fn second_derivatives(
        &self,
        uvs: &[Point2],
        duu: &mut [Vector3],
        duv: &mut [Vector3],
        dvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), duu.len())?;
        check_batch(uvs.len(), duv.len())?;
        check_batch(uvs.len(), dvv.len())?;
        if let Some(ders) = self.routed_compute(uvs, |s, uvs| s.compute_derivatives(uvs, 2)) {
            for ((a, b), c) in duu.iter_mut().zip(duv.iter_mut()).zip(ders.iter()) {
                *a = Vector3::from(c[2][0]);
                *b = Vector3::from(c[1][1]);
            }
            for (e, c) in dvv.iter_mut().zip(ders.iter()) {
                *e = Vector3::from(c[0][2]);
            }
            return Ok(());
        }
        self.serial_batch(uvs, 2, |i, s| {
            duu[i] = Vector3::from(s[2][0]);
            duv[i] = Vector3::from(s[1][1]);
            dvv[i] = Vector3::from(s[0][2]);
        })
    }

    fn third_derivatives(
        &self,
        uvs: &[Point2],
        duuu: &mut [Vector3],
        dvvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), duuu.len())?;
        check_batch(uvs.len(), dvvv.len())?;
        if let Some(ders) = self.routed_compute(uvs, |s, uvs| s.compute_derivatives(uvs, 3)) {
            for ((a, b), c) in duuu.iter_mut().zip(dvvv.iter_mut()).zip(ders) {
                *a = Vector3::from(c[3][0]);
                *b = Vector3::from(c[0][3]);
            }
            return Ok(());
        }
        self.serial_batch(uvs, 3, |i, s| {
            duuu[i] = Vector3::from(s[3][0]);
            dvvv[i] = Vector3::from(s[0][3]);
        })
    }
}

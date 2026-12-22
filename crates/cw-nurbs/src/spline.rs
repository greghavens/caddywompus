//! Knot-level algorithms on homogeneous B-splines, shared by curves and surfaces.
//!
//! A [`Spline`] is a B-spline whose control points are homogeneous 4-vectors
//! (`w·x, w·y, w·z, w`), so every algorithm here works for rational and non-rational
//! geometry alike. These are editing operations (they allocate their results); evaluation
//! lives in `eval` and never allocates.

// The algorithms below follow the published index-based formulations closely; rewriting
// their loops as iterators would obscure the correspondence.
#![allow(
    clippy::needless_range_loop,
    clippy::manual_memcpy,
    clippy::explicit_counter_loop
)]

use crate::basis::knot_multiplicity;
use crate::curve::KNOT_TOLERANCE;
use crate::point::{Homogeneous, blend, norm4, scale, sub};

/// A homogeneous B-spline: degree, knot vector and weighted control points.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Spline {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub cps: Vec<Homogeneous>,
}

impl Spline {
    /// Parameter range `[knots[degree], knots[n]]`.
    #[inline]
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.cps.len()])
    }

    /// Index of the last knot `<= u` (with at least one knot after it).
    fn last_index_le(&self, u: f64) -> usize {
        let idx = self.knots.partition_point(|&k| k <= u);
        idx.saturating_sub(1).min(self.knots.len() - 2)
    }

    /// Inserts `u` up to `r` times (fewer when the multiplicity would exceed the degree).
    /// `u` must lie in the parameter range. Returns the number of insertions made
    /// (Piegl & Tiller A5.1).
    pub fn insert_knot(&mut self, u: f64, r: usize) -> usize {
        let p = self.degree;
        let s = knot_multiplicity(&self.knots, u);
        if s >= p || r == 0 {
            return 0;
        }
        let r = r.min(p - s);
        let k = self.last_index_le(u);
        let np = self.cps.len() - 1;
        let up = &self.knots;
        let pw = &self.cps;

        let mut uq = Vec::with_capacity(up.len() + r);
        uq.extend_from_slice(&up[..=k]);
        uq.extend(std::iter::repeat_n(u, r));
        uq.extend_from_slice(&up[k + 1..]);

        let mut qw = vec![[0.0; 4]; np + 1 + r];
        qw[..=k - p].copy_from_slice(&pw[..=k - p]);
        for i in k - s..=np {
            qw[i + r] = pw[i];
        }
        let mut rw: Vec<Homogeneous> = pw[k - p..=k - s].to_vec();
        let mut l = 0;
        for j in 1..=r {
            l = k - p + j;
            for i in 0..=p - j - s {
                let alpha = (u - up[l + i]) / (up[i + k + 1] - up[l + i]);
                rw[i] = blend(alpha, rw[i + 1], rw[i]);
            }
            qw[l] = rw[0];
            qw[k + r - j - s] = rw[p - j - s];
        }
        for i in l + 1..k - s {
            qw[i] = rw[i - l];
        }
        self.knots = uq;
        self.cps = qw;
        r
    }

    /// Tries to remove the knot `u` up to `num` times, keeping the curve within `tol`
    /// (homogeneous distance, scaled for rational curves). Returns the number of removals
    /// (Piegl & Tiller A5.8).
    pub fn remove_knot(&mut self, u: f64, num: usize, tol: f64) -> usize {
        let p = self.degree;
        let s = knot_multiplicity(&self.knots, u);
        if s == 0 || num == 0 {
            return 0;
        }
        let n = self.cps.len() - 1;
        // Only interior knots can be removed.
        if !(u > self.knots[p] && u < self.knots[n + 1]) {
            return 0;
        }
        // r: index of the last occurrence of u. Removing at most s times keeps every index
        // below in range.
        let r = self.knots.partition_point(|&k| k <= u) - 1;
        let num = num.min(s);
        let ord = p + 1;
        let tol = self.removal_tolerance(tol);
        let fout = (2 * r - s - p) / 2;
        let mut last = r as isize - s as isize;
        let mut first = r as isize - p as isize;
        let knots = &self.knots;
        let pw = &mut self.cps;
        let mut temp = vec![[0.0f64; 4]; 2 * p + 3];
        let mut t = 0usize;
        while t < num {
            let off = first - 1;
            temp[0] = pw[off as usize];
            temp[(last + 1 - off) as usize] = pw[(last + 1) as usize];
            let (mut i, mut j) = (first, last);
            let (mut ii, mut jj) = (1isize, last - off);
            while j - i > t as isize {
                let (iu, ju) = (i as usize, j as usize);
                let alfi = (u - knots[iu]) / (knots[iu + ord + t] - knots[iu]);
                let alfj = (u - knots[ju - t]) / (knots[ju + ord] - knots[ju - t]);
                temp[ii as usize] = scale(
                    1.0 / alfi,
                    sub(pw[iu], scale(1.0 - alfi, temp[(ii - 1) as usize])),
                );
                temp[jj as usize] = scale(
                    1.0 / (1.0 - alfj),
                    sub(pw[ju], scale(alfj, temp[(jj + 1) as usize])),
                );
                i += 1;
                ii += 1;
                j -= 1;
                jj -= 1;
            }
            let removable = if j - i < t as isize {
                norm4(sub(temp[(ii - 1) as usize], temp[(jj + 1) as usize])) <= tol
            } else {
                let iu = i as usize;
                let alfi = (u - knots[iu]) / (knots[iu + ord + t] - knots[iu]);
                let cand = blend(
                    alfi,
                    temp[(ii + t as isize + 1) as usize],
                    temp[(ii - 1) as usize],
                );
                norm4(sub(pw[iu], cand)) <= tol
            };
            if !removable {
                break;
            }
            let (mut i, mut j) = (first, last);
            while j - i > t as isize {
                pw[i as usize] = temp[(i - off) as usize];
                pw[j as usize] = temp[(j - off) as usize];
                i += 1;
                j -= 1;
            }
            first -= 1;
            last += 1;
            t += 1;
        }
        if t == 0 {
            return 0;
        }
        let m = self.knots.len() - 1;
        for k in r + 1..=m {
            self.knots[k - t] = self.knots[k];
        }
        self.knots.truncate(m + 1 - t);
        let mut j = fout;
        let mut i = j;
        for k in 1..t {
            if k % 2 == 1 {
                i += 1;
            } else {
                j -= 1;
            }
        }
        for k in i + 1..=n {
            self.cps[j] = self.cps[k];
            j += 1;
        }
        self.cps.truncate(n + 1 - t);
        t
    }

    /// Tolerance for knot removal in homogeneous space: `tol` for non-rational splines,
    /// `tol · wmin / (1 + |P|max)` for rational ones (Piegl & Tiller, eq. 5.30).
    fn removal_tolerance(&self, tol: f64) -> f64 {
        let mut wmin = f64::INFINITY;
        let mut wmax = f64::NEG_INFINITY;
        let mut pmax: f64 = 0.0;
        for h in &self.cps {
            wmin = wmin.min(h[3]);
            wmax = wmax.max(h[3]);
            let inv = 1.0 / h[3];
            let len = ((h[0] * inv).powi(2) + (h[1] * inv).powi(2) + (h[2] * inv).powi(2)).sqrt();
            pmax = pmax.max(len);
        }
        if wmin == 1.0 && wmax == 1.0 {
            tol
        } else {
            tol * wmin / (1.0 + pmax)
        }
    }

    /// The same spline with every homogeneous control point multiplied by `s > 0` (the
    /// geometry is unchanged).
    pub fn reweighted(mut self, s: f64) -> Spline {
        for h in &mut self.cps {
            *h = scale(s, *h);
        }
        self
    }

    /// True when both ends are clamped (end knots of multiplicity `degree + 1`).
    pub fn is_clamped(&self) -> bool {
        let p = self.degree;
        let k = &self.knots;
        let m = k.len();
        k[..=p].iter().all(|&x| x == k[0]) && k[m - p - 1..].iter().all(|&x| x == k[m - 1])
    }

    /// The part of the spline over `[a, b]` (inside the parameter range, `a < b`), clamped at
    /// both ends and keeping the original parameter values.
    pub fn sub_spline(&self, a: f64, b: f64) -> Spline {
        let mut s = self.clone();
        let p = s.degree;
        s.insert_knot(a, p);
        s.insert_knot(b, p);
        let last_a = s.knots.partition_point(|&k| k <= a) - 1;
        let first_b = s.knots.partition_point(|&k| k < b);
        let cp0 = last_a - p;
        let cp1 = first_b - 1;
        let mut knots = Vec::with_capacity(cp1 - cp0 + p + 2);
        knots.extend(std::iter::repeat_n(a, p + 1));
        knots.extend_from_slice(&s.knots[last_a + 1..first_b]);
        knots.extend(std::iter::repeat_n(b, p + 1));
        Spline {
            degree: p,
            knots,
            cps: s.cps[cp0..=cp1].to_vec(),
        }
    }

    /// The reversed spline: control points in reverse order and knots mirrored with
    /// `map(k)`.
    pub fn reversed(&self, map: impl Fn(f64) -> f64) -> Spline {
        Spline {
            degree: self.degree,
            knots: self.knots.iter().rev().map(|&k| map(k)).collect(),
            cps: self.cps.iter().rev().copied().collect(),
        }
    }

    /// Splits a clamped spline at its first interior knot of full multiplicity
    /// (`degree + 1`, a jump), giving the clamped pieces before and after it. `None` when
    /// there is no such knot.
    fn split_at_first_jump(&self) -> Option<(Spline, Spline)> {
        let p = self.degree;
        let k = &self.knots;
        let (first, last) = (k[0], k[k.len() - 1]);
        let mut i = p + 1;
        while i + p < k.len() {
            if k[i] > first && k[i] < last && k[i + p] == k[i] {
                let left = Spline {
                    degree: p,
                    knots: k[..=i + p].to_vec(),
                    cps: self.cps[..i].to_vec(),
                };
                let right = Spline {
                    degree: p,
                    knots: k[i..].to_vec(),
                    cps: self.cps[i..].to_vec(),
                };
                return Some((left, right));
            }
            i += 1;
        }
        None
    }

    /// Joins two clamped splines of the same degree where `right` starts at the parameter
    /// where `left` ends, keeping a junction knot of full multiplicity (no continuity is
    /// assumed).
    pub fn concat_full_multiplicity(left: &Spline, right: &Spline) -> Spline {
        let p = left.degree;
        debug_assert_eq!(p, right.degree);
        let mut knots = left.knots.clone();
        knots.extend_from_slice(&right.knots[p + 1..]);
        let mut cps = left.cps.clone();
        cps.extend_from_slice(&right.cps);
        Spline {
            degree: p,
            knots,
            cps,
        }
    }

    /// Raises the degree by `t` without changing the geometry (Piegl & Tiller A5.9). The
    /// spline must be clamped. Interior knots of full multiplicity (jumps) are handled by
    /// elevating the pieces between them separately, since the algorithm assumes a
    /// continuous curve.
    pub fn elevate_degree(&self, t: usize) -> Spline {
        if t == 0 {
            return self.clone();
        }
        debug_assert!(self.is_clamped());
        if let Some((left, right)) = self.split_at_first_jump() {
            return Spline::concat_full_multiplicity(
                &left.elevate_degree(t),
                &right.elevate_degree(t),
            );
        }
        let p = self.degree;
        let n = self.cps.len() - 1;
        let u = &self.knots;
        let pw = &self.cps;
        let m = n + p + 1;
        let ph = p + t;
        let ph2 = ph / 2;
        // Bezier degree elevation coefficients.
        let mut bezalfs = vec![vec![0.0f64; p + 1]; ph + 1];
        bezalfs[0][0] = 1.0;
        bezalfs[ph][p] = 1.0;
        for i in 1..=ph2 {
            let inv = 1.0 / binomial(ph, i);
            let mpi = p.min(i);
            for j in i.saturating_sub(t)..=mpi {
                bezalfs[i][j] = inv * binomial(p, j) * binomial(t, i - j);
            }
        }
        for i in ph2 + 1..ph {
            let mpi = p.min(i);
            for j in i.saturating_sub(t)..=mpi {
                bezalfs[i][j] = bezalfs[ph - i][p - j];
            }
        }
        // Upper bound on the output sizes: every interior knot gains t, plus the ends.
        let distinct = {
            let mut c = 1;
            for w in u.windows(2) {
                if w[1] != w[0] {
                    c += 1;
                }
            }
            c
        };
        let cap_cps = n + 1 + t * distinct + 1;
        let mut qw: Vec<Homogeneous> = vec![[0.0; 4]; cap_cps];
        let mut uh: Vec<f64> = vec![0.0; cap_cps + ph + 2];
        let mut bpts: Vec<Homogeneous> = vec![[0.0; 4]; p + 1];
        let mut ebpts: Vec<Homogeneous> = vec![[0.0; 4]; ph + 1];
        let mut next_bpts: Vec<Homogeneous> = vec![[0.0; 4]; p.max(1)];
        let mut alfs = vec![0.0f64; p.max(1)];

        let mut mh = ph;
        let mut kind = ph + 1;
        let mut r: isize = -1;
        let mut a = p;
        let mut b = p + 1;
        let mut cind = 1usize;
        let mut ua = u[0];
        qw[0] = pw[0];
        for x in uh.iter_mut().take(ph + 1) {
            *x = ua;
        }
        bpts[..=p].copy_from_slice(&pw[..=p]);
        while b < m {
            let i0 = b;
            while b < m && u[b] == u[b + 1] {
                b += 1;
            }
            let mul = b - i0 + 1;
            mh += mul + t;
            let ub = u[b];
            let oldr = r;
            r = p as isize - mul as isize;
            let lbz = if oldr > 0 {
                ((oldr + 2) / 2) as usize
            } else {
                1
            };
            let rbz = if r > 0 {
                ph - ((r + 1) / 2) as usize
            } else {
                ph
            };
            if r > 0 {
                let numer = ub - ua;
                let mut k = p;
                while k > mul {
                    alfs[k - mul - 1] = numer / (u[a + k] - ua);
                    k -= 1;
                }
                for j in 1..=r as usize {
                    let save = r as usize - j;
                    let s = mul + j;
                    let mut k = p;
                    while k >= s {
                        bpts[k] = blend(alfs[k - s], bpts[k], bpts[k - 1]);
                        k -= 1;
                    }
                    next_bpts[save] = bpts[p];
                }
            }
            for i in lbz..=ph {
                let mut acc = [0.0; 4];
                let mpi = p.min(i);
                for j in i.saturating_sub(t)..=mpi {
                    let c = bezalfs[i][j];
                    acc = [
                        acc[0] + c * bpts[j][0],
                        acc[1] + c * bpts[j][1],
                        acc[2] + c * bpts[j][2],
                        acc[3] + c * bpts[j][3],
                    ];
                }
                ebpts[i] = acc;
            }
            if oldr > 1 {
                let mut first = kind - 2;
                let mut last = kind;
                let den = ub - ua;
                let bet = (ub - uh[kind - 1]) / den;
                for tr in 1..oldr as usize {
                    let mut i = first;
                    let mut j = last;
                    let mut kj = j as isize - kind as isize + 1;
                    while j - i > tr {
                        if i < cind {
                            let alf = (ub - uh[i]) / (ua - uh[i]);
                            qw[i] = blend(alf, qw[i], qw[i - 1]);
                        }
                        if j >= lbz {
                            let kju = kj as usize;
                            if (j - tr) as isize <= kind as isize - ph as isize + oldr {
                                let gam = (ub - uh[j - tr]) / den;
                                ebpts[kju] = blend(gam, ebpts[kju], ebpts[kju + 1]);
                            } else {
                                ebpts[kju] = blend(bet, ebpts[kju], ebpts[kju + 1]);
                            }
                        }
                        i += 1;
                        j -= 1;
                        kj -= 1;
                    }
                    first -= 1;
                    last += 1;
                }
            }
            if a != p {
                for _ in 0..(ph as isize - oldr) as usize {
                    uh[kind] = ua;
                    kind += 1;
                }
            }
            for j in lbz..=rbz {
                qw[cind] = ebpts[j];
                cind += 1;
            }
            if b < m {
                bpts[..r.max(0) as usize].copy_from_slice(&next_bpts[..r.max(0) as usize]);
                for j in r.max(0) as usize..=p {
                    bpts[j] = pw[b - p + j];
                }
                a = b;
                b += 1;
                ua = ub;
            } else {
                for i in 0..=ph {
                    uh[kind + i] = ub;
                }
            }
        }
        let nh = mh - ph - 1;
        qw.truncate(nh + 1);
        uh.truncate(nh + ph + 2);
        Spline {
            degree: ph,
            knots: uh,
            cps: qw,
        }
    }

    /// Index of the knot value within [`KNOT_TOLERANCE`] of `u` (the first such knot), if any.
    fn knot_near(&self, u: f64) -> Option<usize> {
        self.knots.iter().position(|&k| (k - u).abs() < KNOT_TOLERANCE)
    }

    /// Brings the multiplicity of the knot `u` to `degree + 1` (a knot within
    /// [`KNOT_TOLERANCE`] of `u` counts as `u` and keeps its own value). Returns the index of
    /// the first knot of the full-multiplicity group, or `None` when no copy had to be
    /// inserted. `u` must lie inside the knot range of a clamped spline.
    pub fn insert_to_full_multiplicity(&mut self, u: f64) -> Option<usize> {
        let p = self.degree;
        let u = self.knot_near(u).map_or(u, |i| self.knots[i]);
        let have = knot_multiplicity(&self.knots, u);
        if have >= p + 1 {
            return None;
        }
        if have < p {
            self.insert_knot(u, p - have);
        }
        // The last copy: the curve passes through the control point at the knot, which is
        // repeated.
        let first = self.knots.partition_point(|&k| k < u);
        let point = first - 1;
        let h = self.cps[point];
        self.cps.insert(point + 1, h);
        self.knots.insert(first, u);
        Some(first)
    }


    /// Removes the last copy of the knot `u` (which must be present) and control point
    /// `point`. No other control point changes.
    pub fn remove_copy_and_point(&mut self, u: f64, point: usize) {
        let last = self.knots.partition_point(|&k| k <= u) - 1;
        self.knots.remove(last);
        self.cps.remove(point);
    }

    /// Inserts `t` into a periodic spline in its compact layout (`N` knots `t₀ … t_L` and `N`
    /// control points, the last one a copy of the first) up to `requested` times, keeping it
    /// periodic and in that layout. Returns the number of copies inserted.
    ///
    /// A parameter at or after the last knot is moved to the first knot. The multiplicity is
    /// raised to at most `degree + 1`; a request that would insert `degree + 1` copies inserts
    /// `degree` and then repeats the control point at the knot together with one more knot
    /// copy. The new control points come from the de Boor triangle over the `degree + 1`
    /// control points around the knot span, read cyclically after `r` new entries (filled
    /// with the value −133 until they are computed) have been put into the array after the
    /// span, and written back cyclically in the same way. With at least `degree + 2` control
    /// points this is exact knot insertion; with fewer the cyclic read reaches the new
    /// entries, whose fill value then enters the result. Finally the first control point is
    /// copied over the last one.
    pub fn periodic_insert(&mut self, t: f64, requested: usize, rational: bool) -> usize {
        let p = self.degree;
        let n = p + 1;
        let kc = self.knots.len();
        if kc < 2 || self.cps.len() != kc {
            return 0;
        }
        let l = kc - 1;
        let last = self.knots[l];
        let mut t = t;
        if t >= last || (t - last).abs() < KNOT_TOLERANCE {
            t = self.knots[0];
        }
        // Span: knots[i] <= t < knots[i + 1], bisection over [0, K - 1].
        let i = {
            let (mut lo, mut hi) = (0usize, kc - 1);
            if t < self.knots[lo] {
                0
            } else if !(t < self.knots[hi]) {
                hi - 1
            } else {
                while hi - lo > 1 {
                    let mid = (lo + hi) / 2;
                    if self.knots[mid] <= t {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                lo
            }
            .min(kc - 2)
        };
        let multiplicity_at = |idx: usize| -> usize {
            let k = &self.knots;
            let v = k[idx];
            let mut c = 1;
            let mut j = idx;
            while j > 0 && (k[j - 1] - v).abs() < KNOT_TOLERANCE {
                c += 1;
                j -= 1;
            }
            let mut j = idx;
            while j + 1 < k.len() && (k[j + 1] - v).abs() < KNOT_TOLERANCE {
                c += 1;
                j += 1;
            }
            c
        };
        let g = if (t - self.knots[i]).abs() < KNOT_TOLERANCE {
            t = self.knots[i];
            multiplicity_at(i)
        } else if (t - self.knots[i + 1]).abs() < KNOT_TOLERANCE {
            t = self.knots[i + 1];
            multiplicity_at(i + 1)
        } else {
            0
        };
        if g >= p + 1 || requested == 0 {
            return 0;
        }
        let total = requested.min(p + 1 - g);
        let r = total.min(p);
        let fill: Homogeneous = [-133.0, -133.0, -133.0, if rational { -133.0 } else { 1.0 }];
        let old = self.knots.clone();
        for _ in 0..r {
            self.cps.insert(i + 1, fill);
        }
        let w = (l + r) as isize;
        let s = i as isize - p as isize;
        let position = |k: usize| -> usize {
            if s >= 0 {
                (s as usize) + k
            } else {
                let first = (s + w) as usize;
                let tail = (w - (s + w)) as usize;
                if k < tail { first + k } else { k - tail }
            }
        };
        // Local knots around the span.
        let mut lk: Vec<f64> = Vec::with_capacity(2 * p + 1);
        let (k0, kl) = (old[0], old[l]);
        if s < 0 {
            for idx in (l as isize + s)..(l as isize) {
                lk.push(old[idx as usize] + k0 - kl);
            }
        }
        let from = s.max(0) as usize;
        let to = ((s + 2 * p as isize).min(l as isize)) as usize;
        lk.extend_from_slice(&old[from..=to]);
        if s + 2 * p as isize > l as isize {
            for j in 1..=((s + 2 * p as isize - l as isize) as usize) {
                lk.push(old[j] - k0 + kl);
            }
        }
        // De Boor triangle.
        let mut tri = vec![vec![[0.0f64; 4]; n]; r + 1];
        for (c, cell) in tri[0].iter_mut().enumerate() {
            *cell = self.cps[position(c)];
        }
        for j in 1..=r {
            for c in j..n {
                let a = (t - lk[c]) / (lk[c + n - j] - lk[c]);
                let (x, y) = (tri[j - 1][c - 1], tri[j - 1][c]);
                let mut v = [0.0; 4];
                for d in 0..4 {
                    v[d] = (1.0 - a) * x[d] + a * y[d];
                }
                tri[j][c] = v;
            }
        }
        let mut seq: Vec<Homogeneous> = Vec::with_capacity(n + r);
        for j in 0..r {
            seq.push(tri[j][j]);
        }
        for c in r..n - 1 {
            seq.push(tri[r][c]);
        }
        for j in (0..=r).rev() {
            seq.push(tri[j][n - 1]);
        }
        for (k, h) in seq.iter().enumerate() {
            let pos = position(k);
            if pos < self.cps.len() {
                self.cps[pos] = *h;
            }
        }
        for _ in 0..r {
            self.knots.insert(i + 1, t);
        }
        let mut inserted = r;
        if total > r {
            // The last copy: repeat the control point at the knot.
            let at = position(r);
            if at < self.cps.len() {
                let h = self.cps[at];
                self.cps.insert(at + 1, h);
                self.knots.insert(i + 1, t);
                inserted += 1;
            }
        }
        let first = self.cps[0];
        if let Some(lst) = self.cps.last_mut() {
            *lst = first;
        }
        inserted
    }

    /// The clamped non-periodic form of a periodic spline in its compact layout: the first
    /// knot is inserted up to multiplicity `degree + 1` (see
    /// [`periodic_insert`](Self::periodic_insert)), `degree` copies of the last knot are
    /// appended and the last control point is dropped.
    pub fn opened_periodic(&self, rational: bool) -> Spline {
        let mut s = self.clone();
        let p = s.degree;
        let t0 = s.knots[0];
        s.periodic_insert(t0, p + 1, rational);
        let last = *s.knots.last().expect("knots");
        s.knots.extend(std::iter::repeat_n(last, p));
        s.cps.pop();
        s
    }

    /// Closes a clamped spline into the compact periodic layout: the last `degree` knots are
    /// dropped and the first control point is repeated at the end.
    pub fn closed_periodic(&self) -> Spline {
        let p = self.degree;
        let mut s = self.clone();
        let m = s.knots.len();
        s.knots.truncate(m.saturating_sub(p));
        let first = s.cps[0];
        s.cps.push(first);
        s
    }
    /// Splits at a knot of multiplicity `degree + 1` whose first copy is at index `i`: the
    /// part before it (knots up to the last copy) and the part after it (knots from the first
    /// copy).
    pub fn split_at_knot(&self, i: usize) -> (Spline, Spline) {
        let p = self.degree;
        let left = Spline {
            degree: p,
            knots: self.knots[..=i + p].to_vec(),
            cps: self.cps[..i].to_vec(),
        };
        let right = Spline {
            degree: p,
            knots: self.knots[i..].to_vec(),
            cps: self.cps[i..].to_vec(),
        };
        (left, right)
    }
}

/// Binomial coefficient as `f64`.
pub(crate) fn binomial(n: usize, k: usize) -> f64 {
    if k > n {
        return 0.0;
    }
    let k = k.min(n - k);
    let mut r = 1.0;
    for i in 0..k {
        r = r * (n - i) as f64 / (i + 1) as f64;
    }
    r.round()
}


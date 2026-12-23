//! Boundary slicing for parallel passes: boundaries are rotated into a drive frame (u across
//! the passes, v along them), bucketed by u, and cut by lines of constant u into intervals of
//! v.

/// Truncating double-to-int conversion with the x86 rule: NaN and out-of-range values give
/// `i32::MIN`.
pub fn cvtt(x: f64) -> i32 {
    if x.is_nan() || x >= 2_147_483_648.0 || x <= -2_147_483_649.0 {
        i32::MIN
    } else {
        x as i32
    }
}

/// The quarter turn the drive frame is measured from (the literal the kernel uses).
const QUARTER_TURN: f64 = 1.570796326794895;
/// Initial lower bound of an empty range.
const EMPTY_MIN: f64 = -8e307;
/// Initial upper bound of an empty range.
const EMPTY_MAX: f64 = -9e307;
/// Tolerance on u and v comparisons.
const EPS: f64 = 1e-6;

/// Cosine and sine of the drive frame for a drive angle (radians).
fn frame(angle: f64) -> (f64, f64) {
    let t = -angle - QUARTER_TURN;
    if t.abs() >= 1e-9 {
        (t.cos(), t.sin())
    } else {
        (1.0, 0.0)
    }
}

/// A set of disjoint, sorted v intervals on one line of constant u.
#[derive(Clone, Debug, PartialEq)]
pub struct SliceSet {
    /// The u of the line.
    pub u: f64,
    cos: f64,
    sin: f64,
    /// The intervals, sorted by their low end.
    pub intervals: Vec<(f64, f64)>,
}

impl SliceSet {
    /// An empty set on the line `u` of the frame `(cos, sin)`.
    pub fn new(u: f64, cos: f64, sin: f64) -> Self {
        SliceSet {
            u,
            cos,
            sin,
            intervals: Vec::new(),
        }
    }

    /// Number of intervals.
    pub fn size(&self) -> usize {
        self.intervals.len()
    }

    /// Adds an interval, merging every interval it touches. An interval that lies strictly
    /// inside an existing one changes nothing.
    pub fn add(&mut self, a: f64, b: f64) {
        let (mut lo, mut hi) = (a.min(b), a.max(b));
        let mut kept = Vec::with_capacity(self.intervals.len() + 1);
        for &(l, h) in &self.intervals {
            if h < lo || hi < l {
                kept.push((l, h));
            } else {
                if l < lo && hi < h {
                    return;
                }
                if l <= lo {
                    lo = l;
                }
                if hi <= h {
                    hi = h;
                }
            }
        }
        let at = kept
            .iter()
            .position(|&(l, _)| l >= lo)
            .unwrap_or(kept.len());
        kept.insert(at, (lo, hi));
        self.intervals = kept;
    }

    /// Adds every interval of `other`.
    pub fn merge(&mut self, other: &SliceSet) {
        for &(l, h) in &other.intervals {
            self.add(l, h);
        }
    }

    /// Widens every interval by `d` on both ends, merging the ones that meet.
    pub fn extend(&mut self, d: f64) {
        let mut out = SliceSet::new(self.u, self.cos, self.sin);
        for &(l, h) in &self.intervals {
            out.add(l - d, h + d);
        }
        self.intervals = out.intervals;
    }

    /// Joining short gaps: the kernel's join does nothing.
    pub fn join(&mut self, _minimum_length: f64) {}

    /// Start and end of interval `i` in XY.
    pub fn slice(&self, i: usize) -> ([f64; 2], [f64; 2]) {
        let (lo, hi) = self.intervals[i];
        let uc = self.u * self.cos;
        let us = self.u * self.sin;
        (
            [lo * self.sin + uc, lo * self.cos - us],
            [hi * self.sin + uc, hi * self.cos - us],
        )
    }
}

/// One boundary segment in the drive frame.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Segment {
    s: [f64; 2],
    e: [f64; 2],
    d: [f64; 2],
}

/// Boundaries in the drive frame, ready to be sliced.
#[derive(Clone, Debug)]
pub struct BoundarySlicer {
    tolerance: f64,
    pass_extension: f64,
    cos: f64,
    sin: f64,
    umin: f64,
    umax: f64,
    segments: Vec<Segment>,
    buckets: Vec<Vec<usize>>,
    bucket_min: f64,
    bucket_max: f64,
    bucket_width: f64,
}

impl BoundarySlicer {
    /// A slicer for the drive angle (radians) and pass extension.
    pub fn new(drive_angle: f64, pass_extension: f64) -> Self {
        let mut s = BoundarySlicer {
            tolerance: 0.0,
            pass_extension,
            cos: 1.0,
            sin: 0.0,
            umin: EMPTY_MIN,
            umax: EMPTY_MAX,
            segments: Vec::new(),
            buckets: Vec::new(),
            bucket_min: EMPTY_MIN,
            bucket_max: EMPTY_MAX,
            bucket_width: 0.0,
        };
        s.apply_drive_angle(drive_angle);
        s
    }

    /// Arc linearising tolerance.
    pub fn set_tolerance(&mut self, t: f64) {
        self.tolerance = t;
    }

    /// Lowest u of the boundaries.
    pub fn minimum(&self) -> f64 {
        self.umin
    }

    /// Highest u of the boundaries.
    pub fn maximum(&self) -> f64 {
        self.umax
    }

    fn to_frame(&self, p: [f64; 2]) -> [f64; 2] {
        [
            self.cos * p[0] - self.sin * p[1],
            self.sin * p[0] + self.cos * p[1],
        ]
    }

    /// Adds one boundary segment (XY).
    pub fn add_segment(&mut self, p: [f64; 2], q: [f64; 2]) {
        let (mut s, mut e) = (self.to_frame(p), self.to_frame(q));
        if e[0] < s[0] {
            std::mem::swap(&mut s, &mut e);
        }
        let d = [e[0] - s[0], e[1] - s[1]];
        if d[0] * d[0] + d[1] * d[1] < 1e-12 {
            return;
        }
        if self.segments.is_empty() {
            self.umin = s[0];
            self.umax = s[0];
        } else {
            if s[0] < self.umin {
                self.umin = s[0];
            }
            if self.umax < s[0] {
                self.umax = s[0];
            }
        }
        if self.umin <= e[0] {
            if self.umax < e[0] {
                self.umax = e[0];
            }
        } else {
            self.umin = e[0];
        }
        self.segments.push(Segment { s, e, d });
    }

    /// Adds a polyline boundary; an open one is closed from its first to its last point.
    pub fn add_boundary(&mut self, points: &[[f64; 2]], closed: bool) {
        for w in points.windows(2) {
            self.add_segment(w[0], w[1]);
        }
        if !closed && let (Some(&f), Some(&l)) = (points.first(), points.last()) {
            self.add_segment(f, l);
        }
    }

    /// Rotates the stored segments into the frame of a new drive angle. The buckets are
    /// dropped, and a segment is not reordered when the rotation reverses it.
    pub fn apply_drive_angle(&mut self, angle: f64) {
        self.buckets.clear();
        self.bucket_width = 0.0;
        self.bucket_min = EMPTY_MIN;
        self.bucket_max = EMPTY_MAX;
        self.umin = EMPTY_MIN;
        self.umax = EMPTY_MAX;
        let (c1, s1) = (self.cos, self.sin);
        let (c, s) = frame(angle);
        self.cos = c;
        self.sin = s;
        let mut first = true;
        for seg in &mut self.segments {
            let rot = |p: [f64; 2]| {
                let x = p[0] * c1 + p[1] * s1;
                let y = p[1] * c1 - p[0] * s1;
                [c * x - s * y, s * x + c * y]
            };
            seg.s = rot(seg.s);
            seg.e = rot(seg.e);
            let su = seg.s[0];
            if first {
                self.umin = su;
                self.umax = su;
            } else {
                if su < self.umin {
                    self.umin = su;
                }
                if self.umax < su {
                    self.umax = su;
                }
            }
            first = false;
            let eu = seg.e[0];
            if self.umin <= eu {
                if self.umax < eu {
                    self.umax = eu;
                }
            } else {
                self.umin = eu;
            }
            seg.d = [seg.e[0] - seg.s[0], seg.e[1] - seg.s[1]];
        }
    }

    /// The u range of the boundaries in the frame of `angle` applied on top of the current
    /// one.
    pub fn probe_u_range(&self, angle: f64) -> (f64, f64) {
        let (c, s) = frame(angle);
        let (mut lo, mut hi) = (EMPTY_MIN, EMPTY_MAX);
        for (k, seg) in self.segments.iter().enumerate() {
            let x = c * seg.s[0] - s * seg.s[1];
            if k == 0 {
                lo = x;
                hi = x;
            } else {
                if x < lo {
                    lo = x;
                }
                if hi < x {
                    hi = x;
                }
            }
            let y = c * seg.e[0] - s * seg.e[1];
            hi = hi.max(y);
            if y <= lo {
                lo = y;
            }
        }
        (lo, hi)
    }

    fn bucket_of(&self, x: f64) -> i32 {
        cvtt((x - self.bucket_min) / self.bucket_width)
    }

    fn clamp(&self, i: i32) -> i32 {
        let n = self.buckets.len() as i32;
        if i < 0 {
            0
        } else if i >= n {
            n - 1
        } else {
            i
        }
    }

    /// Sorts the segments into buckets of about `box_width` along u.
    pub fn process(&mut self, box_width: f64) -> Result<(), &'static str> {
        if self.segments.is_empty() {
            return Ok(());
        }
        if box_width <= 0.0 {
            return Err("invalid box width");
        }
        self.bucket_min = self.umin;
        self.bucket_max = self.umax;
        let range = self.bucket_max - self.bucket_min;
        let n = cvtt(range / box_width).wrapping_add(1);
        self.bucket_width = range / f64::from(n);
        self.buckets = vec![Vec::new(); n.max(0) as usize];
        let eps = self.bucket_width * 0.001;
        for k in 0..self.segments.len() {
            let seg = self.segments[k];
            let i0 = self.clamp(self.bucket_of(seg.s[0] - eps));
            let i1 = self.clamp(self.bucket_of(eps + seg.e[0]));
            for i in i0..=i1 {
                self.buckets[i as usize].push(k);
            }
        }
        Ok(())
    }

    fn values_at(&self, u: f64) -> Option<Vec<f64>> {
        let idx = self.bucket_of(u);
        let n = self.buckets.len() as i32;
        let idx = if idx < 0 { 0 } else { idx.min(n - 1) };
        if idx < 0 || idx >= n {
            return None;
        }
        let mut vs = Vec::new();
        for &k in &self.buckets[idx as usize] {
            let g = &self.segments[k];
            if EPS < g.d[0] && g.s[0] - EPS <= u && u <= g.e[0] - EPS {
                vs.push((u - g.s[0]) * g.d[1] / g.d[0] + g.s[1]);
            }
        }
        Some(vs)
    }

    /// Cuts the boundaries at `u`; with `extend` every interval grows by the pass extension.
    pub fn slice_boundaries(&self, u: f64, extend: bool) -> SliceSet {
        let mut out = SliceSet::new(u, self.cos, self.sin);
        let Some(mut vs) = self.values_at(u) else {
            return out;
        };
        vs.sort_by(f64::total_cmp);
        let n = vs.len();
        if n == 0 {
            return out;
        }
        if extend && self.pass_extension != 0.0 {
            let mut k = 0;
            while k + 1 < n {
                vs[k + 1] += self.pass_extension;
                vs[k] -= self.pass_extension;
                k += 2;
            }
        }
        let mut k = 0;
        while k + 1 < n {
            let lo = vs[k];
            if EPS <= vs[k + 1] - lo {
                while k + 3 < n && vs[k + 2] - EPS < vs[k + 1] {
                    k += 2;
                }
                out.intervals.push((lo, vs[k + 1]));
            }
            k += 2;
        }
        out
    }

    /// Cuts the boundaries at `u` and adds the v extent of every boundary within `offset` of
    /// the line.
    pub fn slice_boundaries_with_offset(&self, u: f64, offset: f64, extend: bool) -> SliceSet {
        let mut plain = self.slice_boundaries(u, false);
        let mut band = SliceSet::new(u, self.cos, self.sin);
        let n = self.buckets.len() as i32;
        let mut i0 = self.clamp(self.bucket_of(u - offset));
        if i0 < 0 {
            i0 = 0;
        }
        let mut i1 = self.clamp(self.bucket_of(u + offset));
        if n - 1 < i1 {
            i1 = n - 1;
        }
        if i1 < 0 || i0 >= n {
            return SliceSet::new(u, self.cos, self.sin);
        }
        for b in i0..=i1 {
            for &k in &self.buckets[b as usize] {
                let g = &self.segments[k];
                let raw = self.bucket_of(g.e[0]);
                let end_bucket = self.clamp(raw);
                let take = end_bucket == b || (b == i1 && raw >= 0 && i1 < raw.min(n - 1));
                if !take {
                    continue;
                }
                if (g.s[0] - offset) - EPS <= u && u <= g.e[0] + offset + EPS {
                    let lo = if u - EPS < g.s[0] + offset || g.d[0] < EPS {
                        g.s[1]
                    } else {
                        ((u - g.s[0]) - offset) * g.d[1] / g.d[0] + g.s[1]
                    };
                    let hi = if g.e[0] - offset < u + EPS || g.d[0] < EPS {
                        g.e[1]
                    } else {
                        ((u - g.s[0]) + offset) * g.d[1] / g.d[0] + g.s[1]
                    };
                    band.add(lo, hi);
                }
            }
        }
        for &(l, h) in &band.intervals {
            plain.add(l, h);
        }
        let ext = self.pass_extension;
        if extend && 0.0 <= ext {
            let mut grown = SliceSet::new(plain.u, plain.cos, plain.sin);
            for &(l, h) in &plain.intervals {
                grown.add(l - ext, ext + h);
            }
            plain = grown;
        }
        let joins: Vec<(f64, f64)> = plain
            .intervals
            .windows(2)
            .filter(|w| w[1].0 - w[0].1 < EPS)
            .map(|w| (w[0].0, w[1].1))
            .collect();
        for (l, h) in joins {
            plain.add(l, h);
        }
        plain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(s: &mut BoundarySlicer) {
        s.add_boundary(
            &[[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [0.0, 4.0], [0.0, 0.0]],
            true,
        );
    }

    #[test]
    fn drive_angle_zero_runs_passes_along_x() {
        let mut s = BoundarySlicer::new(0.0, 0.0);
        square(&mut s);
        // u is Y (up to rounding of the quarter-turn literal), v is -X.
        assert!((s.minimum() - 0.0).abs() < 1e-9 && (s.maximum() - 4.0).abs() < 1e-9);
        s.process(0.25).unwrap();
        let set = s.slice_boundaries(2.0, true);
        assert_eq!(set.size(), 1);
        let (a, b) = set.slice(0);
        assert!((a[0] - 10.0).abs() < 1e-9 && (b[0] - 0.0).abs() < 1e-9);
        assert!((a[1] - 2.0).abs() < 1e-9 && (b[1] - 2.0).abs() < 1e-9);
    }

    #[test]
    fn pass_extension_widens_slices() {
        let mut s = BoundarySlicer::new(0.0, 1.5);
        square(&mut s);
        s.process(0.25).unwrap();
        let (lo, hi) = s.slice_boundaries(2.0, true).intervals[0];
        assert!((lo + 11.5).abs() < 1e-9 && (hi - 1.5).abs() < 1e-9);
        let (lo, hi) = s.slice_boundaries(2.0, false).intervals[0];
        assert!((lo + 10.0).abs() < 1e-9 && hi.abs() < 1e-9);
    }

    #[test]
    fn slice_at_the_top_edge_is_empty() {
        // The upper end of a segment is excluded (u <= end - 1e-6).
        let mut s = BoundarySlicer::new(0.0, 0.0);
        square(&mut s);
        s.process(0.25).unwrap();
        assert_eq!(s.slice_boundaries(4.0, true).size(), 0);
        assert_eq!(s.slice_boundaries(0.0, true).size(), 1);
    }

    #[test]
    fn add_merges_touching_and_ignores_contained() {
        let mut set = SliceSet::new(0.0, 1.0, 0.0);
        set.add(0.0, 1.0);
        set.add(3.0, 2.0);
        set.add(1.0, 1.5);
        assert_eq!(set.intervals, vec![(0.0, 1.5), (2.0, 3.0)]);
        set.add(0.2, 0.3);
        assert_eq!(set.intervals, vec![(0.0, 1.5), (2.0, 3.0)]);
    }

    #[test]
    fn band_slice_covers_nearby_boundary() {
        // A triangle tip above the line still widens the slice within the band.
        let mut s = BoundarySlicer::new(0.0, 0.0);
        square(&mut s);
        s.process(0.25).unwrap();
        let set = s.slice_boundaries_with_offset(3.9, 0.5, true);
        assert_eq!(set.size(), 1);
        let (lo, hi) = set.intervals[0];
        assert!((lo + 10.0).abs() < 1e-9 && hi.abs() < 1e-9);
    }

    #[test]
    fn invalid_box_width_is_refused() {
        let mut s = BoundarySlicer::new(0.0, 0.0);
        square(&mut s);
        assert!(s.process(0.0).is_err());
    }
}

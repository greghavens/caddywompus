//! Spun profile: the silhouette a triangulated body sweeps when it turns about an axis,
//! expressed in the profile half-plane (axial position, radius).
//!
//! This is the facet front end of the profile service: every triangle is cut where its plane
//! meets the projected axis and where the axis pierces it, each resulting edge is turned into
//! the profile plane and linearised to the tolerance, and the pieces are collected as raw
//! profile segments. Arranging the raw segments into closed outer profiles is done by the
//! planar subdivision stage.

/// Minimum distance of the planar subdivision.
pub const MIN_DIST: f64 = 1.0000000000000002e-06;
/// Its square.
pub const MIN_DIST_SQ: f64 = MIN_DIST * MIN_DIST;

pub mod filter;
pub mod smoothing;
pub mod subdivision;

type V3 = [f64; 3];
type V2 = [f64; 2];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn sq(a: V3) -> f64 {
    dot(a, a)
}
fn is_proper(a: V3) -> bool {
    let s = sq(a);
    !(-1e-18 < s && s < 1e-18)
}
fn normalized(a: V3) -> V3 {
    let s = sq(a);
    if s < 1e-18 {
        return [0.0, 0.0, 1.0];
    }
    let k = 1.0 / s.sqrt();
    [k * a[0], k * a[1], k * a[2]]
}

/// True when `c` is a left turn (or straight) from `a` through `b`.
#[must_use]
pub fn left_turn(a: V2, b: V2, c: V2) -> bool {
    0.0 <= (c[1] - b[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - b[0])
}

/// Intersection of the line `a1 a2` with the line `b1 b2`: the point and its parameter on
/// the first line, or `None` when they are parallel.
#[must_use]
pub fn intersect_line_line(a1: V2, a2: V2, b1: V2, b2: V2) -> Option<(V2, f64)> {
    let den = (b2[1] - b1[1]) * (a2[0] - a1[0]) - (b2[0] - b1[0]) * (a2[1] - a1[1]);
    if den == 0.0 {
        return None;
    }
    if a1 == b1 || a1 == b2 {
        return Some((a1, 0.0));
    }
    if a2 == b1 || a2 == b2 {
        return Some((a2, 1.0));
    }
    let t = ((b1[0] - a1[0]) * (b2[1] - b1[1]) - (b1[1] - a1[1]) * (b2[0] - b1[0])) / den;
    Some((
        [t * (a2[0] - a1[0]) + a1[0], t * (a2[1] - a1[1]) + a1[1]],
        t,
    ))
}

/// Distance from `p` to the segment `a b`.
#[must_use]
pub fn dist_point_segment(p: V2, a: V2, b: V2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((p[1] - a[1]) * dy + (p[0] - a[0]) * dx) / (dy * dy + dx * dx);
    let f = [t * dx + a[0], t * dy + a[1]];
    let (ax, ay) = (a[0] - f[0], a[1] - f[1]);
    let at_a = ay * ay + ax * ax <= 0.0;
    let at_b = (b[1] - f[1]) * (b[1] - f[1]) + (b[0] - f[0]) * (b[0] - f[0]) <= 0.0;
    if at_a || at_b || 0.0 <= (f[1] - b[1]) * ay + (f[0] - b[0]) * ax {
        ((f[1] - p[1]).powi(2) + (f[0] - p[0]).powi(2)).sqrt()
    } else {
        let da = ((a[1] - p[1]).powi(2) + (a[0] - p[0]).powi(2)).sqrt();
        let db = ((b[1] - p[1]).powi(2) + (b[0] - p[0]).powi(2)).sqrt();
        if db <= da { db } else { da }
    }
}

/// True when `q` lies on the segment `a b` (inclusive).
fn on_segment(a: V2, b: V2, q: V2) -> bool {
    let (dx, dy) = (a[0] - q[0], a[1] - q[1]);
    if dy * dy + dx * dx <= 0.0 || (b[1] - q[1]).powi(2) + (b[0] - q[0]).powi(2) <= 0.0 {
        return true;
    }
    0.0 <= (q[1] - b[1]) * dy + (q[0] - b[0]) * dx
}

/// One raw profile segment, its ends ordered by axial position then radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RawSegment {
    /// Lower end.
    pub a: V2,
    /// Upper end.
    pub b: V2,
    /// Insertion index.
    pub index: usize,
}

/// The spun-profile accumulator.
#[derive(Clone, Debug)]
pub struct SpunProfile {
    /// Axis origin.
    pub origin: V3,
    /// Axis direction (unit).
    pub axis: V3,
    /// Tolerance.
    pub tolerance: f64,
    /// Mirror the profile about the axis when closing.
    pub mirror: bool,
    /// Keep a straight chord where the turned edge stays within the tolerance of it.
    pub avoid_hyperbolas: bool,
    segments: Vec<RawSegment>,
    /// The arrangement the filtered segments go into, once a bounding box is set.
    pub subdivision: Option<subdivision::PlanarSubdivision>,
}

impl SpunProfile {
    /// A profile about the axis through `origin` along `axis`.
    #[must_use]
    pub fn new(origin: V3, axis: V3, tolerance: f64, mirror: bool, avoid_hyperbolas: bool) -> Self {
        SpunProfile {
            origin,
            axis,
            tolerance,
            mirror,
            avoid_hyperbolas,
            segments: Vec::new(),
            subdivision: None,
        }
    }

    /// Start a new arrangement covering the profile of the box `min`..`max`: the region
    /// spanned by the projected corners (reaching down to the mirrored top when mirroring,
    /// else to the axis), made square and widened by one on every side.
    pub fn set_bounding_box(&mut self, min: V3, max: V3) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for i in 0..8 {
            let c = [
                if i & 1 == 0 { min[0] } else { max[0] },
                if i & 2 == 0 { min[1] } else { max[1] },
                if i & 4 == 0 { min[2] } else { max[2] },
            ];
            let p = self.projected(c);
            for k in 0..2 {
                if p[k] < lo[k] {
                    lo[k] = p[k];
                }
                if hi[k] < p[k] {
                    hi[k] = p[k];
                }
            }
        }
        lo[1] = if self.mirror { -hi[1] } else { 0.0 };
        let (w, h) = (hi[0] - lo[0], hi[1] - lo[1]);
        if w <= h {
            hi[0] = h + lo[0];
        } else {
            hi[1] = w + lo[1];
        }
        self.subdivision = Some(subdivision::PlanarSubdivision::new(
            [lo[0] - 1.0, lo[1] - 1.0],
            [hi[0] + 1.0, hi[1] + 1.0],
            self.tolerance,
            true,
        ));
    }

    /// Pass the raw segments that can be seen from outside into the arrangement, then
    /// forget all raw segments.
    pub fn add_segments_to_add(&mut self) {
        let Some(first) = self.segments.first() else {
            return;
        };
        let (mut minx, mut maxx, mut miny, mut maxy) =
            (first.a[0], first.a[0], first.a[1], first.a[1]);
        for s in &self.segments {
            for p in [s.a, s.b] {
                minx = minx.min(p[0]);
                maxx = maxx.max(p[0]);
                miny = miny.min(p[1]);
                maxy = maxy.max(p[1]);
            }
        }
        let mut f = filter::OutsideFilter::new(minx, maxx, miny, maxy);
        for s in &self.segments {
            f.insert(s.a, s.b);
        }
        let keep = f.process();
        if let Some(ps) = self.subdivision.as_mut() {
            for k in keep {
                let (a, b) = f.pieces[k];
                let mut line = subdivision::InputCurve {
                    start: a,
                    end: b,
                    center: [0.0, 0.0],
                    is_arc: false,
                };
                ps.add_segment(&mut line, None, 0, true);
            }
        }
        self.segments.clear();
    }

    /// Finish the arrangement: add its mirror image when mirroring, then thin it. False
    /// without an arrangement.
    pub fn on_close(&mut self) -> bool {
        let mirror = self.mirror;
        let Some(ps) = self.subdivision.as_mut() else {
            return false;
        };
        if mirror {
            ps.add_mirrored_segments();
        }
        ps.thin_components(MIN_DIST);
        true
    }

    /// The closed outer profiles of the arrangement.
    #[must_use]
    pub fn profiles(&self) -> Vec<Vec<subdivision::ProfileEntity>> {
        self.subdivision
            .as_ref()
            .map(subdivision::PlanarSubdivision::get_profiles)
            .unwrap_or_default()
    }

    /// The raw segments collected so far.
    #[must_use]
    pub fn raw_segments(&self) -> &[RawSegment] {
        &self.segments
    }

    /// A point in the profile plane: axial position and distance from the axis.
    #[must_use]
    pub fn projected(&self, p: V3) -> V2 {
        let d = sub(p, self.origin);
        let t = dot(d, self.axis);
        let foot = [
            t * self.axis[0] + self.origin[0],
            t * self.axis[1] + self.origin[1],
            t * self.axis[2] + self.origin[2],
        ];
        [t, sq(sub(p, foot)).sqrt()]
    }

    fn add_raw_segment(&mut self, a: V2, b: V2) {
        if a == b {
            return;
        }
        let (lo, hi) = if a[0] < b[0] || (a[0] == b[0] && a[1] < b[1]) {
            (a, b)
        } else {
            (b, a)
        };
        let index = self.segments.len();
        self.segments.push(RawSegment {
            a: lo,
            b: hi,
            index,
        });
    }

    /// Turns the 3D segment `p q` into the profile plane, subdividing it until the turned
    /// curve stays within a tenth of the tolerance of its chords.
    pub fn linearize_and_rotate_segment(&mut self, p: V3, q: V3) {
        // Entries are (3D point, profile point).
        let mut done: Vec<(V3, V2)> = vec![(q, self.projected(q))];
        let mut todo: Vec<(V3, V2)> = vec![(p, self.projected(p))];
        let tol2 = (self.tolerance * 0.1) * (self.tolerance * 0.1);
        while let Some(&(a3, a2)) = todo.last() {
            let (b3, b2) = *done.last().expect("done is never empty");
            let m3 = [
                (b3[0] + a3[0]) * 0.5,
                (b3[1] + a3[1]) * 0.5,
                (b3[2] + a3[2]) * 0.5,
            ];
            let t = (m3[1] - self.origin[1]) * self.axis[1]
                + (m3[0] - self.origin[0]) * self.axis[0]
                + (m3[2] - self.origin[2]) * self.axis[2];
            let off = [
                m3[0] - (t * self.axis[0] + self.origin[0]),
                m3[1] - (t * self.axis[1] + self.origin[1]),
                m3[2] - (t * self.axis[2] + self.origin[2]),
            ];
            let r = sq(off).sqrt();
            let (du, dv) = ((a2[0] + b2[0]) * 0.5 - t, (b2[1] + a2[1]) * 0.5 - r);
            let flat = dv * dv + du * du <= tol2
                || (b2[1] - r).powi(2) + (b2[0] - t).powi(2) <= MIN_DIST_SQ * 1.1
                || (a2[1] - r).powi(2) + (a2[0] - t).powi(2) <= MIN_DIST_SQ * 1.1;
            if flat {
                done.push(todo.pop().expect("checked above"));
            } else {
                todo.push((m3, [t, r]));
            }
        }
        let pp = self.projected(p);
        let pq = self.projected(q);
        if !self.avoid_hyperbolas {
            let mut prev = done.pop().expect("non-empty").1;
            while let Some((_, cur)) = done.pop() {
                self.add_raw_segment(prev, cur);
                prev = cur;
            }
            return;
        }
        // Keep the chord unless a subdivision point strays beyond the tolerance.
        let mut stack = vec![*done.last().expect("non-empty")];
        done.pop();
        let mut curved = false;
        while let Some(e) = done.pop() {
            stack.push(e);
            if dist_point_segment(e.1, pp, pq) > self.tolerance {
                curved = true;
            }
        }
        if curved {
            let mut prev = stack.pop().expect("non-empty").1;
            while let Some((_, cur)) = stack.pop() {
                self.add_raw_segment(prev, cur);
                prev = cur;
            }
        } else {
            self.add_raw_segment(pp, pq);
        }
    }

    /// Adds one facet.
    pub fn add_triangle(&mut self, p1: V3, p2: V3, p3: V3) {
        let e1 = sub(p2, p1);
        let e2 = sub(p3, p1);
        let n = cross(e1, e2);
        if !is_proper(n) {
            self.linearize_and_rotate_segment(p1, p2);
            self.linearize_and_rotate_segment(p2, p3);
            self.linearize_and_rotate_segment(p3, p1);
            return;
        }
        let u = normalized(e1);
        let n = normalized(n);
        let w = normalized(cross(n, u));
        let to2 = |p: V3| {
            let d = sub(p, p1);
            [dot(d, u), dot(d, w)]
        };
        let to3 = |q: V2| {
            [
                u[0] * q[0] + p1[0] + w[0] * q[1],
                u[1] * q[0] + p1[1] + w[1] * q[1],
                u[2] * q[0] + p1[2] + w[2] * q[1],
            ]
        };
        let a = [0.0, 0.0];
        let b = to2(p2);
        let c = to2(p3);
        let d = dot(n, self.axis);
        let mut pierce = None;
        if d <= -1e-9 || 1e-9 <= d {
            let t = dot(sub(p1, self.origin), n) / d;
            let p = [
                t * self.axis[0] + self.origin[0],
                t * self.axis[1] + self.origin[1],
                t * self.axis[2] + self.origin[2],
            ];
            let q = to2(p);
            let inside = (left_turn(q, a, b) && left_turn(q, b, c) && left_turn(q, c, a))
                || (left_turn(q, b, a) && left_turn(q, c, b) && left_turn(q, a, c));
            if inside {
                pierce = Some(p);
            }
        }
        let k = dot(self.axis, n) / sq(n);
        let ap = [
            self.axis[0] - k * n[0],
            self.axis[1] - k * n[1],
            self.axis[2] - k * n[2],
        ];
        if !is_proper(ap) {
            if let Some(p) = pierce {
                self.linearize_and_rotate_segment(p, p1);
                self.linearize_and_rotate_segment(p, p2);
                self.linearize_and_rotate_segment(p, p3);
            }
            self.linearize_and_rotate_segment(p1, p2);
            self.linearize_and_rotate_segment(p2, p3);
            self.linearize_and_rotate_segment(p3, p1);
            return;
        }
        let k = dot(sub(self.origin, p1), n) / sq(n);
        let o = [
            self.origin[0] - n[0] * k,
            self.origin[1] - n[1] * k,
            self.origin[2] - n[2] * k,
        ];
        let o2 = to2(o);
        let l1 = o2;
        let l2 = [dot(ap, u) + o2[0], dot(ap, w) + o2[1]];
        // A crossing of an edge with the projected axis splits that edge, unless the turned
        // edge stays within the tolerance of its chord.
        let crossing = |me: &Self, s: V2, e: V2, s3: V3, e3: V3, first: Option<V2>| {
            let (q, _) = intersect_line_line(s, e, l1, l2)?;
            if !on_segment(s, e, q) {
                return None;
            }
            if let Some(f) = first
                && (q[1] - f[1]).powi(2) + (q[0] - f[0]).powi(2) <= MIN_DIST_SQ
            {
                return None;
            }
            let q3 = to3(q);
            if me.avoid_hyperbolas {
                let dist = dist_point_segment(me.projected(q3), me.projected(s3), me.projected(e3));
                if dist <= me.tolerance {
                    return None;
                }
            }
            Some((q, q3))
        };
        let mut first: Option<(V2, V3)> = None;
        let mut second: Option<V3> = None;
        if let Some((q, q3)) = crossing(self, a, b, p1, p2, None) {
            self.linearize_and_rotate_segment(p1, q3);
            self.linearize_and_rotate_segment(q3, p2);
            first = Some((q, q3));
        } else {
            self.linearize_and_rotate_segment(p1, p2);
        }
        if let Some((q, q3)) = crossing(self, b, c, p2, p3, first.map(|f| f.0)) {
            self.linearize_and_rotate_segment(p2, q3);
            self.linearize_and_rotate_segment(q3, p3);
            if first.is_none() {
                first = Some((q, q3));
            } else {
                second = Some(q3);
            }
        } else {
            self.linearize_and_rotate_segment(p2, p3);
        }
        // A third crossing replaces the second.
        if let Some((_, q3)) = crossing(self, c, a, p3, p1, first.map(|f| f.0)) {
            self.linearize_and_rotate_segment(p3, q3);
            self.linearize_and_rotate_segment(q3, p1);
            if first.is_none() {
                return;
            }
            second = Some(q3);
        } else {
            self.linearize_and_rotate_segment(p3, p1);
        }
        let (Some((_, f3)), Some(s3)) = (first, second) else {
            return;
        };
        match pierce {
            Some(p) => {
                self.linearize_and_rotate_segment(f3, p);
                self.linearize_and_rotate_segment(p, s3);
            }
            None => self.linearize_and_rotate_segment(f3, s3),
        }
    }
}

/// Raw spun-profile segments of a triangulated body about an axis.
#[must_use]
pub fn spun_profile_segments(
    triangles: &[[V3; 3]],
    axis_point: V3,
    axis_direction: V3,
    tolerance: f64,
) -> Vec<RawSegment> {
    let mut sp = SpunProfile::new(
        axis_point,
        normalized(axis_direction),
        tolerance,
        true,
        true,
    );
    for t in triangles {
        sp.add_triangle(t[0], t[1], t[2]);
    }
    sp.segments
}

/// The frame that places a profile's (axial position, radius) coordinates in space:
/// `origin + s * x + r * y`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileFrame {
    /// The axis point.
    pub origin: V3,
    /// The axis direction, as given.
    pub x: V3,
    /// The radial direction: the reference direction made perpendicular to the axis.
    pub y: V3,
    /// `x` cross `y`.
    pub z: V3,
}

impl ProfileFrame {
    /// The frame with `x` along `axis` and `y` the part of `reference` perpendicular to it
    /// (the z direction when that part vanishes).
    #[must_use]
    pub fn new(origin: V3, axis: V3, reference: V3) -> Self {
        let x = axis;
        let d = reference[0] * x[0] + x[1] * reference[1] + x[2] * reference[2];
        let mut y = [
            reference[0] - d * x[0],
            reference[1] - d * x[1],
            reference[2] - d * x[2],
        ];
        let l2 = y[1] * y[1] + y[0] * y[0] + y[2] * y[2];
        if l2 < 1e-18 {
            y = [0.0, 0.0, 1.0];
        } else {
            let k = 1.0 / l2.sqrt();
            y = [y[0] * k, y[1] * k, y[2] * k];
        }
        let z = [
            x[1] * y[2] - x[2] * y[1],
            -(x[0] * y[2] - x[2] * y[0]),
            x[0] * y[1] - x[1] * y[0],
        ];
        ProfileFrame { origin, x, y, z }
    }

    /// The point in space of the profile point `p`.
    #[must_use]
    pub fn place(&self, p: V2) -> V3 {
        let f = |k: usize| self.x[k] * p[0] + self.y[k] * p[1] + self.origin[k];
        [f(0), f(1), f(2)]
    }
}

/// Spun profiles with the frame that places them in space.
#[derive(Clone, Debug, PartialEq)]
pub struct SpunProfiles {
    /// Places the profile coordinates in space.
    pub frame: ProfileFrame,
    /// Closed counter-clockwise profiles in (axial position, radius) coordinates.
    pub profiles: Vec<Vec<subdivision::ProfileEntity>>,
}

/// How [`spun_profile_of_facets`] runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SpunProfileOptions {
    /// Replace runs of straight pieces that follow a circle by arcs.
    pub fit_arcs: bool,
    /// Keep only the half profile on the positive radius side instead of mirroring it
    /// about the axis.
    pub half_profile: bool,
}

/// The spun profile of a faceted body about the axis through `origin` along `axis`, in the
/// kernel's length units (millimetres).
///
/// The body's box, grown by 10 on every side, bounds the arrangement; facet corners are
/// taken at single precision, as the facet stream stores them. Profiles are smoothed by
/// merging nearly straight runs within a tenth of the tolerance, after the optional arc
/// fitting.
#[must_use]
pub fn spun_profile_of_facets(
    facets: &[[V3; 3]],
    origin: V3,
    axis: V3,
    reference: V3,
    tolerance: f64,
    options: SpunProfileOptions,
) -> SpunProfiles {
    let frame = ProfileFrame::new(origin, axis, reference);
    let mut sp = SpunProfile::new(origin, axis, tolerance, !options.half_profile, true);
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for t in facets {
        for p in t {
            for k in 0..3 {
                if p[k] < min[k] {
                    min[k] = p[k];
                }
                if p[k] > max[k] {
                    max[k] = p[k];
                }
            }
        }
    }
    let grow = 10.0;
    sp.set_bounding_box(
        [min[0] - grow, min[1] - grow, min[2] - grow],
        [max[0] + grow, max[1] + grow, grow + max[2]],
    );
    let single = |p: V3| {
        [
            f64::from(p[0] as f32),
            f64::from(p[1] as f32),
            f64::from(p[2] as f32),
        ]
    };
    for t in facets {
        sp.add_triangle(single(t[0]), single(t[1]), single(t[2]));
    }
    sp.add_segments_to_add();
    sp.on_close();
    let mut profiles = sp.profiles();
    if options.fit_arcs {
        for p in &mut profiles {
            smoothing::fit_arcs(p, tolerance);
        }
    }
    for p in &mut profiles {
        smoothing::fit_lines(p, tolerance * 0.1);
    }
    SpunProfiles { frame, profiles }
}

/// The closed spun profiles of a triangulated body about an axis: the outline in the
/// (axial position, radius) plane, mirrored about the axis, each profile counter-clockwise.
#[must_use]
pub fn spun_profile(
    triangles: &[[V3; 3]],
    axis_point: V3,
    axis_direction: V3,
    tolerance: f64,
) -> Vec<Vec<subdivision::ProfileEntity>> {
    if triangles.is_empty() {
        return Vec::new();
    }
    spun_profile_of_facets(
        triangles,
        axis_point,
        normalized(axis_direction),
        [0.0, 0.0, 1.0],
        tolerance,
        SpunProfileOptions::default(),
    )
    .profiles
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projection_is_axial_position_and_radius() {
        let sp = SpunProfile::new([0.0; 3], [0.0, 0.0, 1.0], 0.001, true, true);
        assert_eq!(sp.projected([3.0, 4.0, 2.0]), [2.0, 5.0]);
    }

    #[test]
    fn segment_parallel_to_axis_stays_straight() {
        let mut sp = SpunProfile::new([0.0; 3], [0.0, 0.0, 1.0], 0.001, true, true);
        sp.linearize_and_rotate_segment([1.0, 0.0, 0.0], [1.0, 0.0, 5.0]);
        assert_eq!(sp.raw_segments().len(), 1);
        assert_eq!(sp.raw_segments()[0].a, [0.0, 1.0]);
        assert_eq!(sp.raw_segments()[0].b, [5.0, 1.0]);
    }

    #[test]
    fn skew_segment_is_linearised_as_a_hyperbola() {
        // A segment passing the axis at distance 1 turns into a hyperbola r^2 = 1 + s^2.
        let mut sp = SpunProfile::new([0.0; 3], [0.0, 0.0, 1.0], 0.001, true, true);
        sp.linearize_and_rotate_segment([1.0, -5.0, -5.0], [1.0, 5.0, 5.0]);
        let segs = sp.raw_segments();
        assert!(segs.len() > 4);
        for s in segs {
            for p in [s.a, s.b] {
                let expect = (1.0 + p[0] * p[0]).sqrt();
                assert!((p[1] - expect).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn line_line_and_point_segment_helpers() {
        let (q, t) = intersect_line_line([0.0, 0.0], [2.0, 0.0], [1.0, -1.0], [1.0, 1.0]).unwrap();
        assert_eq!((q, t), ([1.0, 0.0], 0.5));
        assert!(intersect_line_line([0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]).is_none());
        assert_eq!(dist_point_segment([1.0, 1.0], [0.0, 0.0], [2.0, 0.0]), 1.0);
        assert_eq!(dist_point_segment([3.0, 0.0], [0.0, 0.0], [2.0, 0.0]), 1.0);
    }

    #[test]
    fn triangle_crossing_the_axis_plane_is_split() {
        // A triangle in the plane y = 0 straddling the axis: its silhouette reaches r = 0.
        let segs = spun_profile_segments(
            &[[[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 2.0]]],
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.001,
        );
        assert!(!segs.is_empty());
        assert!(segs.iter().all(|s| s.a[1] >= 0.0 && s.b[1] >= 0.0));
    }

    #[test]
    fn a_faceted_cylinder_spins_into_one_rectangle_about_its_axis() {
        let n = 16;
        let ring = |x: f64| -> Vec<V3> {
            (0..n)
                .map(|i| {
                    let a = std::f64::consts::TAU * f64::from(i) / f64::from(n);
                    [x, a.cos(), a.sin()]
                })
                .collect()
        };
        let (r0, r1) = (ring(0.0), ring(2.0));
        let mut tris = Vec::new();
        for i in 0..n as usize {
            let j = (i + 1) % n as usize;
            tris.push([r0[i], r0[j], r1[j]]);
            tris.push([r0[i], r1[j], r1[i]]);
            tris.push([[0.0, 0.0, 0.0], r0[j], r0[i]]);
            tris.push([[2.0, 0.0, 0.0], r1[i], r1[j]]);
        }
        let profiles = spun_profile(&tris, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.001);
        assert_eq!(profiles.len(), 1);
        let p = &profiles[0];
        assert!(subdivision::profile_signed_area(p) > 0.0);
        let mut corners: Vec<V2> = p.iter().map(subdivision::ProfileEntity::end).collect();
        corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(corners.len(), 4, "{corners:?}");
        for (c, e) in corners
            .iter()
            .zip([[0.0, -1.0], [0.0, 1.0], [2.0, -1.0], [2.0, 1.0]])
        {
            assert!(
                (c[0] - e[0]).abs() < 1e-6 && (c[1] - e[1]).abs() < 1e-6,
                "{corners:?}"
            );
        }
    }
    #[test]
    fn profile_frame_takes_the_reference_perpendicular_to_the_axis() {
        let f = ProfileFrame::new([1.0, 2.0, 3.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
        assert_eq!(f.y, [0.0, 1.0, 0.0]);
        assert_eq!(f.z, [0.0, 0.0, 1.0]);
        assert_eq!(f.place([2.0, 5.0]), [3.0, 7.0, 3.0]);
        let g = ProfileFrame::new([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
        assert_eq!(g.y, [0.0, 0.0, 1.0]);
    }
}

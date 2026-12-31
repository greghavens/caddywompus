//! The outline of a part to nest, as the nester's geometry store takes it.

use super::geo::{Geo, KIND_LINE, KIND_SPLINE};

/// A piece of a contour, from the end of the piece before it.
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeSegment {
    /// A straight line.
    Line {
        /// Start point.
        from: (f64, f64),
        /// End point.
        to: (f64, f64),
    },
    /// A circular arc; one whose ends meet is a whole circle.
    Arc {
        /// Start point.
        from: (f64, f64),
        /// End point.
        to: (f64, f64),
        /// Centre.
        center: (f64, f64),
        /// Whether it turns clockwise.
        clockwise: bool,
    },
    /// Any other curve, by points along it.
    Curve {
        /// Start point.
        from: (f64, f64),
        /// End point.
        to: (f64, f64),
        /// The points between, in order.
        between: Vec<(f64, f64)>,
    },
}

/// Twice the area, the area moments, the length and the box of a contour.
#[derive(Clone, Copy, Debug, Default)]
struct Measure {
    area2: f64,
    mx: f64,
    my: f64,
    length: f64,
    high: (f64, f64),
    low: (f64, f64),
}

impl Measure {
    fn new() -> Self {
        Self {
            high: (f64::NEG_INFINITY, f64::NEG_INFINITY),
            low: (f64::INFINITY, f64::INFINITY),
            ..Self::default()
        }
    }

    fn reach(&mut self, p: (f64, f64)) {
        self.high = (self.high.0.max(p.0), self.high.1.max(p.1));
        self.low = (self.low.0.min(p.0), self.low.1.min(p.1));
    }

    fn line(&mut self, a: (f64, f64), b: (f64, f64)) {
        let cross = a.0 * b.1 - b.0 * a.1;
        self.area2 += cross;
        self.mx += (a.0 + b.0) * cross;
        self.my += (a.1 + b.1) * cross;
        self.length += (b.0 - a.0).hypot(b.1 - a.1);
        self.reach(a);
        self.reach(b);
    }

    fn arc(&mut self, a: (f64, f64), b: (f64, f64), c: (f64, f64), clockwise: bool) {
        let (sweep, start, r) = turn_of(a, b, c, clockwise);
        // The chord, then the segment between it and the arc.
        let before = self.length;
        self.line(a, b);
        self.length = before + r * sweep.abs();
        let seg2 = r * r * (sweep - sweep.sin());
        let mid = start + sweep * 0.5;
        if seg2 != 0.0 {
            let far = 4.0 * r * (sweep.abs() * 0.5).sin().powi(3)
                / (3.0 * (sweep.abs() - sweep.abs().sin()));
            let at = (c.0 + far * mid.cos(), c.1 + far * mid.sin());
            self.area2 += seg2;
            self.mx += 3.0 * at.0 * seg2;
            self.my += 3.0 * at.1 * seg2;
        }
        for k in 0..4 {
            let q = f64::from(k) * std::f64::consts::FRAC_PI_2;
            let ahead = if clockwise { start - q } else { q - start };
            if ahead.rem_euclid(std::f64::consts::TAU) < sweep.abs() {
                self.reach((c.0 + r * q.cos(), c.1 + r * q.sin()));
            }
        }
    }
}

/// The sweep (positive counter-clockwise), start angle and radius of an arc.
fn turn_of(a: (f64, f64), b: (f64, f64), c: (f64, f64), clockwise: bool) -> (f64, f64, f64) {
    let start = (a.1 - c.1).atan2(a.0 - c.0);
    let end = (b.1 - c.1).atan2(b.0 - c.0);
    let tau = std::f64::consts::TAU;
    let r = (a.0 - c.0).hypot(a.1 - c.1);
    let whole = (a.0 - b.0).hypot(a.1 - b.1) <= r * 1e-6;
    let sweep = if whole {
        tau
    } else if clockwise {
        (start - end).rem_euclid(tau)
    } else {
        (end - start).rem_euclid(tau)
    };
    (if clockwise { -sweep } else { sweep }, start, r)
}

impl ShapeSegment {
    fn from(&self) -> (f64, f64) {
        match self {
            Self::Line { from, .. } | Self::Arc { from, .. } | Self::Curve { from, .. } => *from,
        }
    }

    fn to(&self) -> (f64, f64) {
        match self {
            Self::Line { to, .. } | Self::Arc { to, .. } | Self::Curve { to, .. } => *to,
        }
    }

    /// The segment in units `by` times as small.
    #[must_use]
    pub fn scaled(&self, by: f64) -> Self {
        self.mapped(|p| (p.0 * by, p.1 * by), false)
    }

    /// The segment upside down: `y` becomes `width - y`.
    #[must_use]
    pub fn flipped(&self, width: f64) -> Self {
        self.mapped(|p| (p.0, width - p.1), true)
    }

    /// The segment with its points moved by `at`, which mirrors them when `mirrors`.
    fn mapped(&self, at: impl Fn(&(f64, f64)) -> (f64, f64), mirrors: bool) -> Self {
        match self {
            Self::Line { from, to } => Self::Line {
                from: at(from),
                to: at(to),
            },
            Self::Arc {
                from,
                to,
                center,
                clockwise,
            } => Self::Arc {
                from: at(from),
                to: at(to),
                center: at(center),
                clockwise: *clockwise != mirrors,
            },
            Self::Curve { from, to, between } => Self::Curve {
                from: at(from),
                to: at(to),
                between: between.iter().map(at).collect(),
            },
        }
    }

    fn reversed(&self) -> Self {
        match self.clone() {
            Self::Line { from, to } => Self::Line { from: to, to: from },
            Self::Arc {
                from,
                to,
                center,
                clockwise,
            } => Self::Arc {
                from: to,
                to: from,
                center,
                clockwise: !clockwise,
            },
            Self::Curve {
                from,
                to,
                mut between,
            } => {
                between.reverse();
                Self::Curve {
                    from: to,
                    to: from,
                    between,
                }
            }
        }
    }
}

/// The contour turned the other way.
pub(crate) fn reversed(contour: &[ShapeSegment]) -> Vec<ShapeSegment> {
    contour.iter().rev().map(ShapeSegment::reversed).collect()
}

fn measure(contour: &[ShapeSegment]) -> Measure {
    let mut m = Measure::new();
    for s in contour {
        match s {
            ShapeSegment::Line { from, to } => m.line(*from, *to),
            ShapeSegment::Arc {
                from,
                to,
                center,
                clockwise,
            } => m.arc(*from, *to, *center, *clockwise),
            ShapeSegment::Curve { from, to, between } => {
                let mut at = *from;
                for p in between.iter().chain(std::iter::once(to)) {
                    m.line(at, *p);
                    at = *p;
                }
            }
        }
    }
    m
}

/// Whether a closed contour holds a point: a ray from it towards greater x crosses the
/// contour an odd number of times. An arc is taken by its rising and falling pieces, so it
/// follows the same rule as a straight edge where it starts and ends.
fn holds(contour: &[ShapeSegment], p: (f64, f64)) -> bool {
    use std::f64::consts::{FRAC_PI_2, PI};
    let mut inside = false;
    // An edge from `a` to `b`, met at the height of `p` where `x` says.
    let mut edge = |a: f64, b: f64, x: &dyn Fn() -> f64| {
        if (a > p.1) != (b > p.1) && p.0 < x() {
            inside = !inside;
        }
    };
    for s in contour {
        let points: &[(f64, f64)] = match s {
            ShapeSegment::Line { .. } => &[],
            ShapeSegment::Curve { between, .. } => between,
            ShapeSegment::Arc {
                from,
                to,
                center,
                clockwise,
            } => {
                let (sweep, start, r) = turn_of(*from, *to, *center, *clockwise);
                let dy = p.1 - center.1;
                let (mut at, mut angle) = (from.1, start);
                while angle != start + sweep {
                    // On to the next highest or lowest point, or the end.
                    let quarter = (angle - FRAC_PI_2) / PI;
                    let turn = if sweep > 0.0 {
                        FRAC_PI_2 + PI * ((quarter + 1e-12).floor() + 1.0)
                    } else {
                        FRAC_PI_2 + PI * ((quarter - 1e-12).ceil() - 1.0)
                    };
                    let last = if sweep > 0.0 {
                        turn >= start + sweep
                    } else {
                        turn <= start + sweep
                    };
                    let (next, y) = if last {
                        (start + sweep, to.1)
                    } else {
                        (turn, center.1 + r * turn.sin().signum())
                    };
                    let half = (r * r - dy * dy).max(0.0).sqrt();
                    let right = ((angle + next) * 0.5).cos() > 0.0;
                    edge(at, y, &|| center.0 + if right { half } else { -half });
                    (at, angle) = (y, next);
                }
                continue;
            }
        };
        let mut a = s.from();
        for &b in points.iter().chain([&s.to()]) {
            edge(a.1, b.1, &|| (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0);
            a = b;
        }
    }
    inside
}

/// How far a point is from a contour, and which way the contour runs at the place nearest to
/// it.
fn nearest(contour: &[ShapeSegment], p: (f64, f64)) -> (f64, (f64, f64)) {
    let to_line = |a: (f64, f64), b: (f64, f64)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let long = dx * dx + dy * dy;
        let along = (p.0 - a.0) * dx + (p.1 - a.1) * dy;
        let t = if long > 0.0 {
            (along / long).clamp(0.0, 1.0)
        } else {
            0.0
        };
        ((p.0 - a.0 - dx * t).hypot(p.1 - a.1 - dy * t), (dx, dy))
    };
    let mut best = (f64::INFINITY, (0.0, 0.0));
    let mut take = |found: (f64, (f64, f64))| {
        if found.0 < best.0 {
            best = found;
        }
    };
    for s in contour {
        match s {
            ShapeSegment::Line { from, to } => take(to_line(*from, *to)),
            ShapeSegment::Curve { from, to, between } => {
                let mut a = *from;
                for &b in between.iter().chain([to]) {
                    take(to_line(a, b));
                    a = b;
                }
            }
            ShapeSegment::Arc {
                from,
                to,
                center,
                clockwise,
            } => {
                let (sweep, start, r) = turn_of(*from, *to, *center, *clockwise);
                let (dx, dy) = (p.0 - center.0, p.1 - center.1);
                let turn = (dy.atan2(dx) - start) * sweep.signum();
                if turn.rem_euclid(std::f64::consts::TAU) <= sweep.abs() {
                    let way = (-dy * sweep.signum(), dx * sweep.signum());
                    take(((dx.hypot(dy) - r).abs(), way));
                }
            }
        }
    }
    best
}

/// The corners of a contour: the ends of its segments and the points of its curves.
fn corners(contour: &[ShapeSegment]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for s in contour {
        out.push(s.from());
        if let ShapeSegment::Curve { between, .. } = s {
            out.extend_from_slice(between);
        }
    }
    out
}

/// The point a share `k` along a segment.
fn along(s: &ShapeSegment, k: f64) -> (f64, f64) {
    let between =
        |a: (f64, f64), b: (f64, f64), k: f64| (a.0 + (b.0 - a.0) * k, a.1 + (b.1 - a.1) * k);
    match s {
        ShapeSegment::Line { from, to } => between(*from, *to, k),
        ShapeSegment::Curve {
            from,
            to,
            between: points,
        } => {
            let at = |i: usize| match i {
                0 => *from,
                i => points.get(i - 1).copied().unwrap_or(*to),
            };
            let place = k * (points.len() + 1) as f64;
            let i = (place as usize).min(points.len());
            between(at(i), at(i + 1), place - i as f64)
        }
        ShapeSegment::Arc {
            from,
            to,
            center,
            clockwise,
        } => {
            let (sweep, start, r) = turn_of(*from, *to, *center, *clockwise);
            let (y, x) = (start + sweep * k).sin_cos();
            (center.0 + r * x, center.1 + r * y)
        }
    }
}

/// A rectangle by its low and its high corner.
type Extent = ((f64, f64), (f64, f64));

/// The lines and arcs of a contour under a tree of the rectangles around them, so that only
/// those near a point are looked at.
struct Track {
    pieces: Vec<ShapeSegment>,
    /// The rectangles around the pieces from `leaves` on, and before them each that around
    /// the two at twice its place and the next.
    extents: Vec<Extent>,
    leaves: usize,
}

impl Track {
    fn new(contour: &[ShapeSegment]) -> Self {
        let mut pieces = Vec::new();
        for s in contour {
            if let ShapeSegment::Curve { from, to, between } = s {
                let ends = std::iter::once(from).chain(between);
                let next = between.iter().chain([to]);
                pieces.extend(
                    ends.zip(next)
                        .map(|(a, b)| ShapeSegment::Line { from: *a, to: *b }),
                );
            } else {
                pieces.push(s.clone());
            }
        }
        let leaves = pieces.len().next_power_of_two();
        let nothing = (
            (f64::INFINITY, f64::INFINITY),
            (f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        let mut extents = vec![nothing; 2 * leaves];
        for (e, s) in extents[leaves..].iter_mut().zip(&pieces) {
            *e = around(s);
        }
        for i in (1..leaves).rev() {
            let (a, b) = (extents[2 * i], extents[2 * i + 1]);
            extents[i] = (
                (a.0.0.min(b.0.0), a.0.1.min(b.0.1)),
                (a.1.0.max(b.1.0), a.1.1.max(b.1.1)),
            );
        }
        Self {
            pieces,
            extents,
            leaves,
        }
    }

    /// As [`nearest`] for the whole contour.
    fn nearest(&self, p: (f64, f64)) -> (f64, (f64, f64)) {
        let off = |i: usize| {
            let (low, high) = self.extents[i];
            let beside = |v: f64, a: f64, b: f64| (a - v).max(v - b).max(0.0);
            beside(p.0, low.0, high.0).hypot(beside(p.1, low.1, high.1))
        };
        let mut best = (f64::INFINITY, (0.0, 0.0));
        let mut open = vec![(off(1), 1)];
        while let Some((away, i)) = open.pop() {
            if away >= best.0 {
                continue;
            }
            if i < self.leaves {
                let (a, b) = ((off(2 * i), 2 * i), (off(2 * i + 1), 2 * i + 1));
                // The nearer one is looked at first.
                open.extend(if a.0 < b.0 { [b, a] } else { [a, b] });
            } else if let Some(s) = self.pieces.get(i - self.leaves) {
                let found = nearest(std::slice::from_ref(s), p);
                if found.0 < best.0 {
                    best = found;
                }
            }
        }
        best
    }

    /// Whether no part of the contour is as near to a point as `gap`.
    fn clear(&self, p: (f64, f64), gap: f64) -> bool {
        let mut open = vec![1];
        while let Some(i) = open.pop() {
            let (low, high) = self.extents[i];
            let beside = p.0 >= low.0 - gap
                && p.0 <= high.0 + gap
                && p.1 >= low.1 - gap
                && p.1 <= high.1 + gap;
            if !beside {
                continue;
            }
            if i < self.leaves {
                open.extend([2 * i, 2 * i + 1]);
            } else if let Some(s) = self.pieces.get(i - self.leaves)
                && nearest(std::slice::from_ref(s), p).0 <= gap
            {
                return false;
            }
        }
        true
    }
}

/// A rectangle around a segment, which may be larger than need be.
fn around(s: &ShapeSegment) -> Extent {
    let mut points = vec![s.from(), s.to()];
    match s {
        ShapeSegment::Line { .. } => {}
        ShapeSegment::Curve { between, .. } => points.extend_from_slice(between),
        ShapeSegment::Arc {
            from,
            to,
            center,
            clockwise,
        } => {
            let (sweep, _, r) = turn_of(*from, *to, *center, *clockwise);
            // An arc of up to half a turn is nowhere farther from its start than its end is.
            let (c, far) = if sweep.abs() <= std::f64::consts::PI {
                (*from, (to.0 - from.0).hypot(to.1 - from.1))
            } else {
                (*center, r)
            };
            // Its end may be off the circle by a little.
            let far = far + r * 1e-6;
            points.extend([(c.0 - far, c.1 - far), (c.0 + far, c.1 + far)]);
        }
    }
    points
        .iter()
        .fold((points[0], points[0]), |(low, high), p| {
            (
                (low.0.min(p.0), low.1.min(p.1)),
                (high.0.max(p.0), high.1.max(p.1)),
            )
        })
}

/// A step that leads through `n` things to every one of them, far apart one after the other.
fn scattered(n: usize) -> usize {
    let shared = |mut a: usize, mut b: usize| {
        while b > 0 {
            (a, b) = (b, a % b);
        }
        a
    };
    let golden = (n as f64 * 0.618_033_988_75) as usize;
    (golden.max(1)..).find(|&k| shared(k, n) == 1).unwrap_or(1)
}

/// Whether `outer` holds `inner`, two contours that may touch or run along each other but do
/// not cross; `size` is the outer one's extent.
///
/// A place of the inner contour off the outer one is inside it or not, and so is the whole;
/// of the ends and middles of its segments the first clear of the outer contour is taken, or
/// else the farthest from it of some. When they all lie on it, the two run along each other all
/// the way, and the inner one lies inside when both have their insides on the same side. Only a
/// corner of the outer contour would not tell that, so a place well off the corners is taken.
fn encloses(
    outer: (&[ShapeSegment], &Measure),
    inner: (&[ShapeSegment], &Measure),
    size: f64,
) -> bool {
    let mut places = Vec::new();
    for s in inner.0 {
        places.extend([s.from(), along(s, 0.5)]);
        if let ShapeSegment::Curve { between, .. } = s {
            places.extend_from_slice(between);
        }
    }
    // Taken from all round in turn, so that a stretch along the outer contour is soon left.
    let step = scattered(places.len());
    let turn = |i: usize| places[i * step % places.len()];
    let track = Track::new(outer.0);
    if let Some(p) = (0..places.len())
        .map(turn)
        .find(|p| track.clear(*p, size * 1e-7))
    {
        return holds(outer.0, p);
    }
    // The whole contour all but lies on the outer one.
    let off = (0..places.len().min(64))
        .map(|i| (nearest(outer.0, turn(i)).0, turn(i)))
        .fold((0.0, places[0]), |a, b| if b.0 > a.0 { b } else { a });
    if off.0 > size * 1e-9 {
        return holds(outer.0, off.1);
    }
    let long = |s: &ShapeSegment| {
        (0..8).fold(0.0, |sum, k| {
            let (a, b) = (
                along(s, f64::from(k) / 8.0),
                along(s, f64::from(k + 1) / 8.0),
            );
            sum + (b.0 - a.0).hypot(b.1 - a.1)
        })
    };
    let Some(side) = inner.0.iter().max_by(|a, b| long(a).total_cmp(&long(b))) else {
        return false;
    };
    // The corners of the inner contour's own curve do not tell either.
    let mut avoid = corners(outer.0);
    if let ShapeSegment::Curve { between, .. } = side {
        avoid.extend_from_slice(between);
    }
    // Those farther off than the side is long do not matter to it.
    let (middle, length) = (along(side, 0.5), long(side));
    avoid.retain(|c| (c.0 - middle.0).hypot(c.1 - middle.1) <= 2.0 * length);
    // Of one more places than there are corners one is off them all by a part of the distance
    // between two. Where the contours run alongside each other they do so exactly, while
    // near a corner the outer one may run across: the place where they are closest to
    // parallel tells.
    let places = avoid.len() + 1;
    let step = scattered(places);
    let place = |i: usize| along(side, ((i * step % places) as f64 + 0.5) / places as f64);
    let marks: Vec<_> = avoid
        .iter()
        .map(|&c| ShapeSegment::Line { from: c, to: c })
        .collect();
    let marks = Track::new(&marks);
    // Places that cannot be told from a corner are asked only when there are no others.
    let (off, at): (Vec<_>, Vec<_>) = (0..places)
        .map(place)
        .partition(|p| marks.clear(*p, size * 4e-9));
    let mut best = (f64::INFINITY, false);
    for p in if off.is_empty() { at } else { off } {
        let (far, theirs) = track.nearest(p);
        if far > size * 1e-9 {
            return holds(outer.0, p);
        }
        let ours = nearest(std::slice::from_ref(side), p).1;
        let with = ours.0 * theirs.0 + ours.1 * theirs.1;
        let across = (ours.0 * theirs.1 - ours.1 * theirs.0).abs() / with.abs();
        if across < best.0 {
            best = (across, with > 0.0);
        }
        if across < 1e-9 {
            break;
        }
    }
    best.1 == ((outer.1.area2 > 0.0) == (inner.1.area2 > 0.0))
}

/// Orders a part's contours as the nester wants them: by piece of the part, each piece's
/// holes, turning counter-clockwise, then its outer contour, turning clockwise. A contour
/// inside another of a larger area is a hole of the smallest such one that is not a hole.
pub(crate) fn arranged(contours: &[Vec<ShapeSegment>]) -> Vec<Vec<Vec<ShapeSegment>>> {
    let contours: Vec<_> = contours.iter().filter(|c| !c.is_empty()).collect();
    let sizes: Vec<Measure> = contours.iter().map(|c| measure(c)).collect();
    let areas: Vec<f64> = sizes.iter().map(|m| m.area2).collect();
    let extent = |o: usize| {
        let b = &sizes[o];
        b.high.0 - b.low.0 + b.high.1 - b.low.1
    };
    let boxed = |k: usize, o: usize| {
        let (a, b) = (&sizes[k], &sizes[o]);
        let slack = 1e-9 * extent(o);
        a.low.0 >= b.low.0 - slack
            && a.low.1 >= b.low.1 - slack
            && a.high.0 <= b.high.0 + slack
            && a.high.1 <= b.high.1 + slack
    };
    let around = |k: usize| {
        (0..contours.len())
            .filter(|&o| {
                o != k
                    && areas[k].abs() < areas[o].abs()
                    && boxed(k, o)
                    && encloses(
                        (contours[o], &sizes[o]),
                        (contours[k], &sizes[k]),
                        extent(o),
                    )
            })
            .collect::<Vec<_>>()
    };
    let depth: Vec<usize> = (0..contours.len()).map(|k| around(k).len()).collect();
    let turned = |k: usize, clockwise: bool| -> Vec<ShapeSegment> {
        if (areas[k] < 0.0) == clockwise {
            contours[k].clone()
        } else {
            reversed(contours[k])
        }
    };
    let outer: Vec<usize> = (0..contours.len())
        .filter(|&k| depth[k].is_multiple_of(2))
        .collect();
    outer
        .into_iter()
        .map(|o| {
            let mut piece: Vec<_> = (0..contours.len())
                .filter(|&k| depth[k] == depth[o] + 1 && around(k).contains(&o))
                .map(|k| turned(k, false))
                .collect();
            piece.push(turned(o, true));
            piece
        })
        .collect()
}

/// The geometry store of one piece of a part, arranged (see [`arranged`]).
pub(crate) fn geometry(contours: &[Vec<ShapeSegment>]) -> Geo {
    let mut g = Geo::new();
    let (mut seg, mut arcs, mut curves, mut points) = (0, 0, 0, 1);
    g.set_sp_start(1, 1);
    let last = contours.len();
    for (j, contour) in contours.iter().enumerate() {
        let shape = j as i32 + 1;
        g.set_hb(0, shape, seg as i16 + 1);
        g.set_hb(1, shape, seg as i16 + 1);
        for s in contour {
            seg += 1;
            let (a, b) = (s.from(), s.to());
            g.set_p(2 * seg - 1, a.0 as f32, a.1 as f32, 0.0);
            g.set_p(2 * seg, b.0 as f32, b.1 as f32, 0.0);
            g.set_kind(seg, KIND_LINE);
            match s {
                ShapeSegment::Line { .. } => {}
                ShapeSegment::Arc {
                    center, clockwise, ..
                } => {
                    arcs += 1;
                    g.set_ac(arcs, center.0 as f32, center.1 as f32, 0.0);
                    g.set_kind(seg, if *clockwise { 1 } else { -1 });
                    g.set_sref(seg, arcs as i16);
                }
                ShapeSegment::Curve { between, .. } => {
                    curves += 1;
                    for p in between {
                        g.set_cp_xy(points, p.0 as f32, p.1 as f32);
                        points += 1;
                    }
                    g.set_sp_start(curves + 1, points as i16);
                    g.set_kind(seg, KIND_SPLINE);
                    g.set_sref(seg, curves as i16);
                }
            }
        }
        g.set_hb(2, shape, seg as i16 + 1);
        let m = measure(contour);
        let area = m.area2.abs() * 0.5;
        g.set_area(
            shape,
            if shape as usize == last { area } else { -area } as f32,
        );
        g.set_perim(shape, m.length as f32);
        for (k, v) in [m.high.0, m.high.1, m.low.0, m.low.1]
            .into_iter()
            .enumerate()
        {
            g.set_sbox(shape, k as isize, v as f32);
        }
        if m.area2 != 0.0 {
            g.set_cx(shape, (m.mx / (3.0 * m.area2)) as f32);
            g.set_cy(shape, (m.my / (3.0 * m.area2)) as f32);
        }
    }
    g.set_hb(0, last as i32 + 1, seg as i16 + 1);
    g.set_n_shapes(last as i32);
    g.set_n_splines(curves);
    g.set_n_arcs(arcs);
    g
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hole_close_under_an_arc_is_inside() {
        // The hole's first point lies between the arc and any chord of a coarse polygon.
        let whole = |r: f64, c: (f64, f64), at: f64| {
            let p = (c.0 + r * at.cos(), c.1 + r * at.sin());
            vec![ShapeSegment::Arc {
                from: p,
                to: p,
                center: c,
                clockwise: false,
            }]
        };
        let a = std::f64::consts::PI / 32.0;
        let hole = whole(1.0, (998.0 * a.cos(), 998.0 * a.sin()), a);
        let pieces = arranged(&[whole(1000.0, (0.0, 0.0), 0.0), hole.clone()]);
        assert_eq!((pieces.len(), pieces[0].len()), (1, 2));
        // A hole that starts on the line between the ends of the circle's halves.
        let halves = |clockwise: bool| {
            let half = |from: f64, to: f64| ShapeSegment::Arc {
                from: (from, 0.0),
                to: (to, 0.0),
                center: (0.0, 0.0),
                clockwise,
            };
            vec![half(100.0, -100.0), half(-100.0, 100.0)]
        };
        let low = whole(5.0, (0.0, -5.0), std::f64::consts::FRAC_PI_2);
        for clockwise in [false, true] {
            assert_eq!(arranged(&[halves(clockwise), low.clone()]).len(), 1);
        }
        // Circles that touch: beside each other wherever they start, or one in the other.
        let round = |c: (f64, f64), r: f64, at: f64| whole(r, c, at);
        for at in [0.0, 1.0, std::f64::consts::PI] {
            let big = round((0.0, 0.0), 100.0, 0.0);
            let beside = arranged(&[big.clone(), round((-110.0, 0.0), 10.0, at)]);
            assert_eq!(beside.len(), 2, "{at}");
            let within = arranged(&[big, round((-90.0, 0.0), 10.0, at)]);
            assert_eq!((within.len(), within[0].len()), (1, 2), "{at}");
        }
        // A sliver just beside a large plate, from whichever corner it starts.
        let polygon = |p: &[(f64, f64)]| -> Vec<ShapeSegment> {
            let next = p.iter().cycle().skip(1);
            let sides = p.iter().zip(next);
            sides
                .map(|(&from, &to)| ShapeSegment::Line { from, to })
                .collect()
        };
        let plate = polygon(&[(0.0, -100.0), (1e4, -100.0), (1e4, 0.0), (0.0, 0.0)]);
        let mut sliver = [
            (500.0, 0.004),
            (9500.0, 0.004),
            (9500.0, 0.002),
            (500.0, 0.002),
        ];
        for _ in 0..4 {
            sliver.rotate_left(1);
            assert_eq!(arranged(&[plate.clone(), polygon(&sliver)]).len(), 2);
            let inside = sliver.map(|(x, y)| (x, y - 1.0));
            assert_eq!(arranged(&[plate.clone(), polygon(&inside)]).len(), 1);
        }
        // A tongue in a slot a hundredth of a millimetre wide.
        let slotted = polygon(&[
            (0.0, 0.0),
            (1e4, 0.0),
            (1e4, -0.002),
            (1.0, -0.002),
            (1.0, -0.008),
            (1e4, -0.008),
            (1e4, -0.208),
            (0.0, -0.208),
        ]);
        let tongue = polygon(&[
            (4000.0, -0.003),
            (10_001.0, -0.003),
            (10_001.0, 100.0),
            (11_000.0, 100.0),
            (11_000.0, -100.0),
            (10_001.0, -100.0),
            (10_001.0, -0.007),
            (4000.0, -0.007),
        ]);
        assert_eq!(arranged(&[slotted, tongue]).len(), 2);
        // A circle that touches all four sides of a square, from wherever it starts.
        let around = polygon(&[(8.0, 8.0), (24.0, 8.0), (24.0, 24.0), (8.0, 24.0)]);
        for quarter in [0.0, 1.0, 2.0, 3.0, 0.5] {
            let round = whole(8.0, (16.0, 16.0), quarter * std::f64::consts::FRAC_PI_2);
            assert_eq!(arranged(&[around.clone(), round]).len(), 1, "{quarter}");
        }
        // And a square set into a square by its corners.
        let set = [(16.0, 8.0), (24.0, 16.0), (16.0, 24.0), (8.0, 16.0)];
        assert_eq!(arranged(&[around, polygon(&set)]).len(), 1);
        // A square touched along its sides at many places, by an outline that bulges between.
        let corners = [(128.0, 0.0), (128.0, 128.0), (0.0, 128.0), (0.0, 0.0)];
        let marks = [
            vec![0.0, 0.07, 0.19, 0.31, 0.43, 0.59, 0.73, 0.89, 1.0],
            (0..=14).map(|k| f64::from(k) / 14.0).collect(),
        ];
        for marks in marks {
            let mut outline = Vec::new();
            for (n, a) in corners.iter().enumerate() {
                let b = corners[(n + 1) % 4];
                let (dx, dy) = ((b.0 - a.0) / 128.0, (b.1 - a.1) / 128.0);
                for q in marks.windows(2) {
                    let at = |k: f64, out: f64| {
                        (
                            a.0 + dx * 128.0 * k + dy * out,
                            a.1 + dy * 128.0 * k - dx * out,
                        )
                    };
                    outline.push(at(q[0], 0.0));
                    outline.push(at((q[0] + q[1]) * 0.5, 16.0));
                }
            }
            let pieces = arranged(&[polygon(&outline), polygon(&corners)]);
            assert_eq!((pieces.len(), pieces[0].len()), (1, 2));
        }
        // A square that fills a frame's opening, which a cut two micrometres wide joins to
        // the outside.
        let frame = polygon(&[
            (-64.0, -64.0),
            (192.0, -64.0),
            (192.0, 8.959),
            (128.0, 8.959),
            (128.0, 0.0),
            (0.0, 0.0),
            (0.0, 128.0),
            (128.0, 128.0),
            (128.0, 8.961),
            (192.0, 8.961),
            (192.0, 192.0),
            (-64.0, 192.0),
        ]);
        for turn in 0..4 {
            let mut insert = corners;
            insert.rotate_left(turn);
            let (insert, frame) = (polygon(&insert), frame.clone());
            assert_eq!(arranged(&[insert.clone(), frame.clone()]).len(), 2);
            assert_eq!(arranged(&[reversed(&insert), frame]).len(), 2);
        }
        // A wedge whose tip alone touches a frame, beside which it lies.
        let mut frame = vec![
            (0.0, -50.0),
            (1e4, -50.0),
            (1e4, 0.0),
            (20.0, 0.0),
            (20.0, 50.0),
            (1e4, 50.0),
            (1e4, 100.0),
        ];
        let teeth = |i: u32| (1e4 - 10.0 * f64::from(i), 100.0 + f64::from(i % 2));
        frame.extend((1..=999).map(teeth));
        frame.push((0.0, 100.0));
        let mut wedge = [(200.0, 0.0), (100.0, 0.02), (100.0, 0.005)];
        for _ in 0..3 {
            wedge.rotate_left(1);
            let contours = [polygon(&frame), polygon(&wedge)];
            assert_eq!(arranged(&contours).len(), 2);
            assert_eq!(
                arranged(&[contours[0].clone(), reversed(&contours[1])]).len(),
                2
            );
        }
        // A hundred holes near an edge of two thousand facets.
        let mut panel: Vec<(f64, f64)> = (0..=2000_u32)
            .map(|i| (f64::from(i), 0.05 * f64::from(i % 2)))
            .collect();
        panel.extend([(2000.0, 1000.0), (0.0, 1000.0)]);
        let mut contours = vec![polygon(&panel)];
        contours.extend((0..100).map(|i| whole(0.2, (10.0 + 10.0 * f64::from(i), 1.0), 0.0)));
        let start = std::time::Instant::now();
        let pieces = arranged(&contours);
        assert_eq!((pieces.len(), pieces[0].len()), (1, 101));
        // A ring of ten thousand facets inside and out.
        let ring = |r: f64| {
            let at = |i: u32| {
                let a = f64::from(i) * std::f64::consts::TAU / 1e4;
                let r = r + 0.2 * f64::from(i % 2);
                (r * a.cos(), r * a.sin())
            };
            polygon(&(0..10_000).map(at).collect::<Vec<_>>())
        };
        for hole in [800.0, 998.0, 999.9] {
            let pieces = arranged(&[ring(1000.0), ring(hole)]);
            assert_eq!((pieces.len(), pieces[0].len()), (1, 2), "{hole}");
        }
        // Three quarters of the hole hug the outline, or all of it.
        for hugging in [7500, 10_000] {
            let round = |r: &dyn Fn(u32) -> f64| {
                let at = |i: u32| {
                    let a = f64::from(i) * std::f64::consts::TAU / 1e4;
                    (r(i) * a.cos(), r(i) * a.sin())
                };
                polygon(&(0..10_000).map(at).collect::<Vec<_>>())
            };
            let outer = |i: u32| 10_000.0 + 0.2 * f64::from(i % 2);
            let hole = |i: u32| outer(i) - if i < hugging { 0.002 } else { 50.0 };
            let pieces = arranged(&[round(&outer), round(&hole)]);
            assert_eq!((pieces.len(), pieces[0].len()), (1, 2), "{hugging}");
        }
        // Contours of arcs, all of one centre: hugging each other, and all but the same.
        for gap in [0.002, 1e-6] {
            let round = |r: f64| -> Vec<ShapeSegment> {
                let at = |i: u32| {
                    let a = f64::from(i % 10_000) * std::f64::consts::TAU / 1e4;
                    (r * a.cos(), r * a.sin())
                };
                (0..10_000)
                    .map(|i| ShapeSegment::Arc {
                        from: at(i),
                        to: at(i + 1),
                        center: (0.0, 0.0),
                        clockwise: false,
                    })
                    .collect()
            };
            let started = std::time::Instant::now();
            let pieces = arranged(&[round(10_000.0), round(10_000.0 - gap)]);
            assert_eq!((pieces.len(), pieces[0].len()), (1, 2), "{gap}");
            // Looking at every arc from every place took several seconds with optimization.
            assert!(started.elapsed().as_secs() < 5, "{:?}", started.elapsed());
        }
        // An outline of many sides that all but touches a hole of four arcs at their ends and
        // middles.
        let quarter = |i: u32| {
            let a = f64::from(i % 4) * std::f64::consts::FRAC_PI_2;
            (10_000.0 * a.cos(), 10_000.0 * a.sin())
        };
        let quarters: Vec<_> = (0..4)
            .map(|i| ShapeSegment::Arc {
                from: quarter(i),
                to: quarter(i + 1),
                center: (0.0, 0.0),
                clockwise: false,
            })
            .collect();
        let outline: Vec<_> = (0..25_000u32)
            .map(|i| {
                let a = f64::from(i) * std::f64::consts::TAU / 25_000.0;
                let r = if i % 3125 == 0 {
                    10_000.000_02
                } else {
                    10_001.0
                };
                (r * a.cos(), r * a.sin())
            })
            .collect();
        let started = std::time::Instant::now();
        let pieces = arranged(&[polygon(&outline), quarters]);
        assert_eq!((pieces.len(), pieces[0].len()), (1, 2));
        assert!(started.elapsed().as_secs() < 5, "{:?}", started.elapsed());
        // An insert that fills the pocket of a large panel, whose roof is of very short lines.
        let mut panel = vec![(-4400.0, -0.1), (0.09, -0.1), (0.09, 0.0), (0.0, 0.0)];
        panel.extend((0..=10_000).map(|i| (1e-5 * f64::from(i), 0.03)));
        panel.extend([
            (0.1, -0.1),
            (4400.0, -0.1),
            (4400.0, 2199.9),
            (-4400.0, 2199.9),
        ]);
        let insert = [(0.0, 0.0), (0.0, 0.03), (0.1, 0.03), (0.1, 0.0)];
        assert_eq!(arranged(&[polygon(&panel), polygon(&insert)]).len(), 2);
        // The same with an edge that goes on from the pocket's corner.
        let mut panel = vec![(-4400.0, -0.1), (0.09, -0.1), (0.09, 0.0), (0.0, 0.0)];
        panel.extend((0..=10_000).map(|i| (1e-5 * f64::from(i), 0.03)));
        panel.extend([
            (0.1, 0.0),
            (4400.0, 0.0),
            (4400.0, 2199.9),
            (-4400.0, 2199.9),
        ]);
        assert_eq!(arranged(&[polygon(&panel), polygon(&insert)]).len(), 2);
        // The same with a shorter roof and a slanted wall.
        let mut panel = vec![(-4400.0, -0.1), (0.09, -0.1), (0.09, 0.0), (0.0, 0.0)];
        panel.extend((0..=10_000).map(|i| (4e-6 * f64::from(i), 0.03)));
        panel.extend([
            (0.3, -0.1),
            (4400.0, -0.1),
            (4400.0, 2199.9),
            (-4400.0, 2199.9),
        ]);
        let insert = [(0.0, 0.0), (0.0, 0.03), (0.04, 0.03), (0.1, 0.0)];
        assert_eq!(arranged(&[polygon(&panel), polygon(&insert)]).len(), 2);
        // Small inserts that fill cutouts at the edge of a panel with many corners far away.
        let round = |x: f64| {
            let (from, to) = ((x - 0.01, 4.5), (x + 0.01, 4.5));
            (
                from,
                to,
                ShapeSegment::Arc {
                    from,
                    to,
                    center: (x, 5.0),
                    clockwise: true,
                },
            )
        };
        let line = |from, to| ShapeSegment::Line { from, to };
        let mut panel = Vec::new();
        let mut at = (0.0, 0.0);
        for i in 0..200 {
            let (from, to, arc) = round(25.0 + 50.0 * f64::from(i));
            panel.extend([line(at, (from.0, 0.0)), line((from.0, 0.0), from), arc]);
            panel.push(line(to, (to.0, 0.0)));
            at = (to.0, 0.0);
        }
        let mut top = vec![at, (10_000.0, 0.0)];
        top.extend((0..=25_000).map(|i| (10_000.0 - 0.4 * f64::from(i), 1000.0)));
        top.push((0.0, 0.0));
        panel.extend(top.windows(2).map(|w| line(w[0], w[1])));
        let mut contours = vec![panel];
        contours.extend((0..200).map(|i| {
            let (from, to, arc) = round(25.0 + 50.0 * f64::from(i));
            vec![arc, line(to, from)]
        }));
        let started = std::time::Instant::now();
        assert_eq!(arranged(&contours).len(), 201);
        assert!(started.elapsed().as_secs() < 5, "{:?}", started.elapsed());
        for n in [1, 2, 3, 10, 64, 1000, 20_000] {
            let mut seen: Vec<usize> = (0..n).map(|i| i * scattered(n) % n).collect();
            seen.sort_unstable();
            assert!(seen.iter().copied().eq(0..n));
        }
        assert!(start.elapsed().as_secs() < 5);
        // A hole that shares most of a side with the outline.
        let square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        let along = [(0.0, 1.0), (5.0, 5.0), (0.0, 9.0)];
        assert_eq!(arranged(&[polygon(&square), polygon(&along)]).len(), 1);
        // Halves of the circle, either way round.
        for clockwise in [false, true] {
            let half = |from: f64, to: f64| ShapeSegment::Arc {
                from: (from, 0.0),
                to: (to, 0.0),
                center: (0.0, 0.0),
                clockwise,
            };
            let outer = vec![half(1000.0, -1000.0), half(-1000.0, 1000.0)];
            assert!(holds(&outer, hole[0].from()));
            assert!(!holds(&outer, (1001.0 * a.cos(), 1001.0 * a.sin())));
            assert!(!holds(
                &outer[..1],
                (0.0, if clockwise { 1.0 } else { -1.0 })
            ));
        }
    }
}

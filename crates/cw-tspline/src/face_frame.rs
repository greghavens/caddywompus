//! The parameter frame of a face, which the knot-vector walk uses to cross
//! faces.
//!
//! A frame steps round a face's link loop and keeps, at every link, the
//! link's side of the face and a point in the face's parameter plane:
//!
//! * The loop starts at the face's origin link, on side 0. Stepping forward
//!   onto a link whose `flags & 3` is 0 (a corner of the face) moves to the
//!   next side, onto one whose `flags & 3` is 2 back one side; other links
//!   stay on their side. Stepping back undoes this by the link being left.
//! * On a four-sided face, the point moves along each link by its edge
//!   interval: `+u` on side 0, `+v` on side 1, `−u` on side 2, `−v` on
//!   side 3. A face that carries its side lengths ([`CACHED_LENGTHS`])
//!   scales sides 1 and 2 to the lengths of the sides opposite them, so its
//!   frame is a rectangle. On any other face the point is the length walked
//!   round the loop, in `u`.
//! * A side's length is the sum of its links' intervals.
//!
//! The frame also has a home index it returns to before most queries, and
//! an origin offset that records how far its indices have been rebased.

use crate::tsm::TsmSurface;

/// The face flag that makes a four-sided face carry its side lengths.
pub(crate) const CACHED_LENGTHS: i32 = 0x20;

/// A side length that is not known.
pub(crate) const UNSET: f64 = -1.0;

/// The side opposite each side of a four-sided face.
pub(crate) const OPPOSITE_SIDE: [usize; 4] = [2, 3, 0, 1];

/// The parameter frame of one face.
#[derive(Clone, Debug)]
pub(crate) struct FaceFrame<'s> {
    surface: &'s TsmSurface,
    /// The face.
    pub face: usize,
    /// The number of links in the loop.
    pub links: usize,
    /// The number of sides.
    pub sides: i64,
    /// The number of links that turn back a side (`flags & 3 == 2`).
    reflex: usize,
    /// The index the frame returns to.
    pub home: usize,
    /// How far the indices have been rebased.
    origin_offset: usize,
    /// The current index round the loop.
    pub index: usize,
    /// The current link.
    pub link: usize,
    /// The current link's side.
    pub side: i64,
    /// The current point in the face's parameter plane.
    pub u: f64,
    /// See [`FaceFrame::u`].
    pub v: f64,
    /// The side lengths the face carries, [`UNSET`] when it carries none.
    pub lengths: [f64; 4],
}

impl<'s> FaceFrame<'s> {
    /// The frame of a face, at its origin link; `None` for a face that does
    /// not exist.
    pub(crate) fn new(surface: &'s TsmSurface, face: usize) -> Option<Self> {
        let [origin, flags] = (*surface.faces.get(face)?)?;
        let origin = usize::try_from(origin).ok()?;
        let mut links = 0;
        let (mut straight, mut reflex) = (0usize, 0usize);
        let mut link = origin;
        loop {
            let cells = (*surface.links.get(link)?)?;
            links += 1;
            match cells[6] & 3 {
                1 => straight += 1,
                2 => reflex += 1,
                _ => {}
            }
            link = usize::try_from(cells[1]).ok()?;
            if link == origin || links > surface.links.len() {
                break;
            }
        }
        let sides = links as i64 - 2 * reflex as i64 - straight as i64;
        let mut frame = FaceFrame {
            surface,
            face,
            links,
            sides,
            reflex,
            home: 0,
            origin_offset: 0,
            index: 0,
            link: origin,
            side: 0,
            u: 0.0,
            v: 0.0,
            lengths: [UNSET; 4],
        };
        if sides == 4 {
            if flags & CACHED_LENGTHS != 0 {
                for k in 0..4 {
                    let mut sum = 0.0;
                    while frame.side == k as i64 {
                        sum += frame.interval(frame.link);
                        frame.next();
                    }
                    frame.lengths[k] = sum;
                }
                frame.u = 0.0;
                frame.v = 0.0;
            }
        } else if flags & CACHED_LENGTHS == 0 && reflex == 0 {
            let mut sum = Kahan::default();
            while frame.side == 0 {
                sum.add(frame.interval(frame.link));
                frame.next();
            }
            frame.lengths[0] = sum.total;
            frame.lengths[1] = UNSET;
        }
        Some(frame)
    }

    fn cells(&self, link: usize) -> [i32; 7] {
        self.surface.links[link].expect("live link")
    }

    /// A link's edge interval.
    pub(crate) fn interval(&self, link: usize) -> f64 {
        let edge = self.cells(link)[5];
        usize::try_from(edge)
            .ok()
            .and_then(|e| self.surface.edges.get(e).copied().flatten())
            .map_or(0.0, |(_, interval)| interval)
    }

    /// A link's `flags & 3`.
    pub(crate) fn turn_flags(&self, link: usize) -> i32 {
        self.cells(link)[6] & 3
    }

    /// Whether the side lengths are carried.
    pub(crate) fn is_cached(&self) -> bool {
        self.lengths[1] != UNSET
    }

    /// Whether the frame cannot be measured as a four-sided face: more than
    /// one of reflex links, a side count other than four and carried side
    /// lengths.
    pub(crate) fn is_irregular(&self) -> bool {
        u8::from(self.reflex != 0) + u8::from(self.sides != 4) + u8::from(self.is_cached()) > 1
    }

    /// Whether the face has reflex links.
    pub(crate) fn has_reflex(&self) -> bool {
        self.reflex != 0
    }

    fn wrap_side(&self, side: i64) -> i64 {
        if self.sides == 0 {
            0
        } else {
            side.rem_euclid(self.sides)
        }
    }

    fn step_forward(&mut self) {
        self.index = (self.index + 1) % self.links;
        self.link = self.cells(self.link)[1] as usize;
        match self.turn_flags(self.link) {
            0 => {
                self.side += 1;
                if self.side >= self.sides {
                    self.side -= self.sides;
                }
            }
            2 => {
                self.side -= 1;
                if self.side < 0 {
                    self.side += self.sides;
                }
            }
            _ => {}
        }
    }

    fn step_back(&mut self) {
        self.index = (self.index + self.links - 1) % self.links;
        match self.turn_flags(self.link) {
            0 => {
                self.side -= 1;
                if self.side < 0 {
                    self.side += self.sides;
                }
            }
            2 => {
                self.side += 1;
                if self.side >= self.sides {
                    self.side = 0;
                }
            }
            _ => {}
        }
        self.link = self.cells(self.link)[0] as usize;
    }

    /// The move of the parameter point along `distance` on the current
    /// side of a four-sided face, scaled on a rectangle.
    fn delta(&self, distance: f64) -> (f64, f64) {
        let mut d = distance;
        let side = self.side;
        if self.is_cached() && (side == 1 || side == 2) {
            let s = side as usize;
            d = d * self.lengths[OPPOSITE_SIDE[s]] / self.lengths[s];
        }
        match side {
            0 => (d, 0.0),
            1 => (0.0, d),
            2 => (-d, 0.0),
            3 => (0.0, -d),
            _ => (0.0, 0.0),
        }
    }

    fn at_origin(&self) -> bool {
        self.links != 0 && (self.index + self.origin_offset).is_multiple_of(self.links)
    }

    /// Steps to the next link.
    pub(crate) fn next(&mut self) {
        let d = self.interval(self.link);
        if self.sides != 4 {
            self.step_forward();
            if self.at_origin() {
                self.u = 0.0;
                self.v = 0.0;
            } else {
                self.u += d;
            }
            return;
        }
        let (du, dv) = self.delta(d);
        self.u += du;
        self.v += dv;
        self.step_forward();
    }

    /// Steps to the previous link.
    pub(crate) fn prev(&mut self) {
        if self.sides != 4 && self.at_origin() {
            self.u = self.sides as f64 * self.lengths[0];
            self.v = 0.0;
        }
        self.step_back();
        let d = self.interval(self.link);
        if self.sides != 4 {
            self.u -= d;
            return;
        }
        let (du, dv) = self.delta(d);
        self.u -= du;
        self.v -= dv;
    }

    /// Steps to an index by the shorter way round.
    pub(crate) fn seek_index(&mut self, target: usize) {
        if self.index == target || self.links == 0 {
            return;
        }
        let ahead = (target + self.links - self.index) % self.links;
        if ahead * 2 < self.links {
            while self.index != target {
                self.next();
            }
        } else {
            while self.index != target {
                self.prev();
            }
        }
    }

    /// Returns to the home index.
    pub(crate) fn go_home(&mut self) {
        self.seek_index(self.home);
    }

    /// Steps `k` links from home.
    pub(crate) fn move_by(&mut self, k: i64) {
        let target = (self.home as i64 + k).rem_euclid(self.links.max(1) as i64) as usize;
        self.seek_index(target);
    }

    /// Finds a link of the loop and rebases the indices on it: it becomes
    /// index 0 and home; the parameter point is kept.
    pub(crate) fn seek_link(&mut self, link: usize) {
        self.seek_where(|_, current| current == link);
    }

    /// [`FaceFrame::seek_link`] for the link leaving `vertex`.
    pub(crate) fn seek_vertex(&mut self, vertex: i32) {
        self.seek_where(|cells, _| cells[3] == vertex);
    }

    /// [`FaceFrame::seek_link`] for the link on `edge`.
    pub(crate) fn seek_edge(&mut self, edge: i32) {
        self.seek_where(|cells, _| cells[5] == edge);
    }

    fn seek_where(&mut self, found: impl Fn(&[i32; 7], usize) -> bool) {
        for _ in 0..self.links {
            self.go_home();
            if found(&self.cells(self.link), self.link) {
                self.rebase();
                return;
            }
            self.home = (self.home + 1) % self.links;
        }
    }

    /// Makes home index 0, keeping the parameter point.
    pub(crate) fn rebase(&mut self) {
        self.go_home();
        self.origin_offset = (self.home + self.origin_offset) % self.links;
        self.home = 0;
        self.index = 0;
    }

    /// Makes the current index 0 and home, keeping the parameter point.
    pub(crate) fn rebase_here(&mut self) {
        self.origin_offset = (self.index + self.origin_offset) % self.links;
        self.home = 0;
        self.index = 0;
    }

    /// Moves home to the nearest link that starts a side, forwards or
    /// backwards, and goes there.
    pub(crate) fn corner(&mut self, forward: bool) {
        for _ in 0..=self.links {
            self.go_home();
            if self.turn_flags(self.link) == 0 {
                return;
            }
            self.step_home(if forward { 1 } else { -1 });
        }
    }

    /// Moves home `k` links on, without going there.
    pub(crate) fn step_home(&mut self, k: i64) {
        self.home = (self.home as i64 + k).rem_euclid(self.links.max(1) as i64) as usize;
    }

    /// The parameter point `k` links on from home, the origin on an
    /// irregular frame.
    pub(crate) fn coords_at(&mut self, k: i64) -> (f64, f64) {
        self.move_by(k);
        if self.is_irregular() {
            (0.0, 0.0)
        } else {
            (self.u, self.v)
        }
    }

    /// The surface's tolerance.
    pub(crate) fn tol(&self) -> f64 {
        self.surface.tol
    }

    /// The point `p` along the home link measured from `vertex`, which is
    /// one end of it.
    pub(crate) fn point_from(&mut self, vertex: i32, p: f64) -> (f64, f64) {
        self.go_home();
        if self.is_irregular() {
            return (0.0, 0.0);
        }
        let d = self.interval(self.link);
        let from_origin = self.cells(self.link)[3] == vertex;
        if self.is_cached() {
            let here = (self.u, self.v);
            self.next();
            let there = (self.u, self.v);
            let (a, b) = if from_origin {
                (here, there)
            } else {
                (there, here)
            };
            return ((a.0 * (d - p) + b.0 * p) / d, (a.1 * (d - p) + b.1 * p) / d);
        }
        let tol = self.tol();
        if self.sides != 4 {
            if -tol <= p && p <= tol + d {
                let p = if from_origin { p } else { d - p };
                return (self.u + p, self.v);
            }
            return (0.0, 0.0);
        }
        let p = if from_origin { p } else { d - p };
        match self.side {
            0 => (self.u + p, self.v),
            1 => (self.u, self.v + p),
            2 => (self.u - p, self.v),
            3 => (self.u, self.v - p),
            _ => (self.u, self.v),
        }
    }

    /// Steps to the first link of the side `k` sides on from home's side.
    pub(crate) fn seek_side(&mut self, k: i64) {
        self.go_home();
        let target = self.wrap_side(self.side + k);
        while self.side == target {
            self.prev();
        }
        loop {
            self.next();
            if self.side == target {
                break;
            }
        }
    }

    /// The length of the side `k` sides on from the current side.
    pub(crate) fn length(&mut self, k: i64) -> f64 {
        if self.is_irregular() || self.reflex != 0 {
            let target = self.wrap_side(self.side + k);
            let start = self.link;
            let mut sum = Kahan::default();
            loop {
                if self.side == target {
                    sum.add(self.interval(self.link));
                }
                self.prev();
                if self.link == start {
                    break;
                }
            }
            return sum.total;
        }
        if self.sides != 4 {
            return self.lengths[0];
        }
        self.seek_side(k);
        if self.is_cached() {
            return self.lengths[self.side as usize];
        }
        let side = self.side;
        let mut sum = 0.0;
        loop {
            sum += self.interval(self.link);
            self.next();
            if self.side != side {
                break;
            }
        }
        sum
    }

    /// The parameter point `p` along the home link from its origin. The
    /// frame is left at home, or one link past it on a rectangle.
    pub(crate) fn point_at(&mut self, p: f64) -> (f64, f64) {
        let link = self.link;
        self.go_home();
        if self.is_irregular() {
            return (0.0, 0.0);
        }
        let d = self.interval(link);
        if self.is_cached() {
            let (u0, v0) = (self.u, self.v);
            self.next();
            return (
                ((d - p) * u0 + self.u * p) / d,
                ((d - p) * v0 + self.v * p) / d,
            );
        }
        if self.sides != 4 {
            return (self.u + p, self.v);
        }
        match self.side {
            0 => (self.u + p, self.v),
            1 => (self.u, self.v + p),
            2 => (self.u - p, self.v),
            3 => (self.u, self.v - p),
            _ => (self.u, self.v),
        }
    }
}

/// Compensated summation.
#[derive(Default)]
struct Kahan {
    total: f64,
    carry: f64,
}

impl Kahan {
    fn add(&mut self, value: f64) {
        let y = value - self.carry;
        let t = self.total + y;
        self.carry = (t - self.total) - y;
        self.total = t;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::{PlaneInput, build_plane_cage};
    use crate::tsm::encode_cage;
    use cw_math::{Point3, Vector3};

    fn plane(n: u32) -> TsmSurface {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            f64::from(n),
            f64::from(n),
        )
        .unwrap();
        input.x_face_count = n;
        input.y_face_count = n;
        encode_cage(&build_plane_cage(&input), &TsmSurface::new())
    }

    /// A quad of the plane: four sides of one link each, a closed square
    /// frame.
    #[test]
    fn quad_frame() {
        let s = plane(3);
        let mut f = FaceFrame::new(&s, 0).unwrap();
        assert_eq!((f.links, f.sides), (4, 4));
        assert!(!f.is_irregular() && !f.is_cached());
        let t = 1.0 / 3.0;
        for k in 0..4 {
            assert!((f.length(k) - t).abs() < 1e-12);
        }
        f.go_home();
        let mut seen = Vec::new();
        for _ in 0..4 {
            seen.push((f.side, f.u, f.v));
            f.next();
        }
        assert_eq!(seen[0].0, 0);
        assert_eq!(
            seen.iter().map(|s| s.0).collect::<Vec<_>>(),
            vec![0, 1, 2, 3]
        );
        assert!(f.u.abs() < 1e-12 && f.v.abs() < 1e-12);
        assert!((seen[2].1 - t).abs() < 1e-12 && (seen[2].2 - t).abs() < 1e-12);
        f.seek_index(0);
        let (u, v) = f.point_at(t / 2.0);
        assert!((u - t / 2.0).abs() < 1e-12 && v.abs() < 1e-12);
    }

    /// Stepping forward and back returns to the same point.
    #[test]
    fn steps_undo() {
        let s = plane(2);
        let mut f = FaceFrame::new(&s, 1).unwrap();
        let start = (f.link, f.side, f.u, f.v);
        for _ in 0..3 {
            f.next();
        }
        for _ in 0..3 {
            f.prev();
        }
        assert_eq!((f.link, f.side), (start.0, start.1));
        assert!((f.u - start.2).abs() < 1e-12 && (f.v - start.3).abs() < 1e-12);
    }
}

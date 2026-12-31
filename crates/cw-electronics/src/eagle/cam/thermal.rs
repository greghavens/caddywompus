//! Thermal reliefs of poured copper, and the pour's copper as separate shapes.
//!
//! A contact of the pour's own signal is cut out of the pour with a gap around it and
//! joined to it again by up to four legs. The legs are found along the contact's own
//! axes, their outline is laid out unturned around the contact's centre as one polygon
//! and only then turned to the contact's angle, so a slanted leg's corners are the
//! rounded images of whole-unit points.
use crate::clipper::{ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyTree, PolyType};
use crate::outline;
use std::f64::consts::{FRAC_PI_2, PI};

/// One piece of poured copper: its outer contour and the holes directly in it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Shape {
    pub(super) outer: Path,
    pub(super) holes: Paths,
}

impl Shape {
    /// The outer contour, then the holes.
    pub(super) fn contours(&self) -> impl Iterator<Item = &Path> {
        std::iter::once(&self.outer).chain(&self.holes)
    }
}

/// The contours of `shapes`, each shape's holes right after its outer contour.
pub(super) fn contours(shapes: &[Shape]) -> Paths {
    shapes.iter().flat_map(Shape::contours).cloned().collect()
}

/// Runs a clip with the non-zero rule on both sides.
fn run(k: &mut Clipper, op: ClipType) -> Paths {
    k.execute(op, PolyFillType::NonZero, PolyFillType::NonZero)
        .ok()
        .flatten()
        .unwrap_or_default()
}

/// As [`run`], keeping how the contours nest.
fn run_tree(k: &mut Clipper, op: ClipType) -> PolyTree {
    k.execute_tree(op, PolyFillType::NonZero, PolyFillType::NonZero)
        .unwrap_or_default()
}

/// Adds closed contours; one too small to be an area is left out by the clipper.
fn add(k: &mut Clipper, paths: &Paths, kind: PolyType) {
    let _ = k.add_paths(paths, kind, true);
}

/// The shapes of a clip's result: an outer contour with its holes, followed by the
/// shapes that lie inside each hole.
fn shapes_of(tree: &PolyTree) -> Vec<Shape> {
    fn outer(tree: &PolyTree, n: usize, out: &mut Vec<Shape>) {
        let at = out.len();
        out.push(Shape {
            outer: tree.nodes[n].contour.clone(),
            holes: Paths::new(),
        });
        for &h in &tree.nodes[n].childs {
            out[at].holes.push(tree.nodes[h].contour.clone());
            for &inner in &tree.nodes[h].childs {
                outer(tree, inner, out);
            }
        }
    }
    let mut out = Vec::new();
    for &n in &tree.nodes[0].childs {
        outer(tree, n, &mut out);
    }
    out
}

/// The shapes an area is made of, found by `op` with nothing to clip against.
pub(super) fn shapes(area: &Paths, op: ClipType) -> Vec<Shape> {
    let mut k = Clipper::new(0);
    k.set_strictly_simple(true);
    add(&mut k, area, PolyType::Subject);
    shapes_of(&run_tree(&mut k, op))
}

/// The shapes of a pour's copper joined with the legs of its thermal reliefs.
pub(super) fn join(copper: &Paths, legs: &Paths) -> Vec<Shape> {
    let mut k = Clipper::new(0);
    add(&mut k, copper, PolyType::Subject);
    add(&mut k, legs, PolyType::Subject);
    let whole = run(&mut k, ClipType::Union);
    let mut k = Clipper::new(0);
    add(&mut k, &whole, PolyType::Subject);
    shapes_of(&run_tree(&mut k, ClipType::Difference))
}

/// A contact's angle in radians, taken to a tenth of a degree.
fn angle(rotation: u16) -> f64 {
    let degrees = f64::from(rotation & 0xfff) * 0.000_244_140_625 * 360.0;
    #[allow(clippy::cast_possible_truncation)]
    let tenths = (degrees * 10.0 + 0.5) as i32;
    f64::from(tenths) * 0.1 * PI / 180.0
}

/// `p` turned by `a` about `c`, its offset from `c` rounded.
#[allow(clippy::cast_precision_loss)]
fn turned(p: IntPoint, c: IntPoint, a: f64) -> IntPoint {
    if a == 0.0 {
        return p;
    }
    let (sin, cos) = (cw_math::libm::sin(a), cw_math::libm::cos(a));
    let (dx, dy) = ((p.x - c.x) as f64, (p.y - c.y) as f64);
    IntPoint::new(
        i64::from(outline::round(dx * cos - dy * sin)) + c.x,
        i64::from(outline::round(dy * cos + dx * sin)) + c.y,
    )
}

/// A corner-to-corner box.
type Bounds = (i64, i64, i64, i64);

/// The box around some paths.
fn bounds<'a>(paths: impl IntoIterator<Item = &'a Path>) -> Option<Bounds> {
    paths.into_iter().flatten().fold(None, |b, p| {
        let (x0, y0, x1, y1) = b.unwrap_or((p.x, p.y, p.x, p.y));
        Some((x0.min(p.x), y0.min(p.y), x1.max(p.x), y1.max(p.y)))
    })
}

/// Whether the box around `p` meets the box `w`.
fn near(p: &Path, w: Bounds) -> bool {
    bounds([p]).is_some_and(|b| b.0 <= w.2 && w.0 <= b.2 && b.1 <= w.3 && w.1 <= b.3)
}

fn rectangle((x0, y0, x1, y1): Bounds) -> Path {
    [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        .map(|(x, y)| IntPoint::new(x, y))
        .to_vec()
}

/// The only piece of the line `line` inside `area`, when there is exactly one and it is
/// straight.
fn only_piece(line: &Path, area: &Paths) -> Option<[IntPoint; 2]> {
    let mut k = Clipper::new(0);
    let _ = k.add_path(line, PolyType::Subject, false);
    add(&mut k, area, PolyType::Clip);
    let tree = run_tree(&mut k, ClipType::Intersection);
    match tree.nodes[0].childs[..] {
        [n] => <[IntPoint; 2]>::try_from(tree.nodes[n].contour.as_slice()).ok(),
        _ => None,
    }
}

/// A contact to be given a thermal relief.
pub(super) struct Relief {
    pub(super) at: IntPoint,
    /// The contact's rotation in 4096ths of a turn.
    pub(super) rotation: u16,
    /// The width of the legs: the pour's, but no more than the contact's lesser size.
    pub(super) width: i32,
    /// The contact grown to where the legs may begin and to where they must reach.
    pub(super) from: Paths,
    pub(super) to: Paths,
}

impl Relief {
    /// How far each leg reaches from the contact's centre, turning counter-clockwise from
    /// the contact's own x axis; 0 where there is no leg.
    ///
    /// A leg is there when the line down its middle, between the two grown outlines,
    /// lies wholly in the pour's `copper`.
    pub(super) fn reach(&self, copper: &Paths) -> [i32; 4] {
        let mut ring = Clipper::new(0);
        ring.set_strictly_simple(true);
        add(&mut ring, &self.to, PolyType::Subject);
        add(&mut ring, &self.from, PolyType::Clip);
        let ring = run(&mut ring, ClipType::Difference);
        let (Some((x0, y0, x1, y1)), false) = (bounds(&self.to), ring.is_empty()) else {
            return [0; 4];
        };
        let span = (x1 - x0).max(y1 - y0);
        let g = i64::from(self.width) * 2;
        let window = (x0 - g, y0 - g, x1 + g, y1 + g);
        let mut k = Clipper::new(0);
        for p in copper.iter().filter(|p| near(p, window)) {
            let _ = k.add_path(p, PolyType::Subject, true);
        }
        add(&mut k, &vec![rectangle(window)], PolyType::Clip);
        let copper = run(&mut k, ClipType::Intersection);
        let a = angle(self.rotation);
        std::array::from_fn(|k| {
            #[allow(clippy::cast_precision_loss)]
            let a = k as f64 * FRAC_PI_2 + a;
            let far = IntPoint::new(self.at.x + span * 2, self.at.y);
            let ray = vec![self.at, turned(far, self.at, a)];
            let Some([p, q]) = only_piece(&ray, &ring) else {
                return 0;
            };
            let whole = only_piece(&vec![p, q], &copper);
            if whole != Some([p, q]) && whole != Some([q, p]) {
                return 0;
            }
            #[allow(clippy::cast_precision_loss)]
            let away = |p: IntPoint| {
                let (dx, dy) = ((p.x - self.at.x) as f64, (p.y - self.at.y) as f64);
                (dy * dy + dx * dx).sqrt()
            };
            outline::round(away(p).min(away(q)).ceil())
        })
    }

    /// The legs of a hatched pour, each a band around the line from the contact's centre as
    /// far as `reach` says.
    pub(super) fn lines(&self, reach: [i32; 4]) -> Paths {
        let a = angle(self.rotation);
        let units = |v: i64| i32::try_from(v).unwrap_or_default();
        let mut out = Paths::new();
        for (k, r) in reach.into_iter().enumerate().filter(|&(_, r)| r > 0) {
            let far = IntPoint::new(self.at.x + i64::from(r), self.at.y);
            #[allow(clippy::cast_precision_loss)]
            let end = turned(far, self.at, k as f64 * FRAC_PI_2 + a);
            let shape = outline::WireShape {
                start: (units(self.at.x), units(self.at.y)),
                end: (units(end.x), units(end.y)),
                width: self.width,
                curve: 0,
                styles: outline::CapStyles {
                    end_cap: 1,
                    join: 1,
                    setting: 16,
                },
            };
            let caps = outline::wire_caps(1, 1, 16, None, 0.0);
            for piece in outline::wire_outline(&shape, 0, 0, caps) {
                if let outline::Piece::Contour(c) = piece {
                    out.push(super::board_dxf::path_of(&c));
                }
            }
        }
        out
    }

    /// The outline of the legs, which reach from the contact's centre as far as `reach`
    /// says, or `None` when there are none. A leg that `meets` something foreign is left
    /// out; so are all of them when they are not one simple outline. When the square in the
    /// middle meets something, only its part within the contact's own outline, `bare`, is
    /// taken.
    pub(super) fn legs(
        &self,
        reach: [i32; 4],
        bare: impl FnOnce() -> Paths,
        meets: impl Fn(&Path) -> bool,
    ) -> Option<Path> {
        let a = angle(self.rotation);
        let turn = |p: Path| -> Path { p.into_iter().map(|p| turned(p, self.at, a)).collect() };
        let h = i64::from(self.width / 2);
        // The square in the middle, and each leg's end beyond the corner before it.
        let corners = [(h, h), (-h, h), (-h, -h), (h, -h)];
        let r = reach.map(i64::from);
        let ends = [
            [(r[0], -h), (r[0], h)],
            [(h, r[1]), (-h, r[1])],
            [(-r[2], h), (-r[2], -h)],
            [(-h, -r[3]), (h, -r[3])],
        ];
        let place = |(x, y): (i64, i64)| IntPoint::new(self.at.x + x, self.at.y + y);
        let square: Path = corners.map(place).to_vec();
        let blocked = meets(&turn(square.clone()));
        // The outline running round the middle and out along each leg, and each leg on its
        // own from the centre line, one after the other.
        let (mut out, mut alone) = (Path::new(), Path::new());
        for k in 0..4 {
            // The corner next to the leg's end on the clockwise side.
            let near = corners[(k + 3) % 4];
            let far = ends[k][1];
            let area = rectangle((
                self.at.x + near.0.min(far.0),
                self.at.y + near.1.min(far.1),
                self.at.x + near.0.max(far.0),
                self.at.y + near.1.max(far.1),
            ));
            let there = r[k] > 0 && !meets(&turn(area));
            let points = ends[k].iter().filter(|_| there).chain([&corners[k]]);
            out.extend(points.map(|&p| place(p)));
            if there {
                let from = [(0, -h), (h, 0), (0, h), (-h, 0)][k];
                let leg = [from, ends[k][0], ends[k][1], (-from.0, -from.1), from];
                alone.extend(leg.map(place));
            }
        }
        if out.len() == 4 {
            return None;
        }
        let (outline, rule) = if blocked {
            alone.push(alone[0]);
            let mut middle = vec![square];
            let bare = bare();
            if bare.iter().any(|p| !p.is_empty()) {
                let mut k = Clipper::new(0);
                add(&mut k, &middle, PolyType::Subject);
                add(&mut k, &bare, PolyType::Clip);
                middle = run(&mut k, ClipType::Intersection);
            }
            let mut k = Clipper::new(0);
            add(&mut k, &middle, PolyType::Subject);
            add(&mut k, &vec![alone], PolyType::Clip);
            (run(&mut k, ClipType::Union), PolyFillType::NonZero)
        } else {
            (vec![out], PolyFillType::Positive)
        };
        let mut simple = crate::clipper::simplify_polygons(&outline, rule).ok()?;
        if simple.len() != 1 {
            return None;
        }
        simple.pop().map(turn)
    }
}

/// Whether any part of `a` lies in `b`.
pub(super) fn overlap(a: &Paths, b: &Paths) -> bool {
    let mut k = Clipper::new(0);
    let Some(window) = bounds(a) else {
        return false;
    };
    add(&mut k, a, PolyType::Subject);
    for p in b.iter().filter(|p| near(p, window)) {
        let _ = k.add_path(p, PolyType::Clip, true);
    }
    !run(&mut k, ClipType::Intersection).is_empty()
}

/// The shapes joined to any of the signal's `own` copper. When no shape is, or there is
/// only one, all stay.
pub(super) fn joined(shapes: Vec<Shape>, own: &Paths) -> Vec<Shape> {
    if shapes.len() < 2 {
        return shapes;
    }
    let kept: Vec<Shape> = shapes
        .iter()
        .filter(|s| overlap(own, &s.contours().cloned().collect()))
        .cloned()
        .collect();
    if kept.is_empty() { shapes } else { kept }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(x0: i64, y0: i64, x1: i64, y1: i64) -> Path {
        rectangle((x0, y0, x1, y1))
    }

    /// The contact [`relief`] is for, grown by `by`.
    fn grown(rotation: u16, by: i64) -> Paths {
        let c = IntPoint::new(5000, 5000);
        let (w, h) = (1000 + by, 500 + by);
        let p = block(c.x - w, c.y - h, c.x + w, c.y + h);
        vec![
            p.into_iter()
                .map(|p| turned(p, c, angle(rotation)))
                .collect(),
        ]
    }

    /// A contact of 2000 by 1000 units at (5000, 5000) with a gap of 400 units.
    fn relief(rotation: u16) -> Relief {
        Relief {
            at: IntPoint::new(5000, 5000),
            rotation,
            width: 400,
            from: grown(rotation, 500),
            to: grown(rotation, 600),
        }
    }

    #[test]
    fn legs_reach_a_quarter_width_past_the_gap() {
        let copper = vec![block(0, 0, 10_000, 10_000)];
        let r = relief(0);
        assert_eq!(r.reach(&copper), [1500, 1000, 1500, 1000]);
        let legs = r.legs(r.reach(&copper), Paths::new, |_| false).unwrap();
        assert_eq!(legs.len(), 12);
        assert_eq!(
            bounds([&legs]),
            Some((3500, 4000, 6500, 6000)),
            "the cross spans both pairs of legs"
        );
    }

    #[test]
    fn a_leg_outside_the_copper_or_against_something_foreign_is_left_out() {
        // The copper ends short of the right leg's end.
        let copper = vec![block(0, 0, 6550, 10_000)];
        let r = relief(0);
        let reach = r.reach(&copper);
        assert_eq!(reach, [0, 1000, 1500, 1000]);
        // Something foreign beside the upper leg touches its edge, not its middle line.
        let foreign = vec![block(5150, 5900, 5300, 6200)];
        let legs = r
            .legs(reach, Paths::new, |leg| {
                overlap(&vec![leg.clone()], &foreign)
            })
            .unwrap();
        assert_eq!(bounds([&legs]), Some((3500, 4000, 5200, 5200)));
        assert_eq!(r.legs([0; 4], Paths::new, |_| false), None);
    }

    #[test]
    fn slanted_legs_are_laid_out_straight_and_then_turned() {
        // An eighth of a turn.
        let r = relief(512);
        let straight = relief(0);
        let reach = [1500, 1000, 1500, 1000];
        let a = angle(512);
        assert!((a - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        let want: Path = straight
            .legs(reach, Paths::new, |_| false)
            .unwrap()
            .into_iter()
            .map(|p| turned(p, r.at, a))
            .collect();
        assert_eq!(r.legs(reach, Paths::new, |_| false), Some(want));
        // The angle is taken to a tenth of a degree: 1/4096 of a turn is 0.0879 degrees.
        assert!((angle(1).to_degrees() - 0.1).abs() < 1e-12);
    }

    #[test]
    fn a_blocked_middle_takes_only_what_lies_in_the_contact() {
        let r = relief(0);
        let meets = |p: &Path| {
            *p == block(4800, 4800, 5200, 5200) || bounds([p]) == Some((4800, 4800, 5200, 5200))
        };
        let legs = r.legs([1500, 0, 0, 0], || grown(0, 0), meets).unwrap();
        assert_eq!(bounds([&legs]), Some((4800, 4800, 6500, 5200)));
    }

    #[test]
    fn shapes_keep_their_holes_and_the_islands_inside_them() {
        let mut hole = block(100, 100, 900, 900);
        hole.reverse();
        let area = vec![
            block(0, 0, 1000, 1000),
            hole,
            block(300, 300, 500, 500),
            block(2000, 0, 2500, 500),
        ];
        let got = shapes(&area, ClipType::Union);
        assert_eq!(got.len(), 3);
        assert_eq!(contours(&got).len(), 4);
        // Only the shape a piece of own copper touches stays; all do when none is touched.
        let kept = joined(got.clone(), &vec![block(2400, 100, 2600, 200)]);
        assert_eq!(kept.len(), 1);
        assert_eq!(bounds(kept[0].contours()), Some((2000, 0, 2500, 500)));
        let apart = joined(got.clone(), &vec![block(5000, 5000, 5100, 5100)]);
        assert_eq!(apart, got);
    }
}

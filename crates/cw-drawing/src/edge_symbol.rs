//! The drawn form of an ISO 13715:2017 edge symbol.
//!
//! Every size comes from the symbol text height `t` through the height table of
//! [`heights`]. A symbol is laid out around its origin, the end of its leader:
//!
//! - The basic symbol is an open corner: up `h3` from the origin, then right `1.4·h1`.
//! - The limits sit inside the corner. The lower limit's bottom-left corner is at
//!   `(2·h2, 2·h2)`, and the upper limit is `4·h2 + h1` higher. Each limit is trimmed on the
//!   left, then a leading `+`, `-` and plus-minus marker are dropped to read its size. When both
//!   limits are numbers of the same size, the upper is not negative and the lower is negative,
//!   one plus-minus sign drawn with three strokes and the lower size replace the two texts.
//! - A landing line runs from the origin away from the leader for `11·h2` plus the width of
//!   the basic symbol and its limits (at least `1.4·h1`). The symbol sits `3·h2` above it,
//!   `7·h2` from the origin when it extends to the right, `4·h2` short of the origin when it
//!   extends to the left.
//! - The all-around circle has radius `3·h3/14` and is centred on the origin. The standard
//!   number `ISO 13715` ends `0.75·h3` before the point where the landing line meets the
//!   symbol's near side.
//!
//! A majority symbol skips the landing step for its own corner and lists its exceptions in
//! round brackets to its right. With the full representation the exceptions are the edge
//! symbols linked to it, each drawn extending to the right without its standard number and
//! separated by a slanted stroke. Otherwise (or with nothing to list) the brackets hold a
//! copy of the bare corner on a reference line. See [`Drawing::edge_exceptions`].

use cw_math::{Point2, Vector2};

use crate::render::{Primitive, Stroke, TextAnchor, line};

/// The plus-minus marker dropped from the front of a limit (two characters).
const PLUS_MINUS_MARKER: &str = "\u{c2}\u{b1}";

/// The standard number shown next to the symbol.
pub const EDGE_STANDARD_NUMBER: &str = "ISO 13715";

/// The six symbol heights for a text height: index 1 is the text-size step, 2 the line
/// spacing step, 3 the corner height, 4 the large step and 5 equals 3.
#[must_use]
pub fn heights(t: f64) -> [f64; 6] {
    let (h1, h2, h3, h4) = if t <= 0.12 {
        (0.12, 0.012, 0.17, 0.3)
    } else if t <= 0.24 {
        (0.24, 0.024, 0.34, 0.6)
    } else if t <= 0.5 {
        (0.5, 0.05, 0.7, 1.2)
    } else if t <= 1.0 {
        (1.0, 0.1, 1.4, 2.4)
    } else if t <= 2.0 {
        (2.0, 0.2, 2.8, 4.8)
    } else if t <= 3.5 {
        (3.5, 0.35, 5.0, 8.5)
    } else if t <= 5.0 {
        (5.0, 0.5, 7.0, 12.5)
    } else if t <= 7.0 {
        (7.0, 0.7, 10.0, 17.5)
    } else if t <= 10.0 {
        (10.0, 1.0, 14.0, 25.0)
    } else {
        (14.0, 1.4, 20.0, 35.0)
    };
    [0.0, h1, h2, h3, h4, h3]
}

/// What one edge symbol shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeLook<'a> {
    /// Upper limit text.
    pub upper: &'a str,
    /// Lower limit text.
    pub lower: &'a str,
    /// All-around circle.
    pub all_around: bool,
    /// Standard number shown.
    pub label: bool,
}

/// One drawn piece in symbol coordinates.
#[derive(Clone, Debug, PartialEq)]
enum Piece {
    Line(Point2, Point2, bool),
    Arc {
        center: Point2,
        radius: f64,
        start: f64,
        end: f64,
    },
    Circle(Point2, f64),
    /// Text with its bottom-left (or bottom-right when `right`) corner at the point.
    Text {
        at: Point2,
        text: String,
        width: f64,
        right: bool,
    },
}

/// A group of pieces that moves and measures as one.
#[derive(Clone, Debug, Default, PartialEq)]
struct Group(Vec<Piece>);

impl Group {
    fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    fn line(&mut self, a: Point2, b: Point2) {
        self.0.push(Piece::Line(a, b, false));
    }

    fn leader_line(&mut self, a: Point2, b: Point2) {
        self.0.push(Piece::Line(a, b, true));
    }

    fn append(&mut self, other: &Group) {
        self.0.extend(other.0.iter().cloned());
    }

    fn translate(&mut self, d: Vector2) {
        for p in &mut self.0 {
            match p {
                Piece::Line(a, b, _) => {
                    *a = *a + d;
                    *b = *b + d;
                }
                Piece::Arc { center, .. } | Piece::Circle(center, _) => *center = *center + d,
                Piece::Text { at, .. } => *at = *at + d,
            }
        }
    }

    /// The box of the pieces alone, `None` when the group is empty.
    fn bounds(&self, t: f64) -> Option<(Point2, Point2)> {
        let mut b: Option<(Point2, Point2)> = None;
        let mut add = |p: Point2| {
            b = Some(match b {
                None => (p, p),
                Some((lo, hi)) => (
                    Point2::new(lo.x.min(p.x), lo.y.min(p.y)),
                    Point2::new(hi.x.max(p.x), hi.y.max(p.y)),
                ),
            });
        };
        for p in &self.0 {
            match p {
                Piece::Line(a, c, _) => {
                    add(*a);
                    add(*c);
                }
                Piece::Circle(c, r) => {
                    add(*c - Vector2::new(*r, *r));
                    add(*c + Vector2::new(*r, *r));
                }
                Piece::Arc {
                    center,
                    radius,
                    start,
                    end,
                } => {
                    let at = |a: f64| *center + Vector2::new(radius * a.cos(), radius * a.sin());
                    add(at(*start));
                    add(at(*end));
                    let tau = std::f64::consts::TAU;
                    for k in 0..8 {
                        let q = f64::from(k) * std::f64::consts::FRAC_PI_2;
                        let mut a = q;
                        while a < *start {
                            a += tau;
                        }
                        if a <= *end {
                            add(at(q));
                        }
                    }
                }
                Piece::Text {
                    at, width, right, ..
                } => {
                    let x0 = if *right { at.x - width } else { at.x };
                    add(Point2::new(x0, at.y));
                    add(Point2::new(x0 + width, at.y + t));
                }
            }
        }
        b
    }

    /// The box of the pieces together with the origin.
    fn bounds_with_origin(&self, t: f64) -> (Point2, Point2) {
        let o = Point2::new(0.0, 0.0);
        match self.bounds(t) {
            None => (o, o),
            Some((lo, hi)) => (
                Point2::new(lo.x.min(0.0), lo.y.min(0.0)),
                Point2::new(hi.x.max(0.0), hi.y.max(0.0)),
            ),
        }
    }
}

/// The arc through three points (start, a point on it, end).
fn arc3(a: Point2, m: Point2, b: Point2) -> Piece {
    let d = 2.0 * (a.x * (m.y - b.y) + m.x * (b.y - a.y) + b.x * (a.y - m.y));
    let sq = |p: Point2| p.x * p.x + p.y * p.y;
    let ux = (sq(a) * (m.y - b.y) + sq(m) * (b.y - a.y) + sq(b) * (a.y - m.y)) / d;
    let uy = (sq(a) * (b.x - m.x) + sq(m) * (a.x - b.x) + sq(b) * (m.x - a.x)) / d;
    let center = Point2::new(ux, uy);
    let radius = center.distance_to(a);
    let ang = |p: Point2| (p.y - uy).atan2(p.x - ux);
    let tau = std::f64::consts::TAU;
    let norm = |x: f64| x.rem_euclid(tau);
    let (sa, sm, sb) = (ang(a), ang(m), ang(b));
    // Counter-clockwise from a to b passing m, or from b to a.
    let ccw_ab = norm(sm - sa) < norm(sb - sa);
    let (start, end) = if ccw_ab {
        (sa, sa + norm(sb - sa))
    } else {
        (sb, sb + norm(sa - sb))
    };
    Piece::Arc {
        center,
        radius,
        start,
        end,
    }
}

/// A limit with its sign and plus-minus marker dropped from the front.
fn bare_limit(s: &str) -> String {
    let mut s = s.to_string();
    for marker in ["+", "-", PLUS_MINUS_MARKER] {
        if let Some(rest) = s.strip_prefix(marker) {
            s = rest.to_string();
        }
    }
    s
}

/// The limit texts in symbol coordinates (before the landing step).
fn limit_texts(look: &EdgeLook<'_>, h: &[f64; 6], width: &dyn Fn(&str) -> f64) -> Group {
    let mut g = Group::default();
    let upper = look.upper.trim_start();
    let lower = look.lower.trim_start();
    if upper.is_empty() && lower.is_empty() {
        return g;
    }
    let bare_upper = bare_limit(upper);
    let bare_lower = bare_limit(lower);
    let origin = Point2::new(2.0 * h[2], 2.0 * h[2]);
    let text = |g: &mut Group, at: Point2, s: &str| {
        g.0.push(Piece::Text {
            at,
            text: s.to_string(),
            width: width(s),
            right: false,
        });
    };
    if bare_lower.is_empty() {
        text(&mut g, origin, upper);
        return g;
    }
    if bare_upper.is_empty() {
        text(&mut g, origin, lower);
        return g;
    }
    let (u, l) = (upper.parse::<f64>(), lower.parse::<f64>());
    let plus_minus = match (u, l) {
        (Ok(u), Ok(l)) => (u.abs() - l.abs()).abs() < 1e-10 && (u < 0.0) != (l < 0.0) && u >= 0.0,
        _ => false,
    };
    if !plus_minus {
        text(&mut g, origin, lower);
        text(&mut g, origin + Vector2::new(0.0, 4.0 * h[2] + h[1]), upper);
        return g;
    }
    // One plus-minus sign of strokes, then the size.
    let w = 0.8 * width("O");
    text(&mut g, origin + Vector2::new(1.75 * w, 0.0), &bare_lower);
    let y = origin.y + 0.18;
    let x = origin.x;
    g.line(Point2::new(x, y), Point2::new(x + w, y));
    g.line(Point2::new(x + w, y + w), Point2::new(x, y + w));
    g.line(
        Point2::new(x + 0.5 * w, y + 1.5 * w),
        Point2::new(x + 0.5 * w, y + 0.5 * w),
    );
    g
}

/// The bare corner.
fn corner(h: &[f64; 6]) -> Group {
    let mut g = Group::default();
    g.line(Point2::new(0.0, h[3]), Point2::new(0.0, 0.0));
    g.line(Point2::new(0.0, 0.0), Point2::new(1.4 * h[1], 0.0));
    g
}

/// Moves the corner and texts above the landing line and adds the line. Returns the
/// x where the standard number is measured from.
fn land(base: &mut Group, texts: &mut Group, to_right: bool, h: &[f64; 6], t: f64) -> f64 {
    let mut both = base.clone();
    both.append(texts);
    let measured = both.bounds(t).map_or(0.0, |(lo, hi)| hi.x - lo.x);
    let w = if measured.abs() <= (1.4 * h[1]).abs() {
        1.4 * h[1]
    } else {
        measured
    };
    // The quantity text is empty and adds no width.
    let reach = 4.0 * h[2] + w.abs() + 4.0 * h[2] + 3.0 * h[2];
    let (dx, end, number_x) = if to_right {
        (7.0 * h[2], reach, 4.0 * h[2])
    } else {
        let dx = -4.0 * h[2] - w.abs();
        (dx, -reach, dx - 3.0 * h[2])
    };
    let d = Vector2::new(dx, 3.0 * h[2]);
    texts.translate(d);
    base.translate(d);
    base.leader_line(Point2::new(end, 0.0), Point2::new(0.0, 0.0));
    number_x
}

/// The standard number text.
fn standard_number(g: &mut Group, number_x: f64, h: &[f64; 6], width: &dyn Fn(&str) -> f64) {
    g.0.push(Piece::Text {
        at: Point2::new(number_x - 0.75 * h[3], 6.0 * h[2]),
        text: EDGE_STANDARD_NUMBER.to_string(),
        width: width(EDGE_STANDARD_NUMBER),
        right: true,
    });
}

/// A plain (non-majority) symbol.
fn plain(
    look: &EdgeLook<'_>,
    to_right: bool,
    in_list: bool,
    t: f64,
    width: &dyn Fn(&str) -> f64,
) -> Group {
    let h = heights(t);
    let mut base = corner(&h);
    let mut texts = limit_texts(look, &h, width);
    let number_x = land(&mut base, &mut texts, to_right, &h, t);
    if look.label && !in_list {
        standard_number(&mut base, number_x, &h, width);
    }
    base.append(&texts);
    if look.all_around {
        base.0
            .push(Piece::Circle(Point2::new(0.0, 0.0), 3.0 * h[3] / 14.0));
    }
    base
}

/// Round brackets around a group; returns the bracket width.
fn bracket(g: &mut Group, t: f64) -> f64 {
    let (lo, hi) = g.bounds_with_origin(t);
    let gap = 0.1 * t;
    let (top, bottom) = (hi.y + gap, lo.y - gap);
    let mid = (top + bottom) / 2.0;
    let open = arc3(
        Point2::new(lo.x, top),
        Point2::new(lo.x - 0.3 * t, mid),
        Point2::new(lo.x, bottom),
    );
    let one = Group(vec![open.clone()]);
    let b = one.bounds(t).map_or(0.0, |(a, c)| (c.x - a.x).abs());
    g.0.push(open);
    let x = hi.x + b;
    g.0.push(arc3(
        Point2::new(x, bottom),
        Point2::new(x + 0.3 * t, mid),
        Point2::new(x, top),
    ));
    b
}

/// The full drawn form of an edge symbol in symbol coordinates.
///
/// `to_right` is whether the symbol extends to the right of its leader end. A majority
/// symbol lists `exceptions` (already filtered and ordered); `listed_ids` is how many linked
/// symbols there were before filtering, and `full` the representation setting.
fn build(
    look: &EdgeLook<'_>,
    majority: bool,
    to_right: bool,
    exceptions: &[EdgeLook<'_>],
    full: bool,
    t: f64,
    width: &dyn Fn(&str) -> f64,
) -> Group {
    if !majority {
        return plain(look, to_right, false, t, width);
    }
    let h = heights(t);
    let mut base = corner(&h);
    let mut texts = limit_texts(look, &h, width);
    let mut list = Group::default();
    if full && !exceptions.is_empty() {
        let rise = t - t / 3.0;
        let mut separator = Group::default();
        separator.line(
            Point2::new(0.0, -0.3 * t),
            Point2::new(rise / 1.346_396_851_538_482_8_f64.tan(), rise - 0.3 * t),
        );
        let sep_w = separator.bounds(t).map_or(0.0, |(lo, hi)| hi.x - lo.x);
        for (k, e) in exceptions.iter().enumerate() {
            let mut entry = plain(e, true, true, t, width);
            let e_min = entry.bounds_with_origin(t).0.x;
            if k > 0 {
                entry.translate(Vector2::new((sep_w - e_min + gap_of(t)).abs(), 0.0));
                entry.append(&separator);
            }
            let (llo, lhi) = list.bounds_with_origin(t);
            entry.translate(Vector2::new((lhi.x - llo.x) - e_min + gap_of(t), 0.0));
            list.append(&entry);
        }
    }
    if list.is_empty() {
        list.append(&base);
        list.translate(Vector2::new(2.0 * h[2], 0.0));
        list.leader_line(
            Point2::new(4.0 * h[2] + 1.4 * h[1], 0.0),
            Point2::new(0.0, 0.0),
        );
    }
    let b = bracket(&mut list, t);
    let number_x = land(&mut base, &mut texts, to_right, &h, t);
    base.append(&texts);
    let (mlo, mhi) = base.bounds_with_origin(t);
    list.translate(Vector2::new(2.0 * b + (mhi.x - mlo.x).abs(), 0.0));
    base.append(&list);
    if look.label {
        standard_number(&mut base, number_x, &h, width);
    }
    base
}

fn gap_of(t: f64) -> f64 {
    0.1 * t
}

/// Draws an edge symbol at `at` (paper mm).
#[allow(clippy::too_many_arguments)]
pub(crate) fn draw(
    out: &mut Vec<Primitive>,
    at: Point2,
    look: &EdgeLook<'_>,
    majority: bool,
    to_right: bool,
    exceptions: &[EdgeLook<'_>],
    full: bool,
    t: f64,
    width: &dyn Fn(&str) -> f64,
    stroke: &Stroke,
    text: &dyn Fn(Point2, String, TextAnchor) -> Primitive,
) {
    let mut g = build(look, majority, to_right, exceptions, full, t, width);
    g.translate(Vector2::new(at.x, at.y));
    for p in g.0 {
        match p {
            Piece::Line(a, b, _) => out.push(line(a, b, stroke)),
            Piece::Circle(center, radius) => out.push(Primitive::Shape {
                geometry: crate::geometry2d::ViewGeometry::Circle { center, radius },
                stroke: stroke.clone(),
            }),
            Piece::Arc {
                center,
                radius,
                start,
                end,
            } => out.push(Primitive::Shape {
                geometry: crate::geometry2d::ViewGeometry::Arc {
                    center,
                    radius,
                    start_angle: start,
                    end_angle: end,
                },
                stroke: stroke.clone(),
            }),
            Piece::Text {
                at, text: s, right, ..
            } => out.push(text(
                at,
                s,
                if right {
                    TextAnchor::Right
                } else {
                    TextAnchor::Left
                },
            )),
        }
    }
}

/// Whether a symbol extends to the right of its leader end: the leader's feature end lies at
/// or to the left of the placement, or there is no leader direction.
#[must_use]
pub fn extends_right(feature: Option<Point2>, placement: Point2) -> bool {
    match feature {
        None => true,
        Some(f) => {
            let v = f - placement;
            if v.x.abs() < 1e-12 && v.y.abs() < 1e-12 {
                return true;
            }
            v.x <= 0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(s: &str) -> f64 {
        s.chars().count() as f64
    }

    fn look<'a>(upper: &'a str, lower: &'a str) -> EdgeLook<'a> {
        EdgeLook {
            upper,
            lower,
            all_around: false,
            label: false,
        }
    }

    #[test]
    fn heights_follow_the_text_height() {
        assert_eq!(heights(3.5), [0.0, 3.5, 0.35, 5.0, 8.5, 5.0]);
        assert_eq!(heights(3.6), [0.0, 5.0, 0.5, 7.0, 12.5, 7.0]);
    }

    #[test]
    fn a_plain_symbol_sits_on_its_landing_line() {
        let h = heights(3.5);
        let g = build(&look("+0.3", "-0.1"), false, true, &[], true, 3.5, &w);
        // Corner moved by (7·h2, 3·h2); limits inside it; landing line from the origin.
        assert!(g.0.contains(&Piece::Line(
            Point2::new(7.0 * h[2], 3.0 * h[2] + h[3]),
            Point2::new(7.0 * h[2], 3.0 * h[2]),
            false
        )));
        let width = (2.0 * h[2] + 4.0).max(1.4 * h[1]);
        assert!(g.0.contains(&Piece::Line(
            Point2::new(11.0 * h[2] + width, 0.0),
            Point2::new(0.0, 0.0),
            true
        )));
        assert!(g.0.iter().any(|p| matches!(p, Piece::Text { at, text, .. }
            if text == "-0.1" && at.distance_to(Point2::new(9.0 * h[2], 5.0 * h[2])) < 1e-12)));
    }

    #[test]
    fn equal_opposite_limits_become_one_plus_minus_size() {
        let g = build(&look("0.2", "-0.2"), false, true, &[], true, 3.5, &w);
        let texts: Vec<&str> =
            g.0.iter()
                .filter_map(|p| match p {
                    Piece::Text { text, .. } => Some(text.as_str()),
                    _ => None,
                })
                .collect();
        assert_eq!(texts, ["0.2"]);
    }

    #[test]
    fn a_majority_symbol_brackets_its_exceptions() {
        let ex = [look("0.1", ""), look("0.2", "")];
        let g = build(&look("0.5", ""), true, true, &ex, true, 3.5, &w);
        let arcs =
            g.0.iter()
                .filter(|p| matches!(p, Piece::Arc { .. }))
                .count();
        assert_eq!(arcs, 2);
        let texts: Vec<&str> =
            g.0.iter()
                .filter_map(|p| match p {
                    Piece::Text { text, .. } => Some(text.as_str()),
                    _ => None,
                })
                .collect();
        assert_eq!(texts, ["0.5", "0.1", "0.2"]);
        // Without the full representation: a copy of the bare corner instead.
        let g = build(&look("0.5", ""), true, true, &ex, false, 3.5, &w);
        let texts =
            g.0.iter()
                .filter(|p| matches!(p, Piece::Text { .. }))
                .count();
        assert_eq!(texts, 1);
    }

    #[test]
    fn the_symbol_extends_away_from_the_feature() {
        let p = Point2::new(10.0, 10.0);
        assert!(extends_right(Some(Point2::new(0.0, 0.0)), p));
        assert!(!extends_right(Some(Point2::new(20.0, 0.0)), p));
        assert!(extends_right(None, p));
    }
}

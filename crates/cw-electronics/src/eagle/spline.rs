//! Splines: how the reader takes a `<spline>`, the curve it describes, and the polyline
//! the board writer and the board outline sample from it.
//!
//! A spline lies on the dimension layer whatever layer the file gives it. Its control
//! points are its `<vertex>` children, read as plain millimetre numbers: a vertex
//! without a readable `x` is left out, and one without a readable `y` keeps the
//! reader's unset value. A spline left with no vertex is not read at all. Without
//! knots the curve is the cubic Bézier of its four vertices; with knots it is the
//! NURBS of its `degree`, `knots` and `weights`.
//!
//! The curve is sampled by halving its parameter range until the curve lies within
//! 0.01 mm of each chord at its middle and at the two points 31 % and 69 % along it;
//! more than 512 samples are replaced by 512 evenly spaced in the parameter. Samples
//! are rounded to whole internal units, halves away from zero.

use super::number::{UNITS_PER_MM, local_mm_text_to_units, mm_text_to_units, units_to_mm_text};
use super::xml::{Element, Node};

/// The layer the reader puts every spline on: dimension.
pub const LAYER: &str = "20";

/// The width a spline keeps when the file gives none the reader takes: 0.1524 mm.
pub const DEFAULT_WIDTH: &str = "0.1524";

/// The value a vertex coordinate keeps when the file gives none the reader takes.
const UNSET: f64 = 2_147_483_647.0;

/// The chord tolerance of the sampling, in mm: a single-precision 0.01.
const TOLERANCE_MM: f64 = 0.009_999_999_776_482_582;

/// The most samples kept before the curve is sampled evenly instead.
const MOST_SAMPLES: usize = 512;

/// The smallest parameter step the sampling halves.
const KNOT_TOLERANCE: f64 = 1e-9;

/// Where along a chord the two further checks lie, from either end.
const CHECK_AT: f64 = 0.689_736_281_928_7;

/// Applies the reader's rules to a `<spline>`: width, layer and vertices. `false` when
/// no vertex is left and the spline is not read.
pub(crate) fn read(e: &mut Element) -> bool {
    // The width is a length, read with a comma for the decimals too, and kept in the
    // form it is written.
    match e
        .attr("width")
        .and_then(local_mm_text_to_units)
        .filter(|u| (0..=crate::units::WIDTH_LIMIT_U).contains(u))
    {
        Some(u) => e.set_attr("width", &units_to_mm_text(u)),
        None => e.set_attr("width", DEFAULT_WIDTH),
    }
    e.set_attr("layer", LAYER);
    e.children.retain(|n| match n {
        Node::Element(v) if v.name == "vertex" => number(v.attr("x")).is_some(),
        _ => true,
    });
    for v in e.elements_mut().filter(|v| v.name == "vertex") {
        if number(v.attr("y")).is_none() {
            v.set_attr("y", "2147483647");
        }
    }
    e.elements().any(|v| v.name == "vertex")
}

/// A number as the reader takes it from attribute text.
fn number(text: Option<&str>) -> Option<f64> {
    text?.trim().parse::<f64>().ok()
}

/// A list of numbers separated by blanks; text that is not a number counts as zero.
fn numbers(text: &str) -> Vec<f64> {
    text.split(' ')
        .filter(|s| !s.is_empty())
        .map(|s| s.trim().parse::<f64>().unwrap_or(0.0))
        .collect()
}

/// A rational B-spline curve in the plane, in millimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    degree: usize,
    knots: Vec<f64>,
    points: Vec<(f64, f64)>,
    weights: Vec<f64>,
}

impl Curve {
    /// The curve of a `<spline>` already read; `None` when its knots, degree and
    /// vertices do not make a curve this port evaluates (periodic splines among them).
    pub fn of(e: &Element) -> Option<Self> {
        let points: Vec<(f64, f64)> = e
            .elements()
            .filter(|v| v.name == "vertex")
            .map(|v| {
                (
                    number(v.attr("x")).unwrap_or(UNSET),
                    number(v.attr("y")).unwrap_or(UNSET),
                )
            })
            .collect();
        let knots = e.attr("knots").map(numbers).unwrap_or_default();
        let (degree, knots, weights) = if knots.is_empty() {
            (3, vec![0., 0., 0., 0., 1., 1., 1., 1.], Vec::new())
        } else {
            let degree = e.attr("degree")?.trim().parse::<usize>().ok()?;
            let weights = e.attr("weights").map(numbers).unwrap_or_default();
            (degree, knots, weights)
        };
        if e.attr("periodic") == Some("yes") {
            return None;
        }
        Self::new(degree, knots, points, weights)
    }

    /// A curve from its parts; `None` unless the knots suit the degree and points.
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        points: Vec<(f64, f64)>,
        weights: Vec<f64>,
    ) -> Option<Self> {
        let ok = degree >= 1
            && knots.len() == points.len() + degree + 1
            && knots.windows(2).all(|k| k[0] <= k[1])
            && knots[degree] < knots[points.len()]
            && (weights.is_empty() || weights.len() == points.len())
            && weights.iter().all(|w| *w > 0.0);
        ok.then_some(Self {
            degree,
            knots,
            points,
            weights,
        })
    }

    /// The parameter range.
    pub fn interval(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.points.len()])
    }

    /// The point at parameter `t`.
    pub fn point(&self, t: f64) -> (f64, f64) {
        let p = self.degree;
        let n = self.points.len();
        let mut span = p;
        while span + 1 < n && self.knots[span + 1] <= t {
            span += 1;
        }
        let w = |i: usize| self.weights.get(i).copied().unwrap_or(1.0);
        let mut d: Vec<[f64; 3]> = (0..=p)
            .map(|j| {
                let i = span - p + j;
                let (x, y) = self.points[i];
                [x * w(i), y * w(i), w(i)]
            })
            .collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span - p + j;
                let den = self.knots[i + p + 1 - r] - self.knots[i];
                let a = if den == 0.0 {
                    0.0
                } else {
                    (t - self.knots[i]) / den
                };
                for c in 0..3 {
                    d[j][c] = (1.0 - a) * d[j - 1][c] + a * d[j][c];
                }
            }
        }
        (d[p][0] / d[p][2], d[p][1] / d[p][2])
    }

    /// The sample parameters, in order, at most 512 of them.
    pub fn sample_parameters(&self) -> Vec<f64> {
        self.parameters(true)
    }

    fn parameters(&self, capped: bool) -> Vec<f64> {
        let (t0, t1) = self.interval();
        let mut out = vec![t0];
        self.halve(t0, self.point(t0), t1, self.point(t1), &mut out);
        out.push(t1);
        if capped && out.len() > MOST_SAMPLES {
            let step = (t1 - t0) / (MOST_SAMPLES - 1) as f64;
            out = (0..MOST_SAMPLES).map(|i| t0 + step * i as f64).collect();
            out[MOST_SAMPLES - 1] = t1;
        }
        out
    }

    fn halve(&self, t0: f64, p0: (f64, f64), t1: f64, p1: (f64, f64), out: &mut Vec<f64>) {
        if t1 - t0 < KNOT_TOLERANCE {
            return;
        }
        let tm = (t0 + t1) * 0.5;
        let pm = self.point(tm);
        let off = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).hypot(p.1 - q.1);
        let along = |a: (f64, f64), b: (f64, f64)| {
            ((a.0 - b.0) * CHECK_AT + b.0, (a.1 - b.1) * CHECK_AT + b.1)
        };
        let flat = off(pm, ((p0.0 + p1.0) * 0.5, (p0.1 + p1.1) * 0.5)) < TOLERANCE_MM
            && off(self.point(t1 + (t0 - t1) * CHECK_AT), along(p0, p1)) < TOLERANCE_MM
            && off(self.point(t0 + (t1 - t0) * CHECK_AT), along(p1, p0)) < TOLERANCE_MM;
        if flat {
            return;
        }
        self.halve(t0, p0, tm, pm, out);
        out.push(tm);
        self.halve(tm, pm, t1, p1, out);
    }

    /// The samples in whole internal units, at most 512 of them: what the board writer
    /// and the board shape take.
    pub fn samples(&self) -> Vec<(i32, i32)> {
        self.units(true)
    }

    /// Every sample in whole internal units: what the drawing takes.
    pub fn drawn_samples(&self) -> Vec<(i32, i32)> {
        self.units(false)
    }

    fn units(&self, capped: bool) -> Vec<(i32, i32)> {
        self.parameters(capped)
            .into_iter()
            .map(|t| {
                let (x, y) = self.point(t);
                (to_units(x), to_units(y))
            })
            .collect()
    }
}

/// Millimetres to whole internal units, halves away from zero; a value beyond the
/// integer range becomes the integer the conversion gives for it, the smallest one.
fn to_units(mm: f64) -> i32 {
    let v = mm * UNITS_PER_MM;
    let r = if v >= 0.0 {
        (v + 0.5).floor()
    } else {
        (v - 0.5).ceil()
    };
    if r >= f64::from(i32::MIN) && r <= f64::from(i32::MAX) {
        r as i32
    } else {
        i32::MIN
    }
}

/// The first and last vertices of a spline in whole internal units: the ends it keeps.
pub fn ends(e: &Element) -> Option<((i32, i32), (i32, i32))> {
    let mut v = e.elements().filter(|v| v.name == "vertex").map(|v| {
        (
            to_units(number(v.attr("x")).unwrap_or(UNSET)),
            to_units(number(v.attr("y")).unwrap_or(UNSET)),
        )
    });
    let first = v.next()?;
    Some((first, v.last().unwrap_or(first)))
}

/// The wires the board writer puts in place of a spline: one per pair of successive
/// samples that differ, with the spline's width and layer.
pub fn wires(e: &Element) -> Vec<Element> {
    let Some(curve) = Curve::of(e) else {
        return Vec::new();
    };
    let width = e
        .attr("width")
        .and_then(mm_text_to_units)
        .unwrap_or_default();
    let layer = e.attr("layer").unwrap_or(LAYER);
    curve
        .samples()
        .windows(2)
        .filter(|s| s[0] != s[1])
        .map(|s| {
            Element::new("wire")
                .with_attr("x1", units_to_mm_text(s[0].0))
                .with_attr("y1", units_to_mm_text(s[0].1))
                .with_attr("x2", units_to_mm_text(s[1].0))
                .with_attr("y2", units_to_mm_text(s[1].1))
                .with_attr("width", units_to_mm_text(width))
                .with_attr("layer", layer)
        })
        .collect()
}

/// Replaces every spline below `e` by its wires, as the board writer does.
pub(crate) fn write_as_wires(e: &mut Element) {
    let old = std::mem::take(&mut e.children);
    for n in old {
        match n {
            Node::Element(s) if s.name == "spline" => {
                e.children.extend(wires(&s).into_iter().map(Node::Element));
            }
            Node::Element(mut c) => {
                write_as_wires(&mut c);
                e.children.push(Node::Element(c));
            }
            other => e.children.push(other),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spline(attrs: &[(&str, &str)], vertices: &[(&str, &str)]) -> Element {
        let mut e = Element::new("spline");
        for (k, v) in attrs {
            e.set_attr(k, *v);
        }
        for (x, y) in vertices {
            e = e.with_child(Element::new("vertex").with_attr("x", *x).with_attr("y", *y));
        }
        e
    }

    #[test]
    fn the_reader_puts_a_spline_on_the_dimension_layer_with_a_width_it_takes() {
        let four = [("80", "1"), ("81", "2"), ("82", "1"), ("83", "2")];
        let mut e = spline(&[("width", "250"), ("layer", "21")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        assert_eq!(e.attr("layer"), Some("20"));
        let mut e = spline(&[("width", "200"), ("layer", "21")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("200"));
        let mut e = spline(&[("layer", "1")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        let mut e = spline(&[("width", "-1")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        let mut e = spline(&[("width", "0")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0"));
        // a comma decimal is read too, and the width is kept as it is written
        let mut e = spline(&[("width", "0,2")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.2"));
        let mut e = spline(&[("width", "0.20")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.2"));
    }

    #[test]
    fn a_vertex_without_x_is_left_out_and_one_without_y_keeps_the_unset_value() {
        let mut e = spline(&[], &[("a", "1"), ("1", "b"), ("2", "3")]);
        assert!(read(&mut e));
        let v: Vec<_> = e
            .elements()
            .map(|v| (v.attr("x").unwrap(), v.attr("y").unwrap()))
            .collect();
        assert_eq!(v, [("1", "2147483647"), ("2", "3")]);
        let mut e = spline(&[], &[("x", "1")]);
        assert!(!read(&mut e));
        let mut e = spline(&[], &[]);
        assert!(!read(&mut e));
    }

    #[test]
    fn a_spline_is_written_as_the_wires_the_reference_writes() {
        // The recorded export of a board with this spline on layer 21, width 250.
        let mut e = spline(
            &[("width", "250"), ("layer", "21")],
            &[("80", "1"), ("81", "2"), ("82", "1"), ("83", "2")],
        );
        read(&mut e);
        let got: Vec<String> = wires(&e)
            .iter()
            .map(|w| {
                w.attrs
                    .iter()
                    .map(|(k, v)| format!("{k}={v}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect();
        let pts = [
            ("80", "1"),
            ("80.1875", "1.165040625"),
            ("80.375", "1.2890625"),
            ("80.5625", "1.37793125"),
            ("80.75", "1.4375"),
            ("81.125", "1.4921875"),
            ("81.5", "1.5"),
            ("81.875", "1.5078125"),
            ("82.25", "1.5625"),
            ("82.4375", "1.622071875"),
            ("82.625", "1.7109375"),
            ("82.8125", "1.8349625"),
            ("83", "2"),
        ];
        let want: Vec<String> = pts
            .windows(2)
            .map(|p| {
                format!(
                    "x1={} y1={} x2={} y2={} width=0.1524 layer=20",
                    p[0].0, p[0].1, p[1].0, p[1].1
                )
            })
            .collect();
        assert_eq!(got, want);
    }

    #[test]
    fn knots_degree_and_weights_make_the_curve() {
        // A quadratic arc of a unit circle: weights 1, √2/2, 1.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let c = Curve::new(
            2,
            vec![0., 0., 0., 1., 1., 1.],
            vec![(1., 0.), (1., 1.), (0., 1.)],
            vec![1., h, 1.],
        )
        .unwrap();
        for t in [0.0, 0.25, 0.5, 0.9, 1.0] {
            let (x, y) = c.point(t);
            assert!((x.hypot(y) - 1.0).abs() < 1e-12, "{t}");
        }
        let e = spline(
            &[
                ("degree", "2"),
                ("knots", "0 0 0 1 1 1"),
                ("weights", &format!("1 {h} 1")),
            ],
            &[("1", "0"), ("1", "1"), ("0", "1")],
        );
        assert_eq!(Curve::of(&e), Some(c.clone()));
        // Every sample is on the arc and every chord is within the tolerance.
        let s = c.sample_parameters();
        assert!(s.len() > 2);
        for w in s.windows(2) {
            let m = c.point((w[0] + w[1]) / 2.0);
            let (a, b) = (c.point(w[0]), c.point(w[1]));
            let mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
            assert!((m.0 - mid.0).hypot(m.1 - mid.1) < TOLERANCE_MM);
        }
        // Two spans: the knot in the middle is honoured.
        let two = Curve::new(
            1,
            vec![0., 0., 1., 2., 2.],
            vec![(0., 0.), (1., 1.), (2., 0.)],
            vec![],
        )
        .unwrap();
        assert_eq!(two.point(0.5), (0.5, 0.5));
        assert_eq!(two.point(1.5), (1.5, 0.5));
        assert_eq!(two.samples(), [(0, 0), (320_000, 320_000), (640_000, 0)]);
        // At a knot the span to its right is taken: across a break the curve starts anew.
        let broken = Curve::new(
            1,
            vec![0., 0., 1., 1., 2., 2.],
            vec![(0., 0.), (1., 0.), (5., 5.), (6., 5.)],
            vec![],
        )
        .unwrap();
        assert_eq!(broken.point(1.0), (5., 5.));
    }

    #[test]
    fn the_chord_is_checked_at_both_further_points() {
        // Straight lines through the chord's middle with a bump at only one of the two
        // further points: each check alone finds it.
        for (bump, other) in [(CHECK_AT, 1.0 - CHECK_AT), (1.0 - CHECK_AT, CHECK_AT)] {
            let (a, b) = if bump < 0.5 { (0.2, bump) } else { (bump, 0.8) };
            let mut points = vec![(0., 0.), (0.5, 0.)];
            let mut knots = vec![0., 0., 0.5];
            if bump < 0.5 {
                points = vec![(0., 0.), (a, 0.), (b, 1.), (0.5, 0.)];
                knots = vec![0., 0., a, b, 0.5];
            } else {
                points.extend([(a, 1.), (b, 0.)]);
                knots.extend([a, b]);
            }
            points.push((1., 0.));
            knots.extend([1., 1.]);
            let c = Curve::new(1, knots, points, vec![]).unwrap();
            assert_eq!(c.point(0.5), (0.5, 0.));
            assert_eq!(c.point(other).1, 0.);
            assert!(c.sample_parameters().len() > 2, "{bump}");
        }
    }

    #[test]
    fn curves_the_port_does_not_evaluate_are_refused() {
        let four = [("0", "0"), ("1", "1"), ("2", "0"), ("3", "1")];
        assert!(Curve::of(&spline(&[], &four)).is_some());
        assert!(Curve::of(&spline(&[], &four[..3])).is_none());
        assert!(Curve::of(&spline(&[("periodic", "yes")], &four)).is_none());
        assert!(Curve::of(&spline(&[("knots", "0 0 1 1")], &four)).is_none());
        assert!(Curve::of(&spline(&[("degree", "0"), ("knots", "0 1 2 3 4")], &four)).is_none());
        assert!(Curve::of(&spline(&[("degree", "1"), ("knots", "0 0 0 0 0 0")], &four)).is_none());
        // Blanks between knots are skipped; a knot that is not a number counts as zero.
        assert!(
            Curve::of(&spline(
                &[("degree", "1"), ("knots", " 0  0 1 2 3 3 ")],
                &four
            ))
            .is_some()
        );
        let odd = Curve::of(&spline(&[("degree", "1"), ("knots", "x 0 1 2 3 3")], &four));
        assert_eq!(
            odd,
            Curve::new(
                1,
                vec![0., 0., 1., 2., 3., 3.],
                vec![(0., 0.), (1., 1.), (2., 0.), (3., 1.)],
                vec![]
            )
        );
        assert!(Curve::of(&spline(&[("degree", "1"), ("knots", "0 0 1 2 3 3")], &four)).is_some());
        assert!(Curve::of(&spline(&[("degree", "1"), ("knots", "0 0 2 1 3 3")], &four)).is_none());
        assert!(
            Curve::of(&spline(
                &[
                    ("degree", "1"),
                    ("knots", "0 0 1 2 3 3"),
                    ("weights", "1 1")
                ],
                &four
            ))
            .is_none()
        );
        assert!(
            Curve::of(&spline(
                &[
                    ("degree", "1"),
                    ("knots", "0 0 1 2 3 3"),
                    ("weights", "1 0 1 1")
                ],
                &four
            ))
            .is_none()
        );
    }

    #[test]
    fn units_are_rounded_halves_away_and_the_ends_are_the_outer_vertices() {
        assert_eq!(to_units(1.1650390625), 372_813);
        assert_eq!(to_units(-1.1650390625), -372_813);
        // 0.49999999999999994 units: adding a half rounds it up, as the reference does.
        assert_eq!(to_units(0.499_999_999_999_999_94 / UNITS_PER_MM), 1);
        assert_eq!(to_units(-0.499_999_999_999_999_94 / UNITS_PER_MM), -1);
        assert_eq!(to_units(UNSET), i32::MIN);
        assert_eq!(to_units(-UNSET), i32::MIN);
        assert_eq!(to_units(6710.8863), 2_147_483_616);
        let e = spline(&[], &[("1", "2"), ("5", "5"), ("3", "4")]);
        assert_eq!(ends(&e), Some(((320_000, 640_000), (960_000, 1_280_000))));
        let e = spline(&[], &[("1", "2")]);
        assert_eq!(ends(&e), Some(((320_000, 640_000), (320_000, 640_000))));
        assert_eq!(ends(&spline(&[], &[])), None);
    }

    #[test]
    fn more_than_512_samples_become_512_even_ones() {
        // A long wavy curve: many control points of degree 1 make many samples.
        let n = 600;
        let points: Vec<(f64, f64)> = (0..n)
            .map(|i| (i as f64, if i % 2 == 0 { 0.0 } else { 1.0 }))
            .collect();
        // The range ends at 15.97, which 511 even steps miss by a rounding error.
        let end = 15.97;
        assert_ne!(end / 511.0 * 511.0, end);
        let mut knots = vec![0.0];
        knots.extend((0..n - 1).map(|i| i as f64 * end / (n - 1) as f64));
        knots.extend([end, end]);
        let c = Curve::new(1, knots, points, vec![]).unwrap();
        assert!(c.parameters(false).len() > 1000);
        assert!(c.drawn_samples().len() > 1000);
        assert_eq!(c.samples().len(), 512);
        let s = c.sample_parameters();
        assert_eq!(s.len(), 512);
        assert_eq!(s[0], 0.0);
        assert_eq!(s[511], end);
        assert!((s[1] - end / 511.0).abs() < 1e-12);
    }

    #[test]
    fn a_spline_is_drawn_as_a_path_through_all_its_samples() {
        let f = super::super::EagleFile::parse(
            r#"<eagle version="9.7.0"><drawing><board><plain>
<spline width="0.5" layer="21"><vertex x="80" y="1"/><vertex x="81" y="2"/><vertex x="82" y="1"/><vertex x="83" y="2"/></spline>
</plain></board></drawing></eagle>"#,
        )
        .unwrap();
        let b = f.board().unwrap();
        let plot = super::super::plot::flatten(b, b, b);
        let [(20, super::super::plot::Shape::Path(v, w, false))] = &plot[..] else {
            panic!("{plot:?}")
        };
        assert_eq!(*w, 0.5);
        assert_eq!(v.len(), 13);
        assert_eq!(
            (v[0], v[1], v[12]),
            ((80., 1.), (80.1875, 1.165040625), (83., 2.))
        );
    }

    #[test]
    fn splines_anywhere_are_written_as_wires() {
        let mut plain = Element::new("plain")
            .with_child(Element::new("wire").with_attr("x1", "0"))
            .with_child(spline(
                &[("width", "1"), ("layer", "20")],
                &[("0", "0"), ("0", "0"), ("0", "0"), ("0", "0")],
            ))
            .with_child(Element::new("text"));
        let mut root = Element::new("board").with_child(plain.clone());
        write_as_wires(&mut root);
        let names: Vec<_> = root
            .child("plain")
            .unwrap()
            .elements()
            .map(|e| e.name.clone())
            .collect();
        // A spline whose samples all coincide leaves no wire.
        assert_eq!(names, ["wire", "text"]);
        plain.children.remove(1);
        assert_eq!(root.child("plain").unwrap(), &plain);
    }
}

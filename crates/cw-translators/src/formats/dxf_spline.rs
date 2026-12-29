//! What the reference database's spline object derives from its curve when it is written
//! to DXF: the plane its control points lie in, the fit data it builds from a curve given
//! by control points, and how it names the parameterization of fit points.
//!
//! **Planarity.** One control point, or two equal ones, lie on a line with the Z axis as
//! normal. Two others lie on their line, whose normal is the Z axis when the line is
//! perpendicular to it and otherwise a unit vector perpendicular to the line. Three or more
//! lie on a line when every point is within the point tolerance (1e-10) of the line through
//! the two points farthest apart along one axis; else in a plane when every point is within
//! it of the plane through those two points and the point farthest from their line (normal
//! flipped away from minus X, Y and Z); else in no plane. The normal written is that of the
//! plane made from the result, which normalizes it again.
//!
//! **Fit data.** Only a cubic has any. Its fit points are the curve's points at its distinct
//! knots, its end tangents the first derivatives at the ends of its domain (none for a
//! periodic curve), its tolerance the point tolerance, and its parameterization the first of
//! the one asked for, uniform, square-root chord and chord that the fit points and knots
//! agree with to 1e-10, or custom.

use super::dxf_fit;
use super::dxf_nurbs::{
    Curve, EvalCache, Evaluator, GLOBAL_KNOT_TOLERANCE, POINT_TOLERANCE, build, make_periodic,
    repair_knots,
};
pub(crate) use cw_geom::spline_out::*;

/// The parameterization fit `points` and their `knots` agree with, `hint` tried first.
pub(crate) fn parameterization(points: &[V3], knots: &[f64], hint: i32) -> i32 {
    let n = points.len();
    if n != knots.len() || n < 2 {
        return UNSET;
    }
    // Within 1e-10; a NaN difference passes, as the reference comparison lets it.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let close = |x: f64| !(x.abs() > 1e-10);
    let span = knots[1] - knots[0];
    if n == 2 {
        let d = distance(points[1], points[0]);
        let early = match hint {
            UNIFORM => (span == 1.0).then_some(UNIFORM),
            SQRT_CHORD => (1e-10 > (d.sqrt() - span).abs()).then_some(SQRT_CHORD),
            CHORD => (1e-10 > (d - span).abs()).then_some(CHORD),
            _ => None,
        };
        if let Some(k) = early {
            return k;
        }
        if 1e-10 > (d - span).abs() {
            return CHORD;
        }
        if 1e-10 > (d.sqrt() - span).abs() {
            return SQRT_CHORD;
        }
        return if span == 1.0 { UNIFORM } else { CUSTOM };
    }
    let uniform = || knots.iter().enumerate().all(|(i, &k)| close(k - i as f64));
    let d01 = distance(points[0], points[1]);
    let sqrt_chord = || {
        let r = d01.sqrt();
        (2..n).all(|i| {
            let di = distance(points[i - 1], points[i]);
            close((knots[i] - knots[i - 1]) * r - di.sqrt() * span)
        })
    };
    let chord = || {
        (2..n).all(|i| {
            let di = distance(points[i - 1], points[i]);
            close((knots[i] - knots[i - 1]) * d01 - span * di)
        })
    };
    match hint {
        UNIFORM if uniform() => return UNIFORM,
        SQRT_CHORD if sqrt_chord() => return SQRT_CHORD,
        CHORD if chord() => return CHORD,
        CUSTOM => return CUSTOM,
        _ => {}
    }
    if uniform() {
        UNIFORM
    } else if sqrt_chord() {
        SQRT_CHORD
    } else if chord() {
        CHORD
    } else {
        CUSTOM
    }
}

/// The distinct knots: the first, then each that differs from the one before by more than
/// the tolerance.
pub(crate) fn distinct_knots(knots: &[f64], tolerance: f64) -> Vec<f64> {
    let mut out = Vec::with_capacity(knots.len());
    if let Some(&first) = knots.first() {
        out.push(first);
    }
    for w in knots.windows(2) {
        if tolerance < (w[1] - w[0]).abs() {
            out.push(w[1]);
        }
    }
    out
}

/// The fit data built from a curve given by control points, asked to be parameterized as
/// `hint`, evaluated with `ev` (the curve's own evaluator, in the state earlier evaluations
/// left it); none unless the curve is a cubic.
pub(crate) fn build_fit_data(curve: &Curve, ev: &mut Evaluator<'_>, hint: i32) -> Option<FitData> {
    if curve.degree != 3 {
        return None;
    }
    let knots = distinct_knots(&curve.knots, curve.knot_tolerance);
    let points: Vec<V3> = knots.iter().map(|&u| ev.point(u)).collect();
    let parameterization = parameterization(&points, &knots, hint);
    // The tangents at the first and last distinct knots, which lie outside the domain
    // when the knot vector is not clamped.
    let (start_tangent, end_tangent) = match (curve.periodic, knots.first(), knots.last()) {
        (false, Some(&a), Some(&b)) => (ev.derivative(a), ev.derivative(b)),
        _ => ([0.0; 3], [0.0; 3]),
    };
    // A tangent within the vector tolerance of zero is kept as no tangent at all.
    let given = |t: V3| {
        if vectors_equal(t, [0.0; 3]) {
            [0.0; 3]
        } else {
            t
        }
    };
    let (start_tangent, end_tangent) = (given(start_tangent), given(end_tangent));
    Some(FitData {
        points,
        start_tangent,
        end_tangent,
        tolerance: POINT_TOLERANCE,
        parameterization,
    })
}

/// The groups of a DXF `SPLINE` the reader takes, gathered as it gathers them: each list in
/// file order, the last of a single group winning.
#[derive(Clone, Debug, Default)]
pub(crate) struct SplineGroups {
    /// Group 71 (zero when there is none).
    pub degree: i64,
    /// Group 70.
    pub flags: i64,
    /// Groups 40.
    pub knots: Vec<f64>,
    /// Groups 41.
    pub weights: Vec<f64>,
    /// Group 42 as the reader keeps it: the value when it is at least the global knot
    /// tolerance, else that tolerance; zero when there is none.
    pub knot_tolerance: f64,
    /// Group 44 (zero when there is none).
    pub fit_tolerance: f64,
    /// Groups 10.
    pub control_points: Vec<V3>,
    /// Groups 11.
    pub fit_points: Vec<V3>,
    /// Group 12 (zero when there is none).
    pub start_tangent: V3,
    /// Group 13 (zero when there is none).
    pub end_tangent: V3,
}

impl SplineGroups {
    /// Takes a group 42 value as the reader does.
    pub(crate) fn set_knot_tolerance(&mut self, value: f64) {
        self.knot_tolerance = if GLOBAL_KNOT_TOLERANCE <= value {
            value
        } else {
            GLOBAL_KNOT_TOLERANCE
        };
    }
}

/// A spline as the reader leaves it: its curve and the fit data the curve keeps.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ReadSpline {
    pub curve: Curve,
    pub fit: Option<FitData>,
    /// The control hull shown: set only by a DWG record given by control points.
    pub hull: bool,
}

/// A tangent within the vector tolerance of zero is kept as none.
pub(crate) fn kept_tangent(t: V3) -> V3 {
    if vectors_equal(t, [0.0; 3]) {
        [0.0; 3]
    } else {
        t
    }
}

/// The spline the reader makes of a `SPLINE`'s groups, or `None` where it refuses them.
///
/// Fit points win: two or more, not just two equal ones, give the cubic through them, its
/// fit data those points (as the curve keeps them), the tangents given and the fit
/// tolerance, chord parameterized. Otherwise the spline needs control points and knots,
/// and, when rational (flag 4), one weight per control point; its knots are repaired and
/// it is built from them (flags 1 and 2 asking for a closed and a periodic curve). With
/// flags 2 and 2048 a closed curve not yet periodic is made periodic. With flag 1024 a
/// cubic is given fit data from its own points, parameterized as flags 64 (square-root
/// chord), 128 (uniform) or 256 (as flags 4096, 8192 and 16384 say: chord, square-root
/// chord, uniform; custom when none does or the curve is periodic) ask, else by chord.
/// These steps share one evaluator of the curve, as the reader's curve keeps its own.
pub(crate) fn read_spline(g: &SplineGroups) -> Option<ReadSpline> {
    if g.degree < 1 {
        return None;
    }
    if !g.fit_points.is_empty() {
        let pts = &g.fit_points;
        if pts.len() < 2 || (pts.len() == 2 && points_equal(pts[0], pts[1])) {
            return None;
        }
        let (knots, poles) =
            dxf_fit::spline_through(pts, g.start_tangent, g.end_tangent, g.fit_tolerance, CHORD)?;
        let curve = Curve {
            degree: 3,
            knots,
            knot_tolerance: GLOBAL_KNOT_TOLERANCE,
            stored: poles,
            weights: Vec::new(),
            rational: false,
            periodic: false,
        };
        let fit = FitData {
            points: dxf_fit::kept_points(pts, g.fit_tolerance),
            start_tangent: kept_tangent(g.start_tangent),
            end_tangent: kept_tangent(g.end_tangent),
            tolerance: dxf_fit::kept_tolerance(g.fit_tolerance),
            parameterization: CHORD,
        };
        return Some(ReadSpline {
            curve,
            fit: Some(fit),
            hull: false,
        });
    }
    if g.control_points.is_empty() || g.knots.is_empty() {
        return None;
    }
    let flags = g.flags;
    let rational = flags & 4 != 0;
    if rational && g.weights.len() != g.control_points.len() {
        return None;
    }
    let degree = usize::try_from(g.degree).ok()?;
    let mut knots = g.knots.clone();
    if !repair_knots(degree, &mut knots, g.knot_tolerance) {
        return None;
    }
    let mut curve = build(
        degree,
        rational,
        flags & 1 != 0,
        flags & 2 != 0,
        &g.control_points,
        &knots,
        g.knot_tolerance,
        &g.weights,
    )?;
    let mut cache: Option<EvalCache> = None;
    if flags & 0x802 == 0x802 {
        let mut ev = Evaluator::new(&curve);
        let (a, b) = ev.ends();
        if points_equal(a, b) && !curve.periodic {
            make_periodic(&mut curve);
        } else {
            cache = Some(ev.into_cache());
        }
    }
    let mut fit = None;
    if flags & 0x400 != 0 {
        let hint = if flags & 0x40 != 0 {
            SQRT_CHORD
        } else if flags & 0x80 != 0 {
            UNIFORM
        } else if flags & 0x100 != 0 {
            if curve.periodic {
                CUSTOM
            } else if flags & 0x1000 != 0 {
                CHORD
            } else if flags & 0x2000 != 0 {
                SQRT_CHORD
            } else if flags & 0x4000 != 0 {
                UNIFORM
            } else {
                CUSTOM
            }
        } else {
            CHORD
        };
        let mut ev = match cache {
            Some(c) => Evaluator::resume(&curve, c),
            None => Evaluator::new(&curve),
        };
        fit = build_fit_data(&curve, &mut ev, hint);
    }
    Some(ReadSpline {
        curve,
        fit,
        hull: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::dxf_nurbs::make_non_periodic;

    /// Splines the reference reader built, or refused, from control points, recorded by
    /// calling its own routines: each `I` line the groups (degree, flags, knot tolerance,
    /// knots, control points, weights), each `O` line what it made of them.
    const VECTORS: &str = include_str!("dxf_spline_vectors.txt");

    fn bits(t: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(t, 16).expect("hex"))
    }

    fn hex(x: f64) -> String {
        format!("{:016x}", x.to_bits())
    }

    /// The tokens after `label` in `line`, up to the next label.
    fn field<'a>(line: &'a str, label: &str) -> Option<Vec<&'a str>> {
        let mut it = line.split(' ');
        it.by_ref().find(|t| *t == label)?;
        Some(
            it.take_while(|t| t.len() == 16 || t.len() <= 2 && t.parse::<u8>().is_ok())
                .collect(),
        )
    }

    fn groups(line: &str) -> SplineGroups {
        let t: Vec<&str> = line.split_whitespace().collect();
        let mut q = 1;
        let mut next = || {
            let v = t[q];
            q += 1;
            v
        };
        let degree = next().parse().unwrap();
        let flags = next().parse().unwrap();
        let knot_tolerance = bits(next());
        let mut list = |label: &str, width: usize| {
            assert_eq!(next(), label);
            let n: usize = next().parse().unwrap();
            (0..n * width).map(|_| bits(next())).collect::<Vec<f64>>()
        };
        let knots = list("K", 1);
        let points = list("P", 3);
        let weights = list("W", 1);
        SplineGroups {
            degree,
            flags,
            knots,
            weights,
            knot_tolerance,
            control_points: points.chunks(3).map(|c| [c[0], c[1], c[2]]).collect(),
            ..SplineGroups::default()
        }
    }

    fn hexes(values: impl IntoIterator<Item = f64>) -> Vec<String> {
        values.into_iter().map(hex).collect()
    }

    #[test]
    fn matches_recorded_reads_and_writes() {
        let lines: Vec<&str> = VECTORS.lines().collect();
        assert_eq!(lines.len() % 2, 0);
        let mut built = 0;
        for (n, pair) in lines.chunks(2).enumerate() {
            let g = groups(pair[0]);
            let want = pair[1];
            let weights_given = g.flags & 4 == 0 || g.weights.len() == g.control_points.len();
            let reader_built = want.contains(" OK") && weights_given;
            let read = read_spline(&g);
            assert_eq!(read.is_some(), reader_built, "built or refused, case {n}");
            let Some(read) = read else { continue };
            built += 1;
            let curve = &read.curve;
            let per = field(want, "per").unwrap();
            assert_eq!(per[0] == "1", curve.periodic, "periodic, case {n}");
            if curve.periodic {
                let ev = Evaluator::new(curve);
                assert_eq!(
                    hex(ev.end_param() - ev.start_param()),
                    per[1],
                    "period, case {n}"
                );
            }
            let out = spline_out(curve, read.fit.as_ref(), false);
            let dd = field(want, "DD").unwrap();
            assert_eq!(out.degree.to_string(), dd[0], "degree, case {n}");
            assert_eq!(out.weights.is_empty(), dd[1] == "0", "rational, case {n}");
            assert_eq!(
                hex(out.knot_tolerance),
                field(want, "kt").unwrap()[0],
                "case {n}"
            );
            let k = field(want, "K").unwrap();
            assert_eq!(hexes(out.knots.iter().copied()), k[1..], "knots, case {n}");
            let p = field(want, "P").unwrap();
            let points = out.control_points.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(points), p[1..], "control points, case {n}");
            let w = want
                .split(" kt ")
                .nth(1)
                .and_then(|s| field(s, "W"))
                .unwrap();
            assert_eq!(
                hexes(out.weights.iter().copied()),
                w[1..],
                "weights, case {n}"
            );
            let closed = field(want, "cl").unwrap()[0] == "1";
            let smooth = field(want, "de").is_some_and(|d| d[0] == "1");
            assert_eq!(out.flags & 1 != 0, closed, "closed, case {n}");
            assert_eq!(
                out.flags & 2 != 0,
                curve.periodic || smooth,
                "flag 2, case {n}"
            );
            let pl = field(want, "PL").unwrap();
            let normal = out.normal.map(hexes);
            match pl[0] {
                "0" => assert_eq!(normal, None, "planarity, case {n}"),
                kind => {
                    assert_eq!(normal.unwrap_or_default(), pl[1..], "normal, case {n}");
                    assert_eq!(out.flags & 16 != 0, kind == "2", "linear, case {n}");
                }
            }
            assert_eq!(out.flags & 8 != 0, pl[0] != "0", "planar, case {n}");
            let fd = field(want, "FD").unwrap();
            match (&read.fit, fd[0]) {
                (None, "0") => {}
                (Some(f), "1") => {
                    let rest = want.split(" FD 1 ").nth(1).unwrap();
                    assert_eq!(
                        f.parameterization.to_string(),
                        field(rest, "kp").unwrap()[0]
                    );
                    assert_eq!(hex(f.tolerance), field(rest, "tol").unwrap()[0], "case {n}");
                    assert_eq!(
                        hexes(f.start_tangent),
                        field(rest, "t0").unwrap(),
                        "case {n}"
                    );
                    assert_eq!(hexes(f.end_tangent), field(rest, "t1").unwrap(), "case {n}");
                    let fp = field(rest, "F").unwrap();
                    let pts = f.points.iter().flat_map(|p| p.iter().copied());
                    assert_eq!(hexes(pts), fp[1..], "fit points, case {n}");
                }
                (fit, _) => panic!("fit data {fit:?} against {fd:?}, case {n}"),
            }
        }
        assert!(built > 300, "{built} built");
    }

    /// A periodic quadratic of one control point, written as the reader recorded it: the
    /// point repeated three times over the clamped domain.
    #[test]
    fn writes_a_periodic_curve_of_one_control_point() {
        let a = bits("4001c552cd2db388");
        let b = bits("400463d8c5b82dd9");
        let point = [bits("400b4fdf3b645a1d"), bits("bff9ced916872b02"), 0.0];
        let g = SplineGroups {
            degree: 2,
            flags: 2058,
            knots: vec![a, b],
            knot_tolerance: bits("3ddb7cdfd9d7bdbb"),
            control_points: vec![point],
            ..SplineGroups::default()
        };
        let read = read_spline(&g).expect("the reader builds it");
        assert!(read.curve.periodic);
        let out = spline_out(&read.curve, None, false);
        assert_eq!(out.knots, [a, a, a, b, b, b]);
        assert_eq!(out.control_points, [point; 3]);
    }

    /// Splines the reference library built through fit points, recorded by calling it:
    /// each `I` line the points, start and end tangents and fit tolerance, each `O` line
    /// the curve and the fit data it kept.
    const FIT_VECTORS: &str = include_str!("dxf_spline_fit_vectors.txt");

    #[test]
    fn matches_recorded_fit_point_reads() {
        let lines: Vec<&str> = FIT_VECTORS.lines().collect();
        let mut built = 0;
        for (n, pair) in lines.chunks(2).enumerate() {
            let t: Vec<&str> = pair[0].split_whitespace().collect();
            let count: usize = t[1].parse().unwrap();
            let v = |i: usize| [bits(t[i]), bits(t[i + 1]), bits(t[i + 2])];
            let points: Vec<V3> = (0..count).map(|i| v(2 + 3 * i)).collect();
            let at = 2 + 3 * count;
            assert_eq!((t[at], t[at + 4], t[at + 8]), ("S", "E", "T"));
            let g = SplineGroups {
                degree: 3,
                fit_points: points.clone(),
                start_tangent: v(at + 1),
                end_tangent: v(at + 5),
                fit_tolerance: bits(t[at + 9]),
                ..SplineGroups::default()
            };
            let read = read_spline(&g);
            // The library builds through two points the reader takes for one; the reader
            // refuses them first.
            if count == 2 && points_equal(points[0], points[1]) {
                assert!(read.is_none(), "case {n}");
                continue;
            }
            let read = read.unwrap_or_else(|| panic!("case {n} refused"));
            built += 1;
            let want = pair[1];
            let k = field(want, "K").unwrap();
            assert_eq!(
                hexes(read.curve.knots.iter().copied()),
                k[1..],
                "knots, case {n}"
            );
            let p = field(want, "P").unwrap();
            let poles = read.curve.stored.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(poles), p[1..], "control points, case {n}");
            let f = read.fit.expect("fit data");
            let rest = want.split(" FD 1 ").nth(1).unwrap();
            assert_eq!(
                f.parameterization.to_string(),
                field(rest, "kp").unwrap()[0]
            );
            assert_eq!(hex(f.tolerance), field(rest, "tol").unwrap()[0], "case {n}");
            assert_eq!(
                hexes(f.start_tangent),
                field(rest, "t0").unwrap(),
                "case {n}"
            );
            assert_eq!(hexes(f.end_tangent), field(rest, "t1").unwrap(), "case {n}");
            let fp = field(rest, "F").unwrap();
            let kept = f.points.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(kept), fp[1..], "fit points, case {n}");
        }
        assert!(built > 100, "{built} built");
    }

    /// Curves the reference DWG writer was given, recorded with its own routines: each
    /// line a curve as read (`d` degree, `p` periodic, `r` rational, `t` knot tolerance, `K`
    /// knots, `P` stored points, `W` weights), then `E` its start and end parameters and the
    /// points there, `C` whether it is closed, and `L` the closed and periodic flags of the
    /// curve written before release 2013 and, when it is closed and not periodic, whether its
    /// end derivatives agree (`-` when not tested).
    const CLOSURE_VECTORS: &str = include_str!("dwg_closure_vectors.txt");

    #[test]
    fn the_dwg_writer_finds_closure_as_the_reference_does() {
        let mut n = 0;
        for line in CLOSURE_VECTORS.lines() {
            let t: Vec<&str> = line.split(' ').collect();
            let at = |label: &str| t.iter().position(|x| *x == label).expect(label) + 1;
            let count = |label: &str| t[at(label)].parse::<usize>().expect("count");
            let reals = |label: &str| -> Vec<f64> {
                let i = at(label) + 1;
                t[i..i + count(label)].iter().map(|x| bits(x)).collect()
            };
            let stored: Vec<f64> = {
                let i = at("P") + 1;
                t[i..i + 3 * count("P")].iter().map(|x| bits(x)).collect()
            };
            let curve = Curve {
                degree: t[at("d")].parse().expect("degree"),
                knots: reals("K"),
                knot_tolerance: bits(t[at("t")]),
                stored: stored.chunks(3).map(|c| [c[0], c[1], c[2]]).collect(),
                weights: reals("W"),
                rational: t[at("r")] == "1",
                periodic: t[at("p")] == "1",
            };
            let e = at("E");
            let mut ev = Evaluator::new(&curve);
            let (u0, u1) = (ev.start_param(), ev.end_param());
            let a = ev.position(u0);
            let b = ev.position(u1);
            let got: Vec<String> = [u0, u1].into_iter().chain(a).chain(b).map(hex).collect();
            assert_eq!(got, t[e..e + 8], "{}: ends", t[0]);
            assert_eq!(
                written_closure(&curve).0,
                t[at("C")] == "1",
                "{}: closed",
                t[0]
            );
            let written = if curve.periodic {
                make_non_periodic(&curve)
            } else {
                curve.clone()
            };
            let l = at("L");
            let (closed, smooth) = written_closure(&written);
            assert_eq!(closed, t[l] == "1", "{}: closed when written", t[0]);
            assert_eq!(written.periodic, t[l + 1] == "1", "{}: periodic", t[0]);
            if t[l + 2] != "-" {
                assert_eq!(smooth, t[l + 2] == "1", "{}: end derivatives", t[0]);
            }
            n += 1;
        }
        assert_eq!(n, 556);
    }
}

//! A DWG `SPLINE` record's own data, read and built as the reference reader does.
//!
//! **Layouts.** From release 2013 the record opens with a scenario, a flag word (fit data
//! kept 1, control hull shown 2, periodic 4, written by fit points 8) and the fit points'
//! parameterization. Before release 2013 it opens with the scenario alone: 1 for control
//! points, 2 for fit points, anything else refused. The fit-point layout holds a degree, the
//! fit tolerance, the start and end tangents and the fit points; the control-point layout a
//! degree, rational, closed and periodic bits, the knot and control-point tolerances, the
//! knot and control-point counts, whether weights follow, the knots, and each control point
//! followed by its weight. A negative count refuses the record.
//!
//! **Fit points.** The spline becomes the cubic through them (whatever degree the record
//! gives), parameterized as the record says (by chord before release 2013), its fit data
//! keeping the parameterization as given. A periodic one from release 2013 is closed first.
//!
//! **Control points.** Knots, coordinates and weights that are zero, subnormal, infinite,
//! not numbers or larger in size than 1e100 are read as zero. The knot tolerance is at least
//! the global knot tolerance; when the knots are clamped (degree + 1 equal knots at each
//! end, strictly increasing between) it is at most a tenth of the shortest span, and when
//! not, a tolerance as large as the whole domain becomes a tenth of it. Fewer than two
//! knots refuse the record; the knots are repaired and the curve built as a DXF reader
//! builds it. Before release 2013 the curve's periodic and fit-data settings come from the
//! extended data of the applications `ACAD_SPLINE_DATA` (key 100: no fit data when 1; key
//! 102: parameterization) and `ACAD_SPLINE_DATA2` (key 103: periodic when 1; key 104:
//! parameterization, used when the first gives none); each key is followed by its value.
//! A closed curve marked periodic is made periodic; one with fit data gets them from its
//! own points.

use crate::formats::dxf_fit;
use crate::formats::dxf_nurbs::{
    Curve, EvalCache, Evaluator, GLOBAL_KNOT_TOLERANCE, POINT_TOLERANCE, build, make_periodic,
    points_equal, repair_knots,
};
use crate::formats::dxf_spline::{
    CHORD, FitData, ReadSpline, SQRT_CHORD, build_fit_data, kept_tangent,
};
use crate::formats::periodic_fit::{self, Spacing};

type V3 = [f64; 3];

/// The values a spline record is read from, in the file's encodings.
pub(crate) trait SplineSource {
    /// A long (32-bit) integer.
    fn int(&mut self) -> Option<i32>;
    fn bit(&mut self) -> Option<bool>;
    fn real(&mut self) -> Option<f64>;
    fn point(&mut self) -> Option<V3>;
}

/// The legacy spline settings an entity's extended data holds: for each of the two
/// applications, when the entity has data for it, the application entry and its items, each
/// read as a short where the item stores one in its first two bytes (none for strings and
/// handles).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct SplineXdata {
    /// `ACAD_SPLINE_DATA`.
    pub data: Option<Vec<Option<i16>>>,
    /// `ACAD_SPLINE_DATA2`.
    pub data2: Option<Vec<Option<i16>>>,
}

/// The values following each `key` in `items`, in order, each item taken as a key in turn.
fn after_key(items: &[Option<i16>], key: i16) -> impl Iterator<Item = Option<i16>> + '_ {
    items
        .windows(2)
        .filter(move |w| w[0] == Some(key))
        .map(|w| w[1])
}

/// The parameterization after each value following `key` that names one (chord, square-root
/// chord, uniform, custom) has replaced `initial`.
fn named(items: &[Option<i16>], key: i16, initial: i32) -> i32 {
    after_key(items, key)
        .filter_map(|v| v.map(i32::from).filter(|v| matches!(v, 0 | 1 | 2 | 15)))
        .last()
        .unwrap_or(initial)
}

/// Whether the last value following `key` is 1, `initial` when none follows.
fn set(items: &[Option<i16>], key: i16, initial: bool) -> bool {
    after_key(items, key)
        .last()
        .map_or(initial, |v| v == Some(1))
}

/// A value as the reader keeps it: zero for zero, subnormal, infinite, not-a-number and
/// any larger in size than 1e100.
fn cleaned(v: f64) -> f64 {
    if v.is_normal() && v.abs() <= 1e100 {
        v
    } else {
        0.0
    }
}

/// The shortest span of clamped knots (degree + 1 equal at each end, strictly increasing
/// between), or `None` when they are not.
fn clamped_span(degree: i32, knots: &[f64]) -> Option<f64> {
    let n = knots.len() as i64;
    let p = i64::from(degree);
    if n < p + 2 {
        return None;
    }
    let mut least = f64::MAX;
    for i in 0..n - 1 {
        let (a, b) = (knots[i as usize], knots[i as usize + 1]);
        if i < p || n - p - 1 <= i {
            if a != b {
                return None;
            }
        } else {
            if b <= a {
                return None;
            }
            least = least.min(b - a);
        }
    }
    Some(least)
}

/// The spline a DWG `SPLINE` record makes, read from `src` (from release 2013 when
/// `modern`) with the entity's extended data `xdata`, or `None` where the reader refuses it.
pub(crate) fn read(
    src: &mut impl SplineSource,
    modern: bool,
    xdata: &SplineXdata,
) -> Option<ReadSpline> {
    let mut flags = 0;
    let mut kp = 15;
    let by_fit;
    if modern {
        src.int()?;
        flags = src.int()?;
        kp = src.int()?;
        by_fit = flags & 8 != 0;
    } else {
        let scenario = src.int()?;
        if !matches!(scenario, 1 | 2) {
            return None;
        }
        by_fit = scenario == 2;
    }
    if by_fit {
        src.int()?;
        let tolerance = src.real()?;
        let start = src.point()?;
        let end = src.point()?;
        let count = usize::try_from(src.int()?).ok()?;
        let mut points = Vec::new();
        for _ in 0..count {
            points.push(src.point()?);
        }
        let kp = if modern { kp } else { CHORD };
        return if flags & 4 != 0 {
            Some(periodic_fit(&points, kp, tolerance))
        } else {
            fit(&points, start, end, kp, tolerance)
        };
    }
    let degree = src.int()?;
    let rational = src.bit()?;
    let closed = src.bit()?;
    let periodic = src.bit()?;
    let mut knot_tolerance = src.real()?;
    src.real()?;
    let nk = usize::try_from(src.int()?).ok()?;
    let nc = usize::try_from(src.int()?).ok()?;
    let weighted = src.bit()?;
    if knot_tolerance < GLOBAL_KNOT_TOLERANCE {
        knot_tolerance = GLOBAL_KNOT_TOLERANCE;
    }
    let mut knots = Vec::new();
    for _ in 0..nk {
        knots.push(cleaned(src.real()?));
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for _ in 0..nc {
        let p = src.point()?;
        points.push([cleaned(p[0]), cleaned(p[1]), cleaned(p[2])]);
        if weighted {
            weights.push(cleaned(src.real()?));
        }
    }
    if knots.len() < 2 {
        return None;
    }
    match clamped_span(degree, &knots) {
        Some(least) => {
            if least * 0.1 < knot_tolerance {
                knot_tolerance = least * 0.1;
            }
        }
        None => {
            let span = knots[knots.len() - 1] - knots[0];
            if span <= knot_tolerance {
                knot_tolerance = span * 0.1;
            }
        }
    }
    let p = usize::try_from(degree).ok().filter(|&p| p >= 1)?;
    if !repair_knots(p, &mut knots, knot_tolerance) {
        return None;
    }
    let (make_periodic_after, fit_data, kp) = if modern {
        (flags & 4 != 0, flags & 1 != 0, kp)
    } else {
        // The first list's parameterization starts from what the knot and point checks
        // leave in its place: zero.
        let (no_fit, kp1) = match &xdata.data {
            None => (true, 15),
            Some(items) => (set(items, 100, false), named(items, 102, 0)),
        };
        // The second list's parameterization starts from the first list's.
        let (periodic, kp2) = match &xdata.data2 {
            None => (false, 15),
            Some(items) => (set(items, 103, false), named(items, 104, kp1)),
        };
        (periodic, !no_fit, if kp1 != 15 { kp1 } else { kp2 })
    };
    let mut curve = build(
        p,
        rational,
        closed,
        periodic,
        &points,
        &knots,
        knot_tolerance,
        &weights,
    )?;
    let mut cache: Option<EvalCache> = None;
    if make_periodic_after {
        let mut ev = Evaluator::new(&curve);
        let (a, b) = ev.ends();
        if points_equal(a, b) && !curve.periodic {
            make_periodic(&mut curve);
        } else {
            cache = Some(ev.into_cache());
        }
    }
    let mut fit = None;
    if fit_data {
        let mut ev = match cache {
            Some(c) => Evaluator::resume(&curve, c),
            None => Evaluator::new(&curve),
        };
        fit = build_fit_data(&curve, &mut ev, kp);
    }
    // The control hull: the flag word's 2 from release 2013, before it the first list's
    // key 101; a spline built through fit points shows none.
    let hull = if modern {
        flags & 2 != 0
    } else {
        xdata
            .data
            .as_ref()
            .is_some_and(|items| set(items, 101, false))
    };
    Some(ReadSpline { curve, fit, hull })
}

/// The cubic through fit points, its fit data keeping the parameterization given.
fn fit(points: &[V3], start: V3, end: V3, kp: i32, tolerance: f64) -> Option<ReadSpline> {
    if points.len() < 2 || points.len() == 2 && points_equal(points[0], points[1]) {
        return None;
    }
    let (knots, poles) = dxf_fit::spline_through(points, start, end, tolerance, kp)?;
    Some(ReadSpline {
        curve: Curve {
            degree: 3,
            knots,
            knot_tolerance: GLOBAL_KNOT_TOLERANCE,
            stored: poles,
            weights: Vec::new(),
            rational: false,
            periodic: false,
        },
        fit: Some(FitData {
            points: dxf_fit::kept_points(points, tolerance),
            start_tangent: kept_tangent(start),
            end_tangent: kept_tangent(end),
            tolerance: dxf_fit::kept_tolerance(tolerance),
            parameterization: kp,
        }),
        hull: false,
    })
}

/// A periodic cubic through fit points parameterized as `kp` (whatever degree the record
/// gives): closed, with
/// neighbours that coincide dropped. Too few points left for a periodic curve give the open
/// chord cubic through the points as read. The reader ignores whether the spline could be
/// built: four points with two of the first three equal, and any fit that fails, leave the
/// new spline's own data.
fn periodic_fit(points: &[V3], kp: i32, tolerance: f64) -> ReadSpline {
    let close = |a: V3, b: V3| {
        let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
        (dy * dy + dx * dx) + dz * dz <= POINT_TOLERANCE * POINT_TOLERANCE
    };
    let mut loop_points = points.to_vec();
    if let (Some(&first), Some(&last)) = (loop_points.first(), loop_points.last())
        && !close(first, last)
    {
        loop_points.push(first);
    }
    let mut i = loop_points.len().saturating_sub(1);
    while i > 0 {
        if close(loop_points[i], loop_points[i - 1]) {
            loop_points.remove(i);
        }
        i -= 1;
    }
    let n = loop_points.len();
    if n < 4 || !close(loop_points[0], loop_points[n - 1]) {
        return fit(points, [0.0; 3], [0.0; 3], CHORD, tolerance).unwrap_or_else(default_spline);
    }
    if n == 4
        && (points_equal(loop_points[0], loop_points[1])
            || points_equal(loop_points[0], loop_points[2])
            || points_equal(loop_points[1], loop_points[2]))
    {
        return default_spline();
    }
    modeler_fit(&loop_points, kp).unwrap_or_else(default_spline)
}

/// The periodic cubic the solid-modeling host builds through the closed `points`, or `None`
/// when its fit fails.
fn modeler_fit(points: &[V3], kp: i32) -> Option<ReadSpline> {
    let spacing = match kp {
        CHORD => Spacing::Chord,
        SQRT_CHORD => Spacing::SquareRootChord,
        _ => Spacing::Uniform,
    };
    let p = 3;
    let (mut knots, poles) = periodic_fit::interpolate(points, p, spacing)?;
    if kp == SQRT_CHORD {
        let total = points
            .windows(2)
            .fold(0.0, |t, w| t + distance(w[1], w[0]).sqrt());
        let (start, end) = (knots[0], knots[knots.len() - 1]);
        for k in knots.iter_mut().skip(1) {
            *k = start + ((*k - start) * total) / (end - start).abs();
        }
    }
    let mut curve = build(
        p,
        false,
        false,
        true,
        &poles,
        &knots,
        GLOBAL_KNOT_TOLERANCE,
        &[],
    )?;
    make_periodic(&mut curve);
    let mut ev = Evaluator::new(&curve);
    let fit = build_fit_data(&curve, &mut ev, kp);
    Some(ReadSpline {
        curve,
        fit,
        hull: false,
    })
}

/// The spline a record keeps when the host cannot fit it: the new spline's own data, the
/// cubic from the origin to (1, 0, 0) with that line's fit data.
fn default_spline() -> ReadSpline {
    let third = f64::from_bits(0x3fd5_5555_5555_5555);
    let two_thirds = f64::from_bits(0x3fe5_5555_5555_5556);
    ReadSpline {
        curve: Curve {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            knot_tolerance: GLOBAL_KNOT_TOLERANCE,
            stored: vec![
                [0.0; 3],
                [third, 0.0, 0.0],
                [two_thirds, 0.0, 0.0],
                [1.0, 0.0, 0.0],
            ],
            weights: Vec::new(),
            rational: false,
            periodic: false,
        },
        fit: Some(FitData {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            start_tangent: [1.0, 0.0, 0.0],
            end_tangent: [1.0, 0.0, 0.0],
            tolerance: POINT_TOLERANCE,
            parameterization: CHORD,
        }),
        hull: false,
    }
}

fn distance(a: V3, b: V3) -> f64 {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    ((dy * dy + dx * dx) + dz * dz).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Spline records the reference reader read, recorded by running its own reader on
    /// them: each `R` line a record's release, extended-data items (-1 and -2 opening the
    /// two applications' entries) and values in order (`I` a long, `B` a bit, `D` a double,
    /// each as 64 hexadecimal bits), each `O` line what the reader made of it (with `HULL`,
    /// where recorded, whether the control hull is shown).
    const VECTORS: &str = include_str!("spline_vectors.txt");

    struct Values {
        values: Vec<(u8, u64)>,
        at: usize,
    }

    impl Values {
        fn next(&mut self, kind: u8) -> Option<u64> {
            let &(k, v) = self.values.get(self.at)?;
            assert_eq!(k, kind, "value {} read as the wrong kind", self.at);
            self.at += 1;
            Some(v)
        }
    }

    impl SplineSource for Values {
        fn int(&mut self) -> Option<i32> {
            self.next(b'I').map(|v| v as u32 as i32)
        }
        fn bit(&mut self) -> Option<bool> {
            self.next(b'B').map(|v| v != 0)
        }
        fn real(&mut self) -> Option<f64> {
            self.next(b'D').map(f64::from_bits)
        }
        fn point(&mut self) -> Option<V3> {
            Some([self.real()?, self.real()?, self.real()?])
        }
    }

    fn hex(x: f64) -> String {
        format!("{:016x}", x.to_bits())
    }

    /// The tokens after `label` in `line`, up to the next label.
    fn field<'a>(line: &'a str, label: &str) -> Vec<&'a str> {
        let mut it = line.split(' ');
        it.by_ref()
            .find(|t| *t == label)
            .unwrap_or_else(|| panic!("{label} in {line}"));
        it.take_while(|t| t.len() == 16 || t.parse::<i64>().is_ok())
            .collect()
    }

    /// The record on an `R` line: its release, extended data and values.
    fn record(line: &str) -> (i32, SplineXdata, Values) {
        let t: Vec<&str> = line.split(' ').collect();
        let version = t[1].parse().unwrap();
        assert_eq!(t[2], "X");
        let nx: usize = t[3].parse().unwrap();
        let mut xdata = SplineXdata::default();
        let mut which = 0;
        for x in &t[4..4 + nx] {
            match x.parse::<i16>().unwrap() {
                -1 => {
                    which = 1;
                    xdata.data.get_or_insert_with(|| vec![None]);
                }
                -2 => {
                    which = 2;
                    xdata.data2.get_or_insert_with(|| vec![None]);
                }
                v => {
                    let list = if which == 1 {
                        xdata.data.as_mut()
                    } else {
                        xdata.data2.as_mut()
                    };
                    if let Some(list) = list
                        && list.len() < 65
                    {
                        list.push(Some(v));
                    }
                }
            }
        }
        assert_eq!(t[4 + nx], "T");
        let values = t[6 + nx..]
            .iter()
            .map(|v| (v.as_bytes()[0], u64::from_str_radix(&v[1..], 16).unwrap()))
            .collect();
        (version, xdata, Values { values, at: 0 })
    }

    /// How `got` differs from what the reader made (`want`, an `O` line), empty when not.
    fn differences(got: Option<&ReadSpline>, want: &str) -> String {
        let status: i32 = field(want, "st")[0].parse().unwrap();
        let Some(r) = got else {
            return if status == 0 {
                "refused".into()
            } else {
                String::new()
            };
        };
        if status != 0 {
            return format!("built, the reader refused it ({status})");
        }
        let mut why = String::new();
        if want.contains(" HULL ") && (field(want, "HULL")[0] == "1") != r.hull {
            why += " control hull";
        }
        let cv = &r.curve;
        if field(want, "deg")[0] != cv.degree.to_string() {
            why += " degree";
        }
        let knots: Vec<String> = cv.knots.iter().map(|&x| hex(x)).collect();
        if knots[..] != field(want, "K")[1..] {
            why += " knots";
        }
        if hex(cv.knot_tolerance) != field(want, "kt")[0] {
            why += " knot tolerance";
        }
        let points: Vec<String> = (0..cv.stored.len())
            .flat_map(|i| cv.control_point(i).map(hex))
            .collect();
        if points[..] != field(want, "P")[1..] {
            why += " points";
        }
        let rational = field(want, "R");
        if (rational[0] == "1") != cv.rational() {
            why += " rational";
        } else if cv.rational() {
            let w: Vec<String> = cv.weights.iter().map(|&x| hex(x)).collect();
            if w[..] != rational[1..] {
                why += " weights";
            }
        }
        if (field(want, "per")[0] == "1") != cv.periodic {
            why += " periodic";
        }
        match (&r.fit, field(want, "FD")[0]) {
            (None, "0") => {}
            (Some(f), "1") => {
                let rest = want.split(" FD 1 ").nth(1).unwrap();
                let tangents: Vec<String> = f
                    .start_tangent
                    .iter()
                    .chain(&f.end_tangent)
                    .map(|&x| hex(x))
                    .collect();
                if tangents[..] != field(rest, "tg")[1..7] {
                    why += " tangents";
                }
                if hex(f.tolerance) != field(rest, "tl")[1] {
                    why += " fit tolerance";
                }
                if field(rest, "kp")[1] != f.parameterization.to_string() {
                    why += " parameterization";
                }
                let fit: Vec<String> = f.points.iter().flat_map(|p| p.map(hex)).collect();
                if fit[..] != field(rest, "F")[1..] {
                    why += " fit points";
                }
            }
            (fit, fd) => why += &format!(" fit data {} vs {fd}", fit.is_some()),
        }
        why
    }

    #[test]
    fn recorded_records_read_as_the_reference_reader_reads_them() {
        let lines: Vec<&str> = VECTORS.lines().collect();
        assert_eq!(lines.len() % 2, 0);
        let mut bad = Vec::new();
        for (i, pair) in lines.chunks(2).enumerate() {
            let (version, xdata, mut values) = record(pair[0]);
            let want = pair[1].strip_prefix("O ").unwrap();
            let got = read(&mut values, version >= 30, &xdata);
            let why = differences(got.as_ref(), want);
            if !why.is_empty() {
                bad.push(format!("record {i}:{why}"));
            }
        }
        assert!(lines.len() >= 1250, "{} records", lines.len() / 2);
        assert!(bad.is_empty(), "{bad:#?}");
    }
}

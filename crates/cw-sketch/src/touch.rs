//! Where two curves touch: a point they have in common with parallel directions there,
//! whatever their kinds and planes. A line counts as long as it goes on, an arc as the whole
//! circle or ellipse it is part of; a conic or spline ends where it ends.

use cw_geom::Curve3D;
use cw_math::{CurveEvaluator, Point3, Vector3};

use crate::contact::Round;
use crate::entity::CurveGeometry;

/// The largest gap (cm) and the largest sine of the angle of curves that touch.
const TOUCH_TOL: f64 = 1e-7;
/// How many places of a round curve, and of another one, are looked at first.
const ROUND_PLACES: usize = 72;
const OTHER_PLACES: usize = 160;

/// A curve to touch, with its places by parameter.
#[derive(Clone, Debug)]
pub(crate) enum Carrier {
    /// A point and the unit direction; the parameter is the distance from the point.
    Line(Point3, Vector3),
    Round(Round),
    Other(Curve3D, f64, f64),
}

impl Carrier {
    pub(crate) fn of(g: &CurveGeometry) -> Option<Self> {
        if let CurveGeometry::Line(l) = g {
            return Some(Self::Line(l.start(), l.direction().try_normalized()?));
        }
        if let Some(round) = Round::of(g) {
            return Some(Self::Round(round));
        }
        let curve = g.to_curve3d()?;
        let (low, high) = curve.parameter_extents()?;
        Some(Self::Other(curve, low, high))
    }

    /// The point and the unit direction at a parameter.
    pub(crate) fn at(&self, t: f64) -> Option<(Point3, Vector3)> {
        match self {
            Self::Line(p, d) => Some((*p + *d * t, *d)),
            Self::Round(r) => {
                let (p, d) = r.at(t);
                Some((p, d.try_normalized()?))
            }
            Self::Other(curve, low, high) => {
                let e = curve.evaluate(t.clamp(*low, *high), 1).ok()?;
                // Past an end the curve has no place: the distance to it counts.
                let d = e.d1.try_normalized()?;
                let past = t - t.clamp(*low, *high);
                Some((e.point + e.d1 * past, d))
            }
        }
    }

    /// Whether a parameter is on the curve.
    fn has(&self, t: f64) -> bool {
        match self {
            Self::Other(_, low, high) => (*low - 1e-9..=*high + 1e-9).contains(&t),
            _ => true,
        }
    }

    /// Places all over the curve; none for a line, which has no end to them.
    fn places(&self) -> Vec<f64> {
        #[allow(clippy::cast_precision_loss)]
        let spread = |low: f64, high: f64, n: usize| {
            (0..n)
                .map(|i| low + (high - low) * i as f64 / n as f64)
                .collect()
        };
        match self {
            Self::Line(..) => Vec::new(),
            Self::Round(_) => spread(0.0, std::f64::consts::TAU, ROUND_PLACES),
            Self::Other(_, low, high) => {
                let mut all: Vec<f64> = spread(*low, *high, OTHER_PLACES);
                all.push(*high);
                all
            }
        }
    }

    /// Whether the places go round.
    const fn is_closed(&self) -> bool {
        matches!(self, Self::Round(_))
    }
}

/// What keeps two curves from touching at a place of each: the gap between the places, and
/// the cross product of the unit directions there.
pub(crate) fn error_at(a: &Carrier, b: &Carrier, places: [f64; 2]) -> Option<[Vector3; 2]> {
    let ((p, d), (q, e)) = (a.at(places[0])?, b.at(places[1])?);
    Some([p - q, d.cross(e)])
}

/// Whether two curves are one: then they touch nowhere in particular.
fn is_same(a: &Carrier, b: &Carrier) -> bool {
    match (a, b) {
        (Carrier::Line(p, d), Carrier::Line(q, e)) => {
            d.cross(*e).length() <= TOUCH_TOL && (*q - *p).cross(*d).length() <= TOUCH_TOL
        }
        (Carrier::Round(a), Carrier::Round(b)) => a.is_same(b),
        _ => false,
    }
}

/// Pairs of places where the curves come nearest to touching, each settled as far as it
/// goes, the best first.
pub(crate) fn near_touches(a: &Carrier, b: &Carrier) -> Vec<[f64; 2]> {
    let mut found: Vec<([f64; 2], f64)> = Vec::new();
    for places in candidates(a, b) {
        let Some((places, error)) = settled(a, b, places) else {
            continue;
        };
        let new = found.iter().all(|(other, _)| {
            let same = |i: usize, c: &Carrier| {
                let (p, q) = (c.at(other[i]), c.at(places[i]));
                p.zip(q).is_some_and(|(p, q)| p.0.distance_to(q.0) < 1e-4)
            };
            !(same(0, a) && same(1, b))
        });
        if new {
            found.push((places, error));
        }
    }
    found.sort_by(|a, b| a.1.total_cmp(&b.1));
    found.into_iter().map(|(places, _)| places).collect()
}

/// Whether two curves touch.
pub(crate) fn touch(a: &Carrier, b: &Carrier) -> bool {
    !is_same(a, b)
        && near_touches(a, b).into_iter().any(|places| {
            a.has(places[0])
                && b.has(places[1])
                && error_at(a, b, places).is_some_and(|e| e.iter().all(|v| v.length() <= TOUCH_TOL))
        })
}

/// Pairs of places to settle from: where the directions are parallel and the gap between is
/// least, and where gap and angle together are.
fn candidates(a: &Carrier, b: &Carrier) -> Vec<[f64; 2]> {
    if matches!(a, Carrier::Line(..)) {
        if matches!(b, Carrier::Line(..)) {
            return Vec::new();
        }
        return candidates(b, a).into_iter().map(|[s, t]| [t, s]).collect();
    }
    let all = |c: &Carrier| -> Vec<(f64, Point3, Vector3)> {
        c.places()
            .into_iter()
            .filter_map(|t| c.at(t).map(|(p, d)| (t, p, d)))
            .collect()
    };
    let ours = all(a);
    let size = ours
        .iter()
        .map(|(_, p, _)| p.distance_to(ours[0].1))
        .fold(1e-3, f64::max);
    let least = |values: &[f64], closed: bool| -> Vec<usize> {
        let n = values.len();
        (0..n)
            .filter(|&i| {
                let side = |step: bool| match (step, i) {
                    (true, i) if i + 1 < n => values[i + 1],
                    (false, i) if i > 0 => values[i - 1],
                    (step, _) if closed => values[if step { 0 } else { n - 1 }],
                    _ => f64::INFINITY,
                };
                values[i] <= side(true) && values[i] <= side(false)
            })
            .collect()
    };
    if let Carrier::Line(o, d) = b {
        // The nearest place of the line to each of ours.
        let along = |p: &Point3| (*p - *o).dot(*d);
        let gap = |p: &Point3| (*p - *o).cross(*d).length();
        let turn: Vec<f64> = ours.iter().map(|(_, _, e)| e.cross(*d).length()).collect();
        let both: Vec<f64> = ours
            .iter()
            .zip(&turn)
            .map(|((_, p, _), t)| gap(p).hypot(size * t))
            .collect();
        let mut picks = least(&turn, a.is_closed());
        picks.extend(least(&both, a.is_closed()));
        return picks
            .into_iter()
            .map(|i| [ours[i].0, along(&ours[i].1)])
            .collect();
    }
    let theirs = all(b);
    let mut out = Vec::new();
    // For each place of ours, those of the other with a parallel direction; of these the
    // ones whose gap is less than at the neighbouring places.
    let parallel: Vec<Vec<usize>> = ours
        .iter()
        .map(|(_, _, d)| {
            let turn: Vec<f64> = theirs
                .iter()
                .map(|(_, _, e)| d.cross(*e).length())
                .collect();
            least(&turn, b.is_closed())
        })
        .collect();
    let gap = |i: usize, j: usize| ours[i].1.distance_to(theirs[j].1);
    let (n, m) = (ours.len(), theirs.len());
    for i in 0..n {
        for &j in &parallel[i] {
            let beside = |k: Option<usize>| {
                k.is_none_or(|k| {
                    parallel[k]
                        .iter()
                        .filter(|&&l| {
                            let d = l.abs_diff(j);
                            d.min(m - d) <= m / 12
                        })
                        .all(|&l| gap(i, j) <= gap(k, l))
                })
            };
            let next = if i + 1 < n {
                Some(i + 1)
            } else {
                a.is_closed().then_some(0)
            };
            let last = if i > 0 {
                Some(i - 1)
            } else {
                a.is_closed().then_some(n - 1)
            };
            if beside(next) && beside(last) {
                out.push([ours[i].0, theirs[j].0]);
            }
        }
    }
    let best: Vec<(usize, f64)> = ours
        .iter()
        .map(|(_, p, d)| {
            theirs
                .iter()
                .enumerate()
                .map(|(j, (_, q, e))| (j, p.distance_to(*q).hypot(size * d.cross(*e).length())))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap_or((0, f64::INFINITY))
        })
        .collect();
    let values: Vec<f64> = best.iter().map(|b| b.1).collect();
    out.extend(
        least(&values, a.is_closed())
            .into_iter()
            .map(|i| [ours[i].0, theirs[best[i].0].0]),
    );
    out
}

/// The places near `places` where the gap and the angle are least, and what is left of them.
fn settled(a: &Carrier, b: &Carrier, mut places: [f64; 2]) -> Option<([f64; 2], f64)> {
    let all = |e: [Vector3; 2]| [e[0].x, e[0].y, e[0].z, e[1].x, e[1].y, e[1].z];
    let size = |e: &[f64; 6]| e.iter().map(|v| v * v).sum::<f64>();
    let error = |places: [f64; 2]| error_at(a, b, places).map(all);
    let mut now = error(places)?;
    for _ in 0..40 {
        const STEP: f64 = 1e-6;
        let rate = |i: usize| -> Option<[f64; 6]> {
            let (mut up, mut down) = (places, places);
            up[i] += STEP;
            down[i] -= STEP;
            let (up, down) = (error(up)?, error(down)?);
            Some(std::array::from_fn(|k| (up[k] - down[k]) / (2.0 * STEP)))
        };
        let (u, v) = (rate(0)?, rate(1)?);
        let dot = |a: &[f64; 6], b: &[f64; 6]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let (uu, uv, vv) = (dot(&u, &u), dot(&u, &v), dot(&v, &v));
        let (ur, vr) = (-dot(&u, &now), -dot(&v, &now));
        // Where both move alike the shorter step is taken.
        let damp = (uu + vv) * 1e-12;
        let det = (uu + damp) * (vv + damp) - uv * uv;
        if det <= 0.0 {
            break;
        }
        let step = [
            (ur * (vv + damp) - vr * uv) / det,
            (vr * (uu + damp) - ur * uv) / det,
        ];
        let mut part = 1.0;
        let next = loop {
            let next = [places[0] + step[0] * part, places[1] + step[1] * part];
            if let Some(e) = error(next)
                && size(&e) < size(&now)
            {
                break Some((next, e));
            }
            part /= 4.0;
            if part < 1e-6 {
                break None;
            }
        };
        let Some((next, e)) = next else { break };
        let done = size(&now) - size(&e) <= 1e-30;
        (places, now) = (next, e);
        if done {
            break;
        }
    }
    Some((places, size(&now).sqrt()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::GeometricConstraint;
    use crate::entity::{CurveKind, EntityId, SketchLine};
    use crate::sketch::{PointArg, Sketch, conic_nurbs, transform_curve};
    use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D};
    use cw_math::Matrix4;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    /// A curve of every kind that passes the origin along X, away from its ends, each bent
    /// another way there.
    fn kinds() -> Vec<(CurveKind, CurveGeometry)> {
        let (x, z) = (Vector3::X, Vector3::Z);
        let pi = std::f64::consts::PI;
        let even = vec![
            p(-3., 2.),
            p(-1.5, -0.3),
            p(0., 0.4),
            p(1.5, -0.3),
            p(3., 2.),
        ];
        let knots = vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.];
        let all = vec![
            (
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(p(-2., 0.), p(3., 0.))),
            ),
            (
                CurveKind::Circle,
                CurveGeometry::Circle(Circle3D::create_proper(p(0., 1.), z, 1.).unwrap()),
            ),
            (
                CurveKind::Arc,
                CurveGeometry::Arc(
                    Arc3D::create_proper(p(0., 2.2), z, x, 2.2, 1.2 * pi, 1.9 * pi).unwrap(),
                ),
            ),
            (
                CurveKind::Ellipse,
                CurveGeometry::Ellipse(
                    Ellipse3D::create_proper(p(0., 0.8), z, x, 1.7, 0.8).unwrap(),
                ),
            ),
            (
                CurveKind::EllipticalArc,
                CurveGeometry::EllipticalArc(
                    EllipticalArc3D::create_proper(p(0., 0.6), z, x, 2.5, 0.6, 1.2 * pi, 1.9 * pi)
                        .unwrap(),
                ),
            ),
            (
                CurveKind::Conic,
                CurveGeometry::Conic {
                    nurbs: conic_nurbs(p(-1., 0.5), p(0., -0.5), p(1., 0.5), 0.5),
                    rho: 0.5,
                    control_points: vec![p(-1., 0.5), p(0., -0.5), p(1., 0.5)],
                },
            ),
            (
                CurveKind::ControlPointSpline,
                CurveGeometry::ControlPointSpline {
                    degree: 3,
                    control_points: even.clone(),
                    knots: knots.clone(),
                },
            ),
            (
                CurveKind::FittedSpline,
                CurveGeometry::FittedSpline {
                    degree: 5,
                    fit_points: vec![p(-2., 1.), p(-1., 0.3), p(0., 0.), p(1., 0.3), p(2., 1.)],
                    conditions: Vec::new(),
                    curve: None,
                },
            ),
            (
                CurveKind::FixedSpline,
                CurveGeometry::FixedSpline {
                    degree: 3,
                    control_points: even.iter().map(|q| p(q.x * 0.7, q.y * 1.3)).collect(),
                    knots,
                    weights: None,
                    fit_points: Vec::new(),
                },
            ),
        ];
        // The middle of a spline is brought to the origin: each is even about the Y axis.
        all.into_iter()
            .map(|(kind, g)| {
                let Some(Carrier::Other(c, low, high)) = Carrier::of(&g) else {
                    return (kind, g);
                };
                let middle = c.evaluate((low + high) / 2.0, 1).unwrap();
                assert!(middle.point.x.abs() < 1e-9 && middle.d1.y.abs() < 1e-9);
                let down = Matrix4::from_translation(Vector3::new(0., -middle.point.y, 0.));
                (kind, transform_curve(&g, &down).unwrap())
            })
            .collect()
    }

    fn turned(g: &CurveGeometry, degrees: f64, axis: Vector3) -> CurveGeometry {
        let m = Matrix4::rotation(degrees.to_radians(), axis, p(0., 0.));
        transform_curve(g, &m).unwrap()
    }

    /// A sketch with the two curves, both fixed, and a tangency asked of them.
    fn asked(
        a: &(CurveKind, CurveGeometry),
        b: &(CurveKind, CurveGeometry),
    ) -> (Sketch, bool, bool) {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let ids: Vec<EntityId> = [a, b]
            .map(|(kind, g)| s.push_curve(*kind, g.clone(), Vec::new()))
            .to_vec();
        for id in &ids {
            s.set_is_fixed(*id, true).unwrap();
        }
        let before = format!("{:?}", s.iter().collect::<Vec<_>>());
        let taken = s.add_tangent(Some(ids[0]), Some(ids[1])).is_ok();
        let same = format!("{:?}", s.iter().collect::<Vec<_>>()) == before;
        (s, taken, same)
    }

    #[test]
    fn every_pair_of_kinds_touches_along_one_direction_and_not_across() {
        let all = kinds();
        for (i, a) in all.iter().enumerate() {
            for b in &all[i..] {
                if a.0 == CurveKind::Line && b.0 == CurveKind::Line {
                    continue;
                }
                let name = format!("{:?} and {:?}", a.0, b.0);
                // Along X in one plane, bent the other way, in another plane, and there
                // again turned about together.
                for (tilt, about) in [(180., 0.), (35., 0.), (-110., 50.)] {
                    let other = (b.0, turned(&b.1, tilt, Vector3::X));
                    let [one, two] = [a.clone(), other]
                        .map(|(k, g)| (k, turned(&g, about, Vector3::new(1., 2., 0.5))));
                    // Either way round, once in space.
                    let orders = [(&one, &two), (&two, &one)];
                    for (one, two) in &orders[..if about == 0. { 1 } else { 2 }] {
                        let (s, taken, same) = asked(one, two);
                        assert!(taken && same, "{name}, {tilt}: {:?}", s.constraints());
                    }
                }
                // Through the same point across it, in one plane and out of it.
                for (turn, axis) in [(40., Vector3::Z), (65., Vector3::new(0., 1., 0.4))] {
                    let other = (b.0, turned(&b.1, turn, axis));
                    for (one, two) in [(a, &other), (&other, a)] {
                        let (s, taken, same) = asked(one, two);
                        assert!(!taken && same, "{name} across, {turn}");
                        assert!(s.constraints().is_empty());
                    }
                }
            }
        }
    }

    #[test]
    fn an_arc_across_an_ellipse_in_space_is_refused() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let e = s
            .add_ellipse(PointArg::Raw(p(-2., 0.)), p(0., 0.), p(-2., 1.))
            .unwrap();
        let arc = s
            .add_three_point_arc(
                PointArg::Raw(Point3::new(1., 1., -2.)),
                p(0., 0.),
                PointArg::Raw(Point3::new(1., -2., 1.)),
            )
            .unwrap();
        for id in [e, arc] {
            s.set_is_fixed(id, true).unwrap();
        }
        let (held, count) = (s.positions(), s.constraints().len());
        assert!(s.add_tangent(Some(arc), Some(e)).is_err());
        assert!(s.add_tangent(Some(e), Some(arc)).is_err());
        assert_eq!((s.positions(), s.constraints().len()), (held, count));
    }

    #[test]
    fn equal_circles_on_each_other_come_to_touch() {
        for free_first in [true, false] {
            let mut s = Sketch::new("s", Matrix4::IDENTITY);
            let [a, b] = [(); 2].map(|()| {
                s.add_circle_by_center_radius(Some(PointArg::Raw(p(0., 0.))), 2.)
                    .unwrap()
            });
            s.set_is_fixed(a, true).unwrap();
            s.add_radial_dimension(b, p(3., 3.), true).unwrap();
            let (one, two) = if free_first { (b, a) } else { (a, b) };
            s.add_tangent(Some(one), Some(two)).unwrap();
            let round = |id| match s.entity_by_id(id) {
                Some(crate::entity::SketchEntity::Curve(c)) => Round::of(&c.curve).unwrap(),
                other => panic!("{other:?}"),
            };
            assert!(round(a).centre.distance_to(p(0., 0.)) < 1e-12);
            assert!((round(b).centre.distance_to(p(0., 0.)) - 4.).abs() < 1e-7);
            assert!((round(b).extent(Vector3::X) - 2.).abs() < 1e-9);
        }
    }

    #[test]
    fn a_free_line_comes_to_touch_a_fixed_curve_of_every_kind() {
        for (kind, g) in kinds().into_iter().skip(1) {
            for held in [0, 1] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let fixed = s.push_curve(kind, g.clone(), Vec::new());
                s.set_is_fixed(fixed, true).unwrap();
                let l = s
                    .add_line_by_two_points(
                        Some(PointArg::Raw(p(-3., -0.5))),
                        Some(PointArg::Raw(p(2., -0.7))),
                    )
                    .unwrap();
                let end = match s.entity_by_id(l) {
                    Some(crate::entity::SketchEntity::Curve(c)) => c.point_refs()[held],
                    other => panic!("{other:?}"),
                };
                s.set_is_fixed(end, true).unwrap();
                let c = GeometricConstraint::Tangent {
                    first: l,
                    second: fixed,
                };
                s.add_solved_constraint(c.clone())
                    .unwrap_or_else(|e| panic!("{kind:?}, end {held}: {e:?}"));
                assert!(s.holds_now(&c), "{kind:?}");
            }
        }
    }
}

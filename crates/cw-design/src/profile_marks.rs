//! The profiles features take, kept by the curves that bound them.
//!
//! A feature names a profile by its place in the sketch's profile order, and a change to the
//! sketch can renumber the profiles. When a feature takes a profile, the curves of the
//! profile's loops are noted with the way each one runs, which tells the regions on the two
//! sides of a curve apart, and with the crossings each piece lies between, which tell the
//! regions of the same curves apart. After every change to the sketch the place is set again
//! to the profile with the same outer curves, or to the one that has most of them; between
//! equals the one that passes them in the same order and between the same crossings wins. A profile none of whose outer curves is left is a lost reference:
//! the feature fails instead of taking another region, and finds the profile again when the
//! sketch has it again.
//!
//! The notes follow from the history, so they are not stored.

use std::collections::BTreeSet;

use cw_math::CurveEvaluator;
use cw_sketch::{CurveGeometry, EntityId, ProfileCurve, Sketch};

use crate::geometry::{FeatureGeometry, PathSection, loop_shape};
use crate::sheet_metal::SheetSection;
use crate::state::{Node, State};

/// The place of a profile that is no longer in its sketch.
const LOST: usize = usize::MAX;
/// The health identifier of a feature whose profile is gone.
const LOST_PROFILE: &str = "PROFILE_REFERENCE_LOST";

/// What a profile is known by.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Mark {
    /// The pieces of the outer loop, in loop order.
    outer: Vec<Piece>,
    /// The curves of the inner loops.
    inner: BTreeSet<Side>,
}

/// A curve, and whether the loop runs along its direction.
type Side = (EntityId, bool);

/// The part of a curve between two crossings that a loop runs along.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece {
    side: Side,
    /// The crossings it lies between, as fractions of the whole curve: they stay the same
    /// while the curves move together.
    span: [f64; 2],
    /// Whether the curve closes on itself, its end being its start.
    closed: bool,
}

impl Piece {
    fn of(c: &ProfileCurve) -> Self {
        let g = c.geometry();
        let closed = matches!(g, CurveGeometry::Circle(_) | CurveGeometry::Ellipse(_));
        let (low, high) = if closed {
            (0.0, std::f64::consts::TAU)
        } else {
            g.to_curve3d()
                .and_then(|g| g.parameter_extents())
                .unwrap_or((0.0, 1.0))
        };
        let part = |t: f64| (t - low) / (high - low);
        Self {
            side: (c.sketch_entity(), c.runs_along_curve()),
            span: [part(c.start_parameter()), part(c.end_parameter())],
            closed,
        }
    }

    /// How far the crossings of two pieces of one curve are apart.
    fn apart(&self, other: &Self) -> f64 {
        let gap = |i: usize| {
            let d = (self.span[i] - other.span[i]).abs();
            if self.closed {
                let d = d.rem_euclid(1.0);
                d.min(1.0 - d)
            } else {
                d
            }
        };
        gap(0) + gap(1)
    }
}

/// A profile a feature takes.
#[derive(Clone, Debug)]
pub(crate) struct Taken {
    sketch: u64,
    mark: Mark,
}

/// The marks of a sketch's profiles, in the order features number them.
fn marks(sketch: &Sketch) -> Vec<Mark> {
    sketch
        .profiles()
        .iter()
        .filter(|p| {
            p.profile_loops()
                .iter()
                .all(|l| loop_shape(l.profile_curves().iter()).is_some())
        })
        .map(|p| {
            let mut mark = Mark {
                outer: Vec::new(),
                inner: BTreeSet::new(),
            };
            for l in p.profile_loops().iter() {
                let pieces = l.profile_curves();
                let pieces = pieces.iter().map(Piece::of);
                if l.is_outer() {
                    mark.outer.extend(pieces);
                } else {
                    mark.inner.extend(pieces.map(|p| p.side));
                }
            }
            mark
        })
        .collect()
}

/// Whether two loops pass the curves they have in common in one order, wherever each starts.
fn same_order(a: &[Piece], b: &[Piece]) -> bool {
    let shared = |own: &[Piece], other: &[Piece]| -> Vec<Side> {
        own.iter()
            .map(|p| p.side)
            .filter(|s| other.iter().any(|q| q.side == *s))
            .collect()
    };
    let (a, mut b) = (shared(a, b), shared(b, a));
    a.len() == b.len()
        && (0..a.len().max(1)).any(|_| {
            let same = a == b;
            if !b.is_empty() {
                b.rotate_left(1);
            }
            same
        })
}

/// The place of the profile `wanted` among `all`: the one with most of its curves, then the
/// one that has its inner curves, passes the curves in its order and lies between its
/// crossings.
fn place(wanted: &Mark, all: &[Mark]) -> Option<usize> {
    let sides = |m: &Mark| m.outer.iter().map(|p| p.side).collect::<BTreeSet<_>>();
    let own = sides(wanted);
    #[allow(clippy::cast_precision_loss)]
    let likeness = |m: &Mark| {
        let theirs = sides(m);
        let common = own.intersection(&theirs).count();
        let either = own.union(&theirs).count();
        let apart: f64 = wanted
            .outer
            .iter()
            .filter_map(|p| {
                let same = m.outer.iter().filter(|q| q.side == p.side);
                same.map(|q| p.apart(q)).min_by(f64::total_cmp)
            })
            .sum();
        (common > 0).then(|| {
            (
                common as f64 / either as f64,
                m.inner == wanted.inner,
                same_order(&wanted.outer, &m.outer),
                -apart,
            )
        })
    };
    let mut best: Option<(usize, (f64, bool, bool, f64))> = None;
    for (i, m) in all.iter().enumerate() {
        if let Some(l) = likeness(m) {
            let better = best.as_ref().is_none_or(|(_, b)| {
                l.0.total_cmp(&b.0)
                    .then(l.1.cmp(&b.1))
                    .then(l.2.cmp(&b.2))
                    .then(l.3.total_cmp(&b.3))
                    .is_gt()
            });
            if better {
                best = Some((i, l));
            }
        }
    }
    best.map(|(i, _)| i)
}

/// The profiles a feature's geometry names: the sketch and the place of each.
fn named(geometry: &mut FeatureGeometry) -> Vec<(u64, &mut usize)> {
    match geometry {
        FeatureGeometry::Extrude {
            sketch, profile, ..
        }
        | FeatureGeometry::Revolve {
            sketch, profile, ..
        }
        | FeatureGeometry::BaseFlange {
            sketch, profile, ..
        }
        | FeatureGeometry::Rest {
            sketch, profile, ..
        }
        | FeatureGeometry::AlongPath {
            section: PathSection::Profile(sketch, profile),
            ..
        } => vec![(*sketch, profile)],
        FeatureGeometry::Loft { sections, .. } => {
            sections.iter_mut().map(|(k, i)| (*k, i)).collect()
        }
        FeatureGeometry::LoftedFlange { sections, .. } => sections
            .iter_mut()
            .filter_map(|(k, s)| match s {
                SheetSection::Profile(i) => Some((*k, i)),
                SheetSection::Chain(_) => None,
            })
            .collect(),
        _ => Vec::new(),
    }
}

impl State {
    /// The profiles feature `entry` names now.
    fn named_profiles(&mut self, entry: u64) -> Vec<(u64, &mut usize)> {
        let mut out: Vec<(u64, &mut usize)> = self
            .feature_geometry
            .get_mut(&entry)
            .map(named)
            .unwrap_or_default();
        if let Some(p) = self.sketches.profile_inputs.get_mut(&entry) {
            out.push((p.sketch, &mut p.profile));
        }
        out
    }

    /// Notes the profiles feature `entry` takes, as its sketches are now.
    pub(crate) fn note_profiles(&mut self, entry: u64) {
        let places: Vec<(u64, usize)> = self
            .named_profiles(entry)
            .into_iter()
            .map(|(k, i)| (k, *i))
            .collect();
        let taken: Vec<Option<Taken>> = places
            .into_iter()
            .map(|(sketch, i)| {
                let g = self.sketches.sketches.get(&sketch)?;
                let mark = marks(&g.sketch).into_iter().nth(i)?;
                Some(Taken { sketch, mark })
            })
            .collect();
        if taken.iter().any(Option::is_some) {
            self.sketches.taken.insert(entry, taken);
        } else {
            self.sketches.taken.remove(&entry);
        }
    }

    /// Sets the places of the profiles taken from `sketch` after it changed. While the
    /// sketch is open the features wait for it to finish.
    pub(crate) fn follow_profiles(&mut self, sketch: u64) {
        if self.open_sketch.is_some_and(|o| o.sketch == sketch) {
            return;
        }
        let features: Vec<u64> = self
            .sketches
            .taken
            .iter()
            .filter(|(_, t)| t.iter().flatten().any(|t| t.sketch == sketch))
            .map(|(entry, _)| *entry)
            .collect();
        if features.is_empty() {
            return;
        }
        let Some(g) = self.sketches.sketches.get(&sketch) else {
            return;
        };
        let now = marks(&g.sketch);
        for entry in features {
            let Some(mut taken) = self.sketches.taken.remove(&entry) else {
                continue;
            };
            let (mut lost, mut changed) = (false, false);
            for (slot, (_, index)) in taken.iter_mut().zip(self.named_profiles(entry)) {
                if let Some(t) = slot.as_mut().filter(|t| t.sketch == sketch) {
                    let found = place(&t.mark, &now);
                    if let Some(i) = found {
                        t.mark = now[i].clone();
                    }
                    let i = found.unwrap_or(LOST);
                    changed |= *index != i;
                    *index = i;
                }
                lost |= *index == LOST;
            }
            self.sketches.taken.insert(entry, taken);
            if !changed {
                continue;
            }
            let list = self.lost_references.entry(entry).or_default();
            list.retain(|l| *l != LOST_PROFILE);
            if lost {
                list.push(LOST_PROFILE);
            }
            if list.is_empty() {
                self.lost_references.remove(&entry);
            }
            self.edited.insert(Node::Entry(entry));
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::geometry::{BodyOperation, SketchPlane};
    use crate::sketch_geometry::{SketchDimensionInput, SketchDistanceAxis, SketchPointRef};
    use crate::{Design, EntryKey, HealthState};

    /// Rectangles 1 wide at x = 0, 10 and 20, and 1, 2 and 3 high.
    fn three() -> (Design, EntryKey) {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        for (x, h) in [(0., 1.), (10., 2.), (20., 3.)] {
            d.add_sketch_two_point_rectangle(k, [x, 0.], [x + 1., h])
                .unwrap();
        }
        (d, k)
    }

    /// The profile whose lowest X is `x`.
    fn at(d: &Design, k: EntryKey, x: f64) -> usize {
        d.sketch_shapes(k)
            .unwrap()
            .profiles
            .iter()
            .position(|p| {
                let low = p
                    .outer
                    .points()
                    .iter()
                    .map(|q| q[0])
                    .fold(f64::MAX, f64::min);
                (low - x).abs() < 1e-9
            })
            .unwrap()
    }

    fn volume(d: &Design) -> f64 {
        d.solid_bodies()[0].volume(1e-7).unwrap()
    }

    #[test]
    fn an_extrude_keeps_its_profile_when_the_sketch_renumbers_them() {
        let (mut d, k) = three();
        let middle = at(&d, k, 10.);
        let extrude = d.add_extrude_simple(k, middle, "1 cm", 3).unwrap();
        assert!((volume(&d) - 2.).abs() < 1e-9);
        d.edit_sketch_entry(k).unwrap();
        d.set_sketch_curve_construction(k, 0, true).unwrap();
        d.finish_sketch().unwrap();
        assert!((volume(&d) - 2.).abs() < 1e-9);
        assert_ne!(at(&d, k, 10.), middle);
        assert_eq!(
            d.feature_profile_input(extrude).unwrap(),
            Some((k, at(&d, k, 10.), 3))
        );
        // The same from the stored history, and back again by undo.
        let again = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
        assert!((volume(&again) - 2.).abs() < 1e-9);
        for _ in 0..3 {
            d.undo().unwrap();
        }
        assert_eq!(
            d.feature_profile_input(extrude).unwrap(),
            Some((k, middle, 3))
        );
    }

    #[test]
    fn a_profile_that_goes_is_a_lost_reference_until_it_is_back() {
        let (mut d, k) = three();
        let middle = at(&d, k, 10.);
        let extrude = d.add_extrude_simple(k, middle, "1 cm", 3).unwrap();
        d.set_sketch_curve_construction(k, 4, true).unwrap();
        assert!(d.solid_bodies().is_empty());
        assert_eq!(
            d.health_state(extrude).unwrap(),
            HealthState::ErrorFeatureHealthState
        );
        d.set_sketch_curve_construction(k, 4, false).unwrap();
        assert!((volume(&d) - 2.).abs() < 1e-9);
        assert_eq!(
            d.health_state(extrude).unwrap(),
            HealthState::HealthyFeatureHealthState
        );
    }

    #[test]
    fn regions_of_the_same_curves_are_told_apart() {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [20., 0.], [21., 1.])
            .unwrap();
        d.add_sketch_circle(k, [0.; 3], 2.).unwrap();
        d.add_sketch_circle(k, [2., 0., 0.], 2.).unwrap();
        // The lens between the two circles.
        let area = 8. * std::f64::consts::PI / 3. - 2. * 3f64.sqrt();
        let lens = |d: &Design| {
            let areas: Vec<f64> = (0..d.sketch_profile_count(k).unwrap())
                .map(|i| d.sketch_profile_area(k, i).unwrap())
                .collect();
            areas
                .iter()
                .position(|a| (a - area).abs() < 1e-3)
                .unwrap_or_else(|| panic!("{areas:?}"))
        };
        let before = lens(&d);
        d.add_extrude_simple(k, before, "1 cm", 3).unwrap();
        let v = volume(&d);
        assert!((v - area).abs() < 1e-3, "{v}");
        d.set_sketch_curve_construction(k, 0, true).unwrap();
        assert!((volume(&d) - v).abs() < 1e-9);
    }

    #[test]
    fn a_lens_is_kept_when_its_circles_are_dragged_away() {
        use crate::sketch_geometry::SketchItem;
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_circle(k, [0., 10., 0.], 2.).unwrap();
        d.add_sketch_circle(k, [2., 10., 0.], 2.).unwrap();
        let lens = 8. * std::f64::consts::PI / 3. - 2. * 3f64.sqrt();
        for area in [lens, 4. * std::f64::consts::PI - lens] {
            let i = (0..3)
                .find(|i| (d.sketch_profile_area(k, *i).unwrap() - area).abs() < 1e-3)
                .unwrap();
            let f = d.add_extrude_simple(k, i, "1 cm", 3).unwrap();
            d.edit_sketch_entry(k).unwrap();
            for curve in [0, 1] {
                let centre = SketchItem::Point(SketchPointRef::Center(curve));
                let x = d.sketch_shapes(k).unwrap().curves[curve].clone();
                let crate::geometry::SketchCurve::Circle { center: c, .. } = x else {
                    panic!("a circle")
                };
                d.drag_sketch_item(k, centre, c, [c[0] + 10., c[1]])
                    .unwrap();
            }
            d.finish_sketch().unwrap();
            assert!((volume(&d) - area).abs() < 1e-3, "{}", volume(&d));
            d.delete_object(f).unwrap();
        }
    }

    #[test]
    fn the_lobes_of_a_cut_lens_are_kept_when_the_sketch_moves() {
        use crate::sketch_geometry::SketchItem;
        // The area of a lobe, and its height above the centres.
        let lobes = |d: &Design, k: EntryKey, y: f64| -> Vec<(usize, f64)> {
            let shapes = d.sketch_shapes(k).unwrap();
            shapes
                .profiles
                .iter()
                .enumerate()
                .filter_map(|(i, p)| {
                    let pts = p.outer.points();
                    let wide = pts.iter().map(|q| q[0].abs()).fold(0., f64::max);
                    let high = pts.iter().map(|q| q[1] - y).fold(f64::MIN, f64::max);
                    let low = pts.iter().map(|q| q[1] - y).fold(f64::MAX, f64::min);
                    (wide < 0.99 && (high < 0. || low > 0.)).then_some((i, high + low))
                })
                .collect()
        };
        for upper in [true, false] {
            for by in [[0., 10.], [0., -10.], [7., 3.]] {
                let mut d = Design::new_parametric();
                let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
                for (x, r) in [(-1., 2.), (1., 2.), (0., 1.2)] {
                    d.add_sketch_circle(k, [x, 10., 0.], r).unwrap();
                }
                let both = lobes(&d, k, 10.);
                assert_eq!(both.len(), 2, "{both:?}");
                let wanted = both.iter().find(|l| (l.1 > 0.) == upper).unwrap().0;
                let f = d.add_extrude_simple(k, wanted, "1 cm", 3).unwrap();
                d.edit_sketch_entry(k).unwrap();
                for (curve, x) in [(0, -1.), (1, 1.), (2, 0.)] {
                    let centre = SketchItem::Point(SketchPointRef::Center(curve));
                    d.drag_sketch_item(k, centre, [x, 10.], [x + by[0], 10. + by[1]])
                        .unwrap();
                }
                d.finish_sketch().unwrap();
                let (_, now, _) = d.feature_profile_input(f).unwrap().unwrap();
                let shape = &d.sketch_shapes(k).unwrap().profiles[now];
                let ys = shape.outer.points();
                let mean = ys.iter().map(|q| q[1]).sum::<f64>() / ys.len() as f64;
                let above = mean > 10. + by[1];
                assert_eq!(above, upper, "moved {by:?}");
                assert!(
                    ys.iter().all(|q| (q[0] - by[0]).abs() < 0.99),
                    "moved {by:?}: {:?} {ys:?}",
                    d.sketch_shapes(k).unwrap().curves
                );
            }
        }
    }

    #[test]
    fn every_feature_of_a_profile_keeps_it() {
        let (mut d, k) = three();
        let middle = at(&d, k, 10.);
        let axis = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(axis, [9., 0., 0.], [9., 5., 0.]).unwrap();
        let line = crate::RevolveAxisInput::Line(axis, 0);
        d.add_revolve_about(k, middle, line, "90 deg", None, BodyOperation::NewBody)
            .unwrap();
        let top = d
            .add_sketch_on_frame(
                None,
                SketchPlane {
                    origin: [0., 0., 4.],
                    ..SketchPlane::XY
                },
            )
            .unwrap();
        d.add_sketch_two_point_rectangle(top, [10., 0.], [11., 2.])
            .unwrap();
        d.add_loft(&[(k, middle), (top, 0)], BodyOperation::NewBody)
            .unwrap();
        let rail = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
        d.add_sketch_line(rail, [10.5, 0., 0.], [10.5, -3., 0.])
            .unwrap();
        d.add_sweep(
            (k, middle),
            &[(rail, 0)],
            "0 deg",
            "0 deg",
            BodyOperation::NewBody,
        )
        .unwrap();
        let sizes = |d: &Design| {
            d.solid_bodies()
                .iter()
                .map(|b| b.volume(1e-7).unwrap())
                .collect::<Vec<_>>()
        };
        let before = sizes(&d);
        assert_eq!(before.len(), 3);
        d.edit_sketch_entry(k).unwrap();
        d.set_sketch_curve_construction(k, 0, true).unwrap();
        d.finish_sketch().unwrap();
        let after = sizes(&d);
        assert_eq!(after.len(), 3);
        assert!(before.iter().zip(&after).all(|(a, b)| (a - b).abs() < 1e-9));
        // A sheet keeps its region too.
        let (mut d, k) = three();
        let middle = at(&d, k, 10.);
        d.add_base_flange(
            k,
            middle,
            "1 mm",
            "1 mm",
            crate::sheet_metal::SheetSide::Positive,
        )
        .unwrap();
        let before = volume(&d);
        d.set_sketch_curve_construction(k, 0, true).unwrap();
        assert!((volume(&d) - before).abs() < 1e-9);
    }

    #[test]
    fn a_driven_size_does_not_change_the_profile_taken() {
        let (mut d, k) = three();
        let middle = at(&d, k, 10.);
        d.add_extrude_simple(k, middle, "1 cm", 3).unwrap();
        let width = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Distance {
                    points: [SketchPointRef::Start(4), SketchPointRef::End(4)],
                    axis: SketchDistanceAxis::Aligned,
                    text: [10.5, -1., 0.],
                },
                "",
            )
            .unwrap();
        d.set_parameter_expression(width, "15 mm").unwrap();
        assert!(volume(&d) > 2.2);
    }
}

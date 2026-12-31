//! The nest shape of a sketch: one of its closed profiles, as it is cut.
//!
//! The sketch's profiles are the regions its curves bound. The one nested is the one with the
//! most loops, and among those the one with the largest area. Its holes are cut first, then its
//! outer loop; every loop runs backwards, so the outer loop runs clockwise and a hole the other
//! way. Coordinates are the sketch's own, in millimetres. A line no longer than a micrometre is
//! left out, and an arc whose ends are closer than [`TINY_ARC`] in both directions becomes the
//! line between them.

use super::model::NestSegment;
use super::nest_shape::{NestShape, Piece, ShapeFrame, project_edge};
use cw_design::Design;
use cw_design::sketch_geometry::{ProfileBoundary, ProfileBoundaryLoop};
use cw_design::types::EntryKey;

/// The square of the longest line (mm²) that is left out.
const TINY_LINE_SQUARED: f64 = 1e-6;
/// An arc whose ends are closer than this (mm) in both x and y is written as a line.
const TINY_ARC: f64 = 0.03;

/// The profile of `profiles` that is nested: the most loops, then the largest area, then the
/// first.
fn nested_profile(profiles: &[ProfileBoundary]) -> Option<&ProfileBoundary> {
    let mut best = profiles.first()?;
    for p in &profiles[1..] {
        if p.loops.len() > best.loops.len()
            || (p.loops.len() == best.loops.len() && p.area > best.area)
        {
            best = p;
        }
    }
    Some(best)
}

/// A piece run the other way.
fn reversed(piece: Piece) -> Piece {
    match piece {
        Piece::Polyline(mut p) => {
            p.reverse();
            Piece::Polyline(p)
        }
        Piece::Spline(mut p) => {
            p.reverse();
            Piece::Spline(p)
        }
        Piece::Arc {
            start,
            end,
            center,
            radius,
            clockwise,
            mut samples,
        } => {
            samples.reverse();
            Piece::Arc {
                start: end,
                end: start,
                center,
                radius,
                clockwise: !clockwise,
                samples,
            }
        }
    }
}

/// The loop's curves as pieces, in the order and direction the loop runs.
fn pieces(boundary: &ProfileBoundaryLoop) -> Vec<Piece> {
    boundary
        .curves
        .iter()
        .filter_map(|(curve, from, to)| {
            let piece = project_edge(&ShapeFrame::SKETCH, curve, from.min(*to), from.max(*to))?;
            Some(if from <= to { piece } else { reversed(piece) })
        })
        .collect()
}

fn mm((x, y): (f64, f64)) -> (f64, f64) {
    (x * 10.0, y * 10.0)
}

fn line(start: (f64, f64), end: (f64, f64)) -> Option<NestSegment> {
    let (dx, dy) = (end.0 - start.0, end.1 - start.1);
    (dx * dx + dy * dy > TINY_LINE_SQUARED).then_some(NestSegment::Line {
        start,
        end,
        layer: 1,
        pen: 1,
    })
}

/// The segments a piece is cut along (mm); `outer` is the direction of a whole circle.
fn segments(piece: Piece, outer: bool) -> Vec<NestSegment> {
    match piece {
        Piece::Polyline(p) => p
            .windows(2)
            .filter_map(|w| line(mm(w[0]), mm(w[1])))
            .collect(),
        Piece::Spline(p) => vec![NestSegment::Spline {
            start: mm(p[0]),
            end: mm(p[p.len() - 1]),
            points: p[1..p.len() - 1].iter().map(|&q| mm(q)).collect(),
            layer: 1,
            pen: 1,
        }],
        Piece::Arc {
            start,
            end,
            center,
            radius,
            clockwise,
            ..
        } => {
            if start == end {
                // a whole circle starts beside its centre
                let at = mm((center.0 + radius, center.1));
                return vec![NestSegment::Arc {
                    start: at,
                    end: at,
                    center: mm(center),
                    clockwise: outer,
                    layer: 1,
                    pen: 1,
                }];
            }
            let (start, end) = (mm(start), mm(end));
            if (start.0 - end.0).abs() < TINY_ARC && (start.1 - end.1).abs() < TINY_ARC {
                return line(start, end).into_iter().collect();
            }
            vec![NestSegment::Arc {
                start,
                end,
                center: mm(center),
                clockwise,
                layer: 1,
                pen: 1,
            }]
        }
    }
}

/// The nest shape of a sketch; `None` when it has no closed profile.
#[must_use]
pub fn sketch_shape(design: &Design, sketch: EntryKey) -> Option<NestShape> {
    let profiles = design.sketch_profile_boundaries(sketch).ok()?;
    let profile = nested_profile(&profiles)?;
    let mut shape = NestShape::default();
    let holes = profile.loops.iter().filter(|l| !l.is_outer);
    let outer = profile.loops.iter().filter(|l| l.is_outer);
    for boundary in holes.chain(outer) {
        let pieces = pieces(boundary);
        if boundary.is_outer {
            // each piece ends where the next starts
            shape.outline = pieces
                .iter()
                .flat_map(|p| {
                    let s = p.samples();
                    &s[..s.len() - 1]
                })
                .map(|&p| mm(p))
                .collect();
        }
        shape.segments.extend(
            pieces
                .into_iter()
                .rev()
                .flat_map(|p| segments(reversed(p), boundary.is_outer)),
        );
    }
    (!shape.outline.is_empty()).then_some(shape)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::geometry::SketchPlane;

    fn design() -> (Design, EntryKey) {
        let mut d = Design::new_parametric();
        // the plane's place in the model does not matter: coordinates are the sketch's
        let k = d.add_sketch_on_frame(None, SketchPlane::YZ).unwrap();
        (d, k)
    }

    /// Twice the signed area enclosed by a loop's segments, arcs by their chords.
    fn turn(segments: &[NestSegment]) -> f64 {
        segments
            .iter()
            .map(|s| match s {
                NestSegment::Line { start, end, .. }
                | NestSegment::Arc { start, end, .. }
                | NestSegment::Spline { start, end, .. } => start.0 * end.1 - end.0 * start.1,
            })
            .sum()
    }

    #[test]
    fn a_rectangle_with_a_hole_is_cut_hole_first_and_clockwise_outside() {
        let (mut d, k) = design();
        d.add_sketch_two_point_rectangle(k, [1., 1.], [5., 4.])
            .unwrap();
        d.add_sketch_circle(k, [3., 2., 0.], 0.5).unwrap();
        // a separate, larger region with no hole is not the one nested
        d.add_sketch_two_point_rectangle(k, [10., 0.], [30., 20.])
            .unwrap();
        let shape = sketch_shape(&d, k).unwrap();
        assert_eq!(shape.segments.len(), 5);
        assert_eq!(
            shape.segments[0],
            NestSegment::Arc {
                start: (35., 20.),
                end: (35., 20.),
                center: (30., 20.),
                clockwise: false,
                layer: 1,
                pen: 1,
            }
        );
        let outer = &shape.segments[1..];
        assert!(outer.iter().all(|s| matches!(s, NestSegment::Line { .. })));
        // a closed run, clockwise around 40 × 30 mm
        for (a, b) in outer.iter().zip(outer.iter().cycle().skip(1)) {
            let (NestSegment::Line { end, .. }, NestSegment::Line { start, .. }) = (a, b) else {
                unreachable!()
            };
            assert!((end.0 - start.0).hypot(end.1 - start.1) < 1e-9);
        }
        assert!((turn(outer) + 2. * 40. * 30.).abs() < 1e-6);
        assert_eq!(shape.outline.len(), 4);
        for x in [10., 50.] {
            assert!(shape.outline.iter().any(|p| (p.0 - x).abs() < 1e-9));
        }
    }

    #[test]
    fn the_larger_of_profiles_with_as_many_loops_is_nested() {
        let (mut d, k) = design();
        d.add_sketch_circle(k, [0., 0., 0.], 1.).unwrap();
        d.add_sketch_circle(k, [10., 0., 0.], 2.).unwrap();
        d.add_sketch_circle(k, [20., 0., 0.], 1.5).unwrap();
        let shape = sketch_shape(&d, k).unwrap();
        assert_eq!(
            shape.segments,
            [NestSegment::Arc {
                start: (120., 0.),
                end: (120., 0.),
                center: (100., 0.),
                clockwise: true,
                layer: 1,
                pen: 1,
            }]
        );
        let (x0, x1) = shape
            .outline
            .iter()
            .fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.0), b.max(p.0)));
        assert!((x0 - 80.).abs() < 1e-9 && (x1 - 120.).abs() < 1e-9);
    }

    #[test]
    fn an_arc_keeps_its_centre_and_a_sketch_without_a_region_has_no_shape() {
        let (mut d, k) = design();
        d.add_sketch_line(k, [0., 0., 0.], [2., 0., 0.]).unwrap();
        assert!(sketch_shape(&d, k).is_none());
        let half = Piece::Arc {
            start: (1., 0.),
            end: (-1., 0.),
            center: (0., 0.),
            radius: 1.,
            clockwise: false,
            samples: vec![(1., 0.), (0., 1.), (-1., 0.)],
        };
        assert_eq!(
            segments(reversed(half), true),
            [NestSegment::Arc {
                start: (-10., 0.),
                end: (10., 0.),
                center: (0., 0.),
                clockwise: true,
                layer: 1,
                pen: 1,
            }]
        );
        // an arc with its ends together is a line, or nothing
        let tiny = |x: f64| Piece::Arc {
            start: (0., 0.),
            end: (x, 0.),
            center: (0., 1.),
            radius: 1.,
            clockwise: false,
            samples: vec![(0., 0.), (x, 0.)],
        };
        assert!(matches!(
            segments(tiny(0.002), true)[..],
            [NestSegment::Line { .. }]
        ));
        assert!(segments(tiny(0.00005), true).is_empty());
    }

    #[test]
    fn curves_of_a_loop_join_up_when_the_loop_runs_against_one() {
        // half an ellipse run against its curve, closed by a line
        let ellipse = cw_geom::Ellipse3D::create(
            cw_math::Point3::ORIGIN,
            cw_math::Vector3::Z,
            cw_math::Vector3::X,
            2.,
            1.,
        )
        .unwrap();
        let chord = cw_geom::Line3D::create_proper(
            cw_math::Point3::new(2., 0., 0.),
            cw_math::Point3::new(-2., 0., 0.),
        )
        .unwrap();
        let boundary = ProfileBoundaryLoop {
            is_outer: true,
            curves: vec![
                (cw_geom::Curve3D::Ellipse(ellipse), std::f64::consts::PI, 0.),
                (cw_geom::Curve3D::Line(chord), 0., 1.),
            ],
        };
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
        let pieces = pieces(&boundary);
        let ends = |p: &Piece| (p.samples()[0], p.samples()[p.samples().len() - 1]);
        assert!(near(ends(&pieces[0]).0, (-2., 0.)) && near(ends(&pieces[0]).1, (2., 0.)));
        assert!(near(ends(&pieces[1]).0, (2., 0.)) && near(ends(&pieces[1]).1, (-2., 0.)));
        let cut = segments(reversed(pieces[0].clone()), true);
        let [
            NestSegment::Spline {
                start, end, points, ..
            },
        ] = cut.as_slice()
        else {
            panic!("an ellipse is cut as a spline");
        };
        assert!(near(*start, (20., 0.)) && near(*end, (-20., 0.)));
        // every sample lies on the ellipse
        for p in points {
            assert!(((p.0 / 20.).powi(2) + (p.1 / 10.).powi(2) - 1.).abs() < 1e-9);
        }
    }
}

//! The dimension engine's aligned step: the true length of every slanted straight edge of
//! a loop, carried past a quarter arc that runs on from either end.

use std::collections::BTreeSet;

use cw_math::{Point2, Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, FungibleConstraint, LinearDimension, LinearDirection, PointRef,
};
use crate::ade_engine::EngineViewData;
use crate::ade_linear::curve_end_point;

/// The aligned step's footprint bit.
pub const ALIGNED_FOOTPRINT: u64 = 0x80_0000_0000;

/// The aligned step's default priority.
pub const ALIGNED_PRIORITY: i64 = 100;

/// The tolerance the engine's general geometry tests use.
const GLOBAL: Tolerance = Tolerance {
    equal_point: 1e-10,
    equal_vector: 1e-12,
};

/// The tolerance an edge is horizontal or vertical within.
const AXIS: Tolerance = Tolerance {
    equal_point: 1e-8,
    equal_vector: 1e-8,
};

/// What the aligned step is set to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlignedSettings {
    /// The priority of its dimensions.
    pub priority: i64,
    /// What an offset twin's priority adds to the dimension's.
    pub offset_priority: i64,
}

impl Default for AlignedSettings {
    fn default() -> AlignedSettings {
        AlignedSettings {
            priority: ALIGNED_PRIORITY,
            offset_priority: 100,
        }
    }
}

fn position(view: &EngineViewData, p: usize) -> [f64; 3] {
    view.view.points[p].position
}

fn same_point(a: [f64; 3], b: [f64; 3]) -> bool {
    Vector3::new(a[0] - b[0], a[1] - b[1], a[2] - b[2]).length() <= GLOBAL.equal_point
}

/// The point one end of the dimension on `line` goes to. From the start (`from_end` false):
/// the far end of the first quarter arc of `curves` that has an end at the line's start, or
/// else the line's end; from the end, the same with the ends swapped.
fn dimension_end(
    view: &EngineViewData,
    curves: &BTreeSet<usize>,
    line: usize,
    from_end: bool,
) -> Option<usize> {
    let (here, there) = if from_end {
        (PointRole::End, PointRole::Start)
    } else {
        (PointRole::Start, PointRole::End)
    };
    let at = position(view, curve_end_point(view, line, here)?);
    for &c in curves {
        if c == line || !matches!(view.view.curves[c].shape, CurveShape::CircArc { .. }) {
            continue;
        }
        let (Some(s), Some(e)) = (
            curve_end_point(view, c, PointRole::Start),
            curve_end_point(view, c, PointRole::End),
        ) else {
            continue;
        };
        let (sp, ep) = (position(view, s), position(view, e));
        if !same_point(at, sp) && !same_point(at, ep) {
            continue;
        }
        let curve = &view.view.curves[c];
        let (Some(t), Some(u)) = (
            curve.tangent_on(Point2::new(sp[0], sp[1])),
            curve.tangent_on(Point2::new(ep[0], ep[1])),
        ) else {
            continue;
        };
        if Vector3::new(t.x, t.y, 0.0).is_perpendicular_to_with(Vector3::new(u.x, u.y, 0.0), GLOBAL)
        {
            return Some(if same_point(at, sp) { e } else { s });
        }
    }
    curve_end_point(view, line, there)
}

/// Run the aligned step on every view until the recipe is full: in every loop, each
/// slanted straight edge met at the loop's dimension points gets an aligned dimension, each
/// as its own group.
pub fn run_aligned_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    settings: AlignedSettings,
) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let view = &views[v];
        let Some(loops) = &view.loops else {
            continue;
        };
        if loops.loops.is_empty() {
            continue;
        }
        for group in &loops.same_loops {
            for &li in group {
                let Some(lp) = loops.loops.get(li) else {
                    continue;
                };
                let curves: BTreeSet<usize> = lp
                    .points
                    .iter()
                    .flat_map(|&d| {
                        view.dims[d]
                            .points
                            .iter()
                            .map(|&p| view.view.points[p].curve)
                    })
                    .collect();
                for &c in &curves {
                    let CurveShape::Line { start, end } = view.view.curves[c].shape else {
                        continue;
                    };
                    let d = Vector3::new(end.x - start.x, end.y - start.y, 0.0);
                    if d.is_parallel_to_with(Vector3::X, AXIS)
                        || d.is_parallel_to_with(Vector3::Y, AXIS)
                    {
                        continue;
                    }
                    let from = dimension_end(view, &curves, c, false);
                    let to = dimension_end(view, &curves, c, true);
                    let dim_of = |p: Option<usize>| {
                        p.and_then(|p| view.dims.iter().find(|d| d.points.contains(&p)))
                    };
                    let (Some(a), Some(b)) = (dim_of(from), dim_of(to)) else {
                        continue;
                    };
                    let mut fc = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
                        start: PointRef {
                            view: v,
                            point: a.points[0],
                        },
                        end: PointRef {
                            view: v,
                            point: b.points[0],
                        },
                        direction: LinearDirection::Aligned,
                    }));
                    fc.priority = settings.priority;
                    fc.set_footprint(&[ALIGNED_FOOTPRINT, 0, 0, 0]);
                    recipe.add_dimension(views, fc, None);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::{DimensionPoint, EngineView, ViewCurve, ViewPoint};
    use crate::ade_constraint::RecipeSettings;
    use crate::ade_loops::{CanonicalShapeType, EngineLoop, LoopData};
    use crate::projection::{CurveOrigin, EdgeCurve3};

    fn curve(shape: CurveShape) -> ViewCurve {
        ViewCurve {
            origin: CurveOrigin::Silhouette {
                body: 0,
                face: cw_topology::FaceId::new(0),
            },
            shape,
            model: EdgeCurve3::Line {
                start: [0.0; 3],
                end: [0.0; 3],
            },
            visible: true,
            center: None,
            feature: None,
        }
    }

    fn view(curves: Vec<ViewCurve>) -> EngineViewData {
        let mut points = Vec::new();
        for (i, c) in curves.iter().enumerate() {
            let (s, e) = match &c.shape {
                CurveShape::Line { start, end } | CurveShape::CircArc { start, end, .. } => {
                    (*start, *end)
                }
                CurveShape::General(_) => unreachable!(),
            };
            for (q, role) in [(s, PointRole::Start), (e, PointRole::End)] {
                points.push(ViewPoint {
                    position: [q.x, q.y, 0.0],
                    curve: i,
                    role,
                    vertex: None,
                });
            }
        }
        let n = curves.len();
        let ev = EngineView {
            view: crate::drawing::ViewId(1),
            children: Vec::new(),
            curves,
            points,
            direction: Vector3::new(0.0, 0.0, -1.0),
            features: std::collections::BTreeMap::new(),
            frame: crate::ade::identity_frame().0,
            placement: crate::ade::identity_frame().1,
            extent_cache: Default::default(),
        };
        let dims: Vec<DimensionPoint> = crate::ade::dimension_points(&ev);
        let lp = EngineLoop {
            curves: (0..n).collect(),
            points: (0..dims.len()).collect(),
            shape: CanonicalShapeType::Unknown,
            datum: None,
        };
        EngineViewData {
            view: ev,
            parent: None,
            dims,
            loops: Some(LoopData {
                resolution: 1.0,
                cellmaps: Vec::new(),
                loops: vec![lp],
                same_loops: vec![vec![0]],
                symmetry: Vec::new(),
            }),
            sections: Vec::new(),
        }
    }

    fn line(a: (f64, f64), b: (f64, f64)) -> ViewCurve {
        curve(CurveShape::Line {
            start: Point2::new(a.0, a.1),
            end: Point2::new(b.0, b.1),
        })
    }

    fn run(views: &[EngineViewData]) -> Vec<([f64; 3], [f64; 3], f64)> {
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_aligned_step(views, &mut r, AlignedSettings::default());
        r.groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [ALIGNED_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, ALIGNED_PRIORITY);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                assert_eq!(l.direction, LinearDirection::Aligned);
                (
                    crate::ade_constraint::position(views, l.start),
                    crate::ade_constraint::position(views, l.end),
                    l.measuring_distance(views),
                )
            })
            .collect()
    }

    #[test]
    fn a_slanted_edge_gets_its_true_length_from_its_end_to_its_start() {
        let views = vec![view(vec![
            line((0.0, 0.0), (6.0, 8.0)),
            line((6.0, 8.0), (6.0, 0.0)),
            line((6.0, 0.0), (0.0, 0.0)),
        ])];
        let got = run(&views);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].0, [6.0, 8.0, 0.0]);
        assert_eq!(got[0].1, [0.0, 0.0, 0.0]);
        assert!((got[0].2 - 10.0).abs() < 1e-9);
    }

    #[test]
    fn a_quarter_arc_at_the_start_moves_that_end_to_the_arc_s_far_end() {
        let arc = curve(CurveShape::CircArc {
            center: Point2::new(-5.0, 0.0),
            radius: 5.0,
            start: Point2::new(0.0, 0.0),
            end: Point2::new(-5.0, 5.0),
            closed: false,
        });
        let views = vec![view(vec![line((0.0, 0.0), (6.0, 8.0)), arc])];
        let got = run(&views);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].0, [-5.0, 5.0, 0.0]);
        assert_eq!(got[0].1, [0.0, 0.0, 0.0]);
        assert!((got[0].2 - 50f64.sqrt()).abs() < 1e-9);
    }
}

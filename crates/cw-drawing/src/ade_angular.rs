//! The dimension engine's angular dimensions: the angle between two straight edges of a
//! loop that meet, directly or through arcs that run on smoothly, and the step that
//! proposes them.

use std::collections::{BTreeSet, HashMap, VecDeque};

use cw_math::{Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_constraint::{ConstraintKind, DimensionRecipe, FungibleConstraint};
use crate::ade_engine::EngineViewData;
use crate::ade_linear::curve_end_point;

/// The angular step's footprint bit.
pub const ANGULAR_FOOTPRINT: u64 = 0x40_0000_0000;

/// The angular step's default priority.
pub const ANGULAR_PRIORITY: i64 = 100;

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

/// The tolerance two angles are equal within.
const ANGLE_TOLERANCE: f64 = 1e-6;

/// What the angular step is set to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngularSettings {
    /// The priority of its dimensions.
    pub priority: i64,
    /// The tolerance edges are parallel within.
    pub tolerance: Tolerance,
}

impl Default for AngularSettings {
    fn default() -> AngularSettings {
        AngularSettings {
            priority: ANGULAR_PRIORITY,
            tolerance: Tolerance {
                equal_point: 1e-6,
                equal_vector: 1e-4,
            },
        }
    }
}

/// An angle between two straight edges of a view.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AngularDimension {
    /// The view entry.
    pub view: usize,
    /// The first edge (index into the view's curves).
    pub first: usize,
    /// The second edge.
    pub second: usize,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> Vector3 {
    Vector3::new(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

/// The two end positions of a straight edge, when it is straight and has both.
fn line_ends(views: &[EngineViewData], view: usize, curve: usize) -> Option<([f64; 3], [f64; 3])> {
    let v = &views[view];
    if !matches!(v.view.curves[curve].shape, CurveShape::Line { .. }) {
        return None;
    }
    let s = curve_end_point(v, curve, PointRole::Start)?;
    let e = curve_end_point(v, curve, PointRole::End)?;
    Some((v.view.points[s].position, v.view.points[e].position))
}

/// Where the infinite lines through `a0`–`a1` and `b0`–`b1` meet: none when they are
/// parallel or pass each other.
fn intersect(a0: [f64; 3], a1: [f64; 3], b0: [f64; 3], b1: [f64; 3]) -> Option<[f64; 3]> {
    let d1 = sub(a1, a0);
    let d2 = sub(b1, b0);
    if d1.is_parallel_to_with(d2, GLOBAL) {
        return None;
    }
    let n = d1.cross(d2);
    let nn = n.dot(n);
    if nn == 0.0 {
        return None;
    }
    let w = sub(b0, a0);
    if (w.dot(n)).abs() / nn.sqrt() > GLOBAL.equal_point {
        return None;
    }
    let t = w.cross(d2).dot(n) / nn;
    Some([a0[0] + d1.x * t, a0[1] + d1.y * t, a0[2] + d1.z * t])
}

fn same_point(a: [f64; 3], b: [f64; 3]) -> bool {
    sub(a, b).length() <= GLOBAL.equal_point
}

/// Whether a straight edge runs horizontally or vertically.
fn is_axis_aligned(views: &[EngineViewData], view: usize, curve: usize) -> bool {
    let Some((s, e)) = line_ends(views, view, curve) else {
        return false;
    };
    let d = sub(e, s);
    d.is_parallel_to_with(Vector3::X, AXIS) || d.is_parallel_to_with(Vector3::Y, AXIS)
}

impl AngularDimension {
    /// Whether the two edges are the same pair as another dimension's, either way round.
    #[must_use]
    pub fn is_equal(&self, other: &AngularDimension) -> bool {
        self.view == other.view
            && ((self.first == other.first && self.second == other.second)
                || (self.first == other.second && self.second == other.first))
    }

    /// Where the two edges' lines meet.
    #[must_use]
    pub fn center_point(&self, views: &[EngineViewData]) -> Option<[f64; 3]> {
        let (s1, e1) = line_ends(views, self.view, self.first)?;
        let (s2, e2) = line_ends(views, self.view, self.second)?;
        intersect(s1, e1, s2, e2)
    }

    /// The angle measured (radians, 0 to π): between the edges' directions away from where
    /// their lines meet. When the lines do not meet, between the first edge's direction and
    /// the line from the first edge's start to the second edge's end.
    #[must_use]
    pub fn measuring_angle(&self, views: &[EngineViewData]) -> f64 {
        let (Some((s1, e1)), Some((s2, e2))) = (
            line_ends(views, self.view, self.first),
            line_ends(views, self.view, self.second),
        ) else {
            return 0.0;
        };
        let mut a = sub(e1, s1);
        let mut b = sub(e2, s1);
        if let Some(p) = intersect(e1, s1, e2, s2) {
            a = if same_point(p, e1) {
                sub(s1, p)
            } else {
                sub(e1, p)
            };
            b = if same_point(p, e2) {
                sub(s2, p)
            } else {
                sub(e2, p)
            };
        }
        a.angle_to(b)
    }

    /// The engine's order: a dimension with a horizontal or vertical edge before one
    /// without, then the larger angle first, then by where the edges meet.
    #[must_use]
    pub fn is_less_than(&self, views: &[EngineViewData], other: &AngularDimension) -> bool {
        let mine = is_axis_aligned(views, self.view, self.first)
            || is_axis_aligned(views, self.view, self.second);
        let theirs = is_axis_aligned(views, other.view, other.first)
            || is_axis_aligned(views, other.view, other.second);
        if mine != theirs {
            return theirs;
        }
        let (a, b) = (self.measuring_angle(views), other.measuring_angle(views));
        if (a - b).abs() > ANGLE_TOLERANCE {
            return b < a;
        }
        let (Some(p), Some(q)) = (self.center_point(views), other.center_point(views)) else {
            return false;
        };
        for i in 0..3 {
            if (p[i] - q[i]).abs() > 1e-6 {
                return p[i] < q[i];
            }
        }
        false
    }
}

/// The straight edges met from one end of `line`: walking through the dimension points of
/// the loop, past arcs and other curves that run on smoothly from the edge before them.
fn adjacent_lines(
    view: &EngineViewData,
    line: usize,
    at_start: bool,
    point_dims: &HashMap<usize, usize>,
    tol: Tolerance,
    out: &mut Vec<usize>,
) {
    let mut queue = VecDeque::from([(line, at_start)]);
    let mut visited = BTreeSet::new();
    while let Some((c, start)) = queue.pop_front() {
        if !visited.insert(c) {
            continue;
        }
        let role = if start {
            PointRole::Start
        } else {
            PointRole::End
        };
        let Some(p) = curve_end_point(view, c, role) else {
            return;
        };
        let Some(&d) = point_dims.get(&p) else {
            return;
        };
        let dp = &view.dims[d];
        let at = cw_math::Point2::new(dp.position[0], dp.position[1]);
        for &q in &dp.points {
            let e = view.view.points[q].curve;
            if e == c {
                continue;
            }
            if matches!(view.view.curves[e].shape, CurveShape::Line { .. }) {
                out.push(e);
                continue;
            }
            let (Some(t), Some(u)) = (
                view.view.curves[c].tangent_on(at),
                view.view.curves[e].tangent_on(at),
            ) else {
                continue;
            };
            if Vector3::new(t.x, t.y, 0.0).is_parallel_to_with(Vector3::new(u.x, u.y, 0.0), tol) {
                let from_start = curve_end_point(view, e, PointRole::Start)
                    .is_none_or(|s| !dp.points.contains(&s));
                queue.push_back((e, from_start));
            }
        }
    }
}

/// Run the angular step on every view until the recipe is full: in every loop, each
/// slanted straight edge longer than the slant threshold gets an angle to each straight
/// edge it meets (directly or through smooth arcs) that is also longer than the threshold
/// and not parallel to it. Each loop's angles are offered smallest first, each as its own
/// group.
pub fn run_angular_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    settings: AngularSettings,
) {
    let threshold = recipe.settings.slant_threshold;
    let long_enough = |v: usize, c: usize| {
        line_ends(views, v, c).is_some_and(|(s, e)| {
            let l = sub(e, s).length();
            threshold <= l && l != threshold
        })
    };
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
                let mut point_dims = HashMap::new();
                for &d in &lp.points {
                    for &p in &view.dims[d].points {
                        point_dims.insert(p, d);
                    }
                }
                let mut by_angle: Vec<(f64, Vec<AngularDimension>)> = Vec::new();
                for &c in &lp.curves {
                    if !long_enough(v, c) {
                        continue;
                    }
                    let (s, e) = line_ends(views, v, c).expect("checked above");
                    let d = sub(e, s);
                    if d.is_parallel_to_with(Vector3::X, AXIS)
                        || d.is_parallel_to_with(Vector3::Y, AXIS)
                    {
                        continue;
                    }
                    let mut adjacent = Vec::new();
                    adjacent_lines(
                        view,
                        c,
                        true,
                        &point_dims,
                        settings.tolerance,
                        &mut adjacent,
                    );
                    adjacent_lines(
                        view,
                        c,
                        false,
                        &point_dims,
                        settings.tolerance,
                        &mut adjacent,
                    );
                    for a in adjacent {
                        if !long_enough(v, a) {
                            continue;
                        }
                        let (s2, e2) = line_ends(views, v, a).expect("checked above");
                        if d.is_parallel_to_with(sub(e2, s2), settings.tolerance) {
                            continue;
                        }
                        let dim = AngularDimension {
                            view: v,
                            first: c,
                            second: a,
                        };
                        let angle = dim.measuring_angle(views);
                        let k = by_angle
                            .iter()
                            .position(|(k, _)| (k - angle).abs() <= ANGLE_TOLERANCE || angle <= *k);
                        let bucket = match k {
                            Some(k)
                                if !((by_angle[k].0 - angle).abs() > ANGLE_TOLERANCE
                                    && angle < by_angle[k].0) =>
                            {
                                &mut by_angle[k].1
                            }
                            _ => {
                                let at = k.unwrap_or(by_angle.len());
                                by_angle.insert(at, (angle, Vec::new()));
                                &mut by_angle[at].1
                            }
                        };
                        if !bucket.iter().any(|b| b.is_equal(&dim)) {
                            bucket.push(dim);
                        }
                    }
                }
                for (_, dims) in by_angle {
                    for dim in dims {
                        let mut fc = FungibleConstraint::new(ConstraintKind::Angular(dim));
                        fc.set_footprint(&[ANGULAR_FOOTPRINT, 0, 0, 0]);
                        fc.priority = settings.priority;
                        recipe.add_dimension(views, fc, None);
                        if recipe.is_limit_reached() {
                            return;
                        }
                    }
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
    use cw_math::Point2;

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

    fn line(a: Point2, b: Point2) -> ViewCurve {
        curve(CurveShape::Line { start: a, end: b })
    }

    /// One loop: a horizontal edge, a slanted edge rising from its end, a smooth arc on
    /// from the slanted edge, a horizontal edge on from the arc, and a slanted edge too
    /// short to dimension.
    fn view() -> EngineViewData {
        let p = Point2::new(14.0, 6.0);
        let (dx, dy) = (4.0 / 52f64.sqrt(), 6.0 / 52f64.sqrt());
        let r = 2.0;
        let centre = Point2::new(p.x + r * dy, p.y - r * dx);
        let top = Point2::new(centre.x, centre.y + r);
        let curves = vec![
            line(Point2::new(0.0, 0.0), Point2::new(10.0, 0.0)),
            line(Point2::new(10.0, 0.0), p),
            curve(CurveShape::CircArc {
                center: centre,
                radius: r,
                start: top,
                end: p,
                closed: false,
            }),
            line(top, Point2::new(20.0, top.y)),
            line(Point2::new(0.0, 0.0), Point2::new(0.5, 0.6)),
        ];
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
            curves: (0..5).collect(),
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

    #[test]
    fn a_slanted_edge_gets_angles_to_the_edges_it_meets_directly_and_through_a_smooth_arc() {
        let views = vec![view()];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_angular_step(&views, &mut r, AngularSettings::default());
        let got: Vec<(usize, usize, f64)> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [ANGULAR_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, ANGULAR_PRIORITY);
                assert_eq!(c.kind.type_id(), 3);
                let ConstraintKind::Angular(a) = &c.kind else {
                    panic!("not angular");
                };
                (a.first, a.second, a.measuring_angle(&views).to_degrees())
            })
            .collect();
        assert_eq!(got.len(), 2, "{got:?}");
        let interior = 180.0 - (6.0f64).atan2(4.0).to_degrees();
        assert_eq!((got[0].0, got[0].1), (1, 0));
        assert!((got[0].2 - interior).abs() < 1e-9);
        assert_eq!((got[1].0, got[1].1), (1, 3));
        assert!((got[1].2 - interior).abs() < 1e-9);
    }

    #[test]
    fn edges_no_longer_than_the_slant_threshold_get_no_angle() {
        let views = vec![view()];
        let mut r = DimensionRecipe::new(RecipeSettings {
            slant_threshold: 52f64.sqrt(),
            ..RecipeSettings::default()
        });
        run_angular_step(&views, &mut r, AngularSettings::default());
        assert!(r.groups.is_empty());
    }

    #[test]
    fn angles_with_a_horizontal_or_vertical_edge_rank_first_then_the_larger_angle() {
        let views = vec![view()];
        let d = |first, second| AngularDimension {
            view: 0,
            first,
            second,
        };
        assert!(d(1, 4).is_less_than(&views, &d(1, 0)));
        assert!(!d(1, 0).is_less_than(&views, &d(1, 4)));
        assert!(
            d(1, 0).is_less_than(&views, &d(1, 3)),
            "same angle: by where they meet"
        );
    }
}

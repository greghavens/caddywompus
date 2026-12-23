//! The chamfer step: the legs of each chamfer, the distance between chamfers that share an
//! edge, and with a fixed point the distance from the datum to each chamfer.

use crate::ade::PointRole;
use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_linear::{AxisAlignedHelper, curve_end_point, sort_dimension_points};
use crate::projection::EdgeCurve3;

/// The chamfer step's footprint bit.
pub const CHAMFER_FOOTPRINT: u64 = 0x800_0000;

/// The chamfer step's default priority.
pub const CHAMFER_PRIORITY: i64 = 1100;

/// The vector tolerance of the step's parallel and perpendicular tests.
const VECTOR_TOLERANCE: f64 = 1e-6;
/// The point tolerance of its intersection tests.
const POINT_TOLERANCE: f64 = 1e-10;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> V3 {
    let l = length(a);
    if l == 0.0 {
        a
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}
fn is_parallel(a: V3, b: V3) -> bool {
    length(cross(unit(a), unit(b))) <= VECTOR_TOLERANCE
}
fn is_perpendicular(a: V3, b: V3) -> bool {
    dot(unit(a), unit(b)).abs() <= VECTOR_TOLERANCE
}

/// A straight view curve as a segment in 3D.
fn segment(view: &EngineViewData, c: usize) -> Option<(V3, V3)> {
    match view.view.curves[c].model {
        EdgeCurve3::Line { start, end } => Some((start, end)),
        _ => None,
    }
}

/// Whether segment `(s, e)` meets the infinite line through `p` along `d`.
fn segment_meets_line(s: V3, e: V3, p: V3, d: V3) -> bool {
    let u = sub(e, s);
    let n = cross(u, d);
    let nn = dot(n, n);
    if length(cross(unit(u), unit(d))) <= VECTOR_TOLERANCE || nn == 0.0 {
        return false;
    }
    let w = sub(p, s);
    if dot(w, n).abs() / nn.sqrt() > POINT_TOLERANCE {
        return false;
    }
    let t = dot(cross(w, d), n) / nn;
    let len = length(u);
    t * len >= -POINT_TOLERANCE && t * len <= len + POINT_TOLERANCE
}

/// The dimension point holding a view point.
fn dim_of(view: &EngineViewData, p: usize) -> Option<usize> {
    view.dims.iter().position(|d| d.points.contains(&p))
}

/// The edges at one end of a curve: those of the dimension point there, without the curve.
fn connected_edges(view: &EngineViewData, c: usize, start: bool) -> Vec<usize> {
    let role = if start {
        PointRole::Start
    } else {
        PointRole::End
    };
    let Some(d) = curve_end_point(view, c, role).and_then(|p| dim_of(view, p)) else {
        return Vec::new();
    };
    view.dims[d]
        .points
        .iter()
        .map(|&p| view.view.points[p].curve)
        .filter(|&e| e != c)
        .collect()
}

/// The direction of an edge: its start point less its end point (the x axis when it has
/// no ends).
pub(crate) fn edge_direction(view: &EngineViewData, c: usize) -> V3 {
    match (
        curve_end_point(view, c, PointRole::Start),
        curve_end_point(view, c, PointRole::End),
    ) {
        (Some(s), Some(e)) => sub(view.view.points[s].position, view.view.points[e].position),
        _ => [1.0, 0.0, 0.0],
    }
}

/// A chamfer: the edge before it, the chamfer edge, and the edge after it.
pub type ChamferGroup = [usize; 3];

/// The chamfer at a straight curve `c`, if any: a straight edge at its start and one at its
/// end, neither perpendicular to it, perpendicular to each other, with `c` no longer than
/// the shorter of them. When several pairs qualify, the first whose edges do not cross the
/// other's line.
#[must_use]
pub fn chamfer_group(view: &EngineViewData, c: usize) -> Option<ChamferGroup> {
    let (cs, ce) = segment(view, c)?;
    let dc = unit(sub(ce, cs));
    let starts = connected_edges(view, c, true);
    let ends = connected_edges(view, c, false);
    if starts.is_empty() || ends.is_empty() {
        return None;
    }
    let mut cands: Vec<ChamferGroup> = Vec::new();
    for &a in &starts {
        let Some((as_, ae)) = segment(view, a) else {
            continue;
        };
        let da = unit(sub(ae, as_));
        if is_perpendicular(da, dc) {
            continue;
        }
        for &b in &ends {
            let Some((bs, be)) = segment(view, b) else {
                continue;
            };
            let db = unit(sub(be, bs));
            if is_perpendicular(db, dc) || !is_perpendicular(da, db) {
                continue;
            }
            let (la, lb) = (length(sub(ae, as_)), length(sub(be, bs)));
            let m = if la <= lb { la } else { lb };
            let lc = length(sub(ce, cs));
            if 1e-6 < (lc - m).abs() && lc > m {
                continue;
            }
            cands.push([a, c, b]);
        }
    }
    match cands.len() {
        0 => None,
        1 => Some(cands[0]),
        _ => cands.into_iter().find(|g| {
            let (as_, ae) = segment(view, g[0]).expect("straight");
            let (bs, be) = segment(view, g[2]).expect("straight");
            !segment_meets_line(as_, ae, be, sub(be, bs))
                && !segment_meets_line(bs, be, as_, sub(ae, as_))
        }),
    }
}

/// Whether a dimension point lies on a chamfer edge, and if so the direction of the chamfer's
/// neighbouring edge at that point: the edge before the chamfer when the point is one of its
/// ends, else the edge after it. The first of the point's edges that is a chamfer decides.
#[must_use]
pub fn chamfer_point_direction(view: &EngineViewData, d: usize) -> Option<[f64; 3]> {
    let ends = |c: usize, d: usize| {
        [PointRole::Start, PointRole::End]
            .into_iter()
            .any(|r| curve_end_point(view, c, r).and_then(|p| dim_of(view, p)) == Some(d))
    };
    for e in crate::ade_linear::dimension_point_edges(view, d) {
        if let Some(g) = chamfer_group(view, e) {
            let side = if ends(g[0], d) { g[0] } else { g[2] };
            return Some(edge_direction(view, side));
        }
    }
    None
}

/// Every chamfer of a view, in curve order.
#[must_use]
pub fn chamfer_groups(view: &EngineViewData) -> Vec<ChamferGroup> {
    (0..view.view.curves.len())
        .filter_map(|c| chamfer_group(view, c))
        .collect()
}

/// The dimension points at the ends of a group's curves, each once, in order.
fn edge_points(view: &EngineViewData, curves: &[usize], out: &mut Vec<usize>) {
    for &c in curves {
        for role in [PointRole::Start, PointRole::End] {
            if let Some(d) = curve_end_point(view, c, role).and_then(|p| dim_of(view, p))
                && !out.contains(&d)
            {
                out.push(d);
            }
        }
    }
}

/// The datum point of a view along an axis: the first point of the lowest coordinate, or
/// of the highest when the datum is on that side.
#[must_use]
pub fn axis_datum(view: &EngineViewData, horizontal: bool, datum: i32) -> Option<usize> {
    let all: Vec<usize> = (0..view.dims.len()).collect();
    let nodes = sort_dimension_points(view, usize::from(!horizontal), &all);
    let high = if horizontal {
        matches!(datum, 1 | 3)
    } else {
        matches!(datum, 2 | 3)
    };
    let n = if high { nodes.last() } else { nodes.first() }?;
    n.1.first().copied()
}

/// A dimension to make: from the first list to the second, horizontal or vertical.
#[derive(Clone, Debug, PartialEq)]
struct Entry {
    from: Vec<usize>,
    to: Vec<usize>,
    horizontal: bool,
}

/// The dimension along `axis` across `points`: from the datum point (or to it, when the
/// datum is on the high side) to the fixed point or the far end of the points; without a
/// datum point, across the points' whole range.
fn entry(
    view: &EngineViewData,
    points: &[usize],
    axis: usize,
    datum: i32,
    datum_point: Option<usize>,
    fixed: Option<usize>,
) -> Entry {
    let nodes = sort_dimension_points(view, axis, points);
    let first = || nodes.first().map(|n| n.1.clone()).unwrap_or_default();
    let last = || nodes.last().map(|n| n.1.clone()).unwrap_or_default();
    let horizontal = axis == 0;
    let Some(d) = datum_point else {
        return Entry {
            from: first(),
            to: last(),
            horizontal,
        };
    };
    let high = if axis == 0 {
        matches!(datum, 1 | 3)
    } else {
        matches!(datum, 2 | 3)
    };
    let f = fixed.map(|f| vec![f]);
    if high {
        Entry {
            from: f.unwrap_or_else(first),
            to: vec![d],
            horizontal,
        }
    } else {
        Entry {
            from: vec![d],
            to: f.unwrap_or_else(last),
            horizontal,
        }
    }
}

/// The work of the step on one view.
struct ViewRun<'a> {
    views: &'a [EngineViewData],
    view: usize,
    datum: i32,
    datum_h: Option<usize>,
    datum_v: Option<usize>,
    fixed: Option<usize>,
    horizontal: AxisAlignedHelper,
    vertical: AxisAlignedHelper,
    entries: Vec<Entry>,
}

impl ViewRun<'_> {
    fn vd(&self) -> &EngineViewData {
        &self.views[self.view]
    }

    /// Where `edge` of chamfer `current` is the first or last edge of another chamfer still
    /// in `working`: the distance between the two chamfers along the edge's axis, the other
    /// chamfer marked and dropped from `working`.
    fn shared_edge(
        &mut self,
        working: &mut Vec<ChamferGroup>,
        bits: &mut [u8],
        current: ChamferGroup,
        edge: usize,
    ) -> bool {
        for idx in 0..working.len() {
            let g = working[idx];
            if g[1] == current[1] {
                continue;
            }
            let mark = if g[0] == edge {
                1
            } else if g[2] == edge {
                4
            } else {
                continue;
            };
            let dir = edge_direction(self.vd(), edge);
            let axis = if is_parallel(dir, [1.0, 0.0, 0.0]) {
                Some(0)
            } else if is_parallel(dir, [0.0, 1.0, 0.0]) {
                Some(1)
            } else {
                None
            };
            if let Some(axis) = axis {
                let mut pts = Vec::new();
                edge_points(self.vd(), &current, &mut pts);
                edge_points(self.vd(), &g, &mut pts);
                let d = if axis == 0 {
                    self.datum_h
                } else {
                    self.datum_v
                };
                let e = entry(self.vd(), &pts, axis, self.datum, d, self.fixed);
                self.entries.push(e);
            }
            if let Some(b) = bits.get_mut(idx) {
                *b |= mark;
            }
            working.remove(idx);
            return true;
        }
        false
    }

    /// With a fixed point: for each chamfer whose edges are horizontal or vertical, the
    /// distance from the datum along each edge not already measured to a neighbour.
    fn measure_from_fixed_point(&mut self, groups: &[ChamferGroup], bits: &[u8]) {
        if self.fixed.is_none() {
            return;
        }
        let axial = |vd: &EngineViewData, c: usize| {
            let d = edge_direction(vd, c);
            is_parallel(d, [1.0, 0.0, 0.0]) || is_parallel(d, [0.0, 1.0, 0.0])
        };
        for (i, g) in groups.iter().enumerate() {
            if !axial(self.vd(), g[0]) || !axial(self.vd(), g[2]) {
                continue;
            }
            let mut pts = Vec::new();
            edge_points(self.vd(), g, &mut pts);
            for (bit, edge) in [(1u8, g[0]), (4, g[2])] {
                if bits[i] & bit != 0 {
                    continue;
                }
                let along_x = is_parallel(edge_direction(self.vd(), edge), [1.0, 0.0, 0.0]);
                let axis = usize::from(!along_x);
                let d = if along_x { self.datum_h } else { self.datum_v };
                let e = entry(self.vd(), &pts, axis, self.datum, d, self.fixed);
                self.entries.push(e);
            }
        }
    }

    fn helper(&self, horizontal: bool) -> &AxisAlignedHelper {
        if horizontal {
            &self.horizontal
        } else {
            &self.vertical
        }
    }

    /// The legs of every chamfer, chamfers of equal length sharing their groups.
    fn legs(&self, recipe: &mut DimensionRecipe, groups: &[ChamferGroup]) {
        let mut by_length: Vec<(f64, Vec<usize>)> = Vec::new();
        for g in groups {
            let l = length(edge_direction(self.vd(), g[1]));
            let at = by_length.partition_point(|(k, _)| !((k - l).abs() <= 1e-6 || l <= *k));
            if at < by_length.len() && !(1e-6 < (l - by_length[at].0).abs() && l < by_length[at].0)
            {
                by_length[at].1.push(g[1]);
            } else {
                by_length.insert(at, (l, vec![g[1]]));
            }
        }
        for (_, chamfers) in &by_length {
            let mut first: [Option<usize>; 2] = [None, None];
            for &c in chamfers {
                let mut pts = Vec::new();
                edge_points(self.vd(), &[c], &mut pts);
                for axis in 0..2 {
                    let e = entry(self.vd(), &pts, axis, self.datum, None, self.fixed);
                    if e.from == e.to || e.from.is_empty() || e.to.is_empty() {
                        continue;
                    }
                    let made = self.helper(e.horizontal).create_and_add(
                        self.views,
                        recipe,
                        &e.from[..1],
                        &e.to[..1],
                    );
                    match (first[axis], made) {
                        (None, m) => first[axis] = m,
                        (Some(f), Some(m)) if f != m && recipe.merge(f, m) => {
                            for held in first.iter_mut().flatten() {
                                if *held > m {
                                    *held -= 1;
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
    }
}

/// Run the chamfer step on every view until the recipe is full.
pub fn run_chamfer_step(views: &[EngineViewData], recipe: &mut DimensionRecipe, priority: i64) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        if views[v].dims.is_empty() {
            continue;
        }
        let datum = recipe.settings.datum;
        let baseline = recipe.settings.flags & 0xffff == 2;
        let mut run = ViewRun {
            views,
            view: v,
            datum,
            datum_h: if baseline {
                axis_datum(&views[v], true, datum)
            } else {
                None
            },
            datum_v: if baseline {
                axis_datum(&views[v], false, datum)
            } else {
                None
            },
            fixed: recipe.fixed_point(v),
            horizontal: AxisAlignedHelper::new(views, v, 0, [CHAMFER_FOOTPRINT, 0, 0, 0], priority),
            vertical: AxisAlignedHelper::new(views, v, 1, [CHAMFER_FOOTPRINT, 0, 0, 0], priority),
            entries: Vec::new(),
        };
        let groups = chamfer_groups(&views[v]);
        let mut bits = vec![0u8; groups.len()];
        let mut working_start = groups.clone();
        let mut working_end = groups.clone();
        for (i, g) in groups.iter().enumerate() {
            let mut shared = [0u8; 2];
            if run.shared_edge(&mut working_start, &mut bits, *g, g[0]) {
                shared[0] = 1;
            }
            if run.shared_edge(&mut working_end, &mut bits, *g, g[2]) {
                shared[1] = 4;
            }
            bits[i] |= shared[0] | shared[1];
        }
        run.measure_from_fixed_point(&groups, &bits);
        run.legs(recipe, &groups);
        for e in std::mem::take(&mut run.entries) {
            if e.from != e.to && !e.from.is_empty() && !e.to.is_empty() {
                run.helper(e.horizontal)
                    .create_and_add(views, recipe, &e.from[..1], &e.to[..1]);
            }
            if recipe.is_limit_reached() {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::{CurveShape, DimensionPoint, EngineView, ViewCurve, ViewPoint};
    use crate::ade_constraint::{ConstraintKind, LinearDirection, RecipeSettings};
    use crate::projection::CurveOrigin;
    use cw_math::{Point2, Vector3};

    fn line(a: (f64, f64), b: (f64, f64)) -> ViewCurve {
        ViewCurve {
            origin: CurveOrigin::Silhouette {
                body: 0,
                face: cw_topology::FaceId::new(0),
            },
            shape: CurveShape::Line {
                start: Point2::new(a.0, a.1),
                end: Point2::new(b.0, b.1),
            },
            model: EdgeCurve3::Line {
                start: [a.0, a.1, 0.0],
                end: [b.0, b.1, 0.0],
            },
            visible: true,
            center: None,
            feature: None,
        }
    }

    /// A 20 x 10 plate with both top corners chamfered 2 x 2.
    fn plate() -> EngineViewData {
        let curves = vec![
            line((0.0, 0.0), (20.0, 0.0)),
            line((20.0, 0.0), (20.0, 8.0)),
            line((20.0, 8.0), (18.0, 10.0)),
            line((18.0, 10.0), (2.0, 10.0)),
            line((2.0, 10.0), (0.0, 8.0)),
            line((0.0, 8.0), (0.0, 0.0)),
        ];
        let mut points = Vec::new();
        for (i, c) in curves.iter().enumerate() {
            let CurveShape::Line { start, end } = c.shape else {
                unreachable!()
            };
            for (p, role) in [(start, PointRole::Start), (end, PointRole::End)] {
                points.push(ViewPoint {
                    position: [p.x, p.y, 0.0],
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
        EngineViewData {
            view: ev,
            parent: None,
            dims,
            loops: None,
            sections: Vec::new(),
        }
    }

    #[test]
    fn each_chamfer_is_found_between_its_two_perpendicular_edges() {
        let v = plate();
        assert_eq!(chamfer_groups(&v), vec![[1, 2, 3], [3, 4, 5]]);
    }

    #[test]
    fn equal_chamfers_share_their_leg_groups_and_neighbours_are_placed_from_the_datum() {
        let views = vec![plate()];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_chamfer_step(&views, &mut r, CHAMFER_PRIORITY);
        let got: Vec<(bool, f64, usize)> = r
            .groups
            .iter()
            .filter(|g| !g.members.is_empty())
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [CHAMFER_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, CHAMFER_PRIORITY);
                let ConstraintKind::Linear(l) = &c.kind else {
                    panic!("not linear");
                };
                (
                    matches!(l.direction, LinearDirection::X),
                    l.measuring_distance(&views),
                    g.members.len(),
                )
            })
            .collect();
        assert_eq!(got.len(), 3);
        assert_eq!((got[0].0, got[0].1), (true, 2.0));
        assert_eq!((got[1].0, got[1].1), (false, 2.0));
        assert_eq!((got[2].0, got[2].1), (true, 20.0));
        assert!(
            got[0].2 > 1 && got[1].2 > 1,
            "both chamfers in the leg groups"
        );
    }
}

//! The inter-view fungibility step: a distance dimensioned in one view and the same distance
//! dimensioned in another view of the chain become alternatives of one group, so only one
//! of them is placed.

use crate::ade::CurveShape;
use crate::ade_constraint::{ConstraintKind, DimensionRecipe, dimension_point_of};
use crate::ade_engine::EngineViewData;
use crate::ade_modifiers::{GroupIds, join_sets, linear_of};

/// How close two coordinates must be to count as one.
pub const INTER_VIEW_TOLERANCE: f64 = 1e-6;

const VECTOR_TOLERANCE: f64 = 1e-10;

type V3 = [f64; 3];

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

fn unit(a: V3) -> V3 {
    let l = dot(a, a).sqrt();
    if l == 0.0 {
        a
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

fn is_parallel(a: V3, b: V3) -> bool {
    let c = cross(unit(a), unit(b));
    dot(c, c).sqrt() <= VECTOR_TOLERANCE
}

pub(crate) fn is_perpendicular(a: V3, b: V3) -> bool {
    dot(unit(a), unit(b)).abs() <= VECTOR_TOLERANCE
}

/// Which axis of the base view's sheet a direction runs along: 0 across, 1 up, 2 toward the
/// viewer; -1 for none or a zero vector.
fn direction3(v: V3) -> i32 {
    if dot(v, v).sqrt() <= VECTOR_TOLERANCE {
        -1
    } else if is_parallel(v, [1.0, 0.0, 0.0]) {
        0
    } else if is_parallel(v, [0.0, 1.0, 0.0]) {
        1
    } else if is_parallel(v, [0.0, 0.0, 1.0]) {
        2
    } else {
        -1
    }
}

/// Coordinates with the sets of items found at each, a coordinate standing for every
/// coordinate within the tolerance of it (the first one met is kept), in ascending order.
#[derive(Clone, Debug, Default)]
struct FuzzyMap {
    entries: Vec<(f64, Vec<usize>)>,
}

impl FuzzyMap {
    fn less(a: f64, b: f64) -> bool {
        INTER_VIEW_TOLERANCE < (a - b).abs() && a < b
    }

    /// Where `c` sits: the first entry not below it, and whether that entry holds it.
    fn locate(&self, c: f64) -> (usize, bool) {
        let k = self
            .entries
            .iter()
            .position(|(key, _)| !FuzzyMap::less(*key, c))
            .unwrap_or(self.entries.len());
        let found = k < self.entries.len() && !FuzzyMap::less(c, self.entries[k].0);
        (k, found)
    }

    fn insert(&mut self, c: f64, item: usize) {
        match self.locate(c) {
            (k, true) => {
                if !self.entries[k].1.contains(&item) {
                    self.entries[k].1.push(item);
                    self.entries[k].1.sort_unstable();
                }
            }
            (k, false) => self.entries.insert(k, (c, vec![item])),
        }
    }

    fn get(&self, c: f64) -> &[usize] {
        match self.locate(c) {
            (k, true) => &self.entries[k].1,
            _ => &[],
        }
    }
}

/// What the step keeps for one view.
#[derive(Clone, Debug)]
pub(crate) struct ViewInfo {
    /// The base-view axis each of the view's sheet axes runs along (see [`direction3`]).
    pub(crate) dirs: [i32; 2],
    /// The view's dimension points by their sheet coordinate along each axis.
    sorted: [FuzzyMap; 2],
    /// For each dimension point, the linear dimensions on the view that start or end there.
    pub(crate) incident: Vec<Vec<usize>>,
}

impl ViewInfo {
    /// Which of the view's axes runs along a base-view axis.
    pub(crate) fn axis_of(&self, d3: i32) -> Option<usize> {
        if d3 == self.dirs[0] {
            Some(0)
        } else if d3 == self.dirs[1] {
            Some(1)
        } else {
            None
        }
    }
}

/// How the views of a chain line up with each other.
#[derive(Clone, Debug)]
pub(crate) struct InterViewInfo {
    pub(crate) views: Vec<ViewInfo>,
}

impl InterViewInfo {
    pub(crate) fn new(views: &[EngineViewData], recipe: &DimensionRecipe) -> InterViewInfo {
        let base = views.iter().position(|v| v.parent.is_none()).unwrap_or(0);
        let bf = views.get(base).map(|v| v.view.frame);
        let mut out = Vec::with_capacity(views.len());
        for (w, data) in views.iter().enumerate() {
            let dirs = match bf {
                Some(bf) => {
                    let f = data.view.frame;
                    let in_base = |v: cw_math::Vector3| [v.dot(bf.x), v.dot(bf.y), v.dot(bf.z)];
                    [direction3(in_base(f.x)), direction3(in_base(f.y))]
                }
                None => [-1, -1],
            };
            let mut sorted = [FuzzyMap::default(), FuzzyMap::default()];
            for (a, map) in sorted.iter_mut().enumerate() {
                for (d, p) in data.dims.iter().enumerate() {
                    map.insert(p.position[a], d);
                }
            }
            let mut incident = vec![Vec::new(); data.dims.len()];
            for g in &recipe.groups {
                for &m in &g.members {
                    let ConstraintKind::Linear(l) = &recipe.constraints[m].kind else {
                        continue;
                    };
                    if recipe.constraints[m].view() != w {
                        continue;
                    }
                    for p in [l.start, l.end] {
                        if let Some(d) = dimension_point_of(views, p) {
                            incident[d].push(m);
                        }
                    }
                }
            }
            out.push(ViewInfo {
                dirs,
                sorted,
                incident,
            });
        }
        InterViewInfo { views: out }
    }

    /// The dimension points of view `w` lined up, along its axis `b`, with a sheet point of
    /// view `v` (its own position when `w` is `v`, else carried through the model).
    fn lined_up(&self, views: &[EngineViewData], v: usize, p: V3, w: usize, b: usize) -> &[usize] {
        let q = if v == w {
            p
        } else {
            views[w]
                .view
                .model_to_sheet(views[v].view.sheet_to_model(p))
        };
        self.views[w].sorted[b].get(q[b])
    }

    /// The linear dimensions of view `w` that start or end at any of the dimension points
    /// and do not run across its axis `b`, in creation order.
    fn touching(
        &self,
        views: &[EngineViewData],
        recipe: &DimensionRecipe,
        w: usize,
        points: &[usize],
        b: usize,
    ) -> Vec<usize> {
        let axis = if b == 0 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let mut out: Vec<usize> = Vec::new();
        for &n in points {
            for &m in &self.views[w].incident[n] {
                let Some(l) = linear_of(recipe, m) else {
                    continue;
                };
                if !is_perpendicular(l.direction(views), axis) && !out.contains(&m) {
                    out.push(m);
                }
            }
        }
        out.sort_unstable();
        out
    }

    /// The first dimension of view `w` that joins a point of one set to a point of the other.
    fn joining(
        &self,
        views: &[EngineViewData],
        recipe: &DimensionRecipe,
        w: usize,
        a: &[usize],
        b: &[usize],
        axis: usize,
    ) -> Option<usize> {
        let from = self.touching(views, recipe, w, a, axis);
        let to = self.touching(views, recipe, w, b, axis);
        from.into_iter().find(|m| to.contains(m))
    }
}

/// The dimension points of every view, lined up along a base-view axis with any of the
/// sheet points of one dimension point of view `v`.
pub(crate) fn points_including_fungible_ones(
    info: &InterViewInfo,
    views: &[EngineViewData],
    v: usize,
    dim: usize,
    d3: i32,
) -> Vec<Vec<usize>> {
    let mut out = vec![Vec::new(); views.len()];
    for (w, iw) in info.views.iter().enumerate() {
        let Some(b) = iw.axis_of(d3) else {
            continue;
        };
        let mut found: Vec<usize> = Vec::new();
        let positions: Vec<V3> = if w == v {
            vec![views[v].dims[dim].position]
        } else {
            views[v].dims[dim]
                .points
                .iter()
                .map(|&i| views[v].view.points[i].position)
                .collect()
        };
        for p in positions {
            for &n in info.lined_up(views, v, p, w, b) {
                if !found.contains(&n) {
                    found.push(n);
                }
            }
        }
        found.sort_unstable();
        out[w] = found;
    }
    out
}

fn group_of(recipe: &DimensionRecipe, m: usize) -> Option<usize> {
    recipe.groups.iter().position(|g| g.members.contains(&m))
}

fn on_view(views: &[EngineViewData], recipe: &DimensionRecipe, view: usize) -> Vec<usize> {
    let mut out = Vec::new();
    for g in &recipe.groups {
        for &m in &g.members {
            if DimensionRecipe::is_valid_constraint(views, &recipe.constraints[m])
                && recipe.constraints[m].view() == view
            {
                out.push(m);
            }
        }
    }
    out
}

/// Pairs each linear dimension of view `v` along its axis `a` with a dimension of another
/// view that joins the points lined up with its two ends.
fn pair_linear(
    info: &InterViewInfo,
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    v: usize,
    a: usize,
    sets: &mut Vec<Vec<usize>>,
) {
    let d3 = info.views[v].dirs[a];
    let others: Vec<usize> = (0..views.len())
        .filter(|&w| w != v && info.views[w].axis_of(d3).is_some())
        .collect();
    let axis = if a == 0 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    for m in on_view(views, recipe, v) {
        let Some(l) = linear_of(recipe, m) else {
            continue;
        };
        if !is_parallel(l.direction(views), axis) {
            continue;
        }
        let (Some(s), Some(e)) = (
            dimension_point_of(views, l.start),
            dimension_point_of(views, l.end),
        ) else {
            continue;
        };
        let from = points_including_fungible_ones(info, views, v, s, d3);
        let to = points_including_fungible_ones(info, views, v, e, d3);
        for &w in &others {
            if from[w].is_empty() || to[w].is_empty() {
                continue;
            }
            let Some(b) = info.views[w].axis_of(d3) else {
                continue;
            };
            if let Some(found) = info.joining(views, recipe, w, &from[w], &to[w], b)
                && let (Some(gm), Some(gf)) = (group_of(recipe, m), group_of(recipe, found))
            {
                join_sets(sets, [gm, gf]);
            }
        }
    }
}

/// Pairs each circle or arc dimension of view `v` with a dimension of another view across
/// the circle's width along each of the view's axes.
fn pair_circular(
    info: &InterViewInfo,
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    v: usize,
    sets: &mut Vec<Vec<usize>>,
) {
    for m in on_view(views, recipe, v) {
        let ConstraintKind::Circular(c) = &recipe.constraints[m].kind else {
            continue;
        };
        let curve = &views[v].view.curves[c.curve];
        let CurveShape::CircArc { center, radius, .. } = curve.shape else {
            continue;
        };
        let Some(gm) = group_of(recipe, m) else {
            continue;
        };
        let depth = curve.center.as_ref().map_or(0.0, |p| p.position[2]);
        for a in [0usize, 1] {
            let u = if a == 0 { [1.0, 0.0] } else { [0.0, 1.0] };
            let lo = [center.x - radius * u[0], center.y - radius * u[1], depth];
            let hi = [center.x + radius * u[0], center.y + radius * u[1], depth];
            let d3 = info.views[v].dirs[a];
            for w in 0..views.len() {
                if w == v {
                    continue;
                }
                let Some(b) = info.views[w].axis_of(d3) else {
                    continue;
                };
                let sa = info.lined_up(views, v, lo, w, b);
                let sb = info.lined_up(views, v, hi, w, b);
                if sa.is_empty() || sb.is_empty() {
                    continue;
                }
                if let Some(found) = info.joining(views, recipe, w, sa, sb, b)
                    && let Some(gf) = group_of(recipe, found)
                {
                    join_sets(sets, [gm, gf]);
                }
            }
        }
    }
}

/// The inter-view fungibility step: dimensions that measure one distance in different views
/// of the chain join one group.
pub fn run_inter_view_fungibility(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let info = InterViewInfo::new(views, recipe);
    let mut sets: Vec<Vec<usize>> = Vec::new();
    for v in 0..views.len() {
        pair_linear(&info, views, recipe, v, 0, &mut sets);
        pair_linear(&info, views, recipe, v, 1, &mut sets);
    }
    for v in 0..views.len() {
        pair_circular(&info, views, recipe, v, &mut sets);
    }
    let mut ids = GroupIds::new(recipe);
    for set in &sets {
        for &x in &set[1..] {
            ids.merge(recipe, set[0], x);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_constraint::RecipeSettings;
    use crate::ade_engine::DimensionEngine;
    use crate::ade_linear::{HORIZONTAL_CHAIN, VERTICAL_CHAIN, run_axis_step};
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    /// A 10 x 6 x 2 block's front view with a view projected above it.
    fn block_front_and_top() -> DimensionEngine {
        let model = StaticModel::new("Part").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(10.0, 6.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 100.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let mut p = d.create_projected_view_input(v).unwrap();
        p.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 250.0)));
        d.add_projected_view(s, &p).unwrap();
        let mut engine = DimensionEngine::new(
            &engine_view(&d, v).unwrap().unwrap(),
            &crate::ade_engine::DimensionRunSettings::defaults(true),
        );
        engine.initialize();
        engine
    }

    #[test]
    fn the_views_axes_line_up_with_the_base_view() {
        let e = block_front_and_top();
        assert_eq!(e.views.len(), 2);
        let r = DimensionRecipe::new(RecipeSettings::default());
        let info = InterViewInfo::new(&e.views, &r);
        assert_eq!(info.views[0].dirs, [0, 1]);
        // The view above shares the base view's across axis; its up axis is the base's depth.
        assert_eq!(info.views[1].dirs[0], 0);
        assert_eq!(info.views[1].dirs[1], 2);
    }

    #[test]
    fn a_width_dimensioned_in_two_views_becomes_one_group() {
        let e = block_front_and_top();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_axis_step(&e.views, &mut r, HORIZONTAL_CHAIN, 100);
        run_axis_step(&e.views, &mut r, VERTICAL_CHAIN, 100);
        // One width group per view, and one height group per view.
        assert_eq!(r.groups.len(), 4);
        run_inter_view_fungibility(&e.views, &mut r);
        // The two widths join; the heights measure different things and stay apart.
        assert_eq!(r.groups.len(), 3);
        let widths: Vec<&NonFungible> = r
            .groups
            .iter()
            .filter(|g| {
                g.members.iter().any(|&m| r.constraints[m].view() == 0)
                    && g.members.iter().any(|&m| r.constraints[m].view() == 1)
            })
            .collect();
        assert_eq!(widths.len(), 1);
        for &m in &widths[0].members {
            let l = linear_of(&r, m).unwrap();
            assert!((l.measuring_distance(&e.views) - 100.0).abs() < 1e-9);
        }
    }

    type NonFungible = crate::ade_constraint::NonFungibleConstraint;
}

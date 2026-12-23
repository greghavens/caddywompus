//! The last step of a recipe: groups none of whose dimensions are needed to fix the views'
//! points are moved to the yellow zone.
//!
//! Linear dimensions are needed when they carry a fixed position from one point to the next:
//! the points are walked depth first along each axis from a first fixed point, each step taking
//! the best-ranked dimension that reaches a point not yet fixed (or that outranks the one that
//! fixed it). Points lined up across views or along the axis in one view count as one. Angular
//! dimensions are needed when they fix the angle of a slanted edge, starting from the longest
//! slanted edge of a view whose edges are all slanted.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use crate::ade::CurveShape;
use crate::ade_aligned::ALIGNED_FOOTPRINT;
use crate::ade_constraint::{ConstraintKind, DimensionRecipe, ZONE_YELLOW, dimension_point_of};
use crate::ade_engine::EngineViewData;
use crate::ade_interview::{InterViewInfo, is_perpendicular, points_including_fungible_ones};
use crate::ade_modifiers::linear_of;

/// The step's footprint bit.
pub const REDUNDANT_FOOTPRINT: u64 = 0x80_0000;

/// How much the step lowers a dimension's priority, by default.
pub const REDUNDANT_PRIORITY: i64 = 50;

const LENGTH_TOLERANCE: f64 = 1e-6;
const AXIS_TOLERANCE: f64 = 1e-8;

/// What the walk keeps for one dimension point.
#[derive(Clone, Copy, Debug, Default)]
struct Record {
    /// On the current walk path.
    visited: bool,
    /// Fixed along a base axis the view does not show, along its first axis, along its second.
    fixed: [bool; 3],
    /// The dimension that fixed it along each of the view's axes.
    by: [Option<usize>; 2],
}

struct Walk<'a> {
    views: &'a [EngineViewData],
    recipe: &'a DimensionRecipe,
    info: InterViewInfo,
    records: Vec<Vec<Record>>,
}

fn flag_index(info: &InterViewInfo, view: usize, d3: i32) -> usize {
    match info.views[view].axis_of(d3) {
        Some(a) => a + 1,
        None => 0,
    }
}

impl Walk<'_> {
    fn better(&self, a: Option<usize>, b: Option<usize>) -> bool {
        // Whether `b` outranks `a` (a missing `a` never outranks; a missing `b` is outranked).
        match (a, b) {
            (None, _) => false,
            (Some(_), None) => true,
            (Some(x), Some(y)) => self.recipe.ranks_below(self.views, x, y),
        }
    }

    fn linear_ends(&self, m: usize) -> Option<(Option<usize>, Option<usize>)> {
        let l = linear_of(self.recipe, m)?;
        Some((
            dimension_point_of(self.views, l.start),
            dimension_point_of(self.views, l.end),
        ))
    }

    /// Walk from one dimension point along a base axis.
    fn propagate(&mut self, view: usize, dim: usize, d3: i32) {
        struct Frame {
            view: usize,
            dim: usize,
            map: Option<Vec<Vec<usize>>>,
        }
        let mut stack = vec![Frame {
            view,
            dim,
            map: None,
        }];
        while let Some(top) = stack.last_mut() {
            if let Some(map) = top.map.take() {
                for (w, pts) in map.iter().enumerate() {
                    for &p in pts {
                        self.records[w][p].visited = false;
                    }
                }
                stack.pop();
                continue;
            }
            let map = points_including_fungible_ones(&self.info, self.views, top.view, top.dim, d3);
            let mut best: Option<usize> = None;
            for (w, pts) in map.iter().enumerate() {
                let Some(a) = self.info.views[w].axis_of(d3) else {
                    continue;
                };
                for &p in pts {
                    if let Some(c) = self.records[w][p].by[a]
                        && (best.is_none() || self.better(best, Some(c)))
                    {
                        best = Some(c);
                    }
                }
            }
            let mut pairs: Vec<(usize, usize, usize, usize)> = Vec::new();
            for (w, pts) in map.iter().enumerate() {
                let Some(a) = self.info.views[w].axis_of(d3) else {
                    continue;
                };
                for &p in pts {
                    let r = &mut self.records[w][p];
                    r.visited = true;
                    r.fixed[a + 1] = true;
                    r.by[a] = best;
                }
                let axis = if a == 0 {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 1.0, 0.0]
                };
                for &p in pts {
                    for &m in &self.info.views[w].incident[p] {
                        let Some(l) = linear_of(self.recipe, m) else {
                            continue;
                        };
                        if !is_perpendicular(l.direction(self.views), axis) {
                            pairs.push((m, w, p, a));
                        }
                    }
                }
            }
            pairs.sort_by_key(|&(m, ..)| m);
            pairs.dedup_by_key(|&mut (m, ..)| m);
            pairs.sort_by(|x, y| {
                if self.recipe.ranks_below(self.views, y.0, x.0) {
                    Ordering::Less
                } else if self.recipe.ranks_below(self.views, x.0, y.0) {
                    Ordering::Greater
                } else {
                    Ordering::Equal
                }
            });
            let mut next = Vec::new();
            for (m, w, p, a) in pairs {
                let Some((s, e)) = self.linear_ends(m) else {
                    continue;
                };
                let other = if s == Some(p) { e } else { s };
                let Some(o) = other else {
                    continue;
                };
                if self.records[w][o].visited {
                    continue;
                }
                if self.recipe.constraints[m].footprint[0] & ALIGNED_FOOTPRINT != 0
                    && self.records[w][o].by[1 - a] == Some(m)
                {
                    continue;
                }
                let r = self.records[w][o];
                if !r.fixed[a + 1] {
                    let r = &mut self.records[w][o];
                    r.fixed[a + 1] = true;
                    r.by[a] = Some(m);
                    next.push((w, o));
                } else if r.by[a] != Some(m) && r.by[a].is_some() && self.better(r.by[a], Some(m)) {
                    self.records[w][o].by[a] = Some(m);
                    next.push((w, o));
                }
            }
            if let Some(top) = stack.last_mut() {
                top.map = Some(map);
            }
            if next.is_empty() {
                continue;
            }
            for (w, o) in next {
                stack.push(Frame {
                    view: w,
                    dim: o,
                    map: None,
                });
            }
        }
    }
}

/// The linear dimensions that fix the points.
fn needed_linear(views: &[EngineViewData], recipe: &DimensionRecipe) -> BTreeSet<usize> {
    let info = InterViewInfo::new(views, recipe);
    let records = views
        .iter()
        .map(|v| vec![Record::default(); v.dims.len()])
        .collect();
    let mut walk = Walk {
        views,
        recipe,
        info,
        records,
    };
    if let Some(first) = views.iter().position(|v| !v.dims.is_empty()) {
        for d3 in 0..3 {
            let k = flag_index(&walk.info, first, d3);
            walk.records[first][0].fixed[k] = true;
            walk.propagate(first, 0, d3);
        }
    }
    for w in 0..views.len() {
        for p in 0..views[w].dims.len() {
            for a in 0..2 {
                if !walk.records[w][p].fixed[a + 1] {
                    let d3 = walk.info.views[w].dirs[a];
                    let k = flag_index(&walk.info, w, d3);
                    walk.records[w][p].fixed[k] = true;
                    walk.propagate(w, p, d3);
                }
            }
        }
    }
    let mut kept = BTreeSet::new();
    for rs in &walk.records {
        for r in rs {
            kept.extend(r.by.iter().flatten().copied());
        }
    }
    kept
}

fn line_of(v: &EngineViewData, c: usize) -> Option<(cw_math::Point2, cw_math::Point2)> {
    match v.view.curves[c].shape {
        CurveShape::Line { start, end } => Some((start, end)),
        _ => None,
    }
}

fn parallel_to(d: (f64, f64), axis: (f64, f64)) -> bool {
    let l = (d.0 * d.0 + d.1 * d.1).sqrt();
    if l == 0.0 {
        return false;
    }
    ((d.0 / l) * axis.1 - (d.1 / l) * axis.0).abs() <= AXIS_TOLERANCE
}

fn oblique(v: &EngineViewData, c: usize) -> bool {
    match line_of(v, c) {
        Some((s, e)) => {
            let d = (e.x - s.x, e.y - s.y);
            !parallel_to(d, (1.0, 0.0)) && !parallel_to(d, (0.0, 1.0))
        }
        None => false,
    }
}

/// Length, angle to the sheet's x axis and midpoint of a straight edge.
fn line_measures(v: &EngineViewData, c: usize) -> (f64, f64, [f64; 2]) {
    let (s, e) = line_of(v, c).expect("a straight edge");
    let (dx, dy) = (e.x - s.x, e.y - s.y);
    let len = (dx * dx + dy * dy).sqrt();
    let angle = if len == 0.0 {
        0.0
    } else {
        (dx / len).clamp(-1.0, 1.0).acos()
    };
    (len, angle, [(s.x + e.x) / 2.0, (s.y + e.y) / 2.0])
}

fn point_less(a: [f64; 2], b: [f64; 2]) -> bool {
    for k in 0..2 {
        if (a[k] - b[k]).abs() > LENGTH_TOLERANCE {
            return a[k] < b[k];
        }
    }
    false
}

/// Whether the first edge comes before the second: shorter, then a larger angle, then a lower
/// midpoint.
fn first_line_first(v: &EngineViewData, a: usize, b: usize) -> bool {
    let (la, aa, ma) = line_measures(v, a);
    let (lb, ab, mb) = line_measures(v, b);
    if (la - lb).abs() > LENGTH_TOLERANCE {
        return la < lb;
    }
    if (aa - ab).abs() > LENGTH_TOLERANCE {
        return ab < aa;
    }
    point_less(ma, mb)
}

/// The angular dimensions that fix the slanted edges of one view.
fn needed_angular(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    view: usize,
    kept: &mut BTreeSet<usize>,
) {
    let v = &views[view];
    let lines: Vec<usize> = (0..v.view.curves.len())
        .filter(|&c| line_of(v, c).is_some())
        .collect();
    let mut owner: BTreeMap<usize, Option<usize>> = BTreeMap::new();
    if !lines.is_empty() && lines.iter().all(|&c| oblique(v, c)) {
        let mut root = lines[0];
        for &c in &lines[1..] {
            let (lr, ar, mr) = line_measures(v, root);
            let (lc, ac, mc) = line_measures(v, c);
            let switch = if (lr - lc).abs() > LENGTH_TOLERANCE {
                lr < lc
            } else if (ar - ac).abs() > LENGTH_TOLERANCE {
                ac < ar
            } else {
                point_less(mr, mc)
            };
            if switch {
                root = c;
            }
        }
        owner.insert(root, None);
    }
    let ranks_below = |a: Option<usize>, b: usize| match a {
        None => false,
        Some(x) => recipe.ranks_below(views, x, b),
    };
    for g in &recipe.groups {
        for &m in &g.members {
            let c = &recipe.constraints[m];
            if !DimensionRecipe::is_valid_constraint(views, c) || c.view() != view {
                continue;
            }
            let ConstraintKind::Angular(ad) = &c.kind else {
                continue;
            };
            let (l1, l2) = (ad.first, ad.second);
            let (o1, o2) = (oblique(v, l1), oblique(v, l2));
            if o1 != o2 {
                let t = if o1 { l1 } else { l2 };
                match owner.get(&t) {
                    None => {
                        owner.insert(t, Some(m));
                    }
                    Some(&cur) => {
                        if ranks_below(cur, m) {
                            owner.insert(t, Some(m));
                        }
                    }
                }
                continue;
            }
            if !o1 {
                continue;
            }
            match (owner.get(&l1).copied(), owner.get(&l2).copied()) {
                (None, None) => {
                    let t = if first_line_first(v, l1, l2) { l1 } else { l2 };
                    owner.insert(t, Some(m));
                }
                (None, Some(_)) => {
                    owner.insert(l1, Some(m));
                }
                (Some(_), None) => {
                    owner.insert(l2, Some(m));
                }
                (Some(v1), Some(v2)) => {
                    let second = match (v2, v1) {
                        (Some(_), None) => true,
                        (None, _) => false,
                        (Some(x), Some(y)) => recipe.ranks_below(views, x, y),
                    };
                    let chosen = if second { v2 } else { v1 };
                    if ranks_below(chosen, m) {
                        owner.insert(if second { l2 } else { l1 }, Some(m));
                    }
                }
            }
        }
    }
    kept.extend(owner.values().flatten().copied());
}

/// The redundancy step.
pub fn run_redundant_dimension_removal(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let mut kept = needed_linear(views, recipe);
    for view in 0..views.len() {
        needed_angular(views, recipe, view, &mut kept);
    }
    for g in 0..recipe.groups.len() {
        let members = recipe.groups[g].members.clone();
        if members.is_empty() || members.iter().any(|m| kept.contains(m)) {
            continue;
        }
        for m in members {
            let c = &mut recipe.constraints[m];
            if matches!(
                c.kind,
                ConstraintKind::Linear(_) | ConstraintKind::Angular(_)
            ) {
                c.set_zone(ZONE_YELLOW);
                c.decrease_priority(REDUNDANT_PRIORITY);
                c.set_footprint(&[REDUNDANT_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, PointRef, RecipeSettings, ZONE_GREEN,
    };
    use crate::ade_modifiers::tests::lines_view;

    fn rectangle() -> Vec<EngineViewData> {
        let mut v = lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0; 3], [10.0, 0.0, 0.0]),
            ((10.0, 0.0), (10.0, 5.0), [10.0, 0.0, 0.0], [10.0, 5.0, 0.0]),
            ((10.0, 5.0), (0.0, 5.0), [10.0, 5.0, 0.0], [0.0, 5.0, 0.0]),
            ((0.0, 5.0), (0.0, 0.0), [0.0, 5.0, 0.0], [0.0; 3]),
        ]);
        v.dims = crate::ade::dimension_points(&v.view);
        vec![v]
    }

    fn add(
        views: &[EngineViewData],
        r: &mut DimensionRecipe,
        a: usize,
        b: usize,
        direction: LinearDirection,
        priority: i64,
    ) -> usize {
        let mut c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: a },
            end: PointRef { view: 0, point: b },
            direction,
        }));
        c.priority = priority;
        r.add_dimension(views, c, None).unwrap();
        r.constraints.len() - 1
    }

    #[test]
    fn a_second_width_of_a_rectangle_is_redundant() {
        let views = rectangle();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let bottom = add(&views, &mut r, 0, 1, LinearDirection::X, 100);
        let top = add(&views, &mut r, 5, 4, LinearDirection::X, 10);
        let right = add(&views, &mut r, 2, 3, LinearDirection::Y, 100);
        run_redundant_dimension_removal(&views, &mut r);
        assert_eq!(r.constraints[bottom].zone, ZONE_GREEN);
        assert_eq!(r.constraints[right].zone, ZONE_GREEN);
        assert!(r.constraints[top].is_in_zone(ZONE_YELLOW));
        assert_eq!(r.constraints[top].priority, 10 - REDUNDANT_PRIORITY);
        assert_eq!(r.constraints[top].footprint[0], REDUNDANT_FOOTPRINT);
    }

    #[test]
    fn the_better_width_is_the_one_kept() {
        let views = rectangle();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let bottom = add(&views, &mut r, 0, 1, LinearDirection::X, 10);
        let top = add(&views, &mut r, 5, 4, LinearDirection::X, 100);
        run_redundant_dimension_removal(&views, &mut r);
        assert!(r.constraints[bottom].is_in_zone(ZONE_YELLOW));
        assert_eq!(r.constraints[top].zone, ZONE_GREEN);
    }
}

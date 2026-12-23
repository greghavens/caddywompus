//! Horizontal and vertical dimensions between a view's dimension points: chains, baselines
//! and the pairing of points that share a coordinate.

use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, FungibleConstraint, LinearDimension, LinearDirection,
    PointRef, ZONE_GREEN,
};
use crate::ade_engine::EngineViewData;

/// The tolerance two coordinates are the same within.
const COORDINATE_TOLERANCE: f64 = 1e-6;

/// Dimension points that share a coordinate along an axis, lowest coordinate first. The
/// key of each entry is the coordinate of the first point put in it.
#[must_use]
pub fn sort_dimension_points(
    view: &EngineViewData,
    axis: usize,
    points: &[usize],
) -> Vec<(f64, Vec<usize>)> {
    let mut out: Vec<(f64, Vec<usize>)> = Vec::new();
    for &d in points {
        let x = view.dims[d].position[axis];
        let at = out.partition_point(|(k, _)| !((k - x).abs() <= COORDINATE_TOLERANCE || x <= *k));
        if at < out.len() && !(COORDINATE_TOLERANCE < (x - out[at].0).abs() && x < out[at].0) {
            out[at].1.push(d);
        } else {
            out.insert(at, (x, vec![d]));
        }
    }
    out
}

/// What makes horizontal or vertical dimensions on one view.
#[derive(Clone, Debug)]
pub struct AxisAlignedHelper {
    /// The view entry.
    pub view: usize,
    /// 0 for dimensions along x, 1 along y.
    pub axis: usize,
    /// The view's dimension points sorted along the axis.
    sorted: Vec<(f64, Vec<usize>)>,
    /// The footprint the dimensions get.
    pub footprint: [u64; 4],
    /// The priority they get.
    pub priority: i64,
    /// The zone they get.
    pub zone: u8,
    /// Whether the start is put at the lower coordinate.
    pub allow_swap: bool,
    /// Whether the given points are used as they are, not every point at their coordinate.
    pub force_input: bool,
}

impl AxisAlignedHelper {
    /// A helper for one view and axis with the given footprint and priority.
    #[must_use]
    pub fn new(
        views: &[EngineViewData],
        view: usize,
        axis: usize,
        footprint: [u64; 4],
        priority: i64,
    ) -> AxisAlignedHelper {
        let all: Vec<usize> = (0..views[view].dims.len()).collect();
        AxisAlignedHelper {
            view,
            axis,
            sorted: sort_dimension_points(&views[view], axis, &all),
            footprint,
            priority,
            zone: ZONE_GREEN,
            allow_swap: true,
            force_input: false,
        }
    }

    fn direction(&self) -> LinearDirection {
        if self.axis == 0 {
            LinearDirection::X
        } else {
            LinearDirection::Y
        }
    }

    /// Every dimension point of the view at the same coordinate as `d`, or `d` alone.
    #[must_use]
    pub fn points_at_coordinate(&self, views: &[EngineViewData], d: usize) -> Vec<usize> {
        let x = views[self.view].dims[d].position[self.axis];
        let at = self
            .sorted
            .partition_point(|(k, _)| !((k - x).abs() <= COORDINATE_TOLERANCE || x <= *k));
        if let Some((k, list)) = self.sorted.get(at)
            && ((x - k).abs() <= COORDINATE_TOLERANCE || *k <= x)
        {
            return list.clone();
        }
        vec![d]
    }

    /// The point of `list` nearest `d` across the axis (the first of equals).
    fn nearest_across(&self, views: &[EngineViewData], d: usize, list: &[usize]) -> usize {
        let other = 1 - self.axis;
        let dims = &views[self.view].dims;
        let p = dims[d].position[other];
        let mut best = 0;
        let mut best_d = (dims[list[0]].position[other] - p).abs();
        for (i, &q) in list.iter().enumerate().skip(1) {
            let dd = (dims[q].position[other] - p).abs();
            if dd < best_d {
                best_d = dd;
                best = i;
            }
        }
        best
    }

    fn make(&self, views: &[EngineViewData], a: usize, b: usize, swap: bool) -> FungibleConstraint {
        let (s, e) = if swap { (b, a) } else { (a, b) };
        let dims = &views[self.view].dims;
        let point = |d: usize| PointRef {
            view: self.view,
            point: dims[d].points[0],
        };
        let mut c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: point(s),
            end: point(e),
            direction: self.direction(),
        }));
        c.priority = self.priority;
        c.set_footprint(&self.footprint);
        c.set_zone(self.zone);
        c
    }

    /// One group of dimensions between two sets of points: each point of the first with
    /// its nearest in the second, then each point of the second not yet used with its
    /// nearest in the first.
    pub fn create_between(
        &self,
        views: &[EngineViewData],
        recipe: &mut DimensionRecipe,
        a: &[usize],
        b: &[usize],
    ) -> Option<usize> {
        if a.is_empty() || b.is_empty() {
            return None;
        }
        let dims = &views[self.view].dims;
        let xa = dims[a[0]].position[self.axis];
        let xb = dims[b[0]].position[self.axis];
        if (xb - xa).abs() <= COORDINATE_TOLERANCE {
            return None;
        }
        let swap = self.allow_swap && xb < xa;
        let mut used = vec![false; b.len()];
        let mut out = Vec::new();
        for &p in a {
            let j = self.nearest_across(views, p, b);
            used[j] = true;
            out.push(self.make(views, p, b[j], swap));
        }
        for (j, &q) in b.iter().enumerate() {
            if !used[j] {
                let i = self.nearest_across(views, q, a);
                out.push(self.make(views, a[i], q, swap));
            }
        }
        recipe.add_and_merge_dimensions(views, out)
    }

    /// A dimension between two sets of points: unless the points are forced, between every
    /// point at the first set's coordinate and every point at the second's.
    pub fn create_and_add(
        &self,
        views: &[EngineViewData],
        recipe: &mut DimensionRecipe,
        a: &[usize],
        b: &[usize],
    ) -> Option<usize> {
        if a.is_empty() || b.is_empty() {
            return None;
        }
        if self.force_input {
            self.create_between(views, recipe, a, b)
        } else {
            let la = self.points_at_coordinate(views, a[0]);
            let lb = self.points_at_coordinate(views, b[0]);
            self.create_between(views, recipe, &la, &lb)
        }
    }
}

/// Dimensions along the helper's axis between a loop's points: a chain between each pair
/// of neighbouring coordinates, or a baseline from the first coordinate (or from `start`)
/// to each other one. The walk starts at the datum side.
pub fn generate_dimensions(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    helper: &AxisAlignedHelper,
    datum: i32,
    points: &[usize],
    chain: bool,
    start: &[usize],
) {
    if points.len() < 2 {
        return;
    }
    let mut nodes = sort_dimension_points(&views[helper.view], helper.axis, points);
    if nodes.len() < 2 {
        return;
    }
    let reverse = datum != 4
        && if helper.axis == 0 {
            datum == 1 || datum == 3
        } else {
            datum == 2 || datum == 3
        };
    if reverse {
        nodes.reverse();
    }
    let fixed = !(start.is_empty() || chain);
    let mut from_node = 0;
    let first = usize::from(!fixed);
    for i in first..nodes.len() {
        let from: &[usize] = if fixed { start } else { &nodes[from_node].1 };
        helper.create_and_add(views, recipe, from, &nodes[i].1);
        if recipe.is_limit_reached() {
            return;
        }
        if chain {
            from_node = i;
        }
    }
}

/// The first dimension point of a view at a position, if any.
#[must_use]
pub fn find_dimension_point(view: &EngineViewData, at: [f64; 3]) -> Option<usize> {
    view.dims.iter().position(|d| {
        let v = [
            d.position[0] - at[0],
            d.position[1] - at[1],
            d.position[2] - at[2],
        ];
        (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() <= 1e-6
    })
}

/// What one of the four axis steps makes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AxisStep {
    /// Dimensions along x (else along y).
    pub horizontal: bool,
    /// A chain (else a baseline).
    pub chain: bool,
    /// The step's footprint bit.
    pub footprint: u64,
}

/// The horizontal chain step.
pub const HORIZONTAL_CHAIN: AxisStep = AxisStep {
    horizontal: true,
    chain: true,
    footprint: 2,
};
/// The horizontal baseline step.
pub const HORIZONTAL_BASELINE: AxisStep = AxisStep {
    horizontal: true,
    chain: false,
    footprint: 4,
};
/// The vertical chain step.
pub const VERTICAL_CHAIN: AxisStep = AxisStep {
    horizontal: false,
    chain: true,
    footprint: 8,
};
/// The vertical baseline step.
pub const VERTICAL_BASELINE: AxisStep = AxisStep {
    horizontal: false,
    chain: false,
    footprint: 0x10,
};

/// Dimensions along an axis for every loop of a view, loop group by loop group. With a
/// fixed-point datum the baseline starts at the points at `datum_point`'s coordinate.
pub fn generate_view_dimensions(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    view: usize,
    step: AxisStep,
    datum_point: [f64; 3],
    priority: i64,
) {
    let datum = recipe.settings.datum;
    let helper = AxisAlignedHelper::new(
        views,
        view,
        usize::from(!step.horizontal),
        [step.footprint, 0, 0, 0],
        priority,
    );
    let vd = &views[view];
    let Some(loops) = &vd.loops else {
        return;
    };
    if vd.dims.is_empty() || loops.loops.is_empty() {
        return;
    }
    let start = if datum == 4 {
        find_dimension_point(vd, datum_point)
            .map(|d| helper.points_at_coordinate(views, d))
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    for group in &loops.same_loops {
        for &l in group {
            if let Some(lp) = loops.loops.get(l) {
                generate_dimensions(
                    views, recipe, &helper, datum, &lp.points, step.chain, &start,
                );
            }
        }
    }
}

/// Run one axis step over every view until the recipe is full. A baseline starts at the
/// recipe's fixed point of the view, a chain at the origin.
pub fn run_axis_step(
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
    step: AxisStep,
    priority: i64,
) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let point = if step.chain {
            [0.0; 3]
        } else {
            recipe
                .fixed_point(v)
                .map(|d| views[v].dims[d].position)
                .unwrap_or([0.0; 3])
        };
        generate_view_dimensions(views, recipe, v, step, point, priority);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_constraint::RecipeSettings;
    use crate::ade_engine::DimensionEngine;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    fn block_engine() -> DimensionEngine {
        let model = StaticModel::new("Part").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(10.0, 6.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let mut engine = DimensionEngine::new(&engine_view(&d, v).unwrap().unwrap());
        engine.initialize();
        engine
    }

    #[test]
    fn coordinates_within_the_tolerance_share_an_entry() {
        let e = block_engine();
        let all: Vec<usize> = (0..e.views[0].dims.len()).collect();
        let s = sort_dimension_points(&e.views[0], 0, &all);
        assert_eq!(s.len(), 2);
        assert!(s[0].0 < s[1].0);
        assert_eq!(s[0].1.len(), 2);
        assert_eq!(s[1].1.len(), 2);
    }

    #[test]
    fn a_horizontal_chain_on_a_block_is_one_group_of_both_edges() {
        let e = block_engine();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_axis_step(&e.views, &mut r, HORIZONTAL_CHAIN, 100);
        assert_eq!(r.groups.len(), 1);
        assert_eq!(r.groups[0].members.len(), 2);
        for &m in &r.groups[0].members {
            let c = &r.constraints[m];
            assert_eq!(c.priority, 100);
            assert_eq!(c.footprint, [2, 0, 0, 0]);
            let ConstraintKind::Linear(l) = &c.kind else {
                panic!("not linear");
            };
            assert!((l.measuring_distance(&e.views) - 100.0).abs() < 1e-9);
            let (a, b) = (
                crate::ade_constraint::position(&e.views, l.start),
                crate::ade_constraint::position(&e.views, l.end),
            );
            assert!(a[0] < b[0]);
        }
    }

    #[test]
    fn a_second_run_merges_into_the_same_group() {
        let e = block_engine();
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_axis_step(&e.views, &mut r, HORIZONTAL_CHAIN, 100);
        run_axis_step(&e.views, &mut r, HORIZONTAL_BASELINE, 100);
        assert_eq!(r.groups.len(), 1);
        assert_eq!(r.constraints.len(), 2);
        assert_eq!(r.constraints[0].footprint, [6, 0, 0, 0]);
        run_axis_step(&e.views, &mut r, VERTICAL_CHAIN, 100);
        assert_eq!(r.groups.len(), 2);
        let ConstraintKind::Linear(l) = &r.constraints[r.groups[1].members[0]].kind else {
            panic!("not linear");
        };
        assert!((l.measuring_distance(&e.views) - 60.0).abs() < 1e-9);
    }

    #[test]
    fn a_datum_on_the_right_walks_from_the_right() {
        let e = block_engine();
        let mut r = DimensionRecipe::new(RecipeSettings {
            datum: 1,
            ..RecipeSettings::default()
        });
        run_axis_step(&e.views, &mut r, HORIZONTAL_CHAIN, 100);
        let ConstraintKind::Linear(l) = &r.constraints[0].kind else {
            panic!("not linear");
        };
        let (a, b) = (
            crate::ade_constraint::position(&e.views, l.start),
            crate::ade_constraint::position(&e.views, l.end),
        );
        assert!(a[0] < b[0], "the start stays at the lower coordinate");
    }
}

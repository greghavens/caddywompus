//! Regions that keep dimensions in or out of parts of a view, and the step that moves the
//! dimensions they rule out to the red zone.
//!
//! A region set holds four lists of cell maps. A point is tested against them in a fixed
//! order, giving two flags: the first rules a dimension out when any of its points raises
//! it, the second only when every point does. A view shown in a detail view gets the filled
//! detail boundary as a hard exclusion (its dimensions inside the detail go); the detail
//! view gets the boundary's own cells as a soft exclusion (its dimensions touching the cut
//! go).

use std::collections::BTreeMap;

use crate::ade::{CurveShape, PointRole};
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, PointRef, ZONE_RED, dimension_point_of,
};
use crate::ade_engine::EngineViewData;
use crate::ade_linear::curve_end_point;
use crate::ade_loops::{dimension_point_lies_in_cellmap, point_lies_in_cellmap};
use crate::cellmap::{Cellmap, Resolution};

/// The region step's footprint bit.
pub const REGION_FOOTPRINT: u64 = 0x800_0000_0000;

/// How many points are taken along each circle or arc of a dimension.
const CURVE_SAMPLES: usize = 8;

/// The regions of one view.
#[derive(Clone, Debug, PartialEq)]
pub struct InclusionExclusionRegion {
    /// Areas a point must fall in, else it counts against the dimension (every point must).
    pub soft_inclusion: Vec<Cellmap>,
    /// Areas that clear the first flag.
    pub hard_inclusion: Vec<Cellmap>,
    /// Areas any point of a dimension may not touch.
    pub soft_exclusion: Vec<Cellmap>,
    /// Areas every point of a dimension may not fall in.
    pub hard_exclusion: Vec<Cellmap>,
    /// The cell size of the maps.
    pub resolution: Resolution,
}

/// The two flags of a point test.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RegionFlags {
    /// Rules the dimension out when any point raises it.
    pub any: bool,
    /// Rules the dimension out when every point raises it.
    pub all: bool,
}

impl InclusionExclusionRegion {
    /// Regions with no areas yet.
    #[must_use]
    pub fn new(resolution: Resolution) -> InclusionExclusionRegion {
        InclusionExclusionRegion {
            soft_inclusion: Vec::new(),
            hard_inclusion: Vec::new(),
            soft_exclusion: Vec::new(),
            hard_exclusion: Vec::new(),
            resolution,
        }
    }

    /// Add a hard exclusion made of these cells.
    pub fn add_hard_exclusion(&mut self, cells: &[crate::cellmap::AliveCell]) {
        self.hard_exclusion
            .push(Cellmap::from_alive_cells(self.resolution, cells, false));
    }

    /// Add a hard inclusion made of these cells.
    pub fn add_hard_inclusion(&mut self, cells: &[crate::cellmap::AliveCell]) {
        self.hard_inclusion
            .push(Cellmap::from_alive_cells(self.resolution, cells, false));
    }

    /// Add a soft exclusion made of these cells.
    pub fn add_soft_exclusion(&mut self, cells: &[crate::cellmap::AliveCell]) {
        self.soft_exclusion
            .push(Cellmap::from_alive_cells(self.resolution, cells, false));
    }

    /// Add a soft inclusion made of these cells.
    pub fn add_soft_inclusion(&mut self, cells: &[crate::cellmap::AliveCell]) {
        self.soft_inclusion
            .push(Cellmap::from_alive_cells(self.resolution, cells, false));
    }

    /// Whether any area is set.
    #[must_use]
    pub fn any_region_present(&self) -> bool {
        !self.soft_exclusion.is_empty()
            || !self.hard_exclusion.is_empty()
            || !self.soft_inclusion.is_empty()
            || !self.hard_inclusion.is_empty()
    }

    /// Update the flags for one point; `inside` says whether the point lies in a map.
    fn test(&self, flags: &mut RegionFlags, inside: impl Fn(&Cellmap) -> bool) {
        if !flags.any && !self.soft_inclusion.is_empty() {
            flags.all = !self.soft_inclusion.iter().any(&inside);
        }
        if !flags.all && self.hard_inclusion.iter().any(&inside) {
            flags.any = false;
        }
        if !flags.any && !self.soft_exclusion.is_empty() {
            flags.any = self.soft_exclusion.iter().any(&inside);
        }
        if !flags.all {
            for m in &self.hard_exclusion {
                flags.all = inside(m);
                if flags.all {
                    break;
                }
            }
        }
    }

    /// Update the flags for a sheet point.
    pub fn test_point(&self, flags: &mut RegionFlags, x: f64, y: f64) {
        let res = self.resolution.value;
        self.test(flags, |m| point_lies_in_cellmap(m, x, y, res));
    }

    /// Update the flags for a dimension point.
    pub fn test_dimension_point(&self, flags: &mut RegionFlags, view: &EngineViewData, dim: usize) {
        let res = self.resolution.value;
        self.test(flags, |m| {
            dimension_point_lies_in_cellmap(m, &view.view, &view.dims[dim], res)
        });
    }
}

/// The regions of a recipe, by view entry.
pub type RecipeRegions = BTreeMap<usize, InclusionExclusionRegion>;

/// Whether every sample of the curves, tested in order, rules the dimension out.
fn curves_ruled_out(
    region: &InclusionExclusionRegion,
    view: &EngineViewData,
    curves: &[usize],
) -> bool {
    let mut any = false;
    let mut all = true;
    for &c in curves {
        for p in view.view.curves[c].sample_points(CURVE_SAMPLES) {
            let mut f = RegionFlags { any, all: false };
            region.test_point(&mut f, p.x, p.y);
            any = f.any;
            if any {
                break;
            }
            all &= f.all;
        }
    }
    any || all
}

/// Whether the points, tested in order, rule the dimension out.
fn points_ruled_out(region: &InclusionExclusionRegion, points: &[[f64; 3]]) -> bool {
    let mut all = true;
    for p in points {
        let mut f = RegionFlags::default();
        region.test_point(&mut f, p[0], p[1]);
        if f.any {
            return true;
        }
        all &= f.all;
    }
    all
}

fn line_end_positions(view: &EngineViewData, curve: usize) -> Option<([f64; 3], [f64; 3])> {
    if !matches!(view.view.curves[curve].shape, CurveShape::Line { .. }) {
        return None;
    }
    let s = curve_end_point(view, curve, PointRole::Start)?;
    let e = curve_end_point(view, curve, PointRole::End)?;
    Some((view.view.points[s].position, view.view.points[e].position))
}

fn linear_ruled_out(
    region: &InclusionExclusionRegion,
    views: &[EngineViewData],
    start: PointRef,
    end: PointRef,
) -> bool {
    let mut start_flags = RegionFlags::default();
    if let Some(d) = dimension_point_of(views, start) {
        region.test_dimension_point(&mut start_flags, &views[start.view], d);
        if start_flags.any {
            return true;
        }
    }
    let mut end_flags = RegionFlags {
        any: start_flags.any,
        all: false,
    };
    if let Some(d) = dimension_point_of(views, end) {
        region.test_dimension_point(&mut end_flags, &views[end.view], d);
        if end_flags.any {
            return true;
        }
    }
    start_flags.all && end_flags.all
}

/// The region step: on every view with regions, each valid dimension the regions rule out
/// goes to the red zone (a locked one stays locked only).
pub fn dimension_region_based_filter(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    let regions = std::mem::take(&mut recipe.regions);
    for view in 0..views.len() {
        let Some(region) = regions.get(&view) else {
            continue;
        };
        if !region.any_region_present() {
            continue;
        }
        let mut members = Vec::new();
        for g in &recipe.groups {
            for &m in &g.members {
                if DimensionRecipe::is_valid_constraint(views, &recipe.constraints[m])
                    && recipe.constraints[m].view() == view
                {
                    members.push(m);
                }
            }
        }
        let v = &views[view];
        for m in members {
            let out = match &recipe.constraints[m].kind {
                ConstraintKind::Circular(c) => curves_ruled_out(region, v, &[c.curve]),
                ConstraintKind::HoleNote(n) => curves_ruled_out(region, v, &n.curves),
                ConstraintKind::Linear(l) => linear_ruled_out(region, views, l.start, l.end),
                ConstraintKind::Angular(a) => match line_end_positions(v, a.first) {
                    Some((s, e)) => points_ruled_out(region, &[s, e, s, e]),
                    None => false,
                },
            };
            if out {
                let c = &mut recipe.constraints[m];
                c.set_footprint(&[REGION_FOOTPRINT, 0, 0, 0]);
                c.set_zone(ZONE_RED);
            }
        }
    }
    recipe.regions = regions;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, RecipeSettings, ZONE_GREEN,
    };
    use crate::ade_modifiers::tests::lines_view;
    use crate::cellmap::{AliveCell, MapStrategy};

    fn two_edges() -> (Vec<EngineViewData>, DimensionRecipe) {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0; 3], [10.0, 0.0, 0.0]),
            ((50.0, 0.0), (60.0, 0.0), [50.0, 0.0, 0.0], [60.0, 0.0, 0.0]),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        for (a, b) in [(0, 1), (2, 3)] {
            let c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
                start: PointRef { view: 0, point: a },
                end: PointRef { view: 0, point: b },
                direction: LinearDirection::X,
            }));
            r.add_dimension(&views, c, None).unwrap();
        }
        (views, r)
    }

    fn cells(xs: impl Iterator<Item = i32>) -> Vec<AliveCell> {
        xs.map(|x| AliveCell::new(f64::from(x), 0.0, 1)).collect()
    }

    #[test]
    fn a_dimension_inside_a_hard_exclusion_goes_red() {
        let (views, mut r) = two_edges();
        let mut region = InclusionExclusionRegion::new(Resolution::new(1.0, MapStrategy::Round, 0));
        region.add_hard_exclusion(&cells(-2..=12));
        r.set_inclusion_exclusion_regions(0, region);
        dimension_region_based_filter(&views, &mut r);
        assert!(r.constraints[0].is_in_zone(ZONE_RED));
        assert_eq!(r.constraints[0].footprint[0], REGION_FOOTPRINT);
        assert_eq!(r.constraints[1].zone, ZONE_GREEN);
    }

    #[test]
    fn one_end_in_a_hard_exclusion_keeps_the_dimension() {
        let (views, mut r) = two_edges();
        let mut region = InclusionExclusionRegion::new(Resolution::new(1.0, MapStrategy::Round, 0));
        region.add_hard_exclusion(&cells(48..=52));
        r.set_inclusion_exclusion_regions(0, region);
        dimension_region_based_filter(&views, &mut r);
        assert_eq!(r.constraints[1].zone, ZONE_GREEN);
    }

    #[test]
    fn one_end_on_a_soft_exclusion_sends_the_dimension_red() {
        let (views, mut r) = two_edges();
        let mut region = InclusionExclusionRegion::new(Resolution::new(1.0, MapStrategy::Round, 0));
        region.add_soft_exclusion(&cells(59..=61));
        r.set_inclusion_exclusion_regions(0, region);
        dimension_region_based_filter(&views, &mut r);
        assert!(r.constraints[1].is_in_zone(ZONE_RED));
        assert_eq!(r.constraints[0].zone, ZONE_GREEN);
    }
}

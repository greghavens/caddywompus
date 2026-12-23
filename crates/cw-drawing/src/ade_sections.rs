//! The engine's unique-section step: each loop's map is searched for the part that repeats,
//! across the sheet, down it, or around a round loop, and the dimension points on that part
//! are recorded.

use crate::ade::{DimensionPoint, EngineView};
use crate::ade_loops::{
    LOOP_MASK, LoopData, dimension_point_lies_in_cellmap, masked_view_cellmap, view_resolution,
};
use crate::cellmap::{Cell, CellSize, Cellmap, MapStrategy, Resolution};
use crate::cellmap_utils::{
    CircularCheckLogic, explode_cellmap_into_connected_loops, find_unique_section_hz, is_circular,
    make_center_same, make_origin_same, split_into_unique_cellmaps, transpose, unwrap, wrap,
};

/// The score from which a round loop is searched around its centre.
const ROUND_SCORE: f64 = 90.0;

/// How much longer one side of a loop's map must be for it to count as long that way.
const SIDE_RATIO: f64 = 0.7;

/// The distance outside a section a point may lie and still belong to it.
const SECTION_SLACK: f64 = 0.5;

/// The direction a section was searched in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionDirection {
    /// Down the sheet (the map turned on its side first).
    Vertical = 0,
    /// Across the sheet.
    Horizontal = 1,
    /// Around the centre of a round loop.
    Circular = 2,
}

/// A repeating part of a loop.
#[derive(Clone, Debug, PartialEq)]
pub struct UniqueSection {
    /// The points across the repeating stretch, one list.
    pub sections: Vec<Vec<usize>>,
    /// The points lying on the section's map.
    pub points: Vec<usize>,
}

/// How a loop's map is searched.
#[derive(Clone, Copy)]
enum Search {
    Plain,
    Turned,
    Unrolled,
}

/// The section of one loop's map searched one way, if any.
fn section(
    view: &EngineView,
    dims: &[DimensionPoint],
    map: &Cellmap,
    points: &[usize],
    res: f64,
    search: Search,
) -> Option<UniqueSection> {
    let searched = match search {
        Search::Turned => transpose(map).ok()?,
        Search::Unrolled => unwrap(map, true).ok()?,
        Search::Plain => map.clone(),
    };
    let found = find_unique_section_hz(&searched, -1, 1).ok()??;
    let marked = match search {
        Search::Plain => found.marked.clone(),
        Search::Unrolled => {
            let mut wrapped = wrap(&found.marked).ok()?;
            make_center_same(map, &mut wrapped).ok()?;
            let mut copy = map.clone();
            make_origin_same(&mut copy, &mut wrapped).ok()?;
            wrapped
        }
        Search::Turned => transpose(&found.marked).ok()?,
    };
    if found.width == 0 {
        return None;
    }
    build_section(view, dims, points, res, found.width, &found.runs, &marked)
}

/// The points across the stretch the first run ends at, and the points on the section map;
/// none when either list is empty or there are fewer than two runs.
fn build_section(
    view: &EngineView,
    dims: &[DimensionPoint],
    points: &[usize],
    res: f64,
    width: u32,
    runs: &[(u32, Cell)],
    marked: &Cellmap,
) -> Option<UniqueSection> {
    if runs.len() < 2 {
        return None;
    }
    let first = runs[0].0 as i32;
    let start = f64::from((marked.min_x_loc() - width as i32 + first) as u32) * res;
    let end = f64::from((marked.min_x_loc() + first) as u32) * res;
    let across: Vec<usize> = points
        .iter()
        .copied()
        .filter(|&p| {
            let x = dims[p].position[0];
            start - SECTION_SLACK < x && x < end + SECTION_SLACK
        })
        .collect();
    let on_map: Vec<usize> = points
        .iter()
        .copied()
        .filter(|&p| dimension_point_lies_in_cellmap(marked, view, &dims[p], res))
        .collect();
    if across.is_empty() || on_map.is_empty() {
        return None;
    }
    Some(UniqueSection {
        sections: vec![across],
        points: on_map,
    })
}

/// The unique-section step on one view: one entry per loop, each the sections found for it
/// in the order they were found. A view whose maps no longer match its loops one for one
/// gets nothing.
#[must_use]
pub fn generate_unique_sections(
    view: &EngineView,
    dims: &[DimensionPoint],
    loops: &LoopData,
) -> Vec<Vec<(SectionDirection, UniqueSection)>> {
    let resolution = view_resolution(view, CellSize::Optimal);
    let res = Resolution::new(resolution, MapStrategy::Round, 0);
    let maps: Vec<Cellmap> = masked_view_cellmap(res, view, Cell(LOOP_MASK))
        .and_then(|m| explode_cellmap_into_connected_loops(&m).ok())
        .and_then(|m| split_into_unique_cellmaps(&m).ok())
        .unwrap_or_default();
    if loops.loops.is_empty() || maps.len() != loops.loops.len() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(maps.len());
    for (map, lp) in maps.iter().zip(&loops.loops) {
        let pts = &lp.points;
        let mut found = Vec::new();
        let round = is_circular(map, CircularCheckLogic::Penalised)
            .map(|(c, score, _)| c && ROUND_SCORE <= score)
            .unwrap_or(false);
        if round {
            if let Some(s) = section(view, dims, map, pts, resolution, Search::Unrolled) {
                found.push((SectionDirection::Circular, s));
            }
        } else {
            let rows = f64::from(map.rows());
            let cols = f64::from(map.cols());
            let (across, down) = if rows < cols * SIDE_RATIO {
                (true, false)
            } else if rows * SIDE_RATIO < cols {
                (false, true)
            } else {
                (true, true)
            };
            if across && let Some(s) = section(view, dims, map, pts, resolution, Search::Plain) {
                found.push((SectionDirection::Horizontal, s));
            }
            if down && let Some(s) = section(view, dims, map, pts, resolution, Search::Turned) {
                found.push((SectionDirection::Vertical, s));
            }
        }
        out.push(found);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::{dimension_points, engine_view};
    use crate::ade_loops::generate_loops;
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_math::Point2;

    #[test]
    fn every_loop_gets_an_entry_and_found_sections_hold_points() {
        let mut model = StaticModel::new("Part");
        for (i, body) in crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0)
            .into_iter()
            .enumerate()
        {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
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
        let ev = engine_view(&d, v).unwrap().unwrap();
        let dims = dimension_points(&ev);
        let loops = generate_loops(&ev, &dims);
        let sections = generate_unique_sections(&ev, &dims, &loops);
        assert_eq!(sections.len(), loops.loops.len());
        for found in &sections {
            for (_, s) in found {
                assert!(!s.points.is_empty());
                assert_eq!(s.sections.len(), 1);
                assert!(!s.sections[0].is_empty());
            }
        }
    }
}

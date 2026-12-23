//! The center-mark data step (phase 8): a dimension point at the centre of a circle that
//! carries a center mark learns the ends of the mark's lines, and linear dimensions to it then
//! start their extension lines from the nearest of those ends.

use crate::ade::{POINT_TOLERANCE, point_order};
use crate::ade_engine::EngineViewData;
use crate::drawing::Drawing;
use crate::view::CurveRef;

/// An end of a center mark's lines.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CenterMarkPoint {
    /// 1 for the lowest and highest ends, which horizontal dimensions start from; 2 for the
    /// leftmost and rightmost, which the others start from.
    pub kind: u8,
    /// Its sheet position (at depth 0).
    pub position: [f64; 3],
    /// The marked curve.
    pub curve: CurveRef,
    /// Which end, as [`crate::dimension::AttachRole::CenterMarkEnd`] numbers them.
    pub end: u8,
}

/// Give every dimension point of every view entry the ends of the center marks centred on it
/// (its position within 1e-6, depth included: a mark's centre lies at depth 0).
pub fn run_center_mark_data_step(drawing: &Drawing, views: &mut [EngineViewData]) {
    for vd in views.iter_mut() {
        let view = vd.view.view;
        let mut by_centre: Vec<([f64; 3], Vec<CenterMarkPoint>)> = Vec::new();
        for s in &drawing.sheets {
            for m in &s.content.center_marks {
                if m.curve.view != view {
                    continue;
                }
                let Some((c, ends)) = drawing.center_mark_ends(m.curve) else {
                    continue;
                };
                let key = [c.x, c.y, 0.0];
                let at = match by_centre
                    .iter()
                    .position(|(k, _)| point_order(k, &key, POINT_TOLERANCE).is_eq())
                {
                    Some(i) => i,
                    None => {
                        by_centre.push((key, Vec::new()));
                        by_centre.len() - 1
                    }
                };
                for (end, kind) in [(0u8, 2u8), (1, 2), (2, 1), (3, 1)] {
                    let p = ends[usize::from(end)];
                    by_centre[at].1.push(CenterMarkPoint {
                        kind,
                        position: [p.x, p.y, 0.0],
                        curve: m.curve,
                        end,
                    });
                }
            }
        }
        if by_centre.is_empty() {
            continue;
        }
        for d in &mut vd.dims {
            if let Some((_, list)) = by_centre
                .iter()
                .find(|(k, _)| point_order(k, &d.position, POINT_TOLERANCE).is_eq())
            {
                d.center_marks.clone_from(list);
            }
        }
    }
}

/// Where a linear dimension end at dimension point `d` starts its extension line: of the
/// point's center-mark ends of the kind the dimension uses (1 when horizontal, else 2), the
/// one strictly nearest `toward` (the first of equally near ones); none when it has none.
#[must_use]
pub fn nearest_end(
    d: &crate::ade::DimensionPoint,
    horizontal: bool,
    toward: [f64; 3],
) -> Option<CenterMarkPoint> {
    let kind = if horizontal { 1 } else { 2 };
    let mut best: Option<(f64, CenterMarkPoint)> = None;
    for e in d.center_marks.iter().filter(|e| e.kind == kind) {
        let dist = (0..3)
            .map(|i| (e.position[i] - toward[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        if best.is_none_or(|(b, _)| dist < b) {
            best = Some((dist, *e));
        }
    }
    best.map(|(_, e)| e)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::engine_view;
    use crate::ade_engine::{DimensionEngine, DimensionRunSettings};
    use crate::enums::{
        DrawingStandardTypes, DrawingUnitTypes, ViewCurveTypes, ViewOrientationTypes,
    };
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;
    use cw_brep::TemporaryBRepManager;
    use cw_math::{Point2, Point3};

    #[test]
    fn a_marked_centre_at_depth_zero_learns_the_mark_ends() {
        // A 1 cm cylinder whose top circle lies on z = 0, seen along z at 1:1: that circle
        // lies at depth 0, the bottom one 20 mm from it.
        let cylinder = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(5.0, 3.0, -2.0),
                1.0,
                Point3::new(5.0, 3.0, 0.0),
                1.0,
            )
            .unwrap();
        let model = StaticModel::new("Part").with_body(ModelBody::new("p", "c", cylinder));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        d.add_center_mark(s, circle).unwrap();
        let (c, ends) = d.center_mark_ends(circle).unwrap();
        let mut e = DimensionEngine::new(
            &engine_view(&d, v).unwrap().unwrap(),
            &DimensionRunSettings::defaults(true),
        );
        e.initialize_on(Some(&d));
        let marked: Vec<&crate::ade::DimensionPoint> = e.views[0]
            .dims
            .iter()
            .filter(|p| !p.center_marks.is_empty())
            .collect();
        assert_eq!(marked.len(), 1);
        let p = marked[0];
        assert!((p.position[0] - c.x).abs() < 1e-6 && (p.position[1] - c.y).abs() < 1e-6);
        assert!(p.position[2].abs() < 1e-6);
        let got: Vec<(u8, u8, [f64; 3])> = p
            .center_marks
            .iter()
            .map(|m| (m.end, m.kind, m.position))
            .collect();
        let want: Vec<(u8, u8, [f64; 3])> = [(0, 2), (1, 2), (2, 1), (3, 1)]
            .into_iter()
            .map(|(end, kind)| {
                let q = ends[usize::from(end)];
                (end, kind, [q.x, q.y, 0.0])
            })
            .collect();
        assert_eq!(got, want);
        // The arm ends are the centre plus or minus the circle's radius plus the extension.
        let reach = 10.0 + crate::view::center_extension_mm(d.standard());
        assert!((ends[3].y - c.y - reach).abs() < 1e-9 && (c.x - ends[0].x - reach).abs() < 1e-9);
        // A horizontal dimension toward a point up and to the right starts from the top end;
        // any other dimension toward it, from the right end.
        let toward = [c.x + 50.0, c.y + 30.0, 0.0];
        assert_eq!(nearest_end(p, true, toward).unwrap().end, 3);
        assert_eq!(nearest_end(p, false, toward).unwrap().end, 1);
    }
}

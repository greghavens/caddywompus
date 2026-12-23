//! The dimension engine's modifiers: the steps that run after every generator of a recipe,
//! reranking, moving between zones or merging the dimensions proposed.

use cw_math::{Tolerance, Vector3};

use crate::ade::{CurveShape, PointRole};
use crate::ade_constraint::{ConstraintKind, DimensionRecipe, ZONE_RED, dimension_point_of};
use crate::ade_engine::EngineViewData;
use crate::ade_linear::curve_end_point;
use crate::projection::EdgeCurve3;

/// The projected-and-3D length check's footprint bit.
pub const LENGTH_CHECK_FOOTPRINT: u64 = 0x80;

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

fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

/// The edge running between two dimension points: the first edge of the first point whose
/// two ends lie at the two points.
#[must_use]
pub fn edge_shared_by(view: &EngineViewData, a: usize, b: usize) -> Option<usize> {
    let dim_of = |p: usize| view.dims.iter().position(|d| d.points.contains(&p));
    for &p in &view.dims[a].points {
        let e = view.view.points[p].curve;
        let (Some(s), Some(t)) = (
            curve_end_point(view, e, PointRole::Start),
            curve_end_point(view, e, PointRole::End),
        ) else {
            continue;
        };
        let (Some(ds), Some(dt)) = (dim_of(s), dim_of(t)) else {
            continue;
        };
        if (ds == a && dt == b) || (ds == b && dt == a) {
            return Some(e);
        }
    }
    None
}

/// Whether a straight edge measured along `x` (`along_x`) or `y` shows its true length: an
/// edge that runs that way on the sheet but is longer in the model is foreshortened.
fn shows_true_length(view: &EngineViewData, edge: usize, along_x: bool) -> bool {
    let curve = &view.view.curves[edge];
    let EdgeCurve3::Line { start, end } = curve.model else {
        return true;
    };
    let CurveShape::Line { start: s, end: e } = curve.shape else {
        return true;
    };
    let d = Vector3::new(e.x - s.x, e.y - s.y, 0.0);
    let runs = if along_x {
        d.is_parallel_to_with(Vector3::X, AXIS)
    } else {
        d.is_parallel_to_with(Vector3::Y, AXIS)
    };
    if !runs {
        return true;
    }
    let projected = d.length();
    let full = (v3(end) - v3(start)).length();
    (full - projected).abs() <= 1e-6
}

/// The projected-and-3D length check: a horizontal or vertical dimension along an edge that
/// is foreshortened in the view is moved to the red zone.
pub fn run_projected_3d_length_check(views: &[EngineViewData], recipe: &mut DimensionRecipe) {
    for g in 0..recipe.groups.len() {
        for k in 0..recipe.groups[g].members.len() {
            let m = recipe.groups[g].members[k];
            let ConstraintKind::Linear(l) = recipe.constraints[m].kind else {
                continue;
            };
            let d = v3(l.direction(views));
            let along_x = d.is_parallel_to_with(Vector3::X, GLOBAL);
            let along_y = d.is_parallel_to_with(Vector3::Y, GLOBAL);
            if !along_x && !along_y {
                continue;
            }
            let (Some(a), Some(b)) = (
                dimension_point_of(views, l.start),
                dimension_point_of(views, l.end),
            ) else {
                continue;
            };
            let view = &views[l.start.view];
            let Some(e) = edge_shared_by(view, a, b) else {
                continue;
            };
            if !shows_true_length(view, e, along_x) {
                let c = &mut recipe.constraints[m];
                c.set_zone(ZONE_RED);
                c.set_footprint(&[LENGTH_CHECK_FOOTPRINT, 0, 0, 0]);
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::ade::{DimensionPoint, EngineView, ViewCurve, ViewPoint};
    use crate::ade_constraint::{
        FungibleConstraint, LinearDimension, LinearDirection, PointRef, RecipeSettings, ZONE_GREEN,
    };
    use crate::projection::CurveOrigin;
    use cw_math::Point2;

    /// A straight edge: its sheet ends, then its model ends.
    pub(crate) type TestLine = ((f64, f64), (f64, f64), [f64; 3], [f64; 3]);

    /// A view of straight edges.
    pub(crate) fn lines_view(lines: &[TestLine]) -> EngineViewData {
        let mut curves = Vec::new();
        let mut points = Vec::new();
        for (i, &(a, b, ma, mb)) in lines.iter().enumerate() {
            curves.push(ViewCurve {
                origin: CurveOrigin::Silhouette {
                    body: 0,
                    face: cw_topology::FaceId::new(0),
                },
                shape: CurveShape::Line {
                    start: Point2::new(a.0, a.1),
                    end: Point2::new(b.0, b.1),
                },
                model: EdgeCurve3::Line { start: ma, end: mb },
                visible: true,
                center: None,
                feature: None,
            });
            for (q, role) in [(a, PointRole::Start), (b, PointRole::End)] {
                points.push(ViewPoint {
                    position: [q.0, q.1, 0.0],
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

    fn along_x(views: &[EngineViewData], r: &mut DimensionRecipe, a: usize, b: usize) -> usize {
        let c = FungibleConstraint::new(ConstraintKind::Linear(LinearDimension {
            start: PointRef { view: 0, point: a },
            end: PointRef { view: 0, point: b },
            direction: LinearDirection::X,
        }));
        r.add_dimension(views, c, None).unwrap();
        r.constraints.len() - 1
    }

    #[test]
    fn a_dimension_along_a_foreshortened_edge_goes_red() {
        let views = vec![lines_view(&[
            ((0.0, 0.0), (10.0, 0.0), [0.0, 0.0, 0.0], [10.0, 0.0, 5.0]),
            ((0.0, 5.0), (10.0, 5.0), [0.0, 5.0, 0.0], [10.0, 5.0, 0.0]),
        ])];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        let short = along_x(&views, &mut r, 0, 1);
        let full = along_x(&views, &mut r, 2, 3);
        run_projected_3d_length_check(&views, &mut r);
        assert_eq!(r.constraints[short].zone, ZONE_GREEN | ZONE_RED);
        assert_eq!(r.constraints[short].footprint[0], LENGTH_CHECK_FOOTPRINT);
        assert_eq!(r.constraints[full].zone, ZONE_GREEN);
        assert_eq!(r.constraints[full].footprint[0], 0);
    }
}

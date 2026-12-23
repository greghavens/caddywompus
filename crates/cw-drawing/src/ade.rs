//! The automatic dimensioning engine: the view model it works on, built from a drawing view,
//! and the steps that run on it.
//!
//! A view hands the engine every model edge it shows, whole and placed on the sheet: lines and
//! circular arcs as such (by the shape they take on the sheet) and every other edge as a general
//! curve, each with the sheet points that can carry a dimension. The views projected from it
//! come along as child views.

use cw_math::{Point2, Vector3};
use cw_topology::EdgeId;

use crate::drawing::Drawing;
use crate::drawing::ViewId;
use crate::enums::{ViewOrientationTypes, ViewTypes};
use crate::error::DrawingResult;
use crate::geometry2d::ViewGeometry;
use crate::projection::EdgeCurve3;

/// The tolerance the engine compares sheet points with.
pub const POINT_TOLERANCE: f64 = 1e-6;

/// The tolerance two view directions are perpendicular or parallel within.
const DIRECTION_TOLERANCE: f64 = 1e-10;

/// Where on its curve a sheet point lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointRole {
    /// The start of the curve.
    Start,
    /// The end of the curve.
    End,
    /// The centre of a circular arc.
    Center,
}

/// A sheet point of an edge that can carry a dimension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewPoint {
    /// Position on the sheet (paper millimetres; `z` toward the viewer).
    pub position: [f64; 3],
    /// The curve the point belongs to (index into [`EngineView::curves`]).
    pub curve: usize,
    /// Where on the curve.
    pub role: PointRole,
    /// The model vertex at a start or end point (raw index), none for a centre.
    pub vertex: Option<u32>,
}

/// The shape an edge takes on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveShape {
    /// A straight segment.
    Line {
        /// Start point.
        start: Point2,
        /// End point.
        end: Point2,
    },
    /// A circular arc or a full circle.
    CircArc {
        /// Centre.
        center: Point2,
        /// Radius.
        radius: f64,
        /// Start point.
        start: Point2,
        /// End point.
        end: Point2,
        /// A full circle.
        closed: bool,
    },
    /// Any other curve.
    General(ViewGeometry),
}

/// One model edge as the engine sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewCurve {
    /// Body index of the view's design.
    pub body: usize,
    /// The model edge.
    pub edge: EdgeId,
    /// Its shape on the sheet.
    pub shape: CurveShape,
    /// The whole edge in 3D, placed on the sheet.
    pub model: EdgeCurve3,
    /// At least one piece of the edge is visible.
    pub visible: bool,
    /// The centre point of an arc (kept with the arc; in the view's point list only for a
    /// full circle).
    pub center: Option<ViewPoint>,
}

/// A view as the engine sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineView {
    /// The drawing view.
    pub view: ViewId,
    /// The views projected from it that the engine takes in.
    pub children: Vec<EngineView>,
    /// Its edges.
    pub curves: Vec<ViewCurve>,
    /// Its sheet points, in the order the edges give them.
    pub points: Vec<ViewPoint>,
    /// The direction the view looks along (from the eye to the target).
    pub direction: Vector3,
}

/// Whether a view is left out of the engine: an isometric view, or a view projected from
/// another along a direction neither perpendicular nor parallel to its parent's.
///
/// # Errors
/// An unknown view.
pub fn is_left_out(drawing: &Drawing, view: ViewId) -> DrawingResult<bool> {
    let v = drawing.view(view)?;
    if matches!(
        v.orientation,
        ViewOrientationTypes::IsoTopRight
            | ViewOrientationTypes::IsoTopLeft
            | ViewOrientationTypes::IsoBottomRight
            | ViewOrientationTypes::IsoBottomLeft
    ) {
        return Ok(true);
    }
    if v.view_type() == ViewTypes::Base {
        return Ok(false);
    }
    let Some(parent) = v.parent() else {
        return Ok(false);
    };
    let a = -v.frame().z;
    let b = -drawing.view(parent)?.frame().z;
    let perpendicular = a.dot(b).abs() <= DIRECTION_TOLERANCE;
    let parallel = a.cross(b).length() <= DIRECTION_TOLERANCE;
    Ok(!(perpendicular || parallel))
}

/// Builds the engine's view of a drawing view and of the views projected from it; none when
/// the view is left out (see [`is_left_out`]).
///
/// # Errors
/// An unknown view.
pub fn engine_view(drawing: &Drawing, view: ViewId) -> DrawingResult<Option<EngineView>> {
    if is_left_out(drawing, view)? {
        return Ok(None);
    }
    let v = drawing.view(view)?;
    let mut out = EngineView {
        view,
        children: Vec::new(),
        curves: Vec::new(),
        points: Vec::new(),
        direction: -v.frame().z,
    };
    for e in &v.edges {
        // Tangent edges carry no dimension.
        if e.tangent {
            continue;
        }
        let index = out.curves.len();
        let point = |p: Point2, z: f64, role: PointRole, vertex: Option<u32>| ViewPoint {
            position: [p.x, p.y, z],
            curve: index,
            role,
            vertex,
        };
        let (start_z, end_z, center_z) = match &e.curve {
            EdgeCurve3::Line { start, end } | EdgeCurve3::Other { start, end } => {
                (start[2], end[2], 0.0)
            }
            EdgeCurve3::Arc {
                center, start, end, ..
            } => (start[2], end[2], center[2]),
        };
        let (shape, points, center) = match &e.geometry {
            ViewGeometry::Line { start, end } => (
                CurveShape::Line {
                    start: *start,
                    end: *end,
                },
                vec![
                    point(*start, start_z, PointRole::Start, Some(e.start_vertex)),
                    point(*end, end_z, PointRole::End, Some(e.end_vertex)),
                ],
                None,
            ),
            ViewGeometry::Circle { center, radius } => {
                let c = point(*center, center_z, PointRole::Center, None);
                let on = Point2::new(center.x + radius, center.y);
                (
                    CurveShape::CircArc {
                        center: *center,
                        radius: *radius,
                        start: on,
                        end: on,
                        closed: true,
                    },
                    vec![c],
                    Some(c),
                )
            }
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let at =
                    |t: f64| Point2::new(center.x + radius * t.cos(), center.y + radius * t.sin());
                let (s, en) = (at(*start_angle), at(*end_angle));
                let c = point(*center, center_z, PointRole::Center, None);
                (
                    CurveShape::CircArc {
                        center: *center,
                        radius: *radius,
                        start: s,
                        end: en,
                        closed: false,
                    },
                    vec![
                        point(s, start_z, PointRole::Start, Some(e.start_vertex)),
                        point(en, end_z, PointRole::End, Some(e.end_vertex)),
                    ],
                    Some(c),
                )
            }
            other => (CurveShape::General(other.clone()), Vec::new(), None),
        };
        out.curves.push(ViewCurve {
            body: e.body,
            edge: e.edge,
            shape,
            model: e.curve.clone(),
            visible: e.visible,
            center,
        });
        out.points.extend(points);
    }
    let children: Vec<ViewId> = drawing
        .sheets
        .iter()
        .flat_map(|s| s.content.views.iter())
        .filter(|c| c.parent == Some(view))
        .map(|c| c.id)
        .collect();
    for c in children {
        if let Some(child) = engine_view(drawing, c)? {
            out.children.push(child);
        }
    }
    Ok(Some(out))
}

/// Orders two sheet points the engine's way: by `x`, then `y`, then `z`, each coordinate
/// counting as equal within `tol`.
#[must_use]
pub fn point_order(a: &[f64; 3], b: &[f64; 3], tol: f64) -> std::cmp::Ordering {
    for i in 0..3 {
        if (a[i] - b[i]).abs() > tol {
            return a[i].total_cmp(&b[i]);
        }
    }
    std::cmp::Ordering::Equal
}

/// A dimension point: the sheet points of a view that coincide.
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionPoint {
    /// The position of the first point met.
    pub position: [f64; 3],
    /// The coinciding points (indices into [`EngineView::points`]), in list order.
    pub points: Vec<usize>,
}

/// The first engine step: the dimension points of a view, one per set of coinciding sheet
/// points, in point order.
#[must_use]
pub fn dimension_points(view: &EngineView) -> Vec<DimensionPoint> {
    let mut out: Vec<DimensionPoint> = Vec::new();
    for (i, p) in view.points.iter().enumerate() {
        match out.binary_search_by(|d| point_order(&d.position, &p.position, POINT_TOLERANCE)) {
            Ok(k) => out[k].points.push(i),
            Err(k) => out.insert(
                k,
                DimensionPoint {
                    position: p.position,
                    points: vec![i],
                },
            ),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::SheetId;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;

    fn drawing(
        bodies: Vec<cw_brep::BRepBody>,
        orientation: ViewOrientationTypes,
    ) -> (Drawing, SheetId, ViewId) {
        let mut model = StaticModel::new("Part");
        for (i, body) in bodies.into_iter().enumerate() {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input.view_parameters.set_orientation(orientation).unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, s, v)
    }

    #[test]
    fn block_front_view_gives_four_corner_points_of_two_edges_each() {
        let (d, _, v) = drawing(
            vec![crate::test_support::block(10.0, 6.0, 2.0)],
            ViewOrientationTypes::Front,
        );
        let ev = engine_view(&d, v).unwrap().unwrap();
        let lines = ev
            .curves
            .iter()
            .filter(|c| matches!(c.shape, CurveShape::Line { .. }))
            .count();
        assert_eq!(lines, ev.curves.len());
        assert_eq!(ev.points.len(), 2 * ev.curves.len());
        let dp = dimension_points(&ev);
        assert_eq!(dp.len(), 4);
        for p in &dp {
            assert_eq!(p.points.len(), 2);
        }
        for w in dp.windows(2) {
            assert_eq!(
                point_order(&w[0].position, &w[1].position, POINT_TOLERANCE),
                std::cmp::Ordering::Less
            );
        }
        let (dx, dy) = (
            dp[3].position[0] - dp[0].position[0],
            dp[3].position[1] - dp[0].position[1],
        );
        assert!(
            (dx - 100.0).abs() < 1e-6 && (dy - 60.0).abs() < 1e-6,
            "{dx} {dy}"
        );
    }

    #[test]
    fn a_full_circle_gives_only_its_centre_and_an_arc_keeps_its_centre_off_the_list() {
        let (d, _, v) = drawing(
            crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0),
            ViewOrientationTypes::Front,
        );
        let ev = engine_view(&d, v).unwrap().unwrap();
        let circles: Vec<&ViewCurve> = ev
            .curves
            .iter()
            .filter(|c| matches!(c.shape, CurveShape::CircArc { closed: true, .. }))
            .collect();
        assert!(!circles.is_empty());
        for c in circles {
            let centre = c.center.unwrap();
            assert_eq!(centre.role, PointRole::Center);
            assert!(ev.points.contains(&centre));
        }
        assert!(ev.points.iter().all(|p| {
            p.role != PointRole::Center
                || matches!(
                    ev.curves[p.curve].shape,
                    CurveShape::CircArc { closed: true, .. }
                )
        }));
    }

    #[test]
    fn isometric_views_are_left_out() {
        let (d, _, v) = drawing(
            vec![crate::test_support::block(10.0, 6.0, 2.0)],
            ViewOrientationTypes::IsoTopRight,
        );
        assert!(engine_view(&d, v).unwrap().is_none());
    }

    #[test]
    fn points_within_the_tolerance_are_one_dimension_point() {
        let mk = |x: f64, y: f64| ViewPoint {
            position: [x, y, 0.0],
            curve: 0,
            role: PointRole::Start,
            vertex: None,
        };
        let ev = EngineView {
            view: ViewId(1),
            children: Vec::new(),
            curves: Vec::new(),
            points: vec![
                mk(1.0, 2.0),
                mk(0.0, 5.0),
                mk(1.0 + 5e-7, 2.0),
                mk(1.0, 1.0),
            ],
            direction: Vector3::new(0.0, 0.0, -1.0),
        };
        let dp = dimension_points(&ev);
        let groups: Vec<Vec<usize>> = dp.iter().map(|p| p.points.clone()).collect();
        assert_eq!(groups, vec![vec![1], vec![3], vec![0, 2]]);
    }
}

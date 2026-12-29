//! Center marks (drawing spec §14): crosses on circular view curves, placed by the API or
//! automatically from a view's center-mark options.

use cw_math::Point2;

use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::ViewCurveTypes;
use crate::error::{DrawingError, DrawingResult, rejected_index};
use crate::geometry2d::ViewGeometry;
use crate::view::{CurveRef, DrawingPoint, RoundKind};

/// The lines of a center mark at `center` on a circle of `radius` (paper mm), in drawing
/// order: per axis (X, then Y) a small cross line, then, on circles larger than the cross
/// plus the gap, the arm past the gap out to `extension` beyond the circle on the positive
/// side and on the negative side.
#[must_use]
pub(crate) fn mark_lines(center: Point2, radius: f64, extension: f64) -> Vec<(Point2, Point2)> {
    use crate::render::{CENTER_MARK_CROSS_MM, CENTER_MARK_GAP_MM};
    let half = CENTER_MARK_CROSS_MM / 2.0;
    let mut out = Vec::new();
    for dir in [cw_math::Vector2::X, cw_math::Vector2::Y] {
        out.push((center - dir * half, center + dir * half));
        if radius >= half + CENTER_MARK_GAP_MM {
            let from = half + CENTER_MARK_GAP_MM;
            let to = radius + extension;
            out.push((center + dir * from, center + dir * to));
            out.push((center - dir * from, center - dir * to));
        }
    }
    out
}

/// The ends of a center mark's lines a dimension may start from, in this order: leftmost
/// and rightmost (by x, a later point replacing an earlier one within 1e-6), lowest and
/// highest (by y, likewise).
#[must_use]
pub(crate) fn mark_ends(center: Point2, radius: f64, extension: f64) -> Option<[Point2; 4]> {
    fn put(map: &mut Vec<(f64, Point2)>, key: f64, p: Point2) {
        match map.iter_mut().find(|(k, _)| (k - key).abs() <= 1e-6) {
            Some(slot) => slot.1 = p,
            None => {
                let at = map.partition_point(|(k, _)| *k < key);
                map.insert(at, (key, p));
            }
        }
    }
    let (mut by_x, mut by_y) = (Vec::new(), Vec::new());
    for (a, b) in mark_lines(center, radius, extension) {
        put(&mut by_x, a.x, a);
        put(&mut by_x, b.x, b);
        put(&mut by_y, a.y, a);
        put(&mut by_y, b.y, b);
    }
    Some([
        by_x.first()?.1,
        by_x.last()?.1,
        by_y.first()?.1,
        by_y.last()?.1,
    ])
}

/// The centre and radius a center mark on a curve takes: an arc's or circle's own, or for
/// an arc-like spline its centre and the distance from there to its start.
fn mark_circle(geometry: &ViewGeometry) -> Option<(Point2, f64)> {
    let center = match geometry {
        ViewGeometry::Spline { center, .. } => *center,
        g => g.center(),
    }?;
    let radius = geometry
        .radius()
        // as a hypotenuse, so finite coordinates give a finite radius
        .or_else(|| {
            geometry
                .start_point()
                .map(|p| (p.x - center.x).hypot(p.y - center.y))
        })
        .unwrap_or(0.0);
    Some((center, radius))
}

impl Drawing {
    /// Where a center mark on `curve` is drawn (its centre, break-mapped) and its radius, for
    /// the first center mark on that curve.
    pub(crate) fn center_mark_on(&self, curve: CurveRef) -> Option<(Point2, f64)> {
        self.sheets.iter().find_map(|s| {
            let m = s.content.center_marks.iter().find(|m| m.curve == curve)?;
            let c = s
                .content
                .views
                .iter()
                .find(|v| v.id == curve.view)
                .map_or(m.center, |v| v.break_map(m.center));
            Some((c, m.radius))
        })
    }

    /// The ends of the center mark on `curve` (see [`mark_ends`]).
    pub(crate) fn center_mark_ends(&self, curve: CurveRef) -> Option<(Point2, [Point2; 4])> {
        let (c, r) = self.center_mark_on(curve)?;
        let ends = mark_ends(c, r, crate::view::center_extension_mm(self.standard()))?;
        Some((c, ends))
    }
}

/// One center mark.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CenterMark {
    pub(crate) id: EntityId,
    pub(crate) curve: CurveRef,
    /// Centre when created (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) center: Point2,
    /// Mark half-size (paper mm): the curve radius.
    pub(crate) radius: f64,
    pub(crate) automatic: bool,
}

impl CenterMark {
    /// The id.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The attachment curve.
    #[must_use]
    pub fn curve(&self) -> CurveRef {
        self.curve
    }

    /// The centre (paper mm).
    #[must_use]
    pub fn center_mm(&self) -> Point2 {
        self.center
    }

    /// The radius of the marked curve (paper mm).
    #[must_use]
    pub fn radius_mm(&self) -> f64 {
        self.radius
    }

    /// True for a mark generated from the view's options.
    #[must_use]
    pub fn is_automatic(&self) -> bool {
        self.automatic
    }
}

/// Whether the options ask for marks on a round of this kind (fillet radii in model cm).
fn round_wanted(
    options: &crate::settings::CenterMarkOptions,
    kind: RoundKind,
    radius_cm: f64,
) -> bool {
    match kind {
        RoundKind::Hole => options.is_applied_to_holes || options.is_applied_to_round_cuts,
        RoundKind::Boss => options.is_applied_to_round_extrudes,
        RoundKind::Fillet => options.fillet_in_range(radius_cm),
    }
}

/// Centres closer than this (paper mm) are the same mark.
const SAME_CENTER_MM: f64 = 1e-6;

impl Drawing {
    /// Number of center marks on a sheet (placed and automatic).
    pub fn center_mark_count(&self, sheet: SheetId) -> DrawingResult<usize> {
        Ok(self.sheet(sheet)?.content.center_marks.len())
    }

    /// The center mark at a position.
    pub fn center_mark_item(&self, sheet: SheetId, index: usize) -> DrawingResult<EntityId> {
        self.sheet(sheet)?
            .content
            .center_marks
            .get(index)
            .map(|m| m.id)
            .ok_or_else(rejected_index)
    }

    pub(crate) fn center_mark(&self, id: EntityId) -> DrawingResult<(SheetId, &CenterMark)> {
        self.sheets
            .iter()
            .find_map(|s| {
                s.content
                    .center_marks
                    .iter()
                    .find(|m| m.id == id)
                    .map(|m| (s.id, m))
            })
            .ok_or_else(DrawingError::deleted)
    }

    /// Adds a center mark to a circular curve (arc, circle or arc-like spline). A curve may
    /// carry any number of marks.
    pub fn add_center_mark(&mut self, sheet: SheetId, curve: CurveRef) -> DrawingResult<EntityId> {
        let circular = || DrawingError::bad_call("the attachment curve must be circular");
        let record = self
            .view(curve.view)
            .ok()
            .and_then(|v| v.curve(curve.handle));
        let Some(record) = record else {
            return Err(DrawingError::bad_call("the attachment curve is not valid"));
        };
        let kind = record.geometry.curve_type();
        if !matches!(
            kind,
            ViewCurveTypes::Arc | ViewCurveTypes::Circle | ViewCurveTypes::Spline
        ) {
            return Err(circular());
        }
        let (center, radius) = mark_circle(&record.geometry).ok_or_else(circular)?;
        self.sheet(sheet)?;
        if self.view_sheet(curve.view)? != sheet {
            return Err(circular());
        }
        let id = EntityId(self.next());
        self.sheet_mut(sheet)?
            .content
            .center_marks
            .push(CenterMark {
                id,
                curve,
                center,
                radius,
                automatic: false,
            });
        Ok(id)
    }

    /// The curve a center mark is attached to.
    pub fn center_mark_attachment_curve(&self, id: EntityId) -> DrawingResult<CurveRef> {
        let (_, m) = self.center_mark(id)?;
        if self.view(m.curve.view).is_err() {
            return Err(DrawingError::bad_call(
                "the view of the attachment curve cannot be found",
            ));
        }
        Ok(m.curve)
    }

    /// The centre recorded when the mark was created (document unit).
    pub fn center_mark_center_point(&self, id: EntityId) -> DrawingResult<DrawingPoint> {
        let (_, m) = self.center_mark(id)?;
        Ok(DrawingPoint::create(self.from_paper(m.center)))
    }

    /// Replaces a view's automatic center marks with those its options ask for: one per
    /// visible end-on circle of a qualifying kind; of concentric circles (a counterbore, a
    /// stepped boss) only the largest is marked. Hand-placed marks are moved to their
    /// curve's current centre and radius.
    pub(crate) fn refresh_automatic_center_marks(&mut self, view: ViewId) -> DrawingResult<()> {
        let sheet = self.view_sheet(view)?;
        let v = self.view(view)?;
        let options = v.center_marks;
        let mut wanted: Vec<(CurveRef, Point2, f64, RoundKind)> = Vec::new();
        for c in v.curves.iter().filter(|c| c.visible) {
            let Some((kind, radius_cm)) = c.round else {
                continue;
            };
            let Some(center) = c.geometry.center() else {
                continue;
            };
            let r = CurveRef {
                view,
                handle: c.handle,
            };
            let radius = c.geometry.radius().unwrap_or(0.0);
            if !round_wanted(&options, kind, radius_cm) {
                continue;
            }
            match wanted
                .iter_mut()
                .find(|w| w.1.distance_to(center) <= SAME_CENTER_MM)
            {
                Some(w) => {
                    if radius > w.2 {
                        *w = (r, center, radius, kind);
                    }
                }
                None => wanted.push((r, center, radius, kind)),
            }
        }
        let keep: Vec<(CurveRef, Point2, f64)> = wanted
            .into_iter()
            .map(|(r, c, rad, _)| (r, c, rad))
            .collect();
        // a hand-placed mark follows the curve it is attached to, wherever and at whatever
        // size the view draws that curve now
        let attached: Vec<(u64, Point2, f64)> = v
            .curves
            .iter()
            .filter_map(|c| {
                let (center, radius) = mark_circle(&c.geometry)?;
                Some((c.handle, center, radius))
            })
            .collect();
        let ids: Vec<EntityId> = keep.iter().map(|_| EntityId(self.next())).collect();
        let content = &mut self.sheet_mut(sheet)?.content;
        for m in content
            .center_marks
            .iter_mut()
            .filter(|m| !m.automatic && m.curve.view == view)
        {
            if let Some((_, center, radius)) = attached.iter().find(|(h, ..)| *h == m.curve.handle)
            {
                // a mark a file could not hold fails the redraw, which is then undone
                if !(center.x.is_finite() && center.y.is_finite() && radius.is_finite()) {
                    return Err(DrawingError::bad_call(
                        "the view's scale makes its geometry too large to draw",
                    ));
                }
                m.center = *center;
                m.radius = *radius;
            }
        }
        content
            .center_marks
            .retain(|m| !(m.automatic && m.curve.view == view));
        for ((curve, center, radius), id) in keep.into_iter().zip(ids) {
            content.center_marks.push(CenterMark {
                id,
                curve,
                center,
                radius,
                automatic: true,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::settings::CenterMarkOptions;
    use cw_brep::TemporaryBRepManager;
    use cw_math::Point3;

    fn drawing_with_cylinder() -> (Drawing, ViewId) {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let cyl = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                2.0,
                Point3::new(0.0, 0.0, 3.0),
                2.0,
            )
            .unwrap();
        let model = StaticModel::new("Pin")
            .with_body(ModelBody::new("Body1", "Pin", cyl))
            .into_ref();
        d.set_model_reference(model, None);
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 100.0)));
        input.view_parameters.set_scale_value(1.0).unwrap();
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        let sheet = d.active_sheet();
        let v = d.add_base_view(sheet, &input).unwrap();
        (d, v)
    }

    #[test]
    fn marks_attach_to_circles_only() {
        let (mut d, v) = drawing_with_cylinder();
        let sheet = d.active_sheet();
        let curves = d.view_curves(v).unwrap();
        let circle = *curves
            .iter()
            .find(|c| d.curve_type(**c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let m = d.add_center_mark(sheet, circle).unwrap();
        assert_eq!(d.center_mark_count(sheet).unwrap(), 1);
        assert_eq!(d.center_mark_attachment_curve(m).unwrap(), circle);
        let c = d.center_mark_center_point(m).unwrap().coordinate();
        assert!((c.x - 100.0).abs() < 1e-6 && (c.y - 100.0).abs() < 1e-6);
        // A second mark on the same curve is allowed.
        d.add_center_mark(sheet, circle).unwrap();
        assert_eq!(d.center_mark_count(sheet).unwrap(), 2);
        assert!(d.center_mark_item(sheet, 2).is_err());
        let bogus = CurveRef {
            view: v,
            handle: 999_999,
        };
        assert!(
            d.add_center_mark(sheet, bogus)
                .unwrap_err()
                .message()
                .contains("not valid")
        );
    }

    #[test]
    fn a_hand_placed_mark_follows_its_circle_through_a_scale_change() {
        // two pins side by side, so a circle sits away from the view's center
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let pin = |x: f64| {
            TemporaryBRepManager::get()
                .create_cylinder_or_cone(
                    Point3::new(x, 0.0, 0.0),
                    1.0,
                    Point3::new(x, 0.0, 2.0),
                    1.0,
                )
                .unwrap()
        };
        let model = StaticModel::new("Pins")
            .with_body(ModelBody::new("A", "Pins", pin(0.0)))
            .with_body(ModelBody::new("B", "Pins", pin(4.0)))
            .into_ref();
        d.set_model_reference(model, None);
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 100.0)));
        input.view_parameters.set_scale_value(1.0).unwrap();
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        let sheet = d.active_sheet();
        let v = d.add_base_view(sheet, &input).unwrap();
        let circle = *d
            .view_curves(v)
            .unwrap()
            .iter()
            .filter(|c| d.curve_type(**c).unwrap() == ViewCurveTypes::Circle)
            .max_by(|a, b| {
                let x = |c: &CurveRef| d.curve_center_point(*c).unwrap().unwrap().coordinate().x;
                x(a).total_cmp(&x(b))
            })
            .unwrap();
        let m = d.add_center_mark(sheet, circle).unwrap();
        let check = |d: &Drawing| {
            let mark = d
                .sheet(sheet)
                .unwrap()
                .content
                .center_marks
                .iter()
                .find(|x| x.id == m)
                .cloned()
                .unwrap();
            let g = &d
                .view(v)
                .unwrap()
                .curves
                .iter()
                .find(|c| c.handle == circle.handle)
                .unwrap()
                .geometry;
            assert!(mark.center.distance_to(g.center().unwrap()) < 1e-9);
            assert!((mark.radius - g.radius().unwrap()).abs() < 1e-9);
        };
        check(&d);
        let before = d.center_mark_center_point(m).unwrap().coordinate();
        // drawn again from the design
        assert!(d.set_view_scale_from_editor(v, 2.0, None).unwrap());
        check(&d);
        assert!(
            d.center_mark_center_point(m)
                .unwrap()
                .coordinate()
                .distance_to(before)
                > 1.0
        );
        // and from the geometry as opened, without the design
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let mut back = Drawing::from_bytes(&bytes).unwrap().0;
        assert!(back.set_view_scale_from_editor(v, 0.5, None).unwrap());
        check(&back);
    }

    #[test]
    fn a_hand_placed_mark_on_an_arc_like_spline_keeps_its_radius_when_drawn_again() {
        let (mut d, v) = drawing_with_cylinder();
        let sheet = d.active_sheet();
        let circle = *d
            .view_curves(v)
            .unwrap()
            .iter()
            .find(|c| d.curve_type(**c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        // the same circle as an arc-like spline through four of its points
        let center = Point2::new(30.0, 40.0);
        let spline = |r: f64| ViewGeometry::Spline {
            points: (0..4)
                .map(|i| {
                    let a = f64::from(i) * std::f64::consts::FRAC_PI_2;
                    Point2::new(center.x + r * a.cos(), center.y + r * a.sin())
                })
                .collect(),
            center: Some(center),
            fit: None,
            nurbs: None,
        };
        let set = |d: &mut Drawing, g: ViewGeometry| {
            d.view_mut(v)
                .unwrap()
                .curves
                .iter_mut()
                .find(|c| c.handle == circle.handle)
                .unwrap()
                .geometry = g;
        };
        set(&mut d, spline(2.5));
        let m = d.add_center_mark(sheet, circle).unwrap();
        // drawn again at twice the size
        set(&mut d, spline(5.0));
        d.refresh_automatic_center_marks(v).unwrap();
        let mark = d
            .sheet(sheet)
            .unwrap()
            .content
            .center_marks
            .iter()
            .find(|x| x.id == m)
            .cloned()
            .unwrap();
        assert!(mark.center.distance_to(center) < 1e-12);
        assert!((mark.radius - 5.0).abs() < 1e-12);

        // a spline so large its squared radius overflows still gives its finite radius
        set(&mut d, spline(1e160));
        d.refresh_automatic_center_marks(v).unwrap();
        let radius = |d: &Drawing| {
            d.sheet(sheet)
                .unwrap()
                .content
                .center_marks
                .iter()
                .find(|x| x.id == m)
                .unwrap()
                .radius
        };
        assert!((radius(&d) / 1e160 - 1.0).abs() < 1e-12);
        // and a mark that could not be saved fails the redraw
        set(
            &mut d,
            ViewGeometry::Spline {
                points: vec![Point2::new(f64::MAX, 0.0), Point2::new(-f64::MAX, 0.0)],
                center: Some(Point2::new(f64::INFINITY, 0.0)),
                fit: None,
                nurbs: None,
            },
        );
        assert!(d.refresh_automatic_center_marks(v).is_err());
    }

    #[test]
    fn automatic_marks_follow_the_options() {
        let (mut d, v) = drawing_with_cylinder();
        let sheet = d.active_sheet();
        // The cylinder's end disk is a boss.
        let mut o = CenterMarkOptions {
            is_applied_to_holes: true,
            ..CenterMarkOptions::default()
        };
        d.set_view_center_mark_options(v, o).unwrap();
        assert_eq!(d.center_mark_count(sheet).unwrap(), 0);
        o.is_applied_to_round_extrudes = true;
        d.set_view_center_mark_options(v, o).unwrap();
        assert_eq!(d.center_mark_count(sheet).unwrap(), 1);
        let m = d.center_mark_item(sheet, 0).unwrap();
        assert!(d.center_mark(m).unwrap().1.is_automatic());
        d.set_view_center_mark_options(v, CenterMarkOptions::default())
            .unwrap();
        assert_eq!(d.center_mark_count(sheet).unwrap(), 0);
    }
}

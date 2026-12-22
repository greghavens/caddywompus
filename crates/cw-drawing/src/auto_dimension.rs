//! Automatic dimensioning, sheet tidy-up and automatic view breaks (drawing spec §10.2, §13.4,
//! §13.5).
//!
//! Auto-dimension works on the key points of a view's visible curves (line and arc ends,
//! circle and arc centres, and the extreme points of round curves where their tangent runs
//! across the measuring axis). Each strategy turns them into associative dimensions:
//! dimensions refer to curves, so they follow later design changes like hand-made ones.

use cw_math::{Point2, Vector2};

use crate::dimension::{AttachRole, Attachment, DimensionKind, DimensionStyle};
use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{DatumPositionsTypes, DimensionStrategyTypes, DrawingStandardTypes, ViewTypes};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status};
use crate::geometry2d::ViewGeometry;
use crate::view::CurveRef;

/// Distance (mm, paper) kept between parallel rows of dimensions when they are arranged:
/// 0.375 inch.
pub const ROW_PITCH_MM: f64 = 9.525;
/// Shortest leader (mm, paper) of a radius or diameter dimension after tidy-up: 0.75 inch.
pub const MIN_LEADER_MM: f64 = 19.05;
/// Angle of the leader of an automatic diameter dimension.
pub const DIAMETER_LEADER_ANGLE: f64 = std::f64::consts::FRAC_PI_6;
/// Samples per curve of the symmetry test.
const SYMMETRY_SAMPLES: u32 = 24;

/// Auto-break: a stretch must cover this share of the view's length to count (percent).
pub const MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE: f64 = 10.0;
/// Auto-break: the counted stretches together must cover this share (percent).
pub const MINIMUM_TOTAL_BREAK_PERCENTAGE: f64 = 25.0;
/// Auto-break: the long side is shortened to this multiple of the short side.
pub const FINAL_ASPECT_RATIO: f64 = 1.0;
/// Auto-break: cells along the longest view of a chain.
const BREAK_CELLS: f64 = 512.0;

/// The gap (mm) left between the two halves of a break: 6 mm on metric drawings, 6 mm
/// expressed in inches (0.2362204724 in) on inch drawings.
#[must_use]
pub fn break_gap_mm(standard: DrawingStandardTypes) -> f64 {
    match standard {
        DrawingStandardTypes::Iso => 6.0,
        DrawingStandardTypes::Asme => 0.236_220_472_4 * 25.4,
    }
}

/// Input of [`Drawing::auto_dimension`] (§13.4).
#[derive(Clone, Debug, PartialEq, Default)]
pub struct AutoDimensionInput {
    strategy: DimensionStrategyTypes,
    datum: DatumPositionsTypes,
    view: Option<ViewId>,
}

impl AutoDimensionInput {
    /// The strategy (default overall).
    #[must_use]
    pub fn dimension_strategy(&self) -> DimensionStrategyTypes {
        self.strategy
    }

    /// Sets the strategy.
    pub fn set_dimension_strategy(&mut self, value: DimensionStrategyTypes) {
        self.strategy = value;
    }

    /// The datum corner (default bottom-left); used by the baseline and ordinate strategies.
    #[must_use]
    pub fn datum_location(&self) -> DatumPositionsTypes {
        self.datum
    }

    /// Sets the datum corner.
    pub fn set_datum_location(&mut self, value: DatumPositionsTypes) {
        self.datum = value;
    }

    /// The target view (none: chosen by the sheet).
    #[must_use]
    pub fn view(&self) -> Option<ViewId> {
        self.view
    }

    /// Sets the target view; `None` is refused.
    pub fn set_view(&mut self, view: Option<ViewId>) -> DrawingResult<()> {
        let Some(v) = view else {
            return Err(crate::error::rejected_value());
        };
        self.view = Some(v);
        Ok(())
    }
}

/// True when a strategy measures from a datum corner.
#[must_use]
pub fn datum_applicable(strategy: DimensionStrategyTypes) -> bool {
    matches!(
        strategy,
        DimensionStrategyTypes::Ordinate
            | DimensionStrategyTypes::SymmetricWithOrdinate
            | DimensionStrategyTypes::Baseline
            | DimensionStrategyTypes::SymmetricWithBaseline
    )
}

/// A key point of a view and how to attach to it.
#[derive(Clone, Copy, Debug)]
struct KeyPoint {
    at: Attachment,
    p: Point2,
}

/// A round curve of a view: the curve, its centre and radius (paper mm), and whether it is
/// a full circle.
type RoundCurve = (CurveRef, Point2, f64, bool);

/// The key points of a view's visible curves, plus the round curves (with centre and radius).
fn key_points(drawing: &Drawing, view: ViewId) -> DrawingResult<(Vec<KeyPoint>, Vec<RoundCurve>)> {
    let v = drawing.view(view)?;
    let mut pts = Vec::new();
    let mut rounds = Vec::new();
    for c in v.curves().iter().filter(|c| c.is_visible()) {
        let r = CurveRef {
            view,
            handle: c.handle(),
        };
        let g = c.geometry();
        let mut push = |role: AttachRole| {
            if let Some(p) = match role {
                AttachRole::Start => g.start_point(),
                AttachRole::End => g.end_point(),
                AttachRole::Center => g.center(),
                AttachRole::Mid => g.mid_point(),
                AttachRole::Parameter(t) => g.point_at(t),
            } {
                pts.push(KeyPoint {
                    at: Attachment { curve: r, role },
                    p,
                });
            }
        };
        match g {
            ViewGeometry::Line { .. } | ViewGeometry::Polyline { .. } => {
                push(AttachRole::Start);
                push(AttachRole::End);
            }
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                push(AttachRole::Start);
                push(AttachRole::End);
                push(AttachRole::Center);
                // Quadrant points inside the sweep (tangent across an axis).
                for k in 0..8 {
                    let a = f64::from(k) * std::f64::consts::FRAC_PI_2;
                    if a > *start_angle + 1e-9 && a < *end_angle - 1e-9 {
                        push(AttachRole::Parameter(
                            (a - start_angle) / (end_angle - start_angle),
                        ));
                    }
                }
                rounds.push((r, *center, *radius, false));
            }
            ViewGeometry::Circle { center, radius } => {
                push(AttachRole::Center);
                for k in 0..4 {
                    push(AttachRole::Parameter(f64::from(k) / 4.0));
                }
                rounds.push((r, *center, *radius, true));
            }
            ViewGeometry::Ellipse { .. } | ViewGeometry::Spline { .. } => {
                push(AttachRole::Start);
                push(AttachRole::End);
            }
        }
    }
    Ok((pts, rounds))
}

/// Distinct coordinate values along one axis with a representative key point each, sorted
/// ascending.
fn distinct(points: &[KeyPoint], along_x: bool) -> Vec<KeyPoint> {
    let coord = |k: &KeyPoint| if along_x { k.p.x } else { k.p.y };
    let mut sorted: Vec<KeyPoint> = points.to_vec();
    sorted.sort_by(|a, b| coord(a).total_cmp(&coord(b)));
    let mut out: Vec<KeyPoint> = Vec::new();
    for k in sorted {
        if out
            .last()
            .is_none_or(|l| (coord(&k) - coord(l)).abs() > 1e-3)
        {
            out.push(k);
        }
    }
    out
}

/// Whether a view's visible curves are mirror-symmetric about the vertical (`mirror_x`) or
/// horizontal centre line of their extent: every sample of every curve, mirrored, lies on
/// some visible curve.
fn symmetric(drawing: &Drawing, view: ViewId, mirror_x: bool) -> bool {
    let Ok(v) = drawing.view(view) else {
        return false;
    };
    let Some((lo, hi)) = v.extent_mm() else {
        return false;
    };
    let tol = 1e-4 * lo.distance_to(hi) + 1e-6;
    let curves: Vec<&ViewGeometry> = v
        .curves()
        .iter()
        .filter(|c| c.is_visible())
        .map(|c| c.geometry())
        .collect();
    let mirror = |p: Point2| {
        if mirror_x {
            Point2::new(lo.x + hi.x - p.x, p.y)
        } else {
            Point2::new(p.x, lo.y + hi.y - p.y)
        }
    };
    curves.iter().all(|g| {
        (0..=SYMMETRY_SAMPLES).all(|i| {
            g.point_at(f64::from(i) / f64::from(SYMMETRY_SAMPLES))
                .is_none_or(|p| {
                    let m = mirror(p);
                    curves.iter().any(|h| h.distance_to(m) <= tol)
                })
        })
    })
}

/// Where dimension rows go for a view.
struct Layout {
    lo: Point2,
    hi: Point2,
    style: DimensionStyle,
    /// Horizontal rows go below (true) or above the view.
    below: bool,
    /// Vertical rows go left (true) or right of the view.
    left: bool,
}

impl Layout {
    /// Placement of the `k`-th horizontal row.
    fn row(&self, k: usize, x: f64) -> Point2 {
        let d = self.style.row_spacing + ROW_PITCH_MM * k as f64;
        if self.below {
            Point2::new(x, self.lo.y - d)
        } else {
            Point2::new(x, self.hi.y + d)
        }
    }

    /// Placement of the `k`-th vertical column.
    fn column(&self, k: usize, y: f64) -> Point2 {
        let d = self.style.row_spacing + ROW_PITCH_MM * k as f64;
        if self.left {
            Point2::new(self.lo.x - d, y)
        } else {
            Point2::new(self.hi.x + d, y)
        }
    }
}

impl Drawing {
    /// A fresh auto-dimension input.
    pub fn create_auto_dimension_input(&self, sheet: SheetId) -> DrawingResult<AutoDimensionInput> {
        self.sheet(sheet)?;
        Ok(AutoDimensionInput::default())
    }

    /// The view chain auto-dimension works on: the base view of the given (or chosen) view and
    /// every view projected from it.
    fn auto_dimension_chain(
        &self,
        sheet: SheetId,
        input: &AutoDimensionInput,
    ) -> DrawingResult<Vec<ViewId>> {
        let views = &self.sheet(sheet)?.content.views;
        let target = match input.view {
            Some(v) => Some(v),
            None => {
                let bases: Vec<ViewId> = views
                    .iter()
                    .filter(|v| v.view_type() == ViewTypes::Base)
                    .map(|v| v.id())
                    .collect();
                if views.len() >= 2 || bases.len() == 1 {
                    bases.first().copied()
                } else {
                    None
                }
            }
        };
        let Some(mut target) = target else {
            return Ok(Vec::new());
        };
        if !views.iter().any(|v| v.id() == target) {
            return Ok(Vec::new());
        }
        while let Some(p) = self.view(target)?.parent() {
            target = p;
        }
        if self.view(target)?.view_type() == ViewTypes::Perspective {
            return Ok(Vec::new());
        }
        let mut chain = vec![target];
        let mut i = 0;
        while i < chain.len() {
            let id = chain[i];
            chain.extend(
                views
                    .iter()
                    .filter(|v| v.parent() == Some(id))
                    .map(|v| v.id()),
            );
            i += 1;
        }
        Ok(chain)
    }

    /// The strategy `Automatic` resolves to for a view: the drawing's preference for the
    /// design kind; when that is automatic too, ordinate for flat patterns, otherwise
    /// symmetric with baseline for a symmetric view and baseline for the rest.
    fn resolve_strategy(&self, view: ViewId) -> DimensionStrategyTypes {
        let flat = self
            .view(view)
            .is_ok_and(|v| v.view_type() == ViewTypes::FlatPattern);
        let prefs = &self.automation;
        let assembly = self
            .reference
            .as_ref()
            .is_some_and(|r| !r.model.components(r.configuration.as_deref()).is_empty());
        let preferred = if flat {
            prefs
                .flat_pattern_preferences
                .auto_dimension_preferences
                .dimension_strategy_type
        } else if assembly {
            prefs
                .main_assembly_preferences
                .auto_dimension_preferences
                .dimension_strategy_type
        } else {
            prefs
                .component_preferences
                .auto_dimension_preferences
                .dimension_strategy_type
        };
        if preferred != DimensionStrategyTypes::Automatic {
            return preferred;
        }
        if flat {
            return DimensionStrategyTypes::Ordinate;
        }
        if symmetric(self, view, true) || symmetric(self, view, false) {
            DimensionStrategyTypes::SymmetricWithBaseline
        } else {
            DimensionStrategyTypes::Baseline
        }
    }

    /// Adds automatic dimensions to a view chain (§13.4). The target is the input's view, or
    /// with none given the first base view when the sheet has two or more views, or the only
    /// base view. A projected view stands for its whole chain; perspective views get nothing.
    /// Earlier automatic dimensions of the chain are replaced. Returns true whenever the run
    /// ends normally, also when nothing was dimensioned.
    pub fn auto_dimension(
        &mut self,
        sheet: SheetId,
        input: Option<&AutoDimensionInput>,
    ) -> DrawingResult<bool> {
        let Some(input) = input else {
            return Err(DrawingError::bad_call(
                "the auto-dimension input is missing",
            ));
        };
        let chain = self.auto_dimension_chain(sheet, input)?;
        for view in chain {
            let strategy = if input.strategy == DimensionStrategyTypes::Automatic {
                self.resolve_strategy(view)
            } else {
                input.strategy
            };
            let datum = if datum_applicable(strategy) {
                Some(input.datum)
            } else {
                None
            };
            self.sheet_mut(sheet)?
                .content
                .dimensions
                .retain(|d| !(d.automatic && d.view == view));
            self.dimension_view(
                sheet,
                view,
                strategy,
                datum,
                input.strategy == DimensionStrategyTypes::Automatic,
            )?;
        }
        Ok(true)
    }

    #[allow(clippy::too_many_lines)]
    fn dimension_view(
        &mut self,
        sheet: SheetId,
        view: ViewId,
        strategy: DimensionStrategyTypes,
        datum: Option<DatumPositionsTypes>,
        extras: bool,
    ) -> DrawingResult<()> {
        let (pts, rounds) = key_points(self, view)?;
        let Some((lo, hi)) = self.view(view)?.extent_mm() else {
            return Ok(());
        };
        if pts.is_empty() {
            return Ok(());
        }
        let corner = datum.unwrap_or(DatumPositionsTypes::BottomLeft);
        let from_left = matches!(
            corner,
            DatumPositionsTypes::BottomLeft | DatumPositionsTypes::TopLeft
        );
        let from_bottom = matches!(
            corner,
            DatumPositionsTypes::BottomLeft | DatumPositionsTypes::BottomRight
        );
        let layout = Layout {
            lo,
            hi,
            style: DimensionStyle::of(self.standard()),
            below: from_bottom,
            left: from_left,
        };
        let xs = distinct(&pts, true);
        let ys = distinct(&pts, false);
        let mut new: Vec<(DimensionKind, Point2)> = Vec::new();
        let linear = |a: KeyPoint, b: KeyPoint, horizontal: bool| DimensionKind::Linear {
            start: a.at,
            end: b.at,
            aligned: false,
            horizontal,
        };
        // Runs start at the datum end.
        let ordered = |v: &[KeyPoint], forward: bool| -> Vec<KeyPoint> {
            let mut v = v.to_vec();
            if !forward {
                v.reverse();
            }
            v
        };
        let xr = ordered(&xs, from_left);
        let yr = ordered(&ys, from_bottom);
        let mut h_rows = 0;
        let mut v_cols = 0;
        let overall =
            |new: &mut Vec<(DimensionKind, Point2)>, h_rows: &mut usize, v_cols: &mut usize| {
                if xs.len() >= 2 {
                    let (a, b) = (xs[0], xs[xs.len() - 1]);
                    new.push((
                        linear(a, b, true),
                        layout.row(*h_rows, 0.5 * (a.p.x + b.p.x)),
                    ));
                    *h_rows += 1;
                }
                if ys.len() >= 2 {
                    let (a, b) = (ys[0], ys[ys.len() - 1]);
                    new.push((
                        linear(a, b, false),
                        layout.column(*v_cols, 0.5 * (a.p.y + b.p.y)),
                    ));
                    *v_cols += 1;
                }
            };
        let baseline =
            |new: &mut Vec<(DimensionKind, Point2)>, h_rows: &mut usize, v_cols: &mut usize| {
                for b in xr.iter().skip(1) {
                    new.push((
                        linear(xr[0], *b, true),
                        layout.row(*h_rows, 0.5 * (xr[0].p.x + b.p.x)),
                    ));
                    *h_rows += 1;
                }
                for b in yr.iter().skip(1) {
                    new.push((
                        linear(yr[0], *b, false),
                        layout.column(*v_cols, 0.5 * (yr[0].p.y + b.p.y)),
                    ));
                    *v_cols += 1;
                }
            };
        let chain =
            |new: &mut Vec<(DimensionKind, Point2)>, h_rows: &mut usize, v_cols: &mut usize| {
                for w in xr.windows(2) {
                    new.push((
                        linear(w[0], w[1], true),
                        layout.row(*h_rows, 0.5 * (w[0].p.x + w[1].p.x)),
                    ));
                }
                for w in yr.windows(2) {
                    new.push((
                        linear(w[0], w[1], false),
                        layout.column(*v_cols, 0.5 * (w[0].p.y + w[1].p.y)),
                    ));
                }
                *h_rows += 1;
                *v_cols += 1;
            };
        let ordinate =
            |new: &mut Vec<(DimensionKind, Point2)>, h_rows: &mut usize, v_cols: &mut usize| {
                for b in &xr {
                    new.push((
                        DimensionKind::Ordinate {
                            point: b.at,
                            datum: xr[0].at,
                            along_x: true,
                        },
                        layout.row(*h_rows, b.p.x),
                    ));
                }
                for b in &yr {
                    new.push((
                        DimensionKind::Ordinate {
                            point: b.at,
                            datum: yr[0].at,
                            along_x: false,
                        },
                        layout.column(*v_cols, b.p.y),
                    ));
                }
                *h_rows += 1;
                *v_cols += 1;
            };
        let symmetric_pairs =
            |new: &mut Vec<(DimensionKind, Point2)>, h_rows: &mut usize, v_cols: &mut usize| {
                let cx = 0.5 * (lo.x + hi.x);
                let cy = 0.5 * (lo.y + hi.y);
                let mut pairs = |v: &[KeyPoint], along_x: bool, rows: &mut usize| {
                    let c = if along_x { cx } else { cy };
                    let coord = |k: &KeyPoint| if along_x { k.p.x } else { k.p.y };
                    // Outermost pairs first, so the widest ends up farthest out last.
                    let mut found = Vec::new();
                    for a in v.iter().filter(|k| coord(k) < c - 1e-3) {
                        if let Some(b) = v
                            .iter()
                            .find(|k| (coord(k) - (2.0 * c - coord(a))).abs() <= 1e-3)
                        {
                            found.push((*a, *b));
                        }
                    }
                    found.sort_by(|p, q| {
                        (coord(&p.1) - coord(&p.0)).total_cmp(&(coord(&q.1) - coord(&q.0)))
                    });
                    for (a, b) in found {
                        let at = if along_x {
                            layout.row(*rows, cx)
                        } else {
                            layout.column(*rows, cy)
                        };
                        new.push((linear(a, b, along_x), at));
                        *rows += 1;
                    }
                };
                if symmetric(self, view, true) {
                    pairs(&xs, true, h_rows);
                }
                if symmetric(self, view, false) {
                    pairs(&ys, false, v_cols);
                }
            };
        match strategy {
            DimensionStrategyTypes::Overall => overall(&mut new, &mut h_rows, &mut v_cols),
            DimensionStrategyTypes::Baseline => baseline(&mut new, &mut h_rows, &mut v_cols),
            DimensionStrategyTypes::Chain => chain(&mut new, &mut h_rows, &mut v_cols),
            DimensionStrategyTypes::Ordinate => ordinate(&mut new, &mut h_rows, &mut v_cols),
            DimensionStrategyTypes::Symmetric => {
                symmetric_pairs(&mut new, &mut h_rows, &mut v_cols)
            }
            DimensionStrategyTypes::SymmetricWithBaseline => {
                symmetric_pairs(&mut new, &mut h_rows, &mut v_cols);
                baseline(&mut new, &mut h_rows, &mut v_cols);
            }
            DimensionStrategyTypes::SymmetricWithOrdinate => {
                ordinate(&mut new, &mut h_rows, &mut v_cols);
                symmetric_pairs(&mut new, &mut h_rows, &mut v_cols);
            }
            DimensionStrategyTypes::Automatic => {}
        }
        let rounds_too = matches!(
            strategy,
            DimensionStrategyTypes::Baseline
                | DimensionStrategyTypes::Ordinate
                | DimensionStrategyTypes::SymmetricWithOrdinate
        ) || extras;
        if extras {
            overall(&mut new, &mut h_rows, &mut v_cols);
        }
        if rounds_too {
            // Full circles get a diameter with its leader at 30 degrees, arcs a radius
            // through their middle; concentric repeats are dimensioned once.
            let mut seen: Vec<(Point2, f64)> = Vec::new();
            for (c, center, r, full) in &rounds {
                if seen
                    .iter()
                    .any(|(p, q)| p.distance_to(*center) < 1e-3 && (q - r).abs() < 1e-3)
                {
                    continue;
                }
                seen.push((*center, *r));
                if *full {
                    let dir =
                        Vector2::new(DIAMETER_LEADER_ANGLE.cos(), DIAMETER_LEADER_ANGLE.sin());
                    new.push((
                        DimensionKind::Diameter { curve: *c },
                        *center + dir * (r + MIN_LEADER_MM),
                    ));
                } else if let Some(mid) = self
                    .view(view)?
                    .curve(c.handle)
                    .and_then(|k| k.geometry().mid_point())
                {
                    let dir = (mid - *center).try_normalized().unwrap_or(Vector2::X);
                    new.push((
                        DimensionKind::Radius { curve: *c },
                        *center + dir * (r + MIN_LEADER_MM),
                    ));
                }
            }
        }
        for (kind, at) in new {
            if !self.dimension_is_useful(&kind) {
                continue;
            }
            self.push_dimension(sheet, view, kind, at, true)?;
        }
        Ok(())
    }

    /// A dimension whose value is zero (two key points on one coordinate) is not added.
    fn dimension_is_useful(&self, kind: &DimensionKind) -> bool {
        match kind {
            DimensionKind::Linear { start, end, .. } => {
                match (self.attachment_point(start), self.attachment_point(end)) {
                    (Some(a), Some(b)) => a.distance_to(b) > 1e-6,
                    _ => false,
                }
            }
            _ => true,
        }
    }

    /// Moves a view and everything placed relative to it (its dependent views, dimensions and
    /// center marks) by a paper offset.
    pub(crate) fn move_view_by(&mut self, view: ViewId, delta: Vector2) -> DrawingResult<()> {
        let sheet = self.view_sheet(view)?;
        let mut ids = vec![view];
        let mut i = 0;
        while i < ids.len() {
            let id = ids[i];
            ids.extend(
                self.sheet(sheet)?
                    .content
                    .views
                    .iter()
                    .filter(|v| v.parent() == Some(id))
                    .map(|v| v.id()),
            );
            i += 1;
        }
        let s = self.sheet_mut(sheet)?;
        for v in &mut s.content.views {
            if ids.contains(&v.id) {
                v.center += delta;
                for c in &mut v.curves {
                    c.geometry = c.geometry.translated(delta);
                }
                for (a, b) in &mut v.axis_lines {
                    *a += delta;
                    *b += delta;
                }
                let along = if v.breaks_horizontal() {
                    delta.x
                } else {
                    delta.y
                };
                for (a, b) in &mut v.breaks {
                    *a += along;
                    *b += along;
                }
            }
        }
        for d in &mut s.content.dimensions {
            if ids.contains(&d.view) {
                d.placement += delta;
                if let DimensionKind::JoggedRadius {
                    center_override,
                    jog,
                    ..
                } = &mut d.kind
                {
                    *center_override += delta;
                    *jog += delta;
                }
            }
        }
        for m in &mut s.content.center_marks {
            if ids.contains(&m.curve.view) {
                m.center += delta;
            }
        }
        Ok(())
    }

    /// Re-lays-out a sheet (§10.2, §13.5): automatic dimensions that were not moved by hand
    /// are arranged in rows outside their view, at least [`ROW_PITCH_MM`] apart and shortest
    /// first; radius and diameter texts move out to at least [`MIN_LEADER_MM`]; views are
    /// scaled down to fit the drawing area when they do not, and the view chains are nested
    /// side by side, one text height apart, centred in the area above the title block.
    /// Returns true.
    pub fn tidy_up(&mut self, sheet: SheetId) -> DrawingResult<bool> {
        self.arrange_dimensions(sheet)?;
        self.fit_and_nest(sheet)?;
        self.arrange_dimensions(sheet)?;
        Ok(true)
    }

    fn arrange_dimensions(&mut self, sheet: SheetId) -> DrawingResult<()> {
        let style = DimensionStyle::of(self.standard());
        let views: Vec<ViewId> = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .map(|v| v.id())
            .collect();
        for view in views {
            let Some((lo, hi)) = self.view(view)?.extent_mm() else {
                continue;
            };
            let mid = lo.midpoint(hi);
            // (id, measured paper length, horizontal row?, below/left?)
            let mut rows: Vec<(EntityId, f64, bool, bool)> = Vec::new();
            let mut rounds: Vec<EntityId> = Vec::new();
            for d in &self.sheet(sheet)?.content.dimensions {
                if d.view != view || !d.automatic || d.user_placed {
                    continue;
                }
                let len = self.measure(d).map_or(0.0, |m| m.value);
                match &d.kind {
                    DimensionKind::Linear {
                        aligned: false,
                        horizontal,
                        ..
                    } => {
                        let below = if *horizontal {
                            d.placement.y < mid.y
                        } else {
                            d.placement.x < mid.x
                        };
                        rows.push((d.id, len, *horizontal, below));
                    }
                    DimensionKind::Ordinate { along_x, .. } => {
                        let below = if *along_x {
                            d.placement.y < mid.y
                        } else {
                            d.placement.x < mid.x
                        };
                        // Ordinates share one row per side.
                        rows.push((d.id, -1.0, *along_x, below));
                    }
                    DimensionKind::Radius { .. } | DimensionKind::Diameter { .. } => {
                        rounds.push(d.id)
                    }
                    _ => {}
                }
            }
            for horizontal in [true, false] {
                for side in [true, false] {
                    let mut group: Vec<&(EntityId, f64, bool, bool)> = rows
                        .iter()
                        .filter(|r| r.2 == horizontal && r.3 == side)
                        .collect();
                    group.sort_by(|a, b| a.1.total_cmp(&b.1));
                    let mut k = 0usize;
                    let mut ordinate_row = None;
                    for (id, len, _, _) in group {
                        let row = if *len < 0.0 {
                            *ordinate_row.get_or_insert_with(|| {
                                let r = k;
                                k += 1;
                                r
                            })
                        } else {
                            let r = k;
                            k += 1;
                            r
                        };
                        let off = style.row_spacing + ROW_PITCH_MM * row as f64;
                        let d = self.dimension_mut(*id)?;
                        d.placement = match (horizontal, side) {
                            (true, true) => Point2::new(d.placement.x, lo.y - off),
                            (true, false) => Point2::new(d.placement.x, hi.y + off),
                            (false, true) => Point2::new(lo.x - off, d.placement.y),
                            (false, false) => Point2::new(hi.x + off, d.placement.y),
                        };
                    }
                }
            }
            for id in rounds {
                let d = self.dimension(id)?.clone();
                let curve = d.curves()[0];
                let Some(g) = self
                    .view(curve.view)?
                    .curve(curve.handle)
                    .map(|c| c.geometry().clone())
                else {
                    continue;
                };
                let (Some(c), Some(r)) = (g.center(), g.radius()) else {
                    continue;
                };
                let dir = (d.placement - c).try_normalized().unwrap_or(Vector2::new(
                    DIAMETER_LEADER_ANGLE.cos(),
                    DIAMETER_LEADER_ANGLE.sin(),
                ));
                if d.placement.distance_to(c) < r + MIN_LEADER_MM {
                    self.dimension_mut(id)?.placement = c + dir * (r + MIN_LEADER_MM);
                }
            }
        }
        Ok(())
    }

    /// The paper box of a view chain with its dimensions.
    fn chain_box(
        &self,
        sheet: SheetId,
        chain: &[ViewId],
    ) -> DrawingResult<Option<(Point2, Point2)>> {
        let mut pts = Vec::new();
        for v in chain {
            if let Some((lo, hi)) = self.view(*v)?.extent_mm() {
                pts.push(lo);
                pts.push(hi);
            }
        }
        for d in &self.sheet(sheet)?.content.dimensions {
            if chain.contains(&d.view) {
                pts.push(d.placement);
            }
        }
        Ok(crate::geometry2d::extent_of(&pts))
    }

    fn fit_and_nest(&mut self, sheet: SheetId) -> DrawingResult<()> {
        let frame = self.sheet_frame(sheet)?;
        let tb_top = match self.sheet_title_block(sheet)? {
            Some(def) => frame.frame_lo.y + def.size_mm().1,
            None => frame.frame_lo.y,
        };
        let pad = crate::render::Painter::new(self).text_height();
        let area_lo = Point2::new(frame.frame_lo.x + pad, tb_top + pad);
        let area_hi = Point2::new(frame.frame_hi.x - pad, frame.frame_hi.y - pad);
        let roots: Vec<ViewId> = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .filter(|v| v.parent().is_none())
            .map(|v| v.id())
            .collect();
        if roots.is_empty() {
            return Ok(());
        }
        let chain_of = |d: &Drawing, root: ViewId| -> DrawingResult<Vec<ViewId>> {
            let views = &d.sheet(sheet)?.content.views;
            let mut chain = vec![root];
            let mut i = 0;
            while i < chain.len() {
                let id = chain[i];
                chain.extend(
                    views
                        .iter()
                        .filter(|v| v.parent() == Some(id))
                        .map(|v| v.id()),
                );
                i += 1;
            }
            Ok(chain)
        };
        let measure_all = |d: &Drawing| -> DrawingResult<Vec<(ViewId, Point2, Point2)>> {
            let mut out = Vec::new();
            for r in &roots {
                if let Some((lo, hi)) = d.chain_box(sheet, &chain_of(d, *r)?)? {
                    out.push((*r, lo, hi));
                }
            }
            Ok(out)
        };
        let boxes = measure_all(self)?;
        let width: f64 = boxes.iter().map(|(_, lo, hi)| hi.x - lo.x).sum::<f64>()
            + pad * (boxes.len().saturating_sub(1)) as f64;
        let height = boxes
            .iter()
            .map(|(_, lo, hi)| hi.y - lo.y)
            .fold(0.0, f64::max);
        let (aw, ah) = (area_hi.x - area_lo.x, area_hi.y - area_lo.y);
        let factor = (aw / width.max(1e-9)).min(ah / height.max(1e-9));
        if factor < 1.0 {
            for r in &roots {
                let v = self.view(*r)?;
                if v.view_type() == ViewTypes::Perspective {
                    continue;
                }
                let target = v.effective_scale() * factor;
                let ansi = self.standard() == DrawingStandardTypes::Asme;
                let mut scales: Vec<f64> = crate::view::ISO_SCALES.to_vec();
                if ansi {
                    scales.extend_from_slice(&crate::view::ANSI_EXTRA_SCALES);
                }
                let snapped = scales
                    .into_iter()
                    .filter(|s| *s <= target + 1e-12)
                    .fold(None, |b: Option<f64>, s| Some(b.map_or(s, |b| b.max(s))))
                    .unwrap_or(target);
                self.set_view_scale(*r, snapped)?;
            }
            self.refresh_dimension_values();
        }
        let boxes = measure_all(self)?;
        let width: f64 = boxes.iter().map(|(_, lo, hi)| hi.x - lo.x).sum::<f64>()
            + pad * (boxes.len().saturating_sub(1)) as f64;
        let mut x = area_lo.x + (aw - width).max(0.0) / 2.0;
        let cy = 0.5 * (area_lo.y + area_hi.y);
        for (r, lo, hi) in boxes {
            let target_lo = Point2::new(x, cy - (hi.y - lo.y) / 2.0);
            self.move_view_by(r, target_lo - lo)?;
            x += hi.x - lo.x + pad;
        }
        Ok(())
    }

    /// Adds break windows to views (§10.2, §13.5). Views are processed in order; child views
    /// are skipped (they inherit the breaks of their parent when lined up across the break
    /// axis). A view whose cross-section stays constant over long enough stretches along
    /// its longer side gets those stretches cut out, shortening it towards a square, with
    /// [`break_gap_mm`] left between the halves. Returns true.
    pub fn auto_break(
        &mut self,
        sheet: SheetId,
        views: Option<&[Option<ViewId>]>,
    ) -> DrawingResult<bool> {
        let Some(views) = views else {
            return Err(DrawingError::bad_call("the view list is missing"));
        };
        if views.is_empty() {
            return Err(DrawingError::bad_call("the view list is empty"));
        }
        let mut ids = Vec::new();
        for v in views {
            let Some(v) = v else {
                return Err(DrawingError::bad_call("the view list holds a missing view"));
            };
            ids.push(*v);
        }
        for id in ids {
            if self.view_sheet(id)? != sheet {
                return check_status(EngineStatus::InvalidInput, "automatic break").map(|()| false);
            }
            let v = self.view(id)?;
            if v.parent().is_some() {
                continue;
            }
            let windows = self.break_windows(id)?;
            let gap = break_gap_mm(self.standard());
            let horizontal = v.breaks_horizontal();
            let (lo, hi) = v.extent_mm().unwrap_or((Point2::ORIGIN, Point2::ORIGIN));
            let children: Vec<ViewId> = self
                .sheet(sheet)?
                .content
                .views
                .iter()
                .filter(|c| c.parent() == Some(id))
                .filter(|c| {
                    c.extent_mm().is_some_and(|(clo, chi)| {
                        let cell = (hi.x - lo.x).max(hi.y - lo.y) / BREAK_CELLS;
                        if horizontal {
                            (clo.x - lo.x).abs() <= 5.0 * cell && (chi.x - hi.x).abs() <= 5.0 * cell
                        } else {
                            (clo.y - lo.y).abs() <= 5.0 * cell && (chi.y - hi.y).abs() <= 5.0 * cell
                        }
                    })
                })
                .map(|c| c.id())
                .collect();
            for target in std::iter::once(id).chain(children) {
                let vm = self.view_mut(target)?;
                vm.breaks = windows.clone();
                vm.break_gap = gap;
            }
        }
        Ok(true)
    }

    /// The break windows of a view (paper mm along its longer side).
    fn break_windows(&self, id: ViewId) -> DrawingResult<Vec<(f64, f64)>> {
        let v = self.view(id)?;
        let Some((lo, hi)) = v.extent_mm() else {
            return Ok(Vec::new());
        };
        let horizontal = v.breaks_horizontal();
        let (length, cross) = if horizontal {
            (hi.x - lo.x, hi.y - lo.y)
        } else {
            (hi.y - lo.y, hi.x - lo.x)
        };
        if cross <= 0.0 || length / cross < FINAL_ASPECT_RATIO {
            return Ok(Vec::new());
        }
        let cell = length / BREAK_CELLS;
        let cols = BREAK_CELLS as usize;
        let rows = ((cross / cell).ceil() as usize).max(1);
        // Occupancy per column: the set of cross cells the visible curves touch.
        let mut grid = vec![vec![false; rows]; cols];
        for c in v.curves().iter().filter(|c| c.is_visible()) {
            let g = c.geometry();
            let n = ((g.length() / cell) * 2.0).ceil().max(2.0) as usize;
            for i in 0..=n {
                if let Some(p) = g.point_at(i as f64 / n as f64) {
                    let (a, b) = if horizontal {
                        (p.x - lo.x, p.y - lo.y)
                    } else {
                        (p.y - lo.y, p.x - lo.x)
                    };
                    let ci = ((a / cell).floor() as usize).min(cols - 1);
                    let ri = ((b / cell).floor() as usize).min(rows - 1);
                    grid[ci][ri] = true;
                }
            }
        }
        let same = |a: &[bool], b: &[bool], tol: usize| -> bool {
            (0..rows).all(|r| {
                if a[r] == b[r] {
                    return true;
                }
                // A set cell matches a set cell within `tol` neighbours.
                let lo = r.saturating_sub(tol);
                let hi = (r + tol).min(rows - 1);
                if a[r] {
                    (lo..=hi).any(|k| b[k])
                } else {
                    (lo..=hi).any(|k| a[k])
                }
            })
        };
        let big = rows >= 20 && cols >= 20;
        let mut best: Option<(usize, Vec<(usize, usize)>)> = None;
        for k in 1..(cols / 8) {
            let tol = if !big || k <= 2 {
                0
            } else if k > 10 {
                2
            } else {
                1
            };
            // Runs of columns equal to the column k cells earlier.
            let mut runs = Vec::new();
            let mut start = None;
            for c in k..cols {
                if same(&grid[c], &grid[c - k], tol) {
                    start.get_or_insert(c);
                } else if let Some(s) = start.take() {
                    runs.push((s, c));
                }
            }
            if let Some(s) = start {
                runs.push((s, cols));
            }
            let longest = runs.iter().map(|(a, b)| b - a).max().unwrap_or(0);
            if best.as_ref().is_none_or(|(l, _)| longest > *l) {
                best = Some((longest, runs));
            }
        }
        let Some((longest, runs)) = best else {
            return Ok(Vec::new());
        };
        let l = cols as f64;
        if (longest as f64) <= 0.30 * l {
            return Ok(Vec::new());
        }
        let qualifying: Vec<(usize, usize)> = runs
            .into_iter()
            .filter(|(a, b)| (b - a) as f64 >= MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE / 100.0 * l)
            .collect();
        let total: usize = qualifying.iter().map(|(a, b)| b - a).sum();
        if (total as f64) < MINIMUM_TOTAL_BREAK_PERCENTAGE / 100.0 * l {
            return Ok(Vec::new());
        }
        let s_cells = rows as f64;
        let shortening = l - (s_cells * FINAL_ASPECT_RATIO).round();
        if shortening < MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE / 100.0 * l {
            return Ok(Vec::new());
        }
        let origin = if horizontal { lo.x } else { lo.y };
        Ok(qualifying
            .into_iter()
            .map(|(a, b)| {
                let run = (b - a) as f64;
                let share = shortening * run / total as f64;
                let keep = (run / 20.0).floor();
                let cut = if share >= run - run / 20.0 {
                    run - 2.0 * keep
                } else {
                    share
                };
                let mid = 0.5 * (a + b) as f64;
                let (w0, w1) = (mid - cut / 2.0, mid + cut / 2.0);
                (origin + w0 * cell, origin + w1 * cell)
            })
            .filter(|(a, b)| b > a)
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;

    fn drawing(l: f64, w: f64, scale: f64) -> (Drawing, SheetId, ViewId) {
        let mut model = StaticModel::new("Part");
        for (i, body) in crate::test_support::block_and_boss(l, w, 2.0, 1.0)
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
        input.view_parameters.set_scale_value(scale).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, s, v)
    }

    fn values(d: &Drawing, s: SheetId) -> Vec<f64> {
        let mut v: Vec<f64> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions()
            .iter()
            .map(|x| d.dimension_value_of(x))
            .collect();
        v.sort_by(f64::total_cmp);
        v
    }

    #[test]
    fn overall_gives_width_and_height() {
        let (mut d, s, _) = drawing(10.0, 6.0, 1.0);
        assert!(d.auto_dimension(s, None).is_err());
        let input = d.create_auto_dimension_input(s).unwrap();
        assert_eq!(input.dimension_strategy(), DimensionStrategyTypes::Overall);
        assert!(d.auto_dimension(s, Some(&input)).unwrap());
        assert_eq!(values(&d, s), vec![60.0, 100.0]);
        // Running again replaces the automatic dimensions.
        assert!(d.auto_dimension(s, Some(&input)).unwrap());
        assert_eq!(d.dimension_count(s).unwrap(), 2);
        assert!(
            d.dimension(d.dimension_item(s, 0).unwrap())
                .unwrap()
                .is_automatic()
        );
    }

    #[test]
    fn baseline_and_chain_measure_from_the_datum() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_view(Some(v)).unwrap();
        assert!(input.set_view(None).is_err());
        input.set_dimension_strategy(DimensionStrategyTypes::Chain);
        d.auto_dimension(s, Some(&input)).unwrap();
        // Key x positions 0, 40, 50, 60, 100 (boss of radius 10 centred); y 0, 20, 30, 40, 60.
        let chain = values(&d, s);
        assert_eq!(chain.len(), 8);
        assert!((chain.iter().sum::<f64>() - 160.0).abs() < 1e-6);
        input.set_dimension_strategy(DimensionStrategyTypes::Baseline);
        d.auto_dimension(s, Some(&input)).unwrap();
        let base = values(&d, s);
        // Four horizontal and four vertical from the datum, plus the boss diameter.
        assert_eq!(base.len(), 9);
        assert!(base.contains(&100.0) && base.contains(&60.0) && base.contains(&20.0));
        input.set_dimension_strategy(DimensionStrategyTypes::Ordinate);
        input.set_datum_location(DatumPositionsTypes::TopRight);
        d.auto_dimension(s, Some(&input)).unwrap();
        let types: Vec<_> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions()
            .iter()
            .map(|x| x.dimension_type())
            .collect();
        assert_eq!(
            types
                .iter()
                .filter(|t| **t == crate::enums::DrawingDimensionTypes::Ordinate)
                .count(),
            10
        );
    }

    #[test]
    fn automatic_uses_symmetry_and_adds_overall_and_circles() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        d.automation
            .component_preferences
            .auto_dimension_preferences
            .dimension_strategy_type = DimensionStrategyTypes::Automatic;
        assert!(symmetric(&d, v, true) && symmetric(&d, v, false));
        assert_eq!(
            d.resolve_strategy(v),
            DimensionStrategyTypes::SymmetricWithBaseline
        );
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_dimension_strategy(DimensionStrategyTypes::Automatic);
        d.auto_dimension(s, Some(&input)).unwrap();
        let vals = values(&d, s);
        assert!(vals.contains(&20.0)); // boss diameter
        assert!(vals.iter().filter(|x| (**x - 100.0).abs() < 1e-9).count() >= 2);
    }

    #[test]
    fn tidy_up_spaces_rows_and_keeps_hand_placed_dimensions() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_dimension_strategy(DimensionStrategyTypes::Baseline);
        d.auto_dimension(s, Some(&input)).unwrap();
        let first = d.dimension_item(s, 0).unwrap();
        d.set_dimension_placement(first, Point2::new(5.0, 5.0))
            .unwrap();
        let before = d.view(v).unwrap().center_mm();
        assert!(d.tidy_up(s).unwrap());
        // A hand-placed dimension is not rearranged; it only travels with its view.
        let moved = d.view(v).unwrap().center_mm() - before;
        let at = d.dimension(first).unwrap().placement_mm();
        assert!(at.distance_to(Point2::new(5.0, 5.0) + moved) < 1e-9);
        let (lo, _) = d.view(v).unwrap().extent_mm().unwrap();
        let mut ys: Vec<f64> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions()
            .iter()
            .filter(|x| x.id() != first)
            .filter_map(|x| match x.kind() {
                DimensionKind::Linear {
                    horizontal: true, ..
                } => Some(x.placement_mm().y),
                _ => None,
            })
            .collect();
        ys.sort_by(f64::total_cmp);
        for w in ys.windows(2) {
            assert!(w[1] - w[0] >= ROW_PITCH_MM - 1e-9);
        }
        assert!(ys.iter().all(|y| *y < lo.y));
        // The chain is centred in the area above the title block, inside the frame.
        let f = d.sheet_frame(s).unwrap();
        let (vlo, vhi) = d.view(v).unwrap().extent_mm().unwrap();
        assert!(vlo.x > f.frame_lo.x && vhi.x < f.frame_hi.x);
    }

    #[test]
    fn tidy_up_scales_down_views_that_do_not_fit() {
        let (mut d, s, v) = drawing(10.0, 6.0, 5.0);
        d.tidy_up(s).unwrap();
        assert!(d.view_scale(v).unwrap() < 5.0);
        let f = d.sheet_frame(s).unwrap();
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        assert!(lo.x >= f.frame_lo.x && hi.x <= f.frame_hi.x && hi.y <= f.frame_hi.y);
    }

    #[test]
    fn auto_break_cuts_long_uniform_views() {
        // A long bar: 40 x 4 cm; its front view is uniform along most of its length.
        let mut model = StaticModel::new("Bar");
        model = model.with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(40.0, 4.0, 2.0),
        ));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input.view_parameters.set_scale_value(0.5).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        assert!(d.auto_break(s, None).is_err());
        assert!(d.auto_break(s, Some(&[])).is_err());
        assert!(d.auto_break(s, Some(&[None])).is_err());
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let view = d.view(v).unwrap();
        assert!(!view.breaks().is_empty());
        let cut: f64 = view.breaks().iter().map(|(a, b)| b - a).sum();
        // 200 x 20 mm on paper shortened towards a square, keeping 5 % at each run end.
        assert!(cut > 100.0 && cut < 180.0, "{cut}");
        // A square view has nothing to break.
        let (mut d2, s2, v2) = drawing(6.0, 6.0, 1.0);
        d2.auto_break(s2, Some(&[Some(v2)])).unwrap();
        assert!(d2.view(v2).unwrap().breaks().is_empty());
    }
}

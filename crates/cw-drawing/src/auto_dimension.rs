//! Automatic dimensioning, sheet tidy-up and automatic view breaks (drawing spec §10.2, §13.4,
//! §13.5).
//!
//! Auto-dimension works on the view geometry as drawn on the sheet, in paper units
//! (millimetres on ISO drawings, inches on ASME drawings; the view scale is applied). A run
//! dimensions a view chain (a base view and the views projected from it) like this:
//!
//! 1. The strategy picks a *recipe*: which candidate generators run and how many dimensions
//!    are placed (the slider).
//! 2. Each view's visible curves are split into *point groups*: every loop (curves joined end
//!    to end) and every set of collinear lines. A point group's key points (line and arc ends,
//!    arc and circle centres, and the tangency points of round curves) are grouped along each
//!    axis.
//! 3. The generators propose candidate dimensions; modifiers then move each candidate's
//!    priority by one step or put it in another zone. Green candidates are placed, yellow ones
//!    are optional and not placed, red ones are excluded.
//! 4. Candidates are sorted by zone, then by priority (higher first), and the first green
//!    ones are placed, at most as many as the slider says, over the whole chain.
//! 5. When the arrange switch of the design kind is on, the rows are spread out.
//!
//! Dimensions refer to curves, so they follow later design changes like hand-made ones.

use cw_math::{Point2, Vector2};

use crate::dimension::{DimensionKind, DimensionStyle};
use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{
    DatumPositionsTypes, DimensionStrategyTypes, DrawingStandardTypes, DrawingUnitTypes,
    SheetSizes, ViewTypes,
};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status};
use crate::preferences::{AutoDimensionPreferences, AutomationPreferences, ViewFitTypes};

/// Distance (mm, paper) kept between parallel rows of dimensions when they are arranged:
/// 0.375 inch.
pub const ROW_PITCH_MM: f64 = 9.525;
/// Shortest leader (mm, paper) of a radius or diameter dimension after arranging: 0.75 inch.
pub const MIN_LEADER_MM: f64 = 19.05;

/// Distance (paper units) below which two points or coordinates are the same.
pub const LINEAR_TOLERANCE: f64 = 1e-6;

/// Auto-break: a stretch must cover this share of the view's length to count (percent).
pub const MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE: f64 = 10.0;
/// Auto-break: the counted stretches together must cover this share (percent).
pub const MINIMUM_TOTAL_BREAK_PERCENTAGE: f64 = 25.0;
/// Auto-break: the long side is shortened to this multiple of the short side.
pub const FINAL_ASPECT_RATIO: f64 = 1.0;
/// Auto-break: cells along the longest view of a chain.
const BREAK_CELLS: f64 = 512.0;
/// Automatic drawing creation: the long side is shortened to this multiple of the short side.
pub const AUTOMATIC_FINAL_ASPECT_RATIO: f64 = 4.0;
/// Automatic drawing creation: share the counted stretches must cover together (percent).
pub const AUTOMATIC_MINIMUM_TOTAL_BREAK_PERCENTAGE: f64 = 75.0;
/// Automatic drawing creation: share one stretch must cover to count (percent).
pub const AUTOMATIC_MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE: f64 = 30.0;

/// The thresholds of one auto-break run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BreakLimits {
    /// The long side is shortened to this multiple of the short side.
    pub final_aspect_ratio: f64,
    /// Share the counted stretches must cover together (percent).
    pub minimum_total_percentage: f64,
    /// Share one stretch must cover to count (percent).
    pub minimum_individual_percentage: f64,
}

impl BreakLimits {
    /// The limits of [`Drawing::auto_break`] on a sheet.
    pub const SHEET: Self = Self {
        final_aspect_ratio: FINAL_ASPECT_RATIO,
        minimum_total_percentage: MINIMUM_TOTAL_BREAK_PERCENTAGE,
        minimum_individual_percentage: MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE,
    };
    /// The stricter limits automatic drawing creation uses.
    pub const AUTOMATIC: Self = Self {
        final_aspect_ratio: AUTOMATIC_FINAL_ASPECT_RATIO,
        minimum_total_percentage: AUTOMATIC_MINIMUM_TOTAL_BREAK_PERCENTAGE,
        minimum_individual_percentage: AUTOMATIC_MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE,
    };
}

/// Break gap of drawings measured in millimetres (mm).
pub const ISO_BREAK_GAP: f64 = 6.0;
/// Break gap of drawings measured in inches (in).
pub const ASME_BREAK_GAP: f64 = 0.236_220_472_4;

/// The gap (paper mm) left between the two halves of a break. The drawing's unit picks the
/// value, whatever its standard: [`ASME_BREAK_GAP`] inches on inch drawings,
/// [`ISO_BREAK_GAP`] millimetres otherwise.
#[must_use]
pub fn break_gap_mm(units: DrawingUnitTypes) -> f64 {
    match units {
        DrawingUnitTypes::Inch => ASME_BREAK_GAP * crate::units::MM_PER_INCH,
        DrawingUnitTypes::Millimeter => ISO_BREAK_GAP,
    }
}

/// The kind of design a view shows; each kind has its own auto-dimension preferences.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AutoDimensionModelType {
    /// The main assembly.
    MainAssembly,
    /// A sub-assembly.
    SubAssembly,
    /// A single part.
    Component,
    /// A sheet-metal part in its folded state.
    FoldedModel,
    /// The flat pattern of a sheet-metal part.
    FlatPattern,
}

impl AutomationPreferences {
    /// The auto-dimension preferences of a kind of design.
    #[must_use]
    pub fn auto_dimension_preferences_for(
        &self,
        model_type: AutoDimensionModelType,
    ) -> &AutoDimensionPreferences {
        match model_type {
            AutoDimensionModelType::MainAssembly => {
                &self.main_assembly_preferences.auto_dimension_preferences
            }
            AutoDimensionModelType::SubAssembly => {
                &self.sub_assembly_preferences.auto_dimension_preferences
            }
            AutoDimensionModelType::Component => {
                &self.component_preferences.auto_dimension_preferences
            }
            AutoDimensionModelType::FoldedModel => {
                &self.folded_model_preferences.auto_dimension_preferences
            }
            AutoDimensionModelType::FlatPattern => {
                &self.flat_pattern_preferences.auto_dimension_preferences
            }
        }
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

/// Every standard sheet size, smallest first per standard.
pub(crate) const STANDARD_SIZES: [SheetSizes; 10] = [
    SheetSizes::A4Iso,
    SheetSizes::A3Iso,
    SheetSizes::A2Iso,
    SheetSizes::A1Iso,
    SheetSizes::A0Iso,
    SheetSizes::AAsme,
    SheetSizes::BAsme,
    SheetSizes::CAsme,
    SheetSizes::DAsme,
    SheetSizes::EAsme,
];

impl Drawing {
    /// A fresh auto-dimension input.
    pub fn create_auto_dimension_input(&self, sheet: SheetId) -> DrawingResult<AutoDimensionInput> {
        self.sheet(sheet)?;
        Ok(AutoDimensionInput::default())
    }

    /// The view chain auto-dimension works on: the base view of the given (or chosen) view and
    /// every view projected from it.
    /// The base view of the chain to dimension: that of the input's view, or the only chain
    /// on the sheet; none for a perspective view.
    fn auto_dimension_base(
        &self,
        sheet: SheetId,
        input: &AutoDimensionInput,
    ) -> DrawingResult<Option<ViewId>> {
        let views = &self.sheet(sheet)?.content.views;
        let top = |mut v: ViewId| -> DrawingResult<ViewId> {
            while let Some(p) = self.view(v)?.parent() {
                v = p;
            }
            Ok(v)
        };
        let base = match input.view {
            Some(v) => {
                if !views.iter().any(|w| w.id() == v) {
                    return Ok(None);
                }
                top(v)?
            }
            None => {
                let mut roots: Vec<ViewId> = Vec::new();
                for v in views {
                    let r = top(v.id())?;
                    if !roots.contains(&r) {
                        roots.push(r);
                    }
                }
                if roots.len() != 1 {
                    return Ok(None);
                }
                roots[0]
            }
        };
        if self.view(base)?.view_type() == ViewTypes::Perspective {
            return Ok(None);
        }
        Ok(Some(base))
    }

    /// The kind of design a view shows: the kind its chain's root recorded when it was made
    /// or limited to components; without a record, a flat-pattern view shows the flat
    /// pattern; a view limited to one component shows a component (a folded model when the
    /// component is sheet metal), to several a sub-assembly; a view of the whole design
    /// shows the folded model of a sheet-metal design, the main assembly of a design with
    /// components, and otherwise a component.
    pub fn view_model_type(&self, view: ViewId) -> DrawingResult<AutoDimensionModelType> {
        let root = self.root_of(self.view(view)?);
        Ok(root
            .source
            .unwrap_or_else(|| self.design_kind_of(root.view_type(), root.components.as_deref())))
    }

    /// Adds automatic dimensions to a view chain. The chain is that of the input's view, or
    /// with none given the sheet's only chain (nothing when the sheet holds several);
    /// perspective views get nothing. Every recipe is run on the chain; the recipe of the
    /// input's strategy is kept (the automatic strategy keeps the design kind's preferred
    /// one, or the engine's choice), measured from the input's datum corner when the
    /// strategy uses one. Dimensions already on the chain stay and count first; new ones
    /// follow in rank order while the recipe's slider allows. Returns true whenever the run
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
        let Some(base) = self.auto_dimension_base(sheet, input)? else {
            return Ok(true);
        };
        let change = crate::ade_command::strategy_of(input.strategy);
        let datum = datum_applicable(input.strategy).then_some(input.datum as i32);
        self.run_auto_dimension_command(sheet, base, change, datum)?;
        Ok(true)
    }

    /// Moves a view and everything placed relative to it (its dependent views, dimensions and
    /// center marks) by a paper offset.
    ///
    /// # Errors
    /// Unknown view or non-finite paper displacement.
    pub fn move_view_by(&mut self, view: ViewId, delta: Vector2) -> DrawingResult<()> {
        if !delta.x.is_finite() || !delta.y.is_finite() {
            return Err(DrawingError::bad_call("invalid view offset"));
        }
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
                let by = crate::geometry2d::Placement {
                    anchor: Point2::ORIGIN,
                    origin: Point2::ORIGIN + delta,
                    k: 1.0,
                };
                for e in &mut v.edges {
                    e.geometry = e.geometry.translated(delta);
                    e.curve = e.curve.placed(&by);
                }
                if let Some(image) = &mut v.shade {
                    *image = image.placed(&by);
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

    /// The design kind whose preferences drive a sheet's tidy-up: that of its first view
    /// (a component when it has none).
    fn sheet_model_type(&self, sheet: SheetId) -> DrawingResult<AutoDimensionModelType> {
        match self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none())
        {
            Some(v) => self.view_model_type(v.id()),
            None => Ok(AutoDimensionModelType::Component),
        }
    }

    /// Re-lays-out a sheet (§10.2, §13.5) in three steps, each run only when its switch in
    /// the auto-dimension preferences of the sheet's design kind is on:
    ///
    /// 1. arrange: automatic dimensions that were not moved by hand are put in rows outside
    ///    their view, [`ROW_PITCH_MM`] apart and shortest first; radius and diameter texts
    ///    move out to at least [`MIN_LEADER_MM`];
    /// 2. auto-scale: views that do not fit the drawing area are scaled down to a standard
    ///    scale, or the sheet moves to a bigger standard size, as the fit option says (after
    ///    a scale change the rows are arranged again when step 1 is on);
    /// 3. auto-nest: the view chains are placed side by side, one text height apart,
    ///    centred in the area above the title block.
    ///
    /// Returns true.
    pub fn tidy_up(&mut self, sheet: SheetId) -> DrawingResult<bool> {
        let model_type = self.sheet_model_type(sheet)?;
        let prefs = *self.automation.auto_dimension_preferences_for(model_type);
        self.tidy_up_with(sheet, &prefs)?;
        Ok(true)
    }

    /// [`tidy_up`](Self::tidy_up) with the switches of given preferences.
    pub(crate) fn tidy_up_with(
        &mut self,
        sheet: SheetId,
        prefs: &AutoDimensionPreferences,
    ) -> DrawingResult<()> {
        if prefs.is_arrange_dimensions_enabled {
            self.arrange_dimensions(sheet, None)?;
        }
        if prefs.is_auto_scale_views_enabled
            && self.fit_views(sheet, prefs.view_fit_type)?
            && prefs.is_arrange_dimensions_enabled
        {
            self.arrange_dimensions(sheet, None)?;
        }
        if prefs.is_auto_nest_views_enabled {
            self.nest_views(sheet)?;
        }
        Ok(())
    }

    /// Arranges the automatic dimensions of some views (all views of the sheet with none).
    fn arrange_dimensions(&mut self, sheet: SheetId, only: Option<&[ViewId]>) -> DrawingResult<()> {
        let style = DimensionStyle::of(self.standard());
        let views: Vec<ViewId> = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .map(|v| v.id())
            .filter(|v| only.is_none_or(|o| o.contains(v)))
            .collect();
        for view in views {
            let Some((lo, hi)) = self.view(view)?.extent_mm() else {
                continue;
            };
            let spacing = style.spacing(self.view(view)?.effective_scale());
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
                        let off = spacing + ROW_PITCH_MM * row as f64;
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
                    .attached(curve.handle)
                    .map(|(g, _)| g.clone())
                else {
                    continue;
                };
                let (Some(c), Some(r)) = (g.center(), g.radius()) else {
                    continue;
                };
                let dir = (d.placement - c).try_normalized().unwrap_or(Vector2::new(
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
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

    /// The root views of a sheet.
    fn root_views(&self, sheet: SheetId) -> DrawingResult<Vec<ViewId>> {
        Ok(self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .filter(|v| v.parent().is_none())
            .map(|v| v.id())
            .collect())
    }

    /// The paper boxes of the sheet's view chains, with their root views.
    fn chain_boxes(&self, sheet: SheetId) -> DrawingResult<Vec<(ViewId, Point2, Point2)>> {
        let views = &self.sheet(sheet)?.content.views;
        let mut out = Vec::new();
        for root in self.root_views(sheet)? {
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
            if let Some((lo, hi)) = self.chain_box(sheet, &chain)? {
                out.push((root, lo, hi));
            }
        }
        Ok(out)
    }

    /// The drawing area of a sheet (inside the frame, above the title block, one text
    /// height in) and that text height.
    fn drawing_area(&self, sheet: SheetId) -> DrawingResult<(Point2, Point2, f64)> {
        let frame = self.sheet_frame(sheet)?;
        let tb_top = match self.sheet_title_block(sheet)? {
            Some(def) => frame.frame_lo.y + def.size_mm().1,
            None => frame.frame_lo.y,
        };
        let pad = crate::render::Painter::new(self).text_height();
        Ok((
            Point2::new(frame.frame_lo.x + pad, tb_top + pad),
            Point2::new(frame.frame_hi.x - pad, frame.frame_hi.y - pad),
            pad,
        ))
    }

    /// The factor the view chains, side by side, must shrink by to fit the drawing area
    /// (1 or more: they fit).
    fn fit_factor(&self, sheet: SheetId) -> DrawingResult<f64> {
        let (area_lo, area_hi, pad) = self.drawing_area(sheet)?;
        let boxes = self.chain_boxes(sheet)?;
        let width: f64 = boxes.iter().map(|(_, lo, hi)| hi.x - lo.x).sum::<f64>()
            + pad * (boxes.len().saturating_sub(1)) as f64;
        let height = boxes
            .iter()
            .map(|(_, lo, hi)| hi.y - lo.y)
            .fold(0.0, f64::max);
        let (aw, ah) = (area_hi.x - area_lo.x, area_hi.y - area_lo.y);
        Ok((aw / width.max(1e-9)).min(ah / height.max(1e-9)))
    }

    /// Tidy-up step 2. Returns true when view scales changed.
    fn fit_views(&mut self, sheet: SheetId, fit: ViewFitTypes) -> DrawingResult<bool> {
        if self.root_views(sheet)?.is_empty() {
            return Ok(false);
        }
        let factor = self.fit_factor(sheet)?;
        if factor >= 1.0 {
            return Ok(false);
        }
        match fit {
            ViewFitTypes::None => Ok(false),
            ViewFitTypes::ScaleDown => {
                for r in self.root_views(sheet)? {
                    let v = self.view(r)?;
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
                    self.set_view_scale(r, snapped)?;
                }
                self.refresh_dimension_values();
                Ok(true)
            }
            ViewFitTypes::MoveToBiggerSheet => {
                let current = self.sheet(sheet)?.sheet_size();
                let Some((cw, ch)) = current.dimensions_mm() else {
                    return Ok(false);
                };
                let active = self.active;
                let mut bigger: Vec<SheetSizes> = STANDARD_SIZES
                    .into_iter()
                    .filter(|s| s.valid_for_standard(self.standard()))
                    .filter(|s| s.dimensions_mm().is_some_and(|(w, h)| w * h > cw * ch))
                    .collect();
                bigger.sort_by(|a, b| {
                    let area = |s: &SheetSizes| s.dimensions_mm().map_or(0.0, |(w, h)| w * h);
                    area(a).total_cmp(&area(b))
                });
                for size in bigger {
                    self.set_sheet_size(sheet, size)?;
                    if self.fit_factor(sheet)? >= 1.0 {
                        break;
                    }
                }
                self.active = active;
                Ok(false)
            }
        }
    }

    /// Tidy-up step 3: the view chains side by side, centred in the drawing area.
    fn nest_views(&mut self, sheet: SheetId) -> DrawingResult<()> {
        let (area_lo, area_hi, pad) = self.drawing_area(sheet)?;
        let boxes = self.chain_boxes(sheet)?;
        if boxes.is_empty() {
            return Ok(());
        }
        let width: f64 = boxes.iter().map(|(_, lo, hi)| hi.x - lo.x).sum::<f64>()
            + pad * (boxes.len().saturating_sub(1)) as f64;
        let aw = area_hi.x - area_lo.x;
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
        self.auto_break_with(sheet, &ids, BreakLimits::SHEET)
    }

    /// [`auto_break`](Self::auto_break) over a checked list of views with the given limits.
    pub(crate) fn auto_break_with(
        &mut self,
        sheet: SheetId,
        ids: &[ViewId],
        limits: BreakLimits,
    ) -> DrawingResult<bool> {
        for &id in ids {
            if self.view_sheet(id)? != sheet {
                return check_status(EngineStatus::InvalidInput, "automatic break").map(|()| false);
            }
            let v = self.view(id)?;
            if v.parent().is_some() {
                continue;
            }
            let windows = self.break_windows(id, limits)?;
            let gap = break_gap_mm(self.settings.units());
            let horizontal = v.longer_side_horizontal();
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
                vm.break_axis = Some(horizontal);
            }
        }
        Ok(true)
    }

    /// The break windows of a view (paper mm along its longer side).
    fn break_windows(&self, id: ViewId, limits: BreakLimits) -> DrawingResult<Vec<(f64, f64)>> {
        let v = self.view(id)?;
        let Some((lo, hi)) = v.extent_mm() else {
            return Ok(Vec::new());
        };
        let horizontal = v.longer_side_horizontal();
        let (length, cross) = if horizontal {
            (hi.x - lo.x, hi.y - lo.y)
        } else {
            (hi.y - lo.y, hi.x - lo.x)
        };
        if cross <= 0.0 || length / cross < limits.final_aspect_ratio {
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
            .filter(|(a, b)| (b - a) as f64 >= limits.minimum_individual_percentage / 100.0 * l)
            .collect();
        let total: usize = qualifying.iter().map(|(a, b)| b - a).sum();
        if (total as f64) < limits.minimum_total_percentage / 100.0 * l {
            return Ok(Vec::new());
        }
        let s_cells = rows as f64;
        let shortening = l - (s_cells * limits.final_aspect_ratio).round();
        if shortening < limits.minimum_individual_percentage / 100.0 * l {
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

    fn drawing_of(model: StaticModel, scale: f64) -> (Drawing, SheetId, ViewId) {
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

    /// A 10 x 6 cm block (100 x 60 mm on paper at 1:1) with a boss of radius 1 cm at its
    /// centre: key X positions 0, 40, 50, 60, 100 and Y 0, 20, 30, 40, 60 from the corner.
    fn drawing(l: f64, w: f64, scale: f64) -> (Drawing, SheetId, ViewId) {
        let mut model = StaticModel::new("Part");
        for (i, body) in crate::test_support::block_and_boss(l, w, 2.0, 1.0)
            .into_iter()
            .enumerate()
        {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        drawing_of(model, scale)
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
    fn moving_a_view_moves_its_projected_edges_with_its_curves() {
        let (mut d, _, v) = drawing(10.0, 6.0, 1.0);
        let before = d.view(v).unwrap().edges.clone();
        assert!(!before.is_empty());
        let delta = Vector2::new(12.5, -7.0);
        d.move_view_by(v, delta).unwrap();
        let after = &d.view(v).unwrap().edges;
        assert_eq!(after.len(), before.len());
        for (a, b) in before.iter().zip(after) {
            assert_eq!(b.geometry, a.geometry.translated(delta));
            let by = crate::geometry2d::Placement {
                anchor: Point2::ORIGIN,
                origin: Point2::ORIGIN + delta,
                k: 1.0,
            };
            assert_eq!(b.curve, a.curve.placed(&by));
        }
    }

    #[test]
    fn tidy_up_steps_follow_their_switches() {
        // Too big for the sheet at 5:1.
        let (mut d, s, v) = drawing(10.0, 6.0, 5.0);
        let prefs = &mut d
            .automation
            .component_preferences
            .auto_dimension_preferences;
        prefs.is_auto_scale_views_enabled = false;
        prefs.is_auto_nest_views_enabled = false;
        let before = d.view(v).unwrap().center_mm();
        d.tidy_up(s).unwrap();
        assert_eq!(d.view_scale(v).unwrap(), 5.0);
        assert_eq!(d.view(v).unwrap().center_mm(), before);
        // Fit option none: nothing scales even with the step on.
        let prefs = &mut d
            .automation
            .component_preferences
            .auto_dimension_preferences;
        prefs.is_auto_scale_views_enabled = true;
        prefs.view_fit_type = ViewFitTypes::None;
        d.tidy_up(s).unwrap();
        assert_eq!(d.view_scale(v).unwrap(), 5.0);
        // Move to a bigger sheet: the scale stays and the sheet grows.
        let size = d.sheet(s).unwrap().sheet_size();
        d.automation
            .component_preferences
            .auto_dimension_preferences
            .view_fit_type = ViewFitTypes::MoveToBiggerSheet;
        d.tidy_up(s).unwrap();
        assert_eq!(d.view_scale(v).unwrap(), 5.0);
        let grown = d.sheet(s).unwrap().sheet_size();
        let area = |z: SheetSizes| z.dimensions_mm().map_or(0.0, |(w, h)| w * h);
        assert!(area(grown) > area(size));
        // Scale down (the default).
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

    #[test]
    fn automatic_creation_breaks_only_much_longer_views() {
        // On paper 10:1 is long enough for both limit sets; 3:1 only for the sheet's own.
        let bar = |l: f64| {
            let model = StaticModel::new("Bar").with_body(ModelBody::new(
                "b",
                "c",
                crate::test_support::block(l, 4.0, 2.0),
            ));
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            d.set_model_reference(model.into_ref(), None);
            let s = d.active_sheet();
            let mut input = d.create_base_view_input();
            input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
            input.view_parameters.set_scale_value(0.5).unwrap();
            let v = d.add_base_view(s, &input).unwrap();
            (d, s, v)
        };
        for (l, limits, broken) in [
            (40.0, BreakLimits::AUTOMATIC, true),
            (12.0, BreakLimits::AUTOMATIC, false),
            (12.0, BreakLimits::SHEET, true),
        ] {
            let (mut d, s, v) = bar(l);
            assert!(d.auto_break_with(s, &[v], limits).unwrap());
            assert_eq!(
                !d.view(v).unwrap().breaks().is_empty(),
                broken,
                "{l} {limits:?}"
            );
        }
        assert_eq!(BreakLimits::AUTOMATIC.final_aspect_ratio, 4.0);
        assert_eq!(BreakLimits::AUTOMATIC.minimum_total_percentage, 75.0);
        assert_eq!(BreakLimits::AUTOMATIC.minimum_individual_percentage, 30.0);
    }
}

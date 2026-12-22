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

use crate::dimension::{AttachRole, Attachment, DimensionKind, DimensionStyle};
use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{
    DatumPositionsTypes, DimensionStrategyTypes, DrawingStandardTypes, DrawingUnitTypes,
    SheetSizes, ViewTypes,
};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status};
use crate::geometry2d::ViewGeometry;
use crate::preferences::{AutoDimensionPreferences, AutomationPreferences, ViewFitTypes};
use crate::view::{CurveRef, View};

/// Distance (mm, paper) kept between parallel rows of dimensions when they are arranged:
/// 0.375 inch.
pub const ROW_PITCH_MM: f64 = 9.525;
/// Shortest leader (mm, paper) of a radius or diameter dimension after arranging: 0.75 inch.
pub const MIN_LEADER_MM: f64 = 19.05;

/// Distance (paper units) below which two points or coordinates are the same.
pub const LINEAR_TOLERANCE: f64 = 1e-6;
/// Angle (radians) below which two directions are the same.
pub const ANGULAR_TOLERANCE: f64 = 1e-4;
/// Radius difference (paper units) below which two round curves have the same size.
pub const SAME_SIZE_LINEAR_TOLERANCE: f64 = 1e-5;
/// Sweep difference (radians) below which two arcs have the same size.
pub const SAME_SIZE_ANGULAR_TOLERANCE: f64 = 1e-4;
/// Candidates a recipe collects at most; generation stops there.
pub const MAX_CANDIDATES: usize = 1000;
/// The largest slider value.
pub const SLIDER_MAX: u32 = 20;
/// The slider value of every recipe but the overall one.
pub const SLIDER_DEFAULT: u32 = 10;
/// The slider value of the overall recipe.
pub const OVERALL_SLIDER: u32 = 20;
/// A slanted edge gets an angular dimension only when strictly longer than this (paper
/// units).
pub const MIN_ANGULAR_EDGE: f64 = 1.0;
/// An open arc shorter than this (paper units) has a small radius.
pub const SMALL_ARC_LENGTH: f64 = 5.0;
/// An open arc sweeping less than this (radians, 45 degrees) has a small radius.
pub const SMALL_ARC_SWEEP: f64 = std::f64::consts::FRAC_PI_4;
/// A linear dimension shorter than this (paper units) by more than the linear tolerance is
/// optional.
pub const SHORT_LINEAR: f64 = 0.3;
/// Cells along the longer side of a view's cell map (symmetry test).
const SYMMETRY_CELLS: f64 = 512.0;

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
    model_type: Option<AutoDimensionModelType>,
    slider: Option<u32>,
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

    /// The kind of design whose preferences the automatic strategy and the arrange switch
    /// come from (none: read from the target view).
    #[must_use]
    pub fn model_type(&self) -> Option<AutoDimensionModelType> {
        self.model_type
    }

    /// Sets the kind of design.
    pub fn set_model_type(&mut self, value: Option<AutoDimensionModelType>) {
        self.model_type = value;
    }

    /// How many dimensions are placed at most (none: the recipe's own value).
    #[must_use]
    pub fn slider(&self) -> Option<u32> {
        self.slider
    }

    /// Sets the slider; values above [`SLIDER_MAX`] are refused.
    pub fn set_slider(&mut self, value: u32) -> DrawingResult<()> {
        if value > SLIDER_MAX {
            return Err(crate::error::rejected_value());
        }
        self.slider = Some(value);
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

/// The candidate generators a recipe runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct Generators {
    /// One horizontal and one vertical dimension over the whole view.
    pub overall: bool,
    /// Horizontal dimensions from the datum to every group.
    pub horizontal_baseline: bool,
    /// Vertical dimensions from the datum to every group.
    pub vertical_baseline: bool,
    /// Horizontal dimensions between neighbouring groups.
    pub horizontal_chain: bool,
    /// Vertical dimensions between neighbouring groups.
    pub vertical_chain: bool,
    /// Chain candidates start one priority step down.
    pub chains_ranked_down: bool,
    /// The length of every horizontal and vertical edge.
    pub edge: bool,
    /// One ordinate per group and axis from the datum.
    pub ordinate: bool,
    /// The low-side groups of a symmetric axis to its centre line.
    pub symmetric: bool,
    /// A baseline from the centre line of a symmetric axis.
    pub symmetric_baseline: bool,
    /// Ordinates from the centre line of a symmetric axis.
    pub symmetric_ordinate: bool,
    /// A diameter for every circle, a radius for every arc.
    pub circular: bool,
    /// Same-size circles and arcs share one circular dimension.
    pub same_size_circles: bool,
    /// Angles of long slanted edges.
    pub angular: bool,
    /// The true length of slanted edges.
    pub aligned: bool,
    /// The legs of 45-degree corner chamfers.
    pub chamfer: bool,
    /// The priority modifiers.
    pub priority_modifiers: bool,
}

/// What a strategy does: its generators and its placement limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Recipe {
    /// The generators.
    pub generators: Generators,
    /// The largest slider value.
    pub max: u32,
    /// How many green candidates are placed at most.
    pub slider: u32,
    /// The datum corner.
    pub datum: DatumPositionsTypes,
    /// Prefer the symmetric strategies.
    pub prefer_symmetric: bool,
    /// Prefer hole and thread notes to plain dimensions on holes.
    pub prefer_hole_thread_note: bool,
    /// Remove dimensions of the chain whose curves are gone.
    pub remove_disassociated: bool,
}

impl Recipe {
    /// The recipe of a strategy (automatic is resolved before; it gets the overall recipe).
    #[must_use]
    pub fn of(strategy: DimensionStrategyTypes) -> Self {
        let mut g = Generators::default();
        let detail = |g: &mut Generators| {
            g.circular = true;
            g.same_size_circles = true;
            g.angular = true;
            g.priority_modifiers = true;
        };
        match strategy {
            DimensionStrategyTypes::Overall | DimensionStrategyTypes::Automatic => {
                g.overall = true;
            }
            DimensionStrategyTypes::Baseline => {
                detail(&mut g);
                g.horizontal_baseline = true;
                g.vertical_baseline = true;
                g.horizontal_chain = true;
                g.vertical_chain = true;
                g.chains_ranked_down = true;
                g.aligned = true;
                g.chamfer = true;
            }
            DimensionStrategyTypes::Chain => {
                detail(&mut g);
                g.horizontal_chain = true;
                g.vertical_chain = true;
                g.edge = true;
                g.symmetric = true;
                g.aligned = true;
                g.chamfer = true;
            }
            DimensionStrategyTypes::Ordinate => {
                detail(&mut g);
                g.ordinate = true;
            }
            DimensionStrategyTypes::Symmetric => {
                detail(&mut g);
                g.symmetric = true;
                g.aligned = true;
            }
            DimensionStrategyTypes::SymmetricWithBaseline => {
                detail(&mut g);
                g.symmetric_baseline = true;
                g.aligned = true;
            }
            DimensionStrategyTypes::SymmetricWithOrdinate => {
                detail(&mut g);
                g.symmetric_ordinate = true;
            }
        }
        let overall = matches!(
            strategy,
            DimensionStrategyTypes::Overall | DimensionStrategyTypes::Automatic
        );
        Self {
            generators: g,
            max: SLIDER_MAX,
            slider: if overall {
                OVERALL_SLIDER
            } else {
                SLIDER_DEFAULT
            },
            datum: DatumPositionsTypes::BottomLeft,
            prefer_symmetric: false,
            prefer_hole_thread_note: true,
            remove_disassociated: true,
        }
    }
}

/// The zone of a candidate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Zone {
    /// Placed.
    Green,
    /// Optional: not placed.
    Yellow,
    /// Excluded.
    Red,
}

/// A proposed dimension.
#[derive(Clone, Debug)]
pub(crate) struct Candidate {
    pub(crate) view: ViewId,
    pub(crate) kind: DimensionKind,
    pub(crate) placement: Point2,
    pub(crate) zone: Zone,
    pub(crate) priority: u64,
    /// A locked candidate is placed whatever its zone says.
    pub(crate) locked: bool,
    /// The measured points (paper) of a linear or ordinate candidate.
    pub(crate) ends: Option<(Point2, Point2)>,
}

impl Candidate {
    fn new(view: ViewId, kind: DimensionKind, placement: Point2) -> Self {
        Self {
            view,
            kind,
            placement,
            zone: Zone::Green,
            priority: 1,
            locked: false,
            ends: None,
        }
    }

    fn with_ends(mut self, a: Point2, b: Point2) -> Self {
        self.ends = Some((a, b));
        self
    }

    /// One priority step up.
    pub(crate) fn raise(&mut self) {
        self.priority = self.priority.saturating_add(1);
    }

    /// One priority step down.
    pub(crate) fn lower(&mut self) {
        self.priority = self.priority.saturating_sub(1);
    }

    /// Moves the candidate to a less wanted zone (never back to a better one).
    fn demote(&mut self, zone: Zone) {
        self.zone = self.zone.max(zone);
    }

    /// The zone ranking uses: a locked candidate counts as green.
    pub(crate) fn effective_zone(&self) -> Zone {
        if self.locked { Zone::Green } else { self.zone }
    }
}

/// Orders candidates for placement: red ones are dropped, the rest sorted by zone and then
/// by priority, higher first; equal candidates keep their generation order.
pub(crate) fn rank(mut candidates: Vec<Candidate>) -> Vec<Candidate> {
    candidates.retain(|c| c.effective_zone() != Zone::Red);
    candidates.sort_by(|a, b| {
        a.effective_zone()
            .cmp(&b.effective_zone())
            .then(b.priority.cmp(&a.priority))
    });
    candidates
}

/// Whether two candidates measure the same thing on one view.
fn same_measurement(a: &Candidate, b: &Candidate, tol: f64) -> bool {
    if a.view != b.view {
        return false;
    }
    let span = |c: &Candidate, along_x: bool| {
        c.ends.map(|(p, q)| {
            let (u, v) = if along_x { (p.x, q.x) } else { (p.y, q.y) };
            (u.min(v), u.max(v))
        })
    };
    let close = |x: Option<(f64, f64)>, y: Option<(f64, f64)>| match (x, y) {
        (Some(x), Some(y)) => (x.0 - y.0).abs() <= tol && (x.1 - y.1).abs() <= tol,
        _ => false,
    };
    match (&a.kind, &b.kind) {
        (
            DimensionKind::Linear {
                aligned: false,
                horizontal: h1,
                ..
            },
            DimensionKind::Linear {
                aligned: false,
                horizontal: h2,
                ..
            },
        ) => h1 == h2 && close(span(a, *h1), span(b, *h2)),
        (
            DimensionKind::Ordinate { along_x: x1, .. },
            DimensionKind::Ordinate { along_x: x2, .. },
        ) => {
            let at = |c: &Candidate, along_x: bool| {
                c.ends
                    .map(|(p, o)| if along_x { (p.x, o.x) } else { (p.y, o.y) })
            };
            x1 == x2 && close(at(a, *x1), at(b, *x2))
        }
        (
            DimensionKind::Angular { first, second },
            DimensionKind::Angular {
                first: f,
                second: s,
            },
        ) => (first == f && second == s) || (first == s && second == f),
        _ => a.kind == b.kind,
    }
}

/// The candidates that are placed: the ranked green ones without repeats, at most `slider`.
pub(crate) fn select(candidates: Vec<Candidate>, slider: u32, tol: f64) -> Vec<Candidate> {
    let mut kept: Vec<Candidate> = Vec::new();
    for c in rank(candidates) {
        if c.effective_zone() != Zone::Green {
            continue;
        }
        if kept.iter().any(|k| same_measurement(k, &c, tol)) {
            continue;
        }
        kept.push(c);
    }
    kept.truncate(slider as usize);
    kept
}

/// A key point of a view and how to attach to it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KeyPoint {
    pub(crate) at: Attachment,
    pub(crate) p: Point2,
    /// Counts for horizontal (X) dimensions.
    pub(crate) x_ok: bool,
    /// Counts for vertical (Y) dimensions.
    pub(crate) y_ok: bool,
    /// An extreme point of a round curve (otherwise an end or a centre).
    pub(crate) tangency: bool,
}

impl KeyPoint {
    fn plain(at: Attachment, p: Point2) -> Self {
        Self {
            at,
            p,
            x_ok: true,
            y_ok: true,
            tangency: false,
        }
    }

    fn coord(&self, along_x: bool) -> f64 {
        if along_x { self.p.x } else { self.p.y }
    }

    fn counts(&self, along_x: bool) -> bool {
        if along_x { self.x_ok } else { self.y_ok }
    }
}

/// The key points of one curve: ends, centre, and the tangency points of round curves. A
/// tangency point where the tangent runs along Y is an X extreme and counts for X only; one
/// where it runs along X counts for Y only.
fn curve_points(curve: CurveRef, g: &ViewGeometry) -> Vec<KeyPoint> {
    let mut out = Vec::new();
    let mut push = |role: AttachRole| {
        let p = match role {
            AttachRole::Start => g.start_point(),
            AttachRole::End => g.end_point(),
            AttachRole::Center => g.center(),
            _ => None,
        };
        if let Some(p) = p {
            out.push(KeyPoint::plain(Attachment { curve, role }, p));
        }
    };
    let quarter = std::f64::consts::FRAC_PI_2;
    match g {
        ViewGeometry::Line { .. }
        | ViewGeometry::Polyline { .. }
        | ViewGeometry::Ellipse { .. }
        | ViewGeometry::Spline { .. } => {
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
            let sweep = end_angle - start_angle;
            let first = (start_angle / quarter).ceil() as i64;
            let last = (end_angle / quarter).floor() as i64;
            for k in first..=last {
                let a = k as f64 * quarter;
                if a <= *start_angle || a >= *end_angle || sweep <= 0.0 {
                    continue;
                }
                let x_extreme = k.rem_euclid(2) == 0;
                out.push(KeyPoint {
                    at: Attachment {
                        curve,
                        role: AttachRole::Parameter((a - start_angle) / sweep),
                    },
                    p: *center + Vector2::new(a.cos(), a.sin()) * *radius,
                    x_ok: x_extreme,
                    y_ok: !x_extreme,
                    tangency: true,
                });
            }
        }
        ViewGeometry::Circle { center, radius } => {
            push(AttachRole::Center);
            for k in 0..4 {
                let a = f64::from(k) * quarter;
                let x_extreme = k % 2 == 0;
                out.push(KeyPoint {
                    at: Attachment {
                        curve,
                        role: AttachRole::Parameter(f64::from(k) / 4.0),
                    },
                    p: *center + Vector2::new(a.cos(), a.sin()) * *radius,
                    x_ok: x_extreme,
                    y_ok: !x_extreme,
                    tangency: true,
                });
            }
        }
    }
    out
}

/// Merges points closer than `tol`: the merged point counts for an axis when any of its
/// points does, and attaches to an end or centre rather than a tangency point.
pub(crate) fn merge_points(points: &[KeyPoint], tol: f64) -> Vec<KeyPoint> {
    let mut out: Vec<KeyPoint> = Vec::new();
    for k in points {
        if let Some(m) = out.iter_mut().find(|m| m.p.distance_to(k.p) <= tol) {
            m.x_ok |= k.x_ok;
            m.y_ok |= k.y_ok;
            if m.tangency && !k.tangency {
                m.at = k.at;
                m.p = k.p;
                m.tangency = false;
            }
        } else {
            out.push(*k);
        }
    }
    out
}

/// Coordinates along one axis shared by one or more key points.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Group {
    /// The coordinate of the first point that joined the group.
    pub(crate) key: f64,
    /// The first point of the group that counts for the axis.
    pub(crate) rep: KeyPoint,
}

/// Groups points along one axis: sorted by coordinate, a point joins the current group when
/// it lies within `tol` of the group's key (the first value inserted, not an average).
/// Groups come out ascending; a group with no point that counts for the axis is skipped.
pub(crate) fn axis_groups(points: &[KeyPoint], along_x: bool, tol: f64) -> Vec<Group> {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a.coord(along_x).total_cmp(&b.coord(along_x)));
    let mut raw: Vec<(f64, Vec<KeyPoint>)> = Vec::new();
    for k in sorted {
        match raw.last_mut() {
            Some((key, members)) if (k.coord(along_x) - *key).abs() <= tol => members.push(k),
            _ => raw.push((k.coord(along_x), vec![k])),
        }
    }
    raw.into_iter()
        .filter_map(|(key, members)| {
            members
                .into_iter()
                .find(|k| k.counts(along_x))
                .map(|rep| Group { key, rep })
        })
        .collect()
}

/// A rasterised picture of a view's drawn curves.
pub(crate) struct CellMap {
    nx: usize,
    ny: usize,
    occupied: Vec<bool>,
}

impl CellMap {
    /// The cell map of a view: the longer side is split into [`SYMMETRY_CELLS`] square cells
    /// and every cell a drawn curve passes through is set.
    pub(crate) fn of_view(view: &View) -> Option<Self> {
        let (lo, hi) = view.extent_mm()?;
        let (w, h) = (hi.x - lo.x, hi.y - lo.y);
        let longest = w.max(h);
        if longest <= 0.0 {
            return None;
        }
        let cell = longest / SYMMETRY_CELLS;
        let nx = ((w / cell).round() as usize).max(1);
        let ny = ((h / cell).round() as usize).max(1);
        let mut occupied = vec![false; nx * ny];
        for c in view.curves() {
            let g = c.geometry();
            let n = ((g.length() / cell) * 2.0).ceil().max(2.0) as usize;
            for i in 0..=n {
                if let Some(p) = g.point_at(i as f64 / n as f64) {
                    let ix = (((p.x - lo.x) / cell).floor().max(0.0) as usize).min(nx - 1);
                    let iy = (((p.y - lo.y) / cell).floor().max(0.0) as usize).min(ny - 1);
                    occupied[iy * nx + ix] = true;
                }
            }
        }
        Some(Self { nx, ny, occupied })
    }

    fn at(&self, i: usize, j: usize) -> bool {
        self.occupied[j * self.nx + i]
    }

    /// Whether the map equals its mirror image about its vertical (`about_vertical`) or
    /// horizontal centre line: every set cell has a set cell at its mirror position, one
    /// cell of slack either way.
    pub(crate) fn is_mirror_symmetric(&self, about_vertical: bool) -> bool {
        let near = |i: usize, j: usize| {
            let (i0, i1) = (i.saturating_sub(1), (i + 1).min(self.nx - 1));
            let (j0, j1) = (j.saturating_sub(1), (j + 1).min(self.ny - 1));
            (i0..=i1).any(|a| (j0..=j1).any(|b| self.at(a, b)))
        };
        (0..self.ny).all(|j| {
            (0..self.nx).all(|i| {
                if !self.at(i, j) {
                    return true;
                }
                if about_vertical {
                    near(self.nx - 1 - i, j)
                } else {
                    near(i, self.ny - 1 - j)
                }
            })
        })
    }
}

/// A unit direction counts as horizontal or vertical within the angular tolerance.
fn is_horizontal(u: Vector2) -> bool {
    u.y.abs() <= ANGULAR_TOLERANCE.sin()
}

fn is_vertical(u: Vector2) -> bool {
    u.x.abs() <= ANGULAR_TOLERANCE.sin()
}

fn line_dir(g: &ViewGeometry) -> Option<Vector2> {
    match g {
        ViewGeometry::Line { start, end } => (*end - *start).try_normalized(),
        _ => None,
    }
}

fn line_ends(g: &ViewGeometry) -> Option<(Point2, Point2)> {
    match g {
        ViewGeometry::Line { start, end } => Some((*start, *end)),
        _ => None,
    }
}

/// Everything auto-dimension reads from one view.
struct ViewData {
    id: ViewId,
    lo: Point2,
    hi: Point2,
    /// Linear tolerance (paper mm).
    tol: f64,
    /// Paper millimetres per paper unit.
    unit: f64,
    /// Distance from the view to the dimension lines (paper mm).
    spacing: f64,
    /// The datum is on the left (else on the right).
    left: bool,
    /// The datum is at the bottom (else at the top).
    bottom: bool,
    /// The visible curves.
    curves: Vec<(CurveRef, ViewGeometry)>,
    /// Loops as indices into `curves`.
    loops: Vec<Vec<usize>>,
    /// Point groups: one per loop, then one per set of collinear lines.
    point_groups: Vec<Vec<KeyPoint>>,
    /// Mirror-symmetric about the vertical centre line (X) and the horizontal one (Y).
    symmetric_x: bool,
    symmetric_y: bool,
}

impl ViewData {
    fn of(
        drawing: &Drawing,
        view: ViewId,
        datum: DatumPositionsTypes,
    ) -> DrawingResult<Option<Self>> {
        let v = drawing.view(view)?;
        let Some((lo, hi)) = v.extent_mm() else {
            return Ok(None);
        };
        let unit = crate::units::drawing_length_unit_mm(drawing.standard());
        let tol = LINEAR_TOLERANCE * unit;
        let style = DimensionStyle::of(drawing.standard());
        let curves: Vec<(CurveRef, ViewGeometry)> = v
            .curves()
            .iter()
            .filter(|c| c.is_visible())
            .map(|c| {
                (
                    CurveRef {
                        view,
                        handle: c.handle(),
                    },
                    c.geometry().clone(),
                )
            })
            .collect();
        let loops = Self::loops(&curves, tol);
        let mut point_groups: Vec<Vec<KeyPoint>> = loops
            .iter()
            .map(|l| {
                let pts: Vec<KeyPoint> = l
                    .iter()
                    .flat_map(|i| curve_points(curves[*i].0, &curves[*i].1))
                    .collect();
                merge_points(&pts, tol)
            })
            .collect();
        for set in Self::collinear_sets(&curves, tol) {
            let pts: Vec<KeyPoint> = set
                .iter()
                .flat_map(|i| curve_points(curves[*i].0, &curves[*i].1))
                .collect();
            point_groups.push(merge_points(&pts, tol));
        }
        let map = CellMap::of_view(v);
        let left = matches!(
            datum,
            DatumPositionsTypes::BottomLeft | DatumPositionsTypes::TopLeft
        );
        let bottom = matches!(
            datum,
            DatumPositionsTypes::BottomLeft | DatumPositionsTypes::BottomRight
        );
        Ok(Some(Self {
            id: view,
            lo,
            hi,
            tol,
            unit,
            spacing: style.spacing(v.effective_scale()),
            left,
            bottom,
            curves,
            loops,
            point_groups,
            symmetric_x: map.as_ref().is_some_and(|m| m.is_mirror_symmetric(true)),
            symmetric_y: map.as_ref().is_some_and(|m| m.is_mirror_symmetric(false)),
        }))
    }

    /// Curves joined end to end (closed shapes alone), in order of their first curve.
    fn loops(curves: &[(CurveRef, ViewGeometry)], tol: f64) -> Vec<Vec<usize>> {
        let n = curves.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        let ends = |g: &ViewGeometry| -> Vec<Point2> {
            if g.is_closed() {
                return Vec::new();
            }
            [g.start_point(), g.end_point()]
                .into_iter()
                .flatten()
                .collect()
        };
        let all: Vec<Vec<Point2>> = curves.iter().map(|(_, g)| ends(g)).collect();
        for i in 0..n {
            for j in (i + 1)..n {
                let touch = all[i]
                    .iter()
                    .any(|a| all[j].iter().any(|b| a.distance_to(*b) <= tol));
                if touch {
                    let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                    if a != b {
                        parent[b.max(a)] = a.min(b);
                    }
                }
            }
        }
        let mut out: Vec<(usize, Vec<usize>)> = Vec::new();
        for i in 0..n {
            let r = root(&mut parent, i);
            match out.iter_mut().find(|(k, _)| *k == r) {
                Some((_, members)) => members.push(i),
                None => out.push((r, vec![i])),
            }
        }
        out.into_iter().map(|(_, m)| m).collect()
    }

    /// Lines lying on one infinite line, as indices into `curves`.
    fn collinear_sets(curves: &[(CurveRef, ViewGeometry)], tol: f64) -> Vec<Vec<usize>> {
        let mut sets: Vec<(Point2, Vector2, Vec<usize>)> = Vec::new();
        for (i, (_, g)) in curves.iter().enumerate() {
            let (Some((a, _)), Some(u)) = (line_ends(g), line_dir(g)) else {
                continue;
            };
            let found = sets.iter_mut().find(|(o, w, _)| {
                let parallel = (u.x * w.y - u.y * w.x).abs() <= ANGULAR_TOLERANCE.sin();
                let d = a - *o;
                parallel && (d.x * w.y - d.y * w.x).abs() <= tol
            });
            match found {
                Some((_, _, members)) => members.push(i),
                None => sets.push((a, u, vec![i])),
            }
        }
        sets.into_iter().map(|(_, _, m)| m).collect()
    }

    fn center(&self) -> Point2 {
        self.lo.midpoint(self.hi)
    }

    /// The groups of every point group along an axis.
    fn groups(&self, along_x: bool) -> Vec<Vec<Group>> {
        self.point_groups
            .iter()
            .map(|pg| axis_groups(pg, along_x, self.tol))
            .collect()
    }

    /// Whether runs along an axis start at its low end.
    fn runs_upward(&self, along_x: bool) -> bool {
        if along_x { self.left } else { self.bottom }
    }

    /// The datum group of an axis: the first group at the datum end over the whole view.
    fn datum(&self, groups: &[Vec<Group>], along_x: bool) -> Option<Group> {
        let all = groups.iter().flatten();
        if self.runs_upward(along_x) {
            all.min_by(|a, b| a.key.total_cmp(&b.key)).copied()
        } else {
            all.max_by(|a, b| a.key.total_cmp(&b.key)).copied()
        }
    }

    /// A point group's groups in run order (from the datum end).
    fn run(&self, groups: &[Group], along_x: bool) -> Vec<Group> {
        let mut v = groups.to_vec();
        if !self.runs_upward(along_x) {
            v.reverse();
        }
        v
    }

    /// The shared dimension-line position: horizontal dimensions on the datum-side
    /// horizontal edge of the view's extent, one spacing outward; vertical ones likewise.
    fn row(&self, horizontal: bool, along: f64) -> Point2 {
        if horizontal {
            let y = if self.bottom {
                self.lo.y - self.spacing
            } else {
                self.hi.y + self.spacing
            };
            Point2::new(along, y)
        } else {
            let x = if self.left {
                self.lo.x - self.spacing
            } else {
                self.hi.x + self.spacing
            };
            Point2::new(x, along)
        }
    }

    fn linear(
        &self,
        a: Attachment,
        pa: Point2,
        b: Attachment,
        pb: Point2,
        horizontal: bool,
    ) -> Option<Candidate> {
        let (u, w) = if horizontal {
            (pa.x, pb.x)
        } else {
            (pa.y, pb.y)
        };
        if (w - u).abs() <= self.tol {
            return None;
        }
        let kind = DimensionKind::Linear {
            start: a,
            end: b,
            aligned: false,
            horizontal,
        };
        Some(Candidate::new(self.id, kind, self.row(horizontal, 0.5 * (u + w))).with_ends(pa, pb))
    }

    fn between(&self, a: &Group, b: &Group, horizontal: bool) -> Option<Candidate> {
        self.linear(a.rep.at, a.rep.p, b.rep.at, b.rep.p, horizontal)
    }

    /// A dimension from a group to the view's centre line.
    fn to_center(&self, g: &Group, horizontal: bool) -> Option<Candidate> {
        let c = Attachment {
            curve: g.rep.at.curve,
            role: AttachRole::ViewCenter,
        };
        self.linear(g.rep.at, g.rep.p, c, self.center(), horizontal)
    }

    fn ordinate(
        &self,
        point: &KeyPoint,
        datum: Attachment,
        origin: Point2,
        along_x: bool,
    ) -> Candidate {
        let kind = DimensionKind::Ordinate {
            point: point.at,
            datum,
            along_x,
        };
        Candidate::new(self.id, kind, self.row(along_x, point.coord(along_x)))
            .with_ends(point.p, origin)
    }

    fn overall(&self, out: &mut Vec<Candidate>) {
        for along_x in [true, false] {
            let groups = self.groups(along_x);
            let all: Vec<&Group> = groups.iter().flatten().collect();
            let lo = all.iter().min_by(|a, b| a.key.total_cmp(&b.key));
            let hi = all.iter().max_by(|a, b| a.key.total_cmp(&b.key));
            if let (Some(lo), Some(hi)) = (lo, hi)
                && let Some(c) = self.between(lo, hi, along_x)
            {
                out.push(c);
            }
        }
    }

    fn baseline(&self, out: &mut Vec<Candidate>, along_x: bool) {
        let groups = self.groups(along_x);
        let Some(d) = self.datum(&groups, along_x) else {
            return;
        };
        for pg in &groups {
            for g in self.run(pg, along_x) {
                if (g.key - d.key).abs() > self.tol
                    && let Some(c) = self.between(&d, &g, along_x)
                {
                    out.push(c);
                }
            }
        }
    }

    fn chain(&self, out: &mut Vec<Candidate>, along_x: bool, ranked_down: bool) {
        let groups = self.groups(along_x);
        let Some(d) = self.datum(&groups, along_x) else {
            return;
        };
        for pg in &groups {
            let mut seq = self.run(pg, along_x);
            if seq
                .first()
                .is_some_and(|f| (f.key - d.key).abs() > self.tol)
            {
                seq.insert(0, d);
            }
            for w in seq.windows(2) {
                if let Some(mut c) = self.between(&w[0], &w[1], along_x) {
                    if ranked_down {
                        c.lower();
                    }
                    out.push(c);
                }
            }
        }
    }

    fn edges(&self, out: &mut Vec<Candidate>) {
        for (r, g) in &self.curves {
            let (Some((a, b)), Some(u)) = (line_ends(g), line_dir(g)) else {
                continue;
            };
            let horizontal = if is_horizontal(u) {
                true
            } else if is_vertical(u) {
                false
            } else {
                continue;
            };
            let at = |role| Attachment { curve: *r, role };
            if let Some(c) =
                self.linear(at(AttachRole::Start), a, at(AttachRole::End), b, horizontal)
            {
                out.push(c);
            }
        }
    }

    fn ordinates(&self, out: &mut Vec<Candidate>) {
        for along_x in [true, false] {
            let groups = self.groups(along_x);
            let Some(d) = self.datum(&groups, along_x) else {
                continue;
            };
            for pg in &groups {
                for g in self.run(pg, along_x) {
                    out.push(self.ordinate(&g.rep, d.rep.at, d.rep.p, along_x));
                }
            }
        }
    }

    fn symmetric_axes(&self) -> Vec<bool> {
        [(true, self.symmetric_x), (false, self.symmetric_y)]
            .into_iter()
            .filter(|(_, s)| *s)
            .map(|(a, _)| a)
            .collect()
    }

    /// Per symmetric axis and point group: the low-side groups, at most half the group
    /// count, each to the centre line.
    fn symmetric(&self, out: &mut Vec<Candidate>) {
        for along_x in self.symmetric_axes() {
            let c = if along_x {
                self.center().x
            } else {
                self.center().y
            };
            for pg in self.groups(along_x) {
                let half = pg.len() / 2;
                for g in pg.iter().filter(|g| g.key < c - self.tol).take(half) {
                    if let Some(cand) = self.to_center(g, along_x) {
                        out.push(cand);
                    }
                }
            }
        }
    }

    /// Per symmetric axis: a baseline from the centre line to the groups on the datum side,
    /// outward from the centre.
    fn symmetric_baseline(&self, out: &mut Vec<Candidate>) {
        for along_x in self.symmetric_axes() {
            let c = if along_x {
                self.center().x
            } else {
                self.center().y
            };
            let low = self.runs_upward(along_x);
            for pg in self.groups(along_x) {
                let mut side: Vec<Group> = pg
                    .into_iter()
                    .filter(|g| {
                        if low {
                            g.key < c - self.tol
                        } else {
                            g.key > c + self.tol
                        }
                    })
                    .collect();
                if low {
                    side.reverse();
                }
                for g in &side {
                    if let Some(cand) = self.to_center(g, along_x) {
                        out.push(cand);
                    }
                }
            }
        }
    }

    /// Per symmetric axis: one ordinate per group with its zero on the centre line.
    fn symmetric_ordinate(&self, out: &mut Vec<Candidate>) {
        for along_x in self.symmetric_axes() {
            for pg in self.groups(along_x) {
                for g in self.run(&pg, along_x) {
                    let zero = Attachment {
                        curve: g.rep.at.curve,
                        role: AttachRole::ViewCenter,
                    };
                    out.push(self.ordinate(&g.rep, zero, self.center(), along_x));
                }
            }
        }
    }

    /// A diameter for every circle and a radius for every arc; same-size ones share one.
    /// Arcs shorter than [`SMALL_ARC_LENGTH`] or sweeping less than [`SMALL_ARC_SWEEP`] are
    /// optional.
    fn circular(&self, out: &mut Vec<Candidate>, same_size: bool) {
        let mut seen: Vec<(f64, Option<f64>)> = Vec::new();
        let mid = self.center();
        for (r, g) in &self.curves {
            let (center, radius, sweep) = match g {
                ViewGeometry::Circle { center, radius } => (*center, *radius, None),
                ViewGeometry::Arc {
                    center,
                    radius,
                    start_angle,
                    end_angle,
                } => (*center, *radius, Some(end_angle - start_angle)),
                _ => continue,
            };
            if same_size
                && seen.iter().any(|(sr, ss)| {
                    (sr - radius).abs() <= SAME_SIZE_LINEAR_TOLERANCE * self.unit
                        && match (ss, sweep) {
                            (None, None) => true,
                            (Some(a), Some(b)) => (a - b).abs() <= SAME_SIZE_ANGULAR_TOLERANCE,
                            _ => false,
                        }
                })
            {
                continue;
            }
            seen.push((radius, sweep));
            let dir = match sweep {
                Some(_) => g.mid_point().and_then(|m| (m - center).try_normalized()),
                None => (center - mid).try_normalized(),
            }
            .unwrap_or(Vector2::new(
                std::f64::consts::FRAC_1_SQRT_2,
                std::f64::consts::FRAC_1_SQRT_2,
            ));
            let at = center + dir * (radius + self.spacing);
            let mut c = match sweep {
                None => Candidate::new(self.id, DimensionKind::Diameter { curve: *r }, at),
                Some(s) => {
                    let mut c = Candidate::new(self.id, DimensionKind::Radius { curve: *r }, at);
                    if radius * s < SMALL_ARC_LENGTH * self.unit || s < SMALL_ARC_SWEEP {
                        c.demote(Zone::Yellow);
                    }
                    c
                }
            };
            c.ends = None;
            out.push(c);
        }
    }

    /// The lines touching an end point of line `i`, with the shared point.
    fn neighbours(&self, i: usize) -> Vec<(usize, Point2)> {
        let Some((a, b)) = line_ends(&self.curves[i].1) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for (j, (_, g)) in self.curves.iter().enumerate() {
            if j == i {
                continue;
            }
            let Some((c, d)) = line_ends(g) else { continue };
            for p in [a, b] {
                if p.distance_to(c) <= self.tol || p.distance_to(d) <= self.tol {
                    out.push((j, p));
                }
            }
        }
        out
    }

    /// An angle for every slanted edge strictly longer than [`MIN_ANGULAR_EDGE`], against
    /// a neighbouring edge (a horizontal or vertical one when there is one).
    fn angular(&self, out: &mut Vec<Candidate>) {
        let mut done: Vec<(u64, u64)> = Vec::new();
        for (i, (r, g)) in self.curves.iter().enumerate() {
            let (Some((a, b)), Some(u)) = (line_ends(g), line_dir(g)) else {
                continue;
            };
            if is_horizontal(u) || is_vertical(u) {
                continue;
            }
            if a.distance_to(b) - MIN_ANGULAR_EDGE * self.unit <= self.tol {
                continue;
            }
            let nb: Vec<(usize, Point2)> = self
                .neighbours(i)
                .into_iter()
                .filter(|(j, _)| {
                    line_dir(&self.curves[*j].1)
                        .is_some_and(|w| (u.x * w.y - u.y * w.x).abs() > ANGULAR_TOLERANCE.sin())
                })
                .collect();
            let pick = nb
                .iter()
                .find(|(j, _)| {
                    line_dir(&self.curves[*j].1).is_some_and(|w| is_horizontal(w) || is_vertical(w))
                })
                .or_else(|| nb.first());
            let Some((j, vertex)) = pick.copied() else {
                continue;
            };
            let other = self.curves[j].0;
            let key = (r.handle.min(other.handle), r.handle.max(other.handle));
            if done.contains(&key) {
                continue;
            }
            done.push(key);
            let far = |g: &ViewGeometry| {
                line_ends(g).map(|(s, e)| {
                    if s.distance_to(vertex) <= self.tol {
                        e
                    } else {
                        s
                    }
                })
            };
            let (Some(f1), Some(f2)) = (far(g), far(&self.curves[j].1)) else {
                continue;
            };
            let (Some(u1), Some(u2)) = (
                (f1 - vertex).try_normalized(),
                (f2 - vertex).try_normalized(),
            ) else {
                continue;
            };
            let bis = (u1 + u2).try_normalized().unwrap_or(u1.perp());
            out.push(Candidate::new(
                self.id,
                DimensionKind::Angular {
                    first: *r,
                    second: other,
                },
                vertex + bis * self.spacing,
            ));
        }
    }

    /// The true length of every slanted edge.
    fn aligned(&self, out: &mut Vec<Candidate>) {
        let mid = self.center();
        for (r, g) in &self.curves {
            let (Some((a, b)), Some(u)) = (line_ends(g), line_dir(g)) else {
                continue;
            };
            if is_horizontal(u) || is_vertical(u) || a.distance_to(b) <= self.tol {
                continue;
            }
            let m = a.midpoint(b);
            let mut n = u.perp();
            if n.dot(m - mid) < 0.0 {
                n = -n;
            }
            let at = |role| Attachment { curve: *r, role };
            let kind = DimensionKind::Linear {
                start: at(AttachRole::Start),
                end: at(AttachRole::End),
                aligned: true,
                horizontal: false,
            };
            out.push(Candidate::new(self.id, kind, m + n * self.spacing).with_ends(a, b));
        }
    }

    /// The two legs of every 45-degree corner chamfer (a slanted line between a horizontal
    /// and a vertical edge): optional, one step down.
    fn chamfers(&self, out: &mut Vec<Candidate>) {
        for (i, (r, g)) in self.curves.iter().enumerate() {
            let (Some((a, b)), Some(u)) = (line_ends(g), line_dir(g)) else {
                continue;
            };
            let angle = u.y.atan2(u.x).rem_euclid(std::f64::consts::FRAC_PI_2);
            if (angle - std::f64::consts::FRAC_PI_4).abs() > ANGULAR_TOLERANCE {
                continue;
            }
            let touches = |p: Point2, test: fn(Vector2) -> bool| {
                self.neighbours(i).iter().any(|(j, q)| {
                    q.distance_to(p) <= self.tol && line_dir(&self.curves[*j].1).is_some_and(test)
                })
            };
            let corner = (touches(a, is_horizontal) && touches(b, is_vertical))
                || (touches(a, is_vertical) && touches(b, is_horizontal));
            if !corner {
                continue;
            }
            let at = |role| Attachment { curve: *r, role };
            for horizontal in [true, false] {
                if let Some(mut c) =
                    self.linear(at(AttachRole::Start), a, at(AttachRole::End), b, horizontal)
                {
                    c.demote(Zone::Yellow);
                    c.lower();
                    out.push(c);
                }
            }
        }
    }

    /// Whether a point lies on a curve.
    fn on(&self, i: usize, p: Point2) -> bool {
        self.curves[i].1.distance_to(p) <= self.tol
    }

    /// Loops of four axis-parallel lines: two horizontal, two vertical.
    fn rectangular_loops(&self) -> Vec<&Vec<usize>> {
        self.loops
            .iter()
            .filter(|l| {
                l.len() == 4 && {
                    let dirs: Vec<Option<Vector2>> =
                        l.iter().map(|i| line_dir(&self.curves[*i].1)).collect();
                    let h = dirs.iter().filter(|d| d.is_some_and(is_horizontal)).count();
                    let v = dirs.iter().filter(|d| d.is_some_and(is_vertical)).count();
                    h == 2 && v == 2
                }
            })
            .collect()
    }

    /// Loops of two parallel lines and two half-turn arcs.
    fn slot_loops(&self) -> Vec<&Vec<usize>> {
        self.loops
            .iter()
            .filter(|l| {
                if l.len() != 4 {
                    return false;
                }
                let dirs: Vec<Vector2> = l
                    .iter()
                    .filter_map(|i| line_dir(&self.curves[*i].1))
                    .collect();
                let halves = l
                    .iter()
                    .filter(|i| match self.curves[**i].1 {
                        ViewGeometry::Arc {
                            start_angle,
                            end_angle,
                            ..
                        } => {
                            (end_angle - start_angle - std::f64::consts::PI).abs()
                                <= ANGULAR_TOLERANCE
                        }
                        _ => false,
                    })
                    .count();
                dirs.len() == 2
                    && halves == 2
                    && (dirs[0].x * dirs[1].y - dirs[0].y * dirs[1].x).abs()
                        <= ANGULAR_TOLERANCE.sin()
            })
            .collect()
    }

    /// Priority modifiers and zones that depend on the view.
    fn modify(&self, c: &mut Candidate, modifiers: bool) {
        let (
            Some((p, q)),
            DimensionKind::Linear {
                aligned,
                horizontal,
                start,
                end,
            },
        ) = (c.ends, c.kind.clone())
        else {
            return;
        };
        let length = if aligned {
            p.distance_to(q)
        } else if horizontal {
            (q.x - p.x).abs()
        } else {
            (q.y - p.y).abs()
        };
        if length < SHORT_LINEAR * self.unit - self.tol {
            c.demote(Zone::Yellow);
        }
        if !modifiers || aligned {
            return;
        }
        let along_x = horizontal;
        let (u, w) = if along_x { (p.x, q.x) } else { (p.y, q.y) };
        let (lo, hi) = (u.min(w), u.max(w));
        // Overall: the dimension spans the view's key points.
        let groups = self.groups(along_x);
        let keys = groups.iter().flatten().map(|g| g.key);
        let kmin = keys.clone().fold(f64::INFINITY, f64::min);
        let kmax = keys.fold(f64::NEG_INFINITY, f64::max);
        let mut raise = 0;
        let mut lower = 0;
        if (lo - kmin).abs() <= self.tol && (hi - kmax).abs() <= self.tol {
            raise += 1;
        }
        // Rectangular loop: between two parallel edges, measured across them.
        let across = |i: usize| {
            line_dir(&self.curves[i].1).is_some_and(|d| {
                if along_x {
                    is_vertical(d)
                } else {
                    is_horizontal(d)
                }
            })
        };
        if self.rectangular_loops().iter().any(|l| {
            l.iter().any(|i| {
                across(*i)
                    && self.on(*i, p)
                    && l.iter().any(|j| j != i && across(*j) && self.on(*j, q))
            })
        }) {
            raise += 1;
        }
        // Slot: both ends on one slot.
        let on_slot = |l: &Vec<usize>, x: Point2| {
            l.iter().any(|i| {
                self.on(*i, x)
                    || self.curves[*i]
                        .1
                        .center()
                        .is_some_and(|m| m.distance_to(x) <= self.tol)
            })
        };
        if self
            .slot_loops()
            .iter()
            .any(|l| on_slot(l, p) && on_slot(l, q))
        {
            raise += 1;
        }
        // Different X/Y: the two ends are offset across the measuring direction.
        let centred = start.role == AttachRole::ViewCenter || end.role == AttachRole::ViewCenter;
        let off = if along_x { q.y - p.y } else { q.x - p.x };
        if !centred && off.abs() > self.tol {
            lower += 1;
        }
        for _ in 0..raise {
            c.raise();
        }
        for _ in 0..lower {
            c.lower();
        }
    }

    /// Runs a recipe's generators on the view.
    fn generate(&self, g: &Generators) -> Vec<Candidate> {
        let mut out = Vec::new();
        if g.overall {
            self.overall(&mut out);
        }
        if g.horizontal_baseline {
            self.baseline(&mut out, true);
        }
        if g.vertical_baseline {
            self.baseline(&mut out, false);
        }
        if g.horizontal_chain {
            self.chain(&mut out, true, g.chains_ranked_down);
        }
        if g.vertical_chain {
            self.chain(&mut out, false, g.chains_ranked_down);
        }
        if g.edge {
            self.edges(&mut out);
        }
        if g.ordinate {
            self.ordinates(&mut out);
        }
        if g.symmetric {
            self.symmetric(&mut out);
        }
        if g.symmetric_baseline {
            self.symmetric_baseline(&mut out);
        }
        if g.symmetric_ordinate {
            self.symmetric_ordinate(&mut out);
        }
        if g.circular {
            self.circular(&mut out, g.same_size_circles);
        }
        if g.angular {
            self.angular(&mut out);
        }
        if g.aligned {
            self.aligned(&mut out);
        }
        if g.chamfer {
            self.chamfers(&mut out);
        }
        for c in &mut out {
            self.modify(c, g.priority_modifiers);
        }
        out
    }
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

    /// The strategy `Automatic` resolves to for a kind of design: the preference of that
    /// kind; when that is automatic too, the engine default: ordinate for flat patterns and
    /// overall for everything else.
    #[must_use]
    pub fn resolve_strategy(&self, model_type: AutoDimensionModelType) -> DimensionStrategyTypes {
        let preferred = self
            .automation
            .auto_dimension_preferences_for(model_type)
            .dimension_strategy_type;
        if preferred != DimensionStrategyTypes::Automatic {
            return preferred;
        }
        if model_type == AutoDimensionModelType::FlatPattern {
            DimensionStrategyTypes::Ordinate
        } else {
            DimensionStrategyTypes::Overall
        }
    }

    /// The recipe and design kind of a run.
    fn auto_dimension_recipe(
        &self,
        chain: &[ViewId],
        input: &AutoDimensionInput,
    ) -> DrawingResult<(Recipe, AutoDimensionModelType)> {
        let model_type = match (input.model_type, chain.first()) {
            (Some(t), _) => t,
            (None, Some(v)) => self.view_model_type(*v)?,
            (None, None) => AutoDimensionModelType::Component,
        };
        let strategy = if input.strategy == DimensionStrategyTypes::Automatic {
            self.resolve_strategy(model_type)
        } else {
            input.strategy
        };
        let mut recipe = Recipe::of(strategy);
        if datum_applicable(strategy) {
            recipe.datum = input.datum;
        }
        if let Some(s) = input.slider {
            recipe.slider = s.min(recipe.max);
        }
        Ok((recipe, model_type))
    }

    /// The candidates of a recipe on a view chain, at most [`MAX_CANDIDATES`]; automatic
    /// dimensions the user deleted are red.
    pub(crate) fn auto_dimension_candidates(
        &self,
        sheet: SheetId,
        chain: &[ViewId],
        recipe: &Recipe,
    ) -> DrawingResult<Vec<Candidate>> {
        let mut out = Vec::new();
        for v in chain {
            if out.len() >= MAX_CANDIDATES {
                break;
            }
            if let Some(data) = ViewData::of(self, *v, recipe.datum)? {
                out.extend(data.generate(&recipe.generators));
            }
        }
        out.truncate(MAX_CANDIDATES);
        let deleted = &self.sheet(sheet)?.content.deleted_automatic;
        for c in &mut out {
            if deleted.iter().any(|d| d.view == c.view && d.kind == c.kind) {
                c.demote(Zone::Red);
            }
        }
        Ok(out)
    }

    /// Adds automatic dimensions to a view chain (§13.4). The target is the input's view, or
    /// with none given the first base view when the sheet has two or more views, or the only
    /// base view. A projected view stands for its whole chain; perspective views get nothing.
    /// Earlier automatic dimensions of the chain are replaced, and dimensions of the chain
    /// whose curves are gone are removed. At most the slider's count of green candidates is
    /// placed over the whole chain, best first; the rows are then arranged when the arrange
    /// switch of the design kind is on. Returns true whenever the run ends normally, also
    /// when nothing was dimensioned.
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
        if chain.is_empty() {
            return Ok(true);
        }
        let (recipe, model_type) = self.auto_dimension_recipe(&chain, input)?;
        let gone: Vec<EntityId> = self
            .sheet(sheet)?
            .content
            .dimensions
            .iter()
            .filter(|d| chain.contains(&d.view))
            .filter(|d| d.automatic || (recipe.remove_disassociated && self.measure(d).is_none()))
            .map(|d| d.id)
            .collect();
        self.sheet_mut(sheet)?
            .content
            .dimensions
            .retain(|d| !gone.contains(&d.id));
        let candidates = self.auto_dimension_candidates(sheet, &chain, &recipe)?;
        let tol = LINEAR_TOLERANCE * crate::units::drawing_length_unit_mm(self.standard());
        for c in select(candidates, recipe.slider, tol) {
            self.push_dimension(sheet, c.view, c.kind, c.placement, true)?;
        }
        if self
            .automation
            .auto_dimension_preferences_for(model_type)
            .is_arrange_dimensions_enabled
        {
            self.arrange_dimensions(sheet, Some(&chain))?;
        }
        Ok(true)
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
                    .curve(curve.handle)
                    .map(|c| c.geometry().clone())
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
    fn break_windows(&self, id: ViewId, limits: BreakLimits) -> DrawingResult<Vec<(f64, f64)>> {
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
    use crate::enums::{DrawingDimensionTypes, DrawingUnitTypes, ViewOrientationTypes};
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

    /// Replaces a view's curves with plain visible shapes (paper mm).
    fn set_shapes(d: &mut Drawing, v: ViewId, shapes: Vec<ViewGeometry>) {
        let template = d.view(v).unwrap().curves()[0].clone();
        let mut curves = Vec::new();
        for g in shapes {
            let mut c = template.clone();
            c.handle = d.next();
            c.geometry = g;
            c.visible = true;
            c.round = None;
            curves.push(c);
        }
        d.view_mut(v).unwrap().curves = curves;
    }

    fn line(a: (f64, f64), b: (f64, f64)) -> ViewGeometry {
        ViewGeometry::Line {
            start: Point2::new(a.0, a.1),
            end: Point2::new(b.0, b.1),
        }
    }

    fn polygon(pts: &[(f64, f64)]) -> Vec<ViewGeometry> {
        (0..pts.len())
            .map(|i| line(pts[i], pts[(i + 1) % pts.len()]))
            .collect()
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

    fn run(d: &mut Drawing, s: SheetId, v: ViewId, strategy: DimensionStrategyTypes) {
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_view(Some(v)).unwrap();
        input.set_dimension_strategy(strategy);
        d.auto_dimension(s, Some(&input)).unwrap();
    }

    fn approx(a: &[f64], b: &[f64]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    fn kp(x: f64, y: f64, x_ok: bool, y_ok: bool) -> KeyPoint {
        KeyPoint {
            at: Attachment {
                curve: CurveRef {
                    view: ViewId(0),
                    handle: 0,
                },
                role: AttachRole::Start,
            },
            p: Point2::new(x, y),
            x_ok,
            y_ok,
            tangency: !(x_ok && y_ok),
        }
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
    fn groups_join_on_the_first_key_and_skip_tangency_only_groups() {
        let tol = LINEAR_TOLERANCE;
        // 0.9e-6 joins the group keyed 0; 1.5e-6 is more than the tolerance from that key
        // even though it is within it of 0.9e-6, so it starts a new group.
        let pts = [
            kp(0.0, 0.0, true, true),
            kp(0.9e-6, 0.0, true, true),
            kp(1.5e-6, 0.0, true, true),
        ];
        let g = axis_groups(&pts, true, tol);
        assert_eq!(g.len(), 2);
        assert_eq!(g[0].key, 0.0);
        assert_eq!(g[1].key, 1.5e-6);
        // A group of Y-extreme tangency points does not count for X.
        let pts = [
            kp(0.0, 0.0, true, true),
            kp(5.0, 3.0, false, true),
            kp(10.0, 0.0, true, true),
        ];
        let xs: Vec<f64> = axis_groups(&pts, true, tol).iter().map(|g| g.key).collect();
        assert_eq!(xs, vec![0.0, 10.0]);
        let ys: Vec<f64> = axis_groups(&pts, false, tol)
            .iter()
            .map(|g| g.key)
            .collect();
        assert_eq!(ys, vec![0.0, 3.0]);
        // Merging keeps an end point over a tangency point and ORs the axes.
        let m = merge_points(
            &[kp(1.0, 1.0, false, true), kp(1.0, 1.0 + 1e-7, true, true)],
            tol,
        );
        assert_eq!(m.len(), 1);
        assert!(m[0].x_ok && m[0].y_ok && !m[0].tangency);
    }

    #[test]
    fn round_curves_give_tangency_points_per_axis() {
        let r = CurveRef {
            view: ViewId(1),
            handle: 1,
        };
        let circle = ViewGeometry::Circle {
            center: Point2::new(0.0, 0.0),
            radius: 2.0,
        };
        let pts = curve_points(r, &circle);
        assert_eq!(pts.len(), 5);
        for k in pts.iter().filter(|k| k.tangency) {
            // X extremes (tangent along Y) count for X only, and the reverse.
            let x_extreme = k.p.y.abs() < 1e-9;
            assert_eq!(k.x_ok, x_extreme);
            assert_eq!(k.y_ok, !x_extreme);
        }
        // A quarter arc from 0 to 90 degrees has no tangency point strictly inside.
        let arc = ViewGeometry::Arc {
            center: Point2::ORIGIN,
            radius: 1.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::FRAC_PI_2,
        };
        assert!(curve_points(r, &arc).iter().all(|k| !k.tangency));
        // A half arc from -45 to 135 degrees has the X extreme at 0 and Y extreme at 90.
        let arc = ViewGeometry::Arc {
            center: Point2::ORIGIN,
            radius: 1.0,
            start_angle: -std::f64::consts::FRAC_PI_4,
            end_angle: 3.0 * std::f64::consts::FRAC_PI_4,
        };
        let t: Vec<KeyPoint> = curve_points(r, &arc)
            .into_iter()
            .filter(|k| k.tangency)
            .collect();
        assert_eq!(t.len(), 2);
        assert!(t[0].x_ok && !t[0].y_ok && (t[0].p.x - 1.0).abs() < 1e-12);
        assert!(!t[1].x_ok && t[1].y_ok && (t[1].p.y - 1.0).abs() < 1e-12);
    }

    #[test]
    fn baseline_measures_every_group_from_the_datum() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_view(Some(v)).unwrap();
        assert!(input.set_view(None).is_err());
        input.set_dimension_strategy(DimensionStrategyTypes::Baseline);
        d.auto_dimension(s, Some(&input)).unwrap();
        // Four horizontal and four vertical from the bottom-left corner, the boss
        // diameter, and one chain dimension (ranked down) to fill the slider of 10.
        let vals = values(&d, s);
        assert_eq!(vals.len(), 10, "{vals:?}");
        for x in [100.0, 40.0, 50.0, 60.0, 20.0, 30.0] {
            assert!(vals.iter().any(|v| (v - x).abs() < 1e-6), "{x} in {vals:?}");
        }
        assert_eq!(
            vals.iter().filter(|v| (**v - 10.0).abs() < 1e-6).count(),
            1,
            "{vals:?}"
        );
        // From the top-right corner the distances are taken from the other side.
        input.set_datum_location(DatumPositionsTypes::TopRight);
        input.set_slider(8).unwrap();
        d.auto_dimension(s, Some(&input)).unwrap();
        let vals = values(&d, s);
        assert_eq!(vals.len(), 8);
        assert!(
            approx(&vals, &[20.0, 20.0, 30.0, 40.0, 50.0, 60.0, 60.0, 100.0]),
            "{vals:?}"
        );
    }

    #[test]
    fn chain_measures_between_neighbouring_groups() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        run(&mut d, s, v, DimensionStrategyTypes::Chain);
        let vals = values(&d, s);
        assert_eq!(vals.len(), 10, "{vals:?}");
        // The boss is located from the datum edge and chained across.
        assert!(vals.iter().any(|v| (v - 40.0).abs() < 1e-6), "{vals:?}");
        assert!(vals.iter().any(|v| (v - 20.0).abs() < 1e-6), "{vals:?}");
        assert!(vals.iter().filter(|v| (**v - 10.0).abs() < 1e-6).count() >= 2);
    }

    #[test]
    fn ordinate_measures_every_group_from_the_datum_corner() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_view(Some(v)).unwrap();
        input.set_dimension_strategy(DimensionStrategyTypes::Ordinate);
        input.set_datum_location(DatumPositionsTypes::TopRight);
        input.set_slider(20).unwrap();
        d.auto_dimension(s, Some(&input)).unwrap();
        let dims = d.sheet(s).unwrap().content.dimensions();
        let ords: Vec<f64> = dims
            .iter()
            .filter(|x| x.dimension_type() == DrawingDimensionTypes::Ordinate)
            .map(|x| d.dimension_value_of(x))
            .collect();
        assert_eq!(ords.len(), 10);
        // Zero at the top-right corner: X 0, 40, 50, 60, 100 from the right.
        let mut sorted = ords.clone();
        sorted.sort_by(f64::total_cmp);
        assert!(approx(
            &sorted,
            &[0.0, 0.0, 20.0, 30.0, 40.0, 40.0, 50.0, 60.0, 60.0, 100.0]
        ));
        assert_eq!(
            dims.iter()
                .filter(|x| x.dimension_type() == DrawingDimensionTypes::Diameter)
                .count(),
            1
        );
    }

    #[test]
    fn symmetry_comes_from_the_cell_map() {
        let (d, _, v) = drawing(10.0, 6.0, 1.0);
        let map = CellMap::of_view(d.view(v).unwrap()).unwrap();
        assert!(map.is_mirror_symmetric(true) && map.is_mirror_symmetric(false));
        // A boss off the centre breaks the X symmetry only.
        let mut model = StaticModel::new("Off");
        let boss = cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                cw_math::Point3::new(3.0, 3.0, 2.0),
                1.0,
                cw_math::Point3::new(3.0, 3.0, 3.0),
                1.0,
            )
            .unwrap()
            .unwrap();
        for (i, body) in [crate::test_support::block(10.0, 6.0, 2.0), boss]
            .into_iter()
            .enumerate()
        {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        let (d, _, v) = drawing_of(model, 1.0);
        let map = CellMap::of_view(d.view(v).unwrap()).unwrap();
        assert!(!map.is_mirror_symmetric(true));
        assert!(map.is_mirror_symmetric(false));
    }

    #[test]
    fn symmetric_measures_low_side_groups_to_the_centre_line() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        run(&mut d, s, v, DimensionStrategyTypes::Symmetric);
        // X: the left edge (50 to the centre) and the boss's left extreme (10); Y: the
        // bottom edge (30) and the boss's bottom extreme (10); the boss diameter.
        assert!(
            approx(&values(&d, s), &[10.0, 10.0, 20.0, 30.0, 50.0]),
            "{:?}",
            values(&d, s)
        );
        let dims = d.sheet(s).unwrap().content.dimensions();
        assert!(dims.iter().any(|x| matches!(
            x.kind(),
            DimensionKind::Linear { end, .. } if end.role == AttachRole::ViewCenter
        )));
        // With a baseline: from the centre line to every group on the datum side.
        run(&mut d, s, v, DimensionStrategyTypes::SymmetricWithBaseline);
        assert!(
            approx(&values(&d, s), &[10.0, 10.0, 20.0, 30.0, 50.0]),
            "{:?}",
            values(&d, s)
        );
        // With ordinates: one per group (five per axis) with zero on the centre line; they
        // come before the diameter and fill the slider of 10.
        run(&mut d, s, v, DimensionStrategyTypes::SymmetricWithOrdinate);
        let dims = d.sheet(s).unwrap().content.dimensions();
        let ords: Vec<f64> = dims
            .iter()
            .filter(|x| x.dimension_type() == DrawingDimensionTypes::Ordinate)
            .map(|x| d.dimension_value_of(x))
            .collect();
        assert_eq!(dims.len(), 10);
        let mut sorted = ords.clone();
        sorted.sort_by(f64::total_cmp);
        assert!(approx(
            &sorted,
            &[0.0, 0.0, 10.0, 10.0, 10.0, 10.0, 30.0, 30.0, 50.0, 50.0]
        ));
        // A view symmetric about neither axis gets no symmetric dimensions.
        set_shapes(
            &mut d,
            v,
            polygon(&[
                (100.0, 100.0),
                (180.0, 100.0),
                (180.0, 130.0),
                (130.0, 150.0),
                (100.0, 150.0),
            ]),
        );
        run(&mut d, s, v, DimensionStrategyTypes::Symmetric);
        assert!(
            d.sheet(s)
                .unwrap()
                .content
                .dimensions()
                .iter()
                .all(|x| x.dimension_type() != DrawingDimensionTypes::Linear)
        );
    }

    #[test]
    fn automatic_follows_the_design_kind_preference() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        assert_eq!(
            d.view_model_type(v).unwrap(),
            AutoDimensionModelType::Component
        );
        d.automation
            .component_preferences
            .auto_dimension_preferences
            .dimension_strategy_type = DimensionStrategyTypes::Automatic;
        // Unset: the engine default.
        assert_eq!(
            d.resolve_strategy(AutoDimensionModelType::Component),
            DimensionStrategyTypes::Overall
        );
        d.automation
            .flat_pattern_preferences
            .auto_dimension_preferences
            .dimension_strategy_type = DimensionStrategyTypes::Automatic;
        assert_eq!(
            d.resolve_strategy(AutoDimensionModelType::FlatPattern),
            DimensionStrategyTypes::Ordinate
        );
        d.automation
            .sub_assembly_preferences
            .auto_dimension_preferences
            .dimension_strategy_type = DimensionStrategyTypes::Chain;
        assert_eq!(
            d.resolve_strategy(AutoDimensionModelType::SubAssembly),
            DimensionStrategyTypes::Chain
        );
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_dimension_strategy(DimensionStrategyTypes::Automatic);
        d.auto_dimension(s, Some(&input)).unwrap();
        assert_eq!(values(&d, s), vec![60.0, 100.0]);
        // The input's design kind wins over the view's.
        input.set_model_type(Some(AutoDimensionModelType::SubAssembly));
        d.auto_dimension(s, Some(&input)).unwrap();
        assert_eq!(d.dimension_count(s).unwrap(), 10);
    }

    #[test]
    fn ranking_uses_zone_then_priority_and_the_slider_caps_the_chain() {
        let view = ViewId(7);
        let mk = |handle: u64, zone: Zone, priority: u64| {
            let mut c = Candidate::new(
                view,
                DimensionKind::Radius {
                    curve: CurveRef { view, handle },
                },
                Point2::ORIGIN,
            );
            c.zone = zone;
            c.priority = priority;
            c
        };
        let mut locked = mk(4, Zone::Yellow, 0);
        locked.locked = true;
        let ranked = rank(vec![
            mk(1, Zone::Yellow, 9),
            mk(2, Zone::Green, 1),
            mk(3, Zone::Red, 99),
            locked,
            mk(5, Zone::Green, 3),
        ]);
        let order: Vec<u64> = ranked
            .iter()
            .map(|c| match c.kind {
                DimensionKind::Radius { curve } => curve.handle,
                _ => 0,
            })
            .collect();
        assert_eq!(order, vec![5, 2, 4, 1]);
        let placed = select(ranked, 2, 1e-6);
        assert_eq!(placed.len(), 2);
        // Priority saturates.
        let mut c = mk(1, Zone::Green, 0);
        c.lower();
        assert_eq!(c.priority, 0);
        c.priority = u64::MAX;
        c.raise();
        assert_eq!(c.priority, u64::MAX);
        // The slider cannot pass the recipe maximum.
        let mut input = AutoDimensionInput::default();
        assert!(input.set_slider(SLIDER_MAX + 1).is_err());
        input.set_slider(3).unwrap();
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        input.set_view(Some(v)).unwrap();
        input.set_dimension_strategy(DimensionStrategyTypes::Baseline);
        d.auto_dimension(s, Some(&input)).unwrap();
        assert_eq!(d.dimension_count(s).unwrap(), 3);
        // The best three: the two overall spans, raised by the overall and rectangle
        // passes, then the diameter.
        assert!(approx(&values(&d, s), &[20.0, 60.0, 100.0]));
        assert_eq!(Recipe::of(DimensionStrategyTypes::Overall).slider, 20);
        assert_eq!(Recipe::of(DimensionStrategyTypes::Chain).slider, 10);
    }

    #[test]
    fn the_cap_covers_the_whole_view_chain() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let mut p = d.create_projected_view_input(v).unwrap();
        p.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 60.0)));
        d.add_projected_view(s, &p).unwrap();
        run(&mut d, s, v, DimensionStrategyTypes::Baseline);
        assert_eq!(d.dimension_count(s).unwrap(), 10);
        let (recipe, _) = d
            .auto_dimension_recipe(&[v], &AutoDimensionInput::default())
            .unwrap();
        assert_eq!(recipe.slider, OVERALL_SLIDER);
    }

    #[test]
    fn deleted_automatic_dimensions_stay_out() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        run(&mut d, s, v, DimensionStrategyTypes::Overall);
        let first = d.dimension_item(s, 0).unwrap();
        let value = d.dimension_value(first).unwrap();
        assert!(d.delete_dimension(first).unwrap());
        assert!(d.delete_dimension(first).is_err());
        run(&mut d, s, v, DimensionStrategyTypes::Overall);
        assert_eq!(d.dimension_count(s).unwrap(), 1);
        assert!((d.dimension_value(d.dimension_item(s, 0).unwrap()).unwrap() - value).abs() > 1.0);
    }

    #[test]
    fn dimensions_start_on_one_line_per_direction_at_the_datum_side() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        d.automation
            .component_preferences
            .auto_dimension_preferences
            .is_arrange_dimensions_enabled = false;
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        for (datum, y, x) in [
            (DatumPositionsTypes::BottomLeft, lo.y - 10.0, lo.x - 10.0),
            (DatumPositionsTypes::TopRight, hi.y + 10.0, hi.x + 10.0),
        ] {
            let mut input = d.create_auto_dimension_input(s).unwrap();
            input.set_view(Some(v)).unwrap();
            input.set_dimension_strategy(DimensionStrategyTypes::Baseline);
            input.set_datum_location(datum);
            d.auto_dimension(s, Some(&input)).unwrap();
            for dim in d.sheet(s).unwrap().content.dimensions() {
                match dim.kind() {
                    DimensionKind::Linear {
                        horizontal: true, ..
                    } => assert!((dim.placement_mm().y - y).abs() < 1e-9),
                    DimensionKind::Linear {
                        horizontal: false, ..
                    } => assert!((dim.placement_mm().x - x).abs() < 1e-9),
                    _ => {}
                }
            }
        }
        // With arranging on, rows are spread one pitch apart.
        d.automation
            .component_preferences
            .auto_dimension_preferences
            .is_arrange_dimensions_enabled = true;
        run(&mut d, s, v, DimensionStrategyTypes::Baseline);
        let mut ys: Vec<f64> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions()
            .iter()
            .filter(|x| {
                matches!(
                    x.kind(),
                    DimensionKind::Linear {
                        horizontal: true,
                        ..
                    }
                )
            })
            .map(|x| x.placement_mm().y)
            .collect();
        ys.sort_by(f64::total_cmp);
        assert!(ys.windows(2).all(|w| w[1] - w[0] >= ROW_PITCH_MM - 1e-9));
        assert!((ys[ys.len() - 1] - (lo.y - 10.0)).abs() < 1e-9);
        // The spacing follows the style: 0.5 inch on ASME.
        let style = DimensionStyle::of(DrawingStandardTypes::Asme);
        assert!((style.spacing(2.0) - 12.7).abs() < 1e-12);
        let zero = DimensionStyle {
            scale: 0.0,
            ..style
        };
        assert!((zero.spacing(2.0) - 25.4).abs() < 1e-12);
        assert!((zero.spacing(0.0) - 12.7).abs() < 1e-12);
    }

    #[test]
    fn circles_collapse_by_size_and_small_arcs_are_optional() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let circle = |x: f64, r: f64| ViewGeometry::Circle {
            center: Point2::new(x, 100.0),
            radius: r,
        };
        let arc = |x: f64, r: f64, sweep: f64| ViewGeometry::Arc {
            center: Point2::new(x, 200.0),
            radius: r,
            start_angle: 0.0,
            end_angle: sweep,
        };
        set_shapes(
            &mut d,
            v,
            vec![
                circle(100.0, 5.0),
                circle(150.0, 5.0),
                circle(200.0, 6.0),
                // Long enough and wide enough: placed.
                arc(100.0, 10.0, std::f64::consts::FRAC_PI_2),
                // Sweeps less than 45 degrees: optional.
                arc(150.0, 20.0, 0.5),
                // Shorter than 5 mm: optional.
                arc(200.0, 2.0, std::f64::consts::FRAC_PI_2),
            ],
        );
        // The shapes are not symmetric, so the symmetric strategy leaves only the round
        // dimensions.
        run(&mut d, s, v, DimensionStrategyTypes::Symmetric);
        let dims = d.sheet(s).unwrap().content.dimensions();
        assert_eq!(dims.len(), 3);
        let dia: Vec<f64> = dims
            .iter()
            .filter(|x| x.dimension_type() == DrawingDimensionTypes::Diameter)
            .map(|x| d.dimension_value_of(x))
            .collect();
        assert_eq!(dia.len(), 2);
        let rad: Vec<f64> = dims
            .iter()
            .filter(|x| x.dimension_type() == DrawingDimensionTypes::Radius)
            .map(|x| d.dimension_value_of(x))
            .collect();
        assert!(approx(&rad, &[10.0]), "{rad:?}");
        // Overall adds no round dimensions.
        run(&mut d, s, v, DimensionStrategyTypes::Overall);
        assert!(
            d.sheet(s)
                .unwrap()
                .content
                .dimensions()
                .iter()
                .all(|x| x.dimension_type() == DrawingDimensionTypes::Linear)
        );
    }

    #[test]
    fn slanted_edges_get_angles_aligned_lengths_and_chamfer_legs() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        // A 100 x 60 plate with a 5 mm 45-degree chamfer at the top right and a long
        // slanted edge at the bottom right, plus a separate slanted line shorter than 1 mm.
        let mut shapes = polygon(&[
            (100.0, 100.0),
            (180.0, 100.0),
            (200.0, 130.0),
            (200.0, 155.0),
            (195.0, 160.0),
            (100.0, 160.0),
        ]);
        shapes.push(line((120.0, 120.0), (120.5, 120.5)));
        set_shapes(&mut d, v, shapes);
        let recipe = Recipe::of(DimensionStrategyTypes::Baseline);
        let cands = d.auto_dimension_candidates(s, &[v], &recipe).unwrap();
        let angular: Vec<&Candidate> = cands
            .iter()
            .filter(|c| matches!(c.kind, DimensionKind::Angular { .. }))
            .collect();
        // The long slant and the chamfer; not the short line.
        assert_eq!(angular.len(), 2);
        let aligned = cands
            .iter()
            .filter(|c| matches!(c.kind, DimensionKind::Linear { aligned: true, .. }))
            .count();
        assert_eq!(aligned, 3);
        let chamfer: Vec<&Candidate> = cands
            .iter()
            .filter(|c| {
                c.zone == Zone::Yellow
                    && c.ends.is_some_and(|(p, q)| {
                        (p.distance_to(Point2::new(200.0, 155.0)) < 1e-9
                            || q.distance_to(Point2::new(200.0, 155.0)) < 1e-9)
                            && (p.distance_to(Point2::new(195.0, 160.0)) < 1e-9
                                || q.distance_to(Point2::new(195.0, 160.0)) < 1e-9)
                    })
                    && matches!(c.kind, DimensionKind::Linear { aligned: false, .. })
            })
            .collect();
        assert_eq!(chamfer.len(), 2);
        assert!(chamfer.iter().all(|c| c.priority == 0));
        // The angle is measured inside the corner.
        run(&mut d, s, v, DimensionStrategyTypes::Symmetric);
        let angles: Vec<f64> = d
            .sheet(s)
            .unwrap()
            .content
            .dimensions()
            .iter()
            .filter(|x| x.dimension_type() == DrawingDimensionTypes::Angular)
            .map(|x| d.dimension_value_of(x).to_degrees())
            .collect();
        assert_eq!(angles.len(), 2, "{angles:?}");
        assert!(
            angles.iter().any(|a| (a - 135.0).abs() < 1e-6),
            "{angles:?}"
        );
    }

    #[test]
    fn limits_are_in_the_paper_unit_of_the_standard() {
        // A 5 mm step: longer than 0.3 mm on an ISO sheet, shorter than 0.3 inch on an ASME
        // sheet.
        let step = polygon(&[
            (100.0, 100.0),
            (150.0, 100.0),
            (150.0, 130.0),
            (120.0, 130.0),
            (120.0, 135.0),
            (100.0, 135.0),
        ]);
        for (standard, units, zone) in [
            (
                DrawingStandardTypes::Iso,
                DrawingUnitTypes::Millimeter,
                Zone::Green,
            ),
            (
                DrawingStandardTypes::Asme,
                DrawingUnitTypes::Inch,
                Zone::Yellow,
            ),
        ] {
            let mut other = Drawing::new(standard, units);
            let body = crate::test_support::block(10.0, 6.0, 2.0);
            other.set_model_reference(
                StaticModel::new("Step")
                    .with_body(ModelBody::new("b", "c", body))
                    .into_ref(),
                None,
            );
            let s2 = other.active_sheet();
            let mut input = other.create_base_view_input();
            input.placement_point = Some(DrawingPoint::create(
                other.from_paper(Point2::new(200.0, 160.0)),
            ));
            input.view_parameters.set_scale_value(1.0).unwrap();
            let v2 = other.add_base_view(s2, &input).unwrap();
            set_shapes(&mut other, v2, step.clone());
            let recipe = Recipe::of(DimensionStrategyTypes::Chain);
            let cands = other.auto_dimension_candidates(s2, &[v2], &recipe).unwrap();
            let c = cands
                .iter()
                .find(|c| {
                    matches!(
                        c.kind,
                        DimensionKind::Linear {
                            horizontal: false,
                            ..
                        }
                    ) && c
                        .ends
                        .is_some_and(|(p, q)| ((p.y - q.y).abs() - 5.0).abs() < 1e-9)
                })
                .unwrap();
            assert_eq!(c.zone, zone, "{standard:?}");
        }
    }

    #[test]
    fn short_and_offset_linear_candidates() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        // A thin step 0.2 mm high next to a 50 x 30 block.
        set_shapes(
            &mut d,
            v,
            polygon(&[
                (100.0, 100.0),
                (150.0, 100.0),
                (150.0, 130.0),
                (120.0, 130.0),
                (120.0, 130.2),
                (100.0, 130.2),
            ]),
        );
        let recipe = Recipe::of(DimensionStrategyTypes::Chain);
        let cands = d.auto_dimension_candidates(s, &[v], &recipe).unwrap();
        let short = cands
            .iter()
            .filter(|c| {
                c.ends
                    .is_some_and(|(p, q)| ((p.y - q.y).abs() - 0.2).abs() < 1e-9)
                    && matches!(
                        c.kind,
                        DimensionKind::Linear {
                            horizontal: false,
                            ..
                        }
                    )
            })
            .collect::<Vec<_>>();
        assert!(!short.is_empty());
        assert!(short.iter().all(|c| c.zone == Zone::Yellow));
        // A horizontal dimension whose ends sit at different heights is one step down.
        let offset = cands.iter().find(|c| {
            matches!(
                c.kind,
                DimensionKind::Linear {
                    horizontal: true,
                    aligned: false,
                    ..
                }
            ) && c.ends.is_some_and(|(p, q)| (p.y - q.y).abs() > 1.0)
        });
        assert!(offset.is_some_and(|c| c.priority == 0));
    }

    #[test]
    fn a_rectangular_loop_and_a_slot_raise_their_dimensions() {
        let (mut d, s, v) = drawing(10.0, 6.0, 1.0);
        let pi = std::f64::consts::PI;
        let mut shapes = polygon(&[(0.0, 0.0), (80.0, 0.0), (80.0, 50.0), (0.0, 50.0)]);
        // A slot 30 long and 10 wide inside.
        shapes.extend([
            line((20.0, 20.0), (50.0, 20.0)),
            line((50.0, 30.0), (20.0, 30.0)),
            ViewGeometry::Arc {
                center: Point2::new(50.0, 25.0),
                radius: 5.0,
                start_angle: -pi / 2.0,
                end_angle: pi / 2.0,
            },
            ViewGeometry::Arc {
                center: Point2::new(20.0, 25.0),
                radius: 5.0,
                start_angle: pi / 2.0,
                end_angle: 1.5 * pi,
            },
        ]);
        set_shapes(&mut d, v, shapes);
        let recipe = Recipe::of(DimensionStrategyTypes::Chain);
        let cands = d.auto_dimension_candidates(s, &[v], &recipe).unwrap();
        let find = |a: f64, b: f64, horizontal: bool| {
            cands.iter().find(|c| {
                matches!(c.kind, DimensionKind::Linear { aligned: false, horizontal: h, .. } if h == horizontal)
                    && c.ends.is_some_and(|(p, q)| {
                        let (u, w) = if horizontal { (p.x, q.x) } else { (p.y, q.y) };
                        (u.min(w) - a).abs() < 1e-9 && (u.max(w) - b).abs() < 1e-9
                    })
            })
        };
        // Overall and across the rectangle.
        assert_eq!(find(0.0, 80.0, true).unwrap().priority, 3);
        // Across the slot (its arc centres): raised once.
        assert_eq!(find(20.0, 50.0, true).unwrap().priority, 2);
    }

    #[test]
    fn a_dimension_across_a_cylinder_shows_the_diameter_symbol() {
        let cyl = cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                1.0,
                cw_math::Point3::new(0.0, 5.0, 0.0),
                1.0,
            )
            .unwrap()
            .unwrap();
        let model = StaticModel::new("Pin").with_body(ModelBody::new("b", "c", cyl));
        let (mut d, s, v) = drawing_of(model, 1.0);
        let view = d.view(v).unwrap();
        let sil: Vec<CurveRef> = view
            .curves()
            .iter()
            .filter(|c| matches!(c.origin, crate::projection::CurveOrigin::Silhouette { .. }))
            .map(|c| CurveRef {
                view: v,
                handle: c.handle(),
            })
            .collect();
        assert_eq!(sil.len(), 2);
        let a = d.curve_start_point(sil[0]).unwrap();
        let b = d.curve_start_point(sil[1]).unwrap();
        let place = DrawingPoint::create(Point2::new(200.0, 300.0));
        let id = d
            .add_linear_dimension(s, Some(&a), Some(&b), Some(&place), false)
            .unwrap();
        let text = d.dimension_text(id).unwrap();
        assert!(text.starts_with('\u{2300}'), "{text}");
        assert!((d.dimension_value(id).unwrap() - 20.0).abs() < 1e-6);
        // Between a silhouette and an end edge: no symbol.
        let edge = d
            .view(v)
            .unwrap()
            .curves()
            .iter()
            .find(|c| matches!(c.origin, crate::projection::CurveOrigin::Edge { .. }))
            .map(|c| CurveRef {
                view: v,
                handle: c.handle(),
            })
            .unwrap();
        let e = d.curve_mid_point(edge).unwrap();
        let id = d
            .add_linear_dimension(s, Some(&a), Some(&e), Some(&place), true)
            .unwrap();
        assert!(!d.dimension_text(id).unwrap().starts_with('\u{2300}'));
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

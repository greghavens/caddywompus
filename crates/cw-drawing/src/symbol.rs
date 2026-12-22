//! Drawing symbols (drawing spec §18): datum identifiers, taper and slope symbols, edge
//! symbols, feature control frames, surface texture symbols and weld symbols.
//!
//! Every symbol is attached to a view curve, reaches it through a leader (a list of sheet
//! points in order) and sits at its placement point. Symbols are created and read; there is
//! no editing of a placed symbol's content.

use cw_math::{Point2, Vector2};
use serde::{Deserialize, Serialize};

use crate::drawing::{Drawing, EntityId, SheetId};
use crate::enums::{
    DrawingStandardTypes, EdgeSymbolDirectionTypes, GeometricCharacteristicTypes,
    SurfaceTextureDirectionOfLayTypes, SurfaceTextureSymbolTypes, SymbolApplicationModifierTypes,
    SymbolTypes, TaperSlopeSymbolTypes, UndefinedEdgeSymbolTypes,
};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status};
use crate::palette::{SymbolPaletteList, display_text};
use crate::render::{Painter, Primitive, SheetPicture, TextAnchor, arrowhead, layers, line};
use crate::view::{CurveRef, DrawingPoint};
use crate::weld::{WeldContent, weld_type_glyph};

/// Upper bound (bytes) of an edge symbol limit text.
pub const EDGE_LIMIT_MAX_BYTES: usize = 10;

/// The leader, curve and placement shared by every symbol input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DrawingSymbolInput {
    view_curve: Option<CurveRef>,
    leader_points: Vec<DrawingPoint>,
    placement_point: Option<DrawingPoint>,
}

impl DrawingSymbolInput {
    /// The view curve the symbol refers to.
    #[must_use]
    pub fn view_curve(&self) -> Option<CurveRef> {
        self.view_curve
    }

    /// Sets the view curve; `None` is refused.
    pub fn set_view_curve(&mut self, curve: Option<CurveRef>) -> DrawingResult<()> {
        self.view_curve = Some(
            curve.ok_or_else(|| DrawingError::bad_call("the symbol's view curve is missing"))?,
        );
        Ok(())
    }

    /// Copies of the leader points.
    #[must_use]
    pub fn leader_points(&self) -> Vec<DrawingPoint> {
        self.leader_points.clone()
    }

    /// Sets the leader points (in order); `None` or an empty list clears them, a missing
    /// element is refused.
    pub fn set_leader_points(
        &mut self,
        points: Option<&[Option<DrawingPoint>]>,
    ) -> DrawingResult<()> {
        let mut out = Vec::new();
        for p in points.unwrap_or_default() {
            out.push(p.ok_or_else(|| DrawingError::bad_call("a leader point is missing"))?);
        }
        self.leader_points = out;
        Ok(())
    }

    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point; `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point =
            Some(p.ok_or_else(|| DrawingError::bad_call("the placement point is missing"))?);
        Ok(())
    }
}

/// Datum identifier input (§18.3).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DatumIdentifierInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    identifier: String,
    /// Datum notes.
    pub datum_notes: SymbolPaletteList,
    /// Thread notes.
    pub thread_notes: SymbolPaletteList,
}

impl DatumIdentifierInput {
    /// The identifier; empty asks for the next free letter.
    #[must_use]
    pub fn identifier(&self) -> &str {
        &self.identifier
    }

    /// Sets the identifier: at most two bytes.
    pub fn set_identifier(&mut self, value: &str) -> DrawingResult<()> {
        if value.len() > 2 {
            return Err(DrawingError::bad_call(
                "a datum identifier has at most two characters",
            ));
        }
        self.identifier = value.to_string();
        Ok(())
    }
}

/// Taper or slope symbol input (§18.4).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TaperSlopeSymbolInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    /// Taper or slope form.
    pub taper_slope_symbol_type: TaperSlopeSymbolTypes,
    dimension: String,
    exact: bool,
    attachment: Option<CurveRef>,
}

impl TaperSlopeSymbolInput {
    /// The dimension text.
    #[must_use]
    pub fn dimension(&self) -> &str {
        &self.dimension
    }

    /// Sets the dimension text; clearing it also clears the theoretically-exact flag.
    pub fn set_dimension(&mut self, value: Option<&str>) {
        self.dimension = value.unwrap_or_default().to_string();
        if self.dimension.is_empty() {
            self.exact = false;
        }
    }

    /// Whether the value is theoretically exact (boxed).
    #[must_use]
    pub fn is_theoretically_exact(&self) -> bool {
        self.exact
    }

    /// Sets the exact flag; it needs a dimension text.
    pub fn set_is_theoretically_exact(&mut self, value: bool) -> DrawingResult<()> {
        if value && self.dimension.is_empty() {
            return Err(DrawingError::bad_call(
                "a theoretically exact taper needs a dimension",
            ));
        }
        self.exact = value;
        Ok(())
    }

    /// The curve the symbol is attached to.
    #[must_use]
    pub fn attachment_curve(&self) -> Option<CurveRef> {
        self.attachment
    }

    /// Sets the attachment curve; `None` is refused.
    pub fn set_attachment_curve(&mut self, c: Option<CurveRef>) -> DrawingResult<()> {
        self.attachment =
            Some(c.ok_or_else(|| DrawingError::bad_call("the attachment curve is missing"))?);
        Ok(())
    }
}

/// Checks an edge-symbol limit text: empty, or 1..=10 bytes of a number without letters.
fn check_limit(value: &str, which: &str) -> DrawingResult<Option<f64>> {
    if value.is_empty() {
        return Ok(None);
    }
    let bad = || DrawingError::bad_call(format!("the {which} limit is not a valid number"));
    if value.len() > EDGE_LIMIT_MAX_BYTES
        || value == "+"
        || value == "-"
        || value.chars().any(char::is_alphabetic)
    {
        return Err(bad());
    }
    // Leading white space is skipped, the rest must be consumed by the number.
    value
        .trim_start()
        .parse::<f64>()
        .map(Some)
        .map_err(|_| bad())
}

/// Edge symbol input (§18.5, ISO drawings only).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeSymbolInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    /// Direction of the permitted deviation.
    pub direction: EdgeSymbolDirectionTypes,
    /// All-around flag.
    pub is_all_around: bool,
    /// Show the standard label.
    pub is_standard_label_shown: bool,
    upper: String,
    lower: String,
    /// Majority indication.
    pub is_majority: bool,
    /// Allow an undefined size.
    pub is_undefined_size_allowed: bool,
    /// What an undefined edge permits.
    pub undefined_edge_type: UndefinedEdgeSymbolTypes,
}

impl EdgeSymbolInput {
    /// The upper limit text.
    #[must_use]
    pub fn upper_limit(&self) -> &str {
        &self.upper
    }

    /// Sets the upper limit; with both limits set the upper must exceed the lower.
    pub fn set_upper_limit(&mut self, value: &str) -> DrawingResult<()> {
        let u = check_limit(value, "upper")?;
        if let (Some(u), Some(l)) = (u, check_limit(&self.lower, "lower")?)
            && u <= l
        {
            return Err(DrawingError::bad_call(
                "the upper limit must be greater than the lower limit",
            ));
        }
        self.upper = value.to_string();
        Ok(())
    }

    /// The lower limit text.
    #[must_use]
    pub fn lower_limit(&self) -> &str {
        &self.lower
    }

    /// Sets the lower limit; with both limits set the upper must exceed the lower.
    pub fn set_lower_limit(&mut self, value: &str) -> DrawingResult<()> {
        let l = check_limit(value, "lower")?;
        if let (Some(l), Some(u)) = (l, check_limit(&self.upper, "upper")?)
            && u <= l
        {
            return Err(DrawingError::bad_call(
                "the upper limit must be greater than the lower limit",
            ));
        }
        self.lower = value.to_string();
        Ok(())
    }
}

/// One row of a feature control frame.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeatureControlFrameSectionInput {
    /// The geometric characteristic.
    pub geometric_characteristic: GeometricCharacteristicTypes,
    /// Primary tolerance.
    pub primary_tolerance: SymbolPaletteList,
    /// Secondary tolerance (ASME).
    pub secondary_tolerance: SymbolPaletteList,
    /// Primary datum.
    pub primary_datum: SymbolPaletteList,
    /// Secondary datum.
    pub secondary_datum: SymbolPaletteList,
    /// Tertiary datum.
    pub tertiary_datum: SymbolPaletteList,
}

/// Feature control frame input (§18.6).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FeatureControlFrameInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    /// The first row.
    pub first_frame: FeatureControlFrameSectionInput,
    /// Whether the second row is used.
    pub is_second_frame_enabled: bool,
    /// The second row.
    pub second_frame: FeatureControlFrameSectionInput,
    /// Application modifier.
    pub application_modifier: SymbolApplicationModifierTypes,
    /// Note above the frame.
    pub top_note: SymbolPaletteList,
    /// Note below the frame.
    pub bottom_note: SymbolPaletteList,
}

/// Surface texture symbol input (§18.7). Strings are stored as given; members of the other
/// standard are kept but not shown.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[allow(missing_docs)]
pub struct SurfaceTextureContent {
    pub symbol_type: SurfaceTextureSymbolTypes,
    pub application_modifier: SymbolApplicationModifierTypes,
    pub first_requirement: String,
    pub second_requirement: String,
    pub third_requirement: String,
    pub machining_allowance: String,
    pub process: String,
    pub second_process: String,
    pub direction_of_lay: SurfaceTextureDirectionOfLayTypes,
    pub sampling_length: String,
    pub other_roughness_maximum: String,
    pub other_roughness_minimum: String,
    pub cutoff: String,
    pub roughness_maximum: String,
    pub roughness_minimum: String,
}

/// Surface texture symbol input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceTextureSymbolInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    /// The symbol content.
    pub content: SurfaceTextureContent,
}

/// Weld symbol input (§18.8).
#[derive(Clone, Debug, PartialEq)]
pub struct WeldSymbolInput {
    /// Curve, leader and placement.
    pub base: DrawingSymbolInput,
    /// The weld content.
    pub weld: WeldContent,
}

/// What a placed symbol shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) enum SymbolKind {
    Datum {
        identifier: String,
        datum_notes: SymbolPaletteList,
        thread_notes: SymbolPaletteList,
    },
    TaperSlope {
        form: TaperSlopeSymbolTypes,
        dimension: String,
        exact: bool,
        attachment: CurveRef,
    },
    Edge {
        direction: EdgeSymbolDirectionTypes,
        all_around: bool,
        label: bool,
        upper: String,
        lower: String,
        majority: bool,
        undefined_size: bool,
        undefined_type: UndefinedEdgeSymbolTypes,
    },
    FeatureControlFrame {
        rows: Vec<FeatureControlFrameSectionInput>,
        modifier: SymbolApplicationModifierTypes,
        top: SymbolPaletteList,
        bottom: SymbolPaletteList,
    },
    SurfaceTexture(Box<SurfaceTextureContent>),
    Weld(Box<WeldContent>),
}

/// A placed symbol.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DrawingSymbol {
    pub(crate) id: EntityId,
    pub(crate) kind: SymbolKind,
    pub(crate) curve: CurveRef,
    /// Leader points (paper mm).
    #[serde(with = "crate::serde_util::vec_p2")]
    pub(crate) leader: Vec<Point2>,
    /// Placement (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) placement: Point2,
}

impl DrawingSymbol {
    /// The id.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The edge-definition value of an edge symbol: 3 (majority, with further exceptions)
    /// when the majority flag is on, otherwise 0 (all edges). `None` for other symbols.
    #[must_use]
    pub fn edge_definition(&self) -> Option<i32> {
        match self.kind {
            SymbolKind::Edge { majority, .. } => Some(if majority { 3 } else { 0 }),
            _ => None,
        }
    }

    /// The leader points (paper mm).
    #[must_use]
    pub fn leader_points_mm(&self) -> &[Point2] {
        &self.leader
    }

    /// The symbol type.
    #[must_use]
    pub fn symbol_type(&self) -> SymbolTypes {
        match self.kind {
            SymbolKind::Datum { .. } => SymbolTypes::DatumIdentifier,
            SymbolKind::TaperSlope { .. } => SymbolTypes::TaperSlope,
            SymbolKind::Edge { .. } => SymbolTypes::Edge,
            SymbolKind::FeatureControlFrame { .. } => SymbolTypes::FeatureControlFrame,
            SymbolKind::SurfaceTexture(_) => SymbolTypes::SurfaceTexture,
            SymbolKind::Weld(_) => SymbolTypes::Weld,
        }
    }

    /// The datum identifier of a datum symbol.
    #[must_use]
    pub fn datum_identifier(&self) -> Option<&str> {
        match &self.kind {
            SymbolKind::Datum { identifier, .. } => Some(identifier),
            _ => None,
        }
    }

    /// The view curve the symbol refers to.
    #[must_use]
    pub fn view_curve(&self) -> CurveRef {
        self.curve
    }

    /// Placement (paper mm).
    #[must_use]
    pub fn placement_mm(&self) -> Point2 {
        self.placement
    }

    pub(crate) fn remap_view(
        &mut self,
        map: &dyn Fn(crate::drawing::ViewId) -> crate::drawing::ViewId,
    ) {
        self.curve.view = map(self.curve.view);
        if let SymbolKind::TaperSlope { attachment, .. } = &mut self.kind {
            attachment.view = map(attachment.view);
        }
    }
}

/// Checks after the curve checks, in the common order: leader count, then placement.
struct Prepared {
    curve: CurveRef,
    leader: Vec<Point2>,
    placement: Point2,
}

impl Drawing {
    /// Number of symbols on a sheet (every type).
    pub fn symbol_count(&self, sheet: SheetId) -> usize {
        self.sheet(sheet).map_or(0, |s| s.content.symbols.len())
    }

    /// The symbol at an index: positional over all the sheet's symbols in creation order,
    /// whatever their type. A negative index or one at or past the count gives `None`.
    pub fn symbol_item(&self, sheet: SheetId, index: i64) -> Option<EntityId> {
        let s = self.sheet(sheet).ok()?;
        let i = usize::try_from(index).ok()?;
        s.content.symbols.get(i).map(|x| x.id)
    }

    /// A symbol.
    pub fn symbol(&self, id: EntityId) -> DrawingResult<&DrawingSymbol> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.symbols.iter())
            .find(|x| x.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    fn check_symbol_curve(&self, c: Option<CurveRef>) -> DrawingResult<CurveRef> {
        let c = c.ok_or_else(|| DrawingError::bad_call("the symbol needs a view curve"))?;
        self.curve_record(c)
            .map_err(|_| DrawingError::bad_call("the symbol's view curve is not valid"))?;
        Ok(c)
    }

    fn prepare_symbol(
        &self,
        base: &DrawingSymbolInput,
        min_leader: usize,
        extra_curve_check: &dyn Fn(&Drawing) -> DrawingResult<()>,
    ) -> DrawingResult<Prepared> {
        let curve = self.check_symbol_curve(base.view_curve)?;
        extra_curve_check(self)?;
        if base.leader_points.len() < min_leader {
            return Err(DrawingError::bad_call(if min_leader >= 2 {
                "the symbol needs at least two leader points"
            } else {
                "the symbol needs a leader point"
            }));
        }
        let leader = base
            .leader_points
            .iter()
            .map(|p| self.to_paper(p.coordinate()))
            .collect();
        let placement = base
            .placement_point
            .ok_or_else(|| DrawingError::bad_call("the symbol needs a placement point"))?;
        Ok(Prepared {
            curve,
            leader,
            placement: self.to_paper(placement.coordinate()),
        })
    }

    fn finish_symbol(
        &mut self,
        sheet: SheetId,
        p: Prepared,
        kind: SymbolKind,
        label: &str,
    ) -> DrawingResult<EntityId> {
        if self.sheet(sheet)?.name.is_empty() {
            return Err(DrawingError::bad_call("the symbol's sheet has no name"));
        }
        if self.view_sheet(p.curve.view)? != sheet {
            check_status(EngineStatus::InvalidInput, label)?;
        }
        let id = EntityId(self.next());
        self.sheet_mut(sheet)?.content.symbols.push(DrawingSymbol {
            id,
            kind,
            curve: p.curve,
            leader: p.leader,
            placement: p.placement,
        });
        Ok(id)
    }

    /// A fresh datum identifier input.
    #[must_use]
    pub fn create_datum_identifier_input(&self) -> DatumIdentifierInput {
        DatumIdentifierInput::default()
    }

    /// The datum letters in use as one-character identifiers anywhere in the drawing.
    fn used_datum_letters(&self) -> Vec<String> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.symbols.iter())
            .filter_map(|x| x.datum_identifier())
            .filter(|i| i.chars().count() == 1)
            .map(str::to_string)
            .collect()
    }

    /// Adds a datum identifier (§18.3). An empty identifier takes the first letter A-Z no
    /// one-character identifier of the drawing uses; a given one must be one or two letters
    /// or digits and may repeat.
    pub fn add_datum_identifier(
        &mut self,
        sheet: SheetId,
        input: Option<&DatumIdentifierInput>,
    ) -> DrawingResult<EntityId> {
        let input =
            input.ok_or_else(|| DrawingError::bad_call("the datum identifier input is missing"))?;
        let p = self.prepare_symbol(&input.base, 2, &|_| Ok(()))?;
        if self.sheet(sheet)?.name.is_empty() {
            return Err(DrawingError::bad_call("the symbol's sheet has no name"));
        }
        let identifier = if input.identifier.is_empty() {
            let used = self.used_datum_letters();
            ('A'..='Z')
                .map(String::from)
                .find(|l| !used.contains(l))
                .ok_or_else(|| DrawingError::bad_call("every datum letter from A to Z is in use"))?
        } else {
            let ok = (1..=2).contains(&input.identifier.chars().count())
                && input.identifier.chars().all(|c| c.is_ascii_alphanumeric());
            if !ok {
                return Err(DrawingError::bad_call(
                    "a datum identifier is one or two letters or digits",
                ));
            }
            input.identifier.clone()
        };
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::Datum {
                identifier,
                datum_notes: input.datum_notes.clone(),
                thread_notes: input.thread_notes.clone(),
            },
            "datum identifier creation",
        )
    }

    /// A fresh taper or slope input.
    #[must_use]
    pub fn create_taper_slope_symbol_input(&self) -> TaperSlopeSymbolInput {
        TaperSlopeSymbolInput::default()
    }

    /// Adds a taper or slope symbol (§18.4); it needs an attachment curve.
    pub fn add_taper_slope_symbol(
        &mut self,
        sheet: SheetId,
        input: Option<&TaperSlopeSymbolInput>,
    ) -> DrawingResult<EntityId> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the taper input is missing"))?;
        let attachment = input.attachment;
        let p = self.prepare_symbol(&input.base, 1, &|d| {
            let a = attachment
                .ok_or_else(|| DrawingError::bad_call("the taper needs an attachment curve"))?;
            d.curve_record(a)
                .map(|_| ())
                .map_err(|_| DrawingError::bad_call("the taper's attachment curve is not valid"))
        })?;
        let attachment = attachment.ok_or_else(crate::error::rejected_value)?;
        if self.view_sheet(attachment.view)? != sheet {
            check_status(EngineStatus::Failed, "taper symbol placement")?;
        }
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::TaperSlope {
                form: input.taper_slope_symbol_type,
                dimension: input.dimension.clone(),
                exact: input.exact,
                attachment,
            },
            "taper symbol creation",
        )
    }

    /// A fresh edge symbol input.
    #[must_use]
    pub fn create_edge_symbol_input(&self) -> EdgeSymbolInput {
        EdgeSymbolInput::default()
    }

    /// Adds an edge symbol (§18.5); ISO drawings only.
    pub fn add_edge_symbol(
        &mut self,
        sheet: SheetId,
        input: Option<&EdgeSymbolInput>,
    ) -> DrawingResult<EntityId> {
        let input =
            input.ok_or_else(|| DrawingError::bad_call("the edge symbol input is missing"))?;
        let p = self.prepare_symbol(&input.base, 1, &|_| Ok(()))?;
        if self.standard() != DrawingStandardTypes::Iso {
            return Err(DrawingError::bad_call("edge symbols need an ISO drawing"));
        }
        if input.undefined_edge_type != UndefinedEdgeSymbolTypes::None
            && !input.is_undefined_size_allowed
        {
            return Err(DrawingError::bad_call(
                "an undefined edge type needs the undefined size allowed",
            ));
        }
        if input.is_undefined_size_allowed && input.direction == EdgeSymbolDirectionTypes::NoDefined
        {
            return Err(DrawingError::bad_call(
                "an undefined size needs a direction",
            ));
        }
        let mut p = p;
        if input.is_majority {
            // A majority symbol is a general indication: snapping is off and the leader is
            // cut to its first node and a short diagonal stub below-left of the symbol.
            let h = crate::render::Painter::new(self).text_height();
            let first = p.leader.first().copied();
            p.leader = first
                .into_iter()
                .chain(std::iter::once(p.placement - Vector2::new(h, h)))
                .collect();
        }
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::Edge {
                direction: input.direction,
                all_around: input.is_all_around,
                label: input.is_standard_label_shown,
                upper: input.upper.clone(),
                lower: input.lower.clone(),
                majority: input.is_majority,
                undefined_size: input.is_undefined_size_allowed,
                undefined_type: input.undefined_edge_type,
            },
            "edge symbol creation",
        )
    }

    /// A fresh feature control frame input.
    #[must_use]
    pub fn create_feature_control_frame_input(&self) -> FeatureControlFrameInput {
        FeatureControlFrameInput::default()
    }

    /// Adds a feature control frame (§18.6).
    pub fn add_feature_control_frame(
        &mut self,
        sheet: SheetId,
        input: Option<&FeatureControlFrameInput>,
    ) -> DrawingResult<EntityId> {
        let input = input
            .ok_or_else(|| DrawingError::bad_call("the feature control frame input is missing"))?;
        let p = self.prepare_symbol(&input.base, 1, &|_| Ok(()))?;
        let mut rows = vec![input.first_frame.clone()];
        if input.is_second_frame_enabled {
            rows.push(input.second_frame.clone());
        }
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::FeatureControlFrame {
                rows,
                modifier: input.application_modifier,
                top: input.top_note.clone(),
                bottom: input.bottom_note.clone(),
            },
            "feature control frame creation",
        )
    }

    /// A fresh surface texture input.
    #[must_use]
    pub fn create_surface_texture_symbol_input(&self) -> SurfaceTextureSymbolInput {
        SurfaceTextureSymbolInput::default()
    }

    /// Adds a surface texture symbol (§18.7).
    pub fn add_surface_texture_symbol(
        &mut self,
        sheet: SheetId,
        input: Option<&SurfaceTextureSymbolInput>,
    ) -> DrawingResult<EntityId> {
        let input =
            input.ok_or_else(|| DrawingError::bad_call("the surface texture input is missing"))?;
        let p = self.prepare_symbol(&input.base, 1, &|_| Ok(()))?;
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::SurfaceTexture(Box::new(input.content.clone())),
            "surface texture symbol creation",
        )
    }

    /// A fresh weld input; it records whether this drawing is ASME.
    #[must_use]
    pub fn create_weld_symbol_input(&self) -> WeldSymbolInput {
        WeldSymbolInput {
            base: DrawingSymbolInput::default(),
            weld: WeldContent::new(self.standard() == DrawingStandardTypes::Asme),
        }
    }

    /// Adds a weld symbol (§18.8): the sides are normalised (resistance seam, stagger,
    /// spacer) and checked against the drawing's family.
    pub fn add_weld_symbol(
        &mut self,
        sheet: SheetId,
        input: Option<&WeldSymbolInput>,
    ) -> DrawingResult<EntityId> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the weld input is missing"))?;
        let p = self.prepare_symbol(&input.base, 1, &|_| Ok(()))?;
        if self.sheet(sheet)?.name.is_empty() {
            return Err(DrawingError::bad_call("the symbol's sheet has no name"));
        }
        let weld = input
            .weld
            .normalised(self.standard() == DrawingStandardTypes::Asme)?;
        self.finish_symbol(
            sheet,
            p,
            SymbolKind::Weld(Box::new(weld)),
            "weld symbol creation",
        )
    }

    pub(crate) fn render_symbols(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let s = &self.settings.annotation_settings;
        let appearance = &s.note_settings.leader_note;
        let stroke = p.stroke(appearance);
        let color = appearance.color;
        let th = p.text_height();
        let font = p.font();
        let width = |t: &str| crate::render::text_width_mm(&font, false, false, t, th);
        let shown = |l: &SymbolPaletteList| display_text(l.content(), &|_| None);
        let mut out: Vec<Primitive> = Vec::new();
        for sym in &self.sheet(sheet)?.content.symbols {
            let at = sym.placement;
            // Leader: from the first leader point (on the feature) through the rest to the
            // symbol.
            let mut path = sym.leader.clone();
            let stub = matches!(sym.kind, SymbolKind::Edge { majority: true, .. });
            if !stub && path.last().is_none_or(|l| l.distance_to(at) > 1e-9) {
                path.push(at);
            }
            for w in path.windows(2) {
                out.push(line(w[0], w[1], &stroke));
            }
            let tip_dir = if path.len() >= 2 {
                path[0] - path[1]
            } else {
                Vector2::X
            };
            let text = |out: &mut Vec<Primitive>, pos: Point2, t: String| {
                out.push(p.text(pos, th, 0.0, t, color, TextAnchor::Center));
            };
            let boxed = |out: &mut Vec<Primitive>, lo: Point2, hi: Point2| {
                let (a, b) = (Point2::new(hi.x, lo.y), Point2::new(lo.x, hi.y));
                out.push(line(lo, a, &stroke));
                out.push(line(a, hi, &stroke));
                out.push(line(hi, b, &stroke));
                out.push(line(b, lo, &stroke));
            };
            match &sym.kind {
                SymbolKind::Datum {
                    identifier,
                    datum_notes,
                    thread_notes,
                } => {
                    // A filled datum triangle on the feature and a framed letter.
                    if let Some(first) = path.first() {
                        out.push(arrowhead(*first, tip_dir, th, color));
                    }
                    let half = th;
                    boxed(
                        &mut out,
                        at - Vector2::new(half, half),
                        at + Vector2::new(half, half),
                    );
                    text(
                        &mut out,
                        at - Vector2::new(0.0, th / 2.0),
                        identifier.clone(),
                    );
                    let notes = [shown(datum_notes), shown(thread_notes)].join(" ");
                    if !notes.trim().is_empty() {
                        out.push(p.text(
                            at + Vector2::new(half * 1.5, -th / 2.0),
                            th,
                            0.0,
                            notes.trim().to_string(),
                            color,
                            TextAnchor::Left,
                        ));
                    }
                }
                SymbolKind::TaperSlope {
                    form,
                    dimension,
                    exact,
                    ..
                } => {
                    if let Some(first) = path.first() {
                        out.push(arrowhead(*first, tip_dir, th, color));
                    }
                    let flipped = matches!(
                        form,
                        TaperSlopeSymbolTypes::TaperOneFlipped
                            | TaperSlopeSymbolTypes::SlopeOneFlipped
                            | TaperSlopeSymbolTypes::SlopeTwoFlipped
                    );
                    let taper = matches!(
                        form,
                        TaperSlopeSymbolTypes::TaperOneStandard
                            | TaperSlopeSymbolTypes::TaperOneFlipped
                    );
                    let s = if flipped { -1.0 } else { 1.0 };
                    let base = at + Vector2::new(-1.5 * th, 0.0);
                    let tip = base + Vector2::new(2.0 * th * s, th / 2.0);
                    out.push(line(base, tip, &stroke));
                    out.push(line(base, base + Vector2::new(2.0 * th * s, 0.0), &stroke));
                    if taper {
                        out.push(line(
                            base,
                            base + Vector2::new(2.0 * th * s, -th / 2.0),
                            &stroke,
                        ));
                    } else {
                        out.push(line(base + Vector2::new(2.0 * th * s, 0.0), tip, &stroke));
                    }
                    if !dimension.is_empty() {
                        let pos = at + Vector2::new(th, 0.0);
                        out.push(p.text(pos, th, 0.0, dimension.clone(), color, TextAnchor::Left));
                        if *exact {
                            let w = width(dimension);
                            boxed(
                                &mut out,
                                pos - Vector2::new(0.5, 0.5),
                                pos + Vector2::new(w + 0.5, th + 0.5),
                            );
                        }
                    }
                }
                SymbolKind::Edge {
                    upper,
                    lower,
                    all_around,
                    majority,
                    ..
                } => {
                    let body = EdgeBody {
                        upper,
                        lower,
                        all_around: *all_around,
                    };
                    let w = body.draw(&mut out, at, p, &stroke, color, th, &width);
                    if *majority {
                        let listed = self.majority_edge_list(sheet, sym.id);
                        // Round brackets to the right of the body.
                        let offset = EDGE_BRACKET_RATIO * th;
                        let mut x = at.x + w + 2.0 * offset;
                        let (lo, hi) = (at.y - 0.5 * th, at.y + 2.5 * th);
                        out.push(bracket(
                            Point2::new(x, lo),
                            Point2::new(x, hi),
                            true,
                            &stroke,
                        ));
                        x += offset;
                        if listed.is_empty() {
                            // One plain basic frame without values.
                            let plain = EdgeBody {
                                upper: "",
                                lower: "",
                                all_around: false,
                            };
                            x += plain.draw(
                                &mut out,
                                Point2::new(x, at.y),
                                p,
                                &stroke,
                                color,
                                th,
                                &width,
                            );
                        } else {
                            for (i, e) in listed.iter().enumerate() {
                                if i > 0 {
                                    x += EDGE_LIST_SPACING * th;
                                }
                                x += e.draw(
                                    &mut out,
                                    Point2::new(x, at.y),
                                    p,
                                    &stroke,
                                    color,
                                    th,
                                    &width,
                                );
                            }
                        }
                        x += offset;
                        out.push(bracket(
                            Point2::new(x, lo),
                            Point2::new(x, hi),
                            false,
                            &stroke,
                        ));
                    }
                }
                SymbolKind::FeatureControlFrame {
                    rows, top, bottom, ..
                } => {
                    if let Some(first) = path.first() {
                        out.push(arrowhead(*first, tip_dir, th, color));
                    }
                    let row_h = 2.0 * th;
                    let mut y = at.y + rows.len() as f64 * row_h / 2.0;
                    let top_y = y;
                    for r in rows {
                        let cells: Vec<String> = [
                            characteristic_glyph(r.geometric_characteristic).to_string(),
                            [shown(&r.primary_tolerance), shown(&r.secondary_tolerance)]
                                .join(" ")
                                .trim()
                                .to_string(),
                            shown(&r.primary_datum),
                            shown(&r.secondary_datum),
                            shown(&r.tertiary_datum),
                        ]
                        .into_iter()
                        .filter(|c| !c.is_empty())
                        .collect();
                        let mut x = at.x;
                        for c in cells {
                            let w = width(&c) + 2.0 * th;
                            boxed(&mut out, Point2::new(x, y - row_h), Point2::new(x + w, y));
                            text(
                                &mut out,
                                Point2::new(x + w / 2.0, y - row_h / 2.0 - th / 2.0),
                                c,
                            );
                            x += w;
                        }
                        y -= row_h;
                    }
                    if !top.is_empty() {
                        out.push(p.text(
                            Point2::new(at.x, top_y + 0.5 * th),
                            th,
                            0.0,
                            shown(top),
                            color,
                            TextAnchor::Left,
                        ));
                    }
                    if !bottom.is_empty() {
                        out.push(p.text(
                            Point2::new(at.x, y - 1.5 * th),
                            th,
                            0.0,
                            shown(bottom),
                            color,
                            TextAnchor::Left,
                        ));
                    }
                }
                SymbolKind::SurfaceTexture(c) => {
                    // The check mark: a short and a long leg from the surface point.
                    let root = at;
                    let left = root + Vector2::new(-th, 1.2 * th);
                    let right = root + Vector2::new(2.0 * th, 3.5 * th);
                    out.push(line(root, left, &stroke));
                    out.push(line(root, right, &stroke));
                    if matches!(
                        c.symbol_type,
                        SurfaceTextureSymbolTypes::MaterialRemovalRequired
                    ) {
                        out.push(line(
                            left,
                            left + Vector2::new(2.0 * th * 0.8, 0.0),
                            &stroke,
                        ));
                    }
                    let iso = self.standard() == DrawingStandardTypes::Iso;
                    let mut texts: Vec<&str> = if iso {
                        vec![
                            &c.first_requirement,
                            &c.second_requirement,
                            &c.third_requirement,
                        ]
                    } else {
                        vec![&c.roughness_maximum, &c.roughness_minimum, &c.cutoff]
                    };
                    texts.push(&c.process);
                    let mut y = root.y + 3.5 * th;
                    for t in texts.into_iter().filter(|t| !t.is_empty()) {
                        out.push(p.text(
                            Point2::new(right.x, y),
                            th,
                            0.0,
                            t.to_string(),
                            color,
                            TextAnchor::Left,
                        ));
                        y -= 1.4 * th;
                    }
                    if !c.machining_allowance.is_empty() {
                        out.push(p.text(
                            left - Vector2::new(0.5, 0.0),
                            th,
                            0.0,
                            c.machining_allowance.clone(),
                            color,
                            TextAnchor::Right,
                        ));
                    }
                }
                SymbolKind::Weld(w) => {
                    if let Some(first) = path.first() {
                        out.push(arrowhead(*first, tip_dir, th, color));
                    }
                    let len = 8.0 * th;
                    let end = at + Vector2::new(len, 0.0);
                    out.push(line(at, end, &stroke));
                    let (arrow, other) = w.sides();
                    // Arrow side below the reference line, other side above.
                    let mid = at + Vector2::new(len / 2.0, 0.0);
                    let sym_text = |side: &crate::weld::WeldParameters| {
                        let mut t = weld_type_glyph(side.weld_symbol_type()).to_string();
                        if let Some(o) = side.active_options() {
                            let vals: Vec<&str> =
                                o.set_fields().into_iter().map(|(_, v)| v).collect();
                            if !vals.is_empty() {
                                t = format!("{} {t}", vals.join(" "));
                            }
                        }
                        t
                    };
                    let a = sym_text(arrow);
                    if !a.is_empty() {
                        text(&mut out, mid - Vector2::new(0.0, 1.5 * th), a);
                    }
                    let o = sym_text(other);
                    if !o.is_empty() {
                        text(&mut out, mid + Vector2::new(0.0, 0.5 * th), o);
                    }
                    if w.is_all_around {
                        out.push(Primitive::Shape {
                            geometry: crate::geometry2d::ViewGeometry::Circle {
                                center: at,
                                radius: th / 2.0,
                            },
                            stroke: stroke.clone(),
                        });
                    }
                    if w.is_field_weld {
                        let top = at + Vector2::new(0.0, 2.5 * th);
                        out.push(line(at, top, &stroke));
                        out.push(Primitive::Fill {
                            points: vec![
                                top,
                                top + Vector2::new(th, -th / 2.0),
                                top - Vector2::new(0.0, th),
                            ],
                            color,
                        });
                    }
                    if !w.tail_side.process_notes.is_empty() {
                        out.push(line(end, end + Vector2::new(th, th), &stroke));
                        out.push(line(end, end + Vector2::new(th, -th), &stroke));
                        let pos = end + Vector2::new(1.5 * th, -th / 2.0);
                        out.push(p.text(
                            pos,
                            th,
                            0.0,
                            w.tail_side.process_notes.clone(),
                            color,
                            TextAnchor::Left,
                        ));
                        if w.tail_side.is_closed_tail_note() {
                            let tw = width(&w.tail_side.process_notes);
                            boxed(
                                &mut out,
                                pos - Vector2::new(0.5, 0.5),
                                pos + Vector2::new(tw + 0.5, th + 0.5),
                            );
                        }
                    }
                }
            }
        }
        if !out.is_empty() {
            pic.layer(layers::SYMBOLS).extend(out);
        }
        Ok(())
    }
}

/// Horizontal depth of the round brackets of a majority edge symbol, and the bracket
/// offset, as fractions of the text height.
pub const EDGE_BRACKET_RATIO: f64 = 0.3;

/// Space between listed exception symbols, as a fraction of the text height.
pub const EDGE_LIST_SPACING: f64 = 0.1;

/// The drawn part of an edge symbol: the corner frame and its limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct EdgeBody<'a> {
    upper: &'a str,
    lower: &'a str,
    all_around: bool,
}

impl EdgeBody<'_> {
    /// Draws the body with its corner at `c` and returns its width.
    #[allow(clippy::too_many_arguments)]
    fn draw(
        &self,
        out: &mut Vec<Primitive>,
        c: Point2,
        p: &Painter<'_>,
        stroke: &crate::render::Stroke,
        color: crate::settings::Color,
        th: f64,
        width: &dyn Fn(&str) -> f64,
    ) -> f64 {
        out.push(line(c, c + Vector2::new(2.0 * th, 0.0), stroke));
        out.push(line(c, c + Vector2::new(0.0, 2.0 * th), stroke));
        if self.all_around {
            out.push(Primitive::Shape {
                geometry: crate::geometry2d::ViewGeometry::Circle {
                    center: c,
                    radius: th / 3.0,
                },
                stroke: stroke.clone(),
            });
        }
        let pos = c + Vector2::new(0.5 * th, 0.5 * th);
        if !self.upper.is_empty() {
            out.push(p.text(
                pos + Vector2::new(0.0, 1.2 * th),
                th,
                0.0,
                self.upper.to_string(),
                color,
                TextAnchor::Left,
            ));
        }
        if !self.lower.is_empty() {
            out.push(p.text(
                pos,
                th,
                0.0,
                self.lower.to_string(),
                color,
                TextAnchor::Left,
            ));
        }
        let texts = width(self.upper).max(width(self.lower));
        (2.0 * th).max(0.5 * th + texts)
    }
}

/// A round bracket from `lo` to `hi` (an arc bulging left for an opening bracket).
fn bracket(lo: Point2, hi: Point2, opening: bool, stroke: &crate::render::Stroke) -> Primitive {
    let h = hi.y - lo.y;
    let depth = 0.15 * h;
    // The circle through both ends and the apex `depth` away from the chord.
    let r = (h * h / 4.0 + depth * depth) / (2.0 * depth);
    let half = ((h / 2.0) / r).asin();
    let (center, start, end) = if opening {
        let c = Point2::new(lo.x - depth + r, (lo.y + hi.y) / 2.0);
        (c, std::f64::consts::PI - half, std::f64::consts::PI + half)
    } else {
        let c = Point2::new(lo.x + depth - r, (lo.y + hi.y) / 2.0);
        (c, -half, half)
    };
    Primitive::Shape {
        geometry: crate::geometry2d::ViewGeometry::Arc {
            center,
            radius: r,
            start_angle: start,
            end_angle: end,
        },
        stroke: stroke.clone(),
    }
}

impl Drawing {
    /// What a majority edge symbol lists in its brackets: with the full representation,
    /// every other non-majority edge symbol on the sheet in creation order, each distinct
    /// content once; with the simplified one, nothing (a plain frame is drawn instead).
    fn majority_edge_list(&self, sheet: SheetId, own: EntityId) -> Vec<EdgeBody<'_>> {
        if self.settings.symbol_settings.edge_majority != crate::enums::MajorityListTypes::Full {
            return Vec::new();
        }
        let Ok(s) = self.sheet(sheet) else {
            return Vec::new();
        };
        let mut out: Vec<EdgeBody<'_>> = Vec::new();
        for x in &s.content.symbols {
            if x.id == own {
                continue;
            }
            if let SymbolKind::Edge {
                upper,
                lower,
                all_around,
                majority: false,
                ..
            } = &x.kind
            {
                let b = EdgeBody {
                    upper,
                    lower,
                    all_around: *all_around,
                };
                if !out.contains(&b) {
                    out.push(b);
                }
            }
        }
        out
    }
}

/// The printed glyph of a geometric characteristic.
#[must_use]
pub fn characteristic_glyph(c: GeometricCharacteristicTypes) -> &'static str {
    use GeometricCharacteristicTypes as G;
    match c {
        G::None => "",
        G::Straightness => "\u{23E4}",
        G::Flatness => "\u{23E5}",
        G::Circularity => "\u{25CB}",
        G::Cylindricity => "\u{232D}",
        G::ProfileOfLine => "\u{2312}",
        G::ProfileOfSurface => "\u{2313}",
        G::Angularity => "\u{2220}",
        G::Perpendicularity => "\u{27C2}",
        G::Parallelism => "\u{2225}",
        G::Position => "\u{2316}",
        G::Concentricity | G::Coaxiality => "\u{25CE}",
        G::Symmetry => "\u{232F}",
        G::CircularRunout => "\u{2197}",
        G::TotalRunout => "\u{2330}",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingUnitTypes, WeldSymbolTypes};
    use crate::model::{ModelBody, StaticModel};

    fn drawing(standard: DrawingStandardTypes) -> (Drawing, SheetId, CurveRef) {
        let unit = if standard == DrawingStandardTypes::Iso {
            DrawingUnitTypes::Millimeter
        } else {
            DrawingUnitTypes::Inch
        };
        let mut d = Drawing::new(standard, unit);
        let model = StaticModel::new("P").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(4.0, 2.0, 1.0),
        ));
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(
            d.from_paper(Point2::new(150.0, 150.0)),
        ));
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let c = d.view_curve_item(v, 0).unwrap();
        (d, s, c)
    }

    fn base(d: &Drawing, c: CurveRef, leaders: usize) -> DrawingSymbolInput {
        let mut b = DrawingSymbolInput::default();
        b.set_view_curve(Some(c)).unwrap();
        let pts: Vec<Option<DrawingPoint>> = (0..leaders)
            .map(|i| {
                Some(DrawingPoint::create(
                    d.from_paper(Point2::new(140.0 + i as f64 * 5.0, 170.0)),
                ))
            })
            .collect();
        b.set_leader_points(Some(&pts)).unwrap();
        b.set_placement_point(Some(DrawingPoint::create(
            d.from_paper(Point2::new(160.0, 190.0)),
        )))
        .unwrap();
        b
    }

    #[test]
    fn common_checks_run_in_order() {
        let (mut d, s, c) = drawing(DrawingStandardTypes::Iso);
        assert!(d.add_feature_control_frame(s, None).is_err());
        let mut input = d.create_feature_control_frame_input();
        let e = d.add_feature_control_frame(s, Some(&input)).unwrap_err();
        assert!(e.message().contains("view curve"));
        input.base.set_view_curve(Some(c)).unwrap();
        let e = d.add_feature_control_frame(s, Some(&input)).unwrap_err();
        assert!(e.message().contains("leader"));
        input.base = base(&d, c, 1);
        input.base.placement_point = None;
        let e = d.add_feature_control_frame(s, Some(&input)).unwrap_err();
        assert!(e.message().contains("placement"));
        input.base = base(&d, c, 1);
        input.first_frame.geometric_characteristic = GeometricCharacteristicTypes::Position;
        input.first_frame.primary_tolerance.append_text("%%c0.1");
        input.first_frame.primary_datum.append_text("A");
        let id = d.add_feature_control_frame(s, Some(&input)).unwrap();
        assert_eq!(
            d.symbol(id).unwrap().symbol_type(),
            SymbolTypes::FeatureControlFrame
        );
        assert!(input.base.set_leader_points(Some(&[None])).is_err());
        input.base.set_leader_points(None).unwrap();
        assert!(input.base.leader_points().is_empty());
        let pic = d.render_sheet(s).unwrap();
        let texts: Vec<String> = pic
            .primitives()
            .filter_map(|p| match p {
                Primitive::Text { text, .. } => Some(text.clone()),
                _ => None,
            })
            .collect();
        assert!(texts.contains(&"\u{2300}0.1".to_string()));
    }

    #[test]
    fn datum_identifiers() {
        let (mut d, s, c) = drawing(DrawingStandardTypes::Iso);
        let mut input = d.create_datum_identifier_input();
        assert!(input.set_identifier("ABC").is_err());
        input.base = base(&d, c, 1);
        assert!(d.add_datum_identifier(s, Some(&input)).is_err());
        input.base = base(&d, c, 2);
        let a = d.add_datum_identifier(s, Some(&input)).unwrap();
        let b = d.add_datum_identifier(s, Some(&input)).unwrap();
        assert_eq!(d.symbol(a).unwrap().datum_identifier(), Some("A"));
        assert_eq!(d.symbol(b).unwrap().datum_identifier(), Some("B"));
        input.set_identifier("A").unwrap();
        let again = d.add_datum_identifier(s, Some(&input)).unwrap();
        assert_eq!(d.symbol(again).unwrap().datum_identifier(), Some("A"));
        input.set_identifier("a").unwrap();
        d.add_datum_identifier(s, Some(&input)).unwrap();
        input.set_identifier("-").unwrap();
        assert!(d.add_datum_identifier(s, Some(&input)).is_err());
        // Lower case does not take the upper-case letter.
        input.set_identifier("").unwrap();
        let c3 = d.add_datum_identifier(s, Some(&input)).unwrap();
        assert_eq!(d.symbol(c3).unwrap().datum_identifier(), Some("C"));
        assert_eq!(d.symbol_count(s), 5);
        assert_eq!(d.symbol_item(s, 0), Some(a));
        assert_eq!(d.symbol_item(s, 5), None);
    }

    #[test]
    fn taper_needs_attachment_and_dimension_for_exact() {
        let (mut d, s, c) = drawing(DrawingStandardTypes::Iso);
        let mut input = d.create_taper_slope_symbol_input();
        assert!(input.set_is_theoretically_exact(true).is_err());
        input.set_dimension(Some("1:10"));
        input.set_is_theoretically_exact(true).unwrap();
        input.set_dimension(None);
        assert!(!input.is_theoretically_exact());
        input.base = base(&d, c, 1);
        let e = d.add_taper_slope_symbol(s, Some(&input)).unwrap_err();
        assert!(e.message().contains("attachment"));
        assert!(input.set_attachment_curve(None).is_err());
        input.set_attachment_curve(Some(c)).unwrap();
        d.add_taper_slope_symbol(s, Some(&input)).unwrap();
    }

    #[test]
    fn edge_symbol_rules() {
        let mut e = EdgeSymbolInput::default();
        for bad in ["+", "-", "1e3", "abc", "12345678901", "1.2.3", "1 "] {
            assert!(e.set_upper_limit(bad).is_err(), "{bad}");
        }
        e.set_upper_limit(" 0.3").unwrap();
        assert!(e.set_lower_limit("0.3").is_err());
        e.set_lower_limit("-0.1").unwrap();
        assert!(e.set_upper_limit("-0.2").is_err());
        e.set_upper_limit("").unwrap();
        let (mut d, s, c) = drawing(DrawingStandardTypes::Iso);
        e.base = base(&d, c, 1);
        e.undefined_edge_type = UndefinedEdgeSymbolTypes::UndercutRequired;
        assert!(d.add_edge_symbol(s, Some(&e)).is_err());
        e.is_undefined_size_allowed = true;
        assert!(d.add_edge_symbol(s, Some(&e)).is_err());
        e.direction = EdgeSymbolDirectionTypes::Horizontal;
        d.add_edge_symbol(s, Some(&e)).unwrap();
        let (mut a, sa, ca) = drawing(DrawingStandardTypes::Asme);
        e.base = base(&a, ca, 1);
        assert!(a.add_edge_symbol(sa, Some(&e)).is_err());
    }

    #[test]
    fn majority_edge_symbols_list_the_others() {
        use crate::enums::MajorityListTypes;
        let (mut d, s, c) = drawing(DrawingStandardTypes::Iso);
        let arcs = |d: &Drawing| -> usize {
            d.render_sheet(s)
                .unwrap()
                .layers
                .iter()
                .filter(|l| l.name == layers::SYMBOLS)
                .flat_map(|l| &l.primitives)
                .filter(|p| {
                    matches!(
                        p,
                        Primitive::Shape {
                            geometry: crate::geometry2d::ViewGeometry::Arc { .. },
                            ..
                        }
                    )
                })
                .count()
        };
        let texts = |d: &Drawing| -> Vec<String> {
            d.render_sheet(s)
                .unwrap()
                .primitives()
                .filter_map(|p| match p {
                    Primitive::Text { text, .. } => Some(text.clone()),
                    _ => None,
                })
                .collect()
        };
        let m = EdgeSymbolInput {
            base: base(&d, c, 3),
            is_majority: true,
            ..Default::default()
        };
        let id = d.add_edge_symbol(s, Some(&m)).unwrap();
        let sym = d.symbol(id).unwrap();
        assert_eq!(sym.edge_definition(), Some(3));
        // The leader keeps its first node and ends in a stub below-left of the symbol.
        let h = crate::render::Painter::new(&d).text_height();
        let leader = sym.leader_points_mm();
        assert_eq!(leader.len(), 2);
        assert_eq!(leader[0], Point2::new(140.0, 170.0));
        assert_eq!(leader[1], Point2::new(160.0 - h, 190.0 - h));
        // Nothing to list: the brackets hold one plain frame.
        assert_eq!(arcs(&d), 2);
        let mut a = EdgeSymbolInput {
            base: base(&d, c, 1),
            ..Default::default()
        };
        a.set_upper_limit("0.3").unwrap();
        let first = d.add_edge_symbol(s, Some(&a)).unwrap();
        assert_eq!(d.symbol(first).unwrap().edge_definition(), Some(0));
        let mut b = a.clone();
        b.set_upper_limit("0.5").unwrap();
        d.add_edge_symbol(s, Some(&b)).unwrap();
        // A duplicate of the first is listed once.
        d.add_edge_symbol(s, Some(&a)).unwrap();
        let count = |t: &[String], x: &str| t.iter().filter(|y| y.as_str() == x).count();
        let full = texts(&d);
        // Each symbol's own limit, plus one listed copy of each distinct one.
        assert_eq!(count(&full, "0.3"), 3);
        assert_eq!(count(&full, "0.5"), 2);
        d.settings
            .symbol_settings
            .set_edge_sym_std_majority_type(MajorityListTypes::Simplified)
            .unwrap();
        let simple = texts(&d);
        assert_eq!(count(&simple, "0.3"), 2);
        assert_eq!(count(&simple, "0.5"), 1);
        // The setting changes no symbol's flag.
        assert_eq!(d.symbol(first).unwrap().edge_definition(), Some(0));
        assert_eq!(d.symbol(id).unwrap().edge_definition(), Some(3));
        assert_eq!(arcs(&d), 2);
    }

    #[test]
    fn weld_and_surface_texture() {
        let (mut d, s, c) = drawing(DrawingStandardTypes::Asme);
        let mut w = d.create_weld_symbol_input();
        assert!(w.weld.is_asme());
        w.base = base(&d, c, 1);
        assert!(d.add_weld_symbol(s, Some(&w)).is_err());
        w.weld
            .arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::FilletAsme)
            .unwrap();
        w.weld.tail_side.process_notes = "SMAW".into();
        w.weld.is_field_weld = true;
        let id = d.add_weld_symbol(s, Some(&w)).unwrap();
        assert_eq!(d.symbol(id).unwrap().symbol_type(), SymbolTypes::Weld);
        // An input made for an ISO drawing fails the family check on ASME.
        let (iso, _, _) = drawing(DrawingStandardTypes::Iso);
        let mut wi = iso.create_weld_symbol_input();
        wi.base = base(&d, c, 1);
        wi.weld
            .arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        assert!(d.add_weld_symbol(s, Some(&wi)).is_err());
        let mut t = d.create_surface_texture_symbol_input();
        t.base = base(&d, c, 1);
        t.content.roughness_maximum = "63".into();
        d.add_surface_texture_symbol(s, Some(&t)).unwrap();
        let pic = d.render_sheet(s).unwrap();
        assert!(pic.layers.iter().any(|l| l.name == layers::SYMBOLS));
    }
}

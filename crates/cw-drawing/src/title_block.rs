//! Title blocks (drawing spec §9): definitions held by the drawing, their attribute
//! placements, and assignment to sheets.
//!
//! Every drawing holds the two default definitions `ISO_TITLEBLOCK` and `ANSI_TITLEBLOCK`.
//! The title-block collection lists only definitions that have been placed on a sheet (and
//! added ones), so a fresh drawing lists just its own standard's default. The default names
//! are reserved, the defaults are never imported from another file and their attributes
//! cannot be changed. A definition is a ruled box whose bottom-right corner sits on the
//! frame's inner bottom-right corner, with one cell per attribute tag.

use cw_math::Point2;

use crate::datafile::DataFile;
use crate::drawing::{Drawing, SheetId, names_equal_ignoring_case};
use crate::enums::{DrawingStandardTypes, TitleBlockSourceTypes};
use crate::error::{DrawingError, DrawingResult, rejected_index};

/// Name of the default ISO definition.
pub const ISO_TITLE_BLOCK: &str = "ISO_TITLEBLOCK";
/// Name of the default ANSI definition.
pub const ANSI_TITLE_BLOCK: &str = "ANSI_TITLEBLOCK";

/// Characters a title-block name may not contain.
pub const ILLEGAL_NAME_CHARACTERS: [char; 14] = [
    '\\', '<', '>', '/', '?', '"', ':', ';', '*', '|', ',', '=', '`', '$',
];

/// The default definition of a standard.
#[must_use]
pub fn default_title_block_name(standard: DrawingStandardTypes) -> &'static str {
    match standard {
        DrawingStandardTypes::Iso => ISO_TITLE_BLOCK,
        DrawingStandardTypes::Asme => ANSI_TITLE_BLOCK,
    }
}

/// One cell of a title-block layout: tag and rectangle (mm, block space).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TitleBlockCell {
    /// The attribute tag shown in the cell.
    pub tag: String,
    /// Lower-left corner.
    #[serde(with = "crate::serde_util::p2")]
    pub origin: Point2,
    /// Width and height.
    pub size: (f64, f64),
}

/// One placed attribute of a definition.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TitleBlockAttribute {
    pub(crate) id: u64,
    pub(crate) tag: String,
    /// Text position relative to the block's lower-left corner (mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) offset: Point2,
}

impl TitleBlockAttribute {
    /// The tag.
    #[must_use]
    pub fn tag(&self) -> &str {
        &self.tag
    }

    /// Text position relative to the block corner (mm).
    #[must_use]
    pub fn offset_mm(&self) -> Point2 {
        self.offset
    }
}

/// A title-block definition.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TitleBlockDefinition {
    pub(crate) name: String,
    pub(crate) standard: DrawingStandardTypes,
    pub(crate) reserved: bool,
    pub(crate) cells: Vec<TitleBlockCell>,
    pub(crate) size: (f64, f64),
    pub(crate) attributes: Vec<TitleBlockAttribute>,
    /// Shown by the title-block collection (set once the definition is placed on a sheet).
    #[serde(default = "listed_default")]
    pub(crate) listed: bool,
}

fn listed_default() -> bool {
    true
}

/// The attribute tags a non-default title block accepts on ASME drawings, in table order.
/// ISO drawings take `CREATED_BY` and `CREATED_DATE` in place of `DRAWN_BY` and
/// `DRAWN_DATE` ([`dynamic_tags`]).
pub const DYNAMIC_TAGS: [&str; 22] = [
    "SCALE",
    "PROJECT",
    "SIZE",
    "DRAWN_BY",
    "DRAWN_DATE",
    "MODIFIED_DATE",
    "TITLE_1",
    "SHEET",
    "MNG_LIFECYCLE",
    "MNG_DWG_NO",
    "MNG_REVISION",
    "MNG_STATE",
    "MNG_MOD_ITEM_NO",
    "MNG_MOD_LIFECYCLE",
    "MNG_MOD_REVISION",
    "MNG_MOD_STATE",
    "MODEL_PART_NO",
    "MODEL_PART_NAME",
    "MODEL_MASS",
    "MODEL_MATERIAL",
    "MODEL_DESCRIPTION",
    "PROJECT_FOLDER",
];

/// Block names whose attributes cannot be changed (compared without letter case): the
/// default title blocks, the standard sheet frames, the balloons and the detail callout.
pub const RESERVED_BLOCK_NAMES: [&str; 27] = [
    "ANSI_TITLEBLOCK",
    "ISO_TITLEBLOCK",
    "_DETAILCALLOUT",
    "ANSI_A(H)_SHEET",
    "ANSI_A(V)_SHEET",
    "ANSI_B_SHEET",
    "ANSI_C_SHEET",
    "ANSI_D_SHEET",
    "ANSI_E_SHEET",
    "ISO_A0_SHEET",
    "ISO_A1_SHEET",
    "ISO_A2_SHEET",
    "ISO_A3_SHEET",
    "ISO_A4(L)_SHEET",
    "ISO_A4(P)_SHEET",
    "ANSI_BALLOON_CIRCULAR_12",
    "ANSI_BALLOON_CIRCULAR_24",
    "ANSI_BALLOON_REFLINE_12",
    "ANSI_BALLOON_REFLINE_24",
    "ISO_BALLOON_CIRCULAR_10",
    "ISO_BALLOON_CIRCULAR_35",
    "ISO_BALLOON_CIRCULAR_50",
    "ISO_BALLOON_CIRCULAR_70",
    "ISO_BALLOON_REFLINE_10",
    "ISO_BALLOON_REFLINE_35",
    "ISO_BALLOON_REFLINE_50",
    "ISO_BALLOON_REFLINE_70",
];

/// Whether a block name is reserved.
#[must_use]
pub fn is_reserved_block_name(name: &str) -> bool {
    RESERVED_BLOCK_NAMES
        .iter()
        .any(|r| names_equal_ignoring_case(r, name))
}

/// The attribute tags a non-default title block accepts on a drawing of a standard.
#[must_use]
pub fn dynamic_tags(standard: DrawingStandardTypes) -> Vec<&'static str> {
    DYNAMIC_TAGS
        .iter()
        .map(|t| match (standard, *t) {
            (DrawingStandardTypes::Iso, "DRAWN_BY") => "CREATED_BY",
            (DrawingStandardTypes::Iso, "DRAWN_DATE") => "CREATED_DATE",
            (_, t) => t,
        })
        .collect()
}

/// The supported tag a requested tag names (letter case ignored), if any.
#[must_use]
pub fn supported_tag(standard: DrawingStandardTypes, tag: &str) -> Option<&'static str> {
    dynamic_tags(standard)
        .into_iter()
        .find(|t| t.eq_ignore_ascii_case(tag))
}

fn grid(rows: &[(f64, &[(&str, f64)])], width: f64) -> (Vec<TitleBlockCell>, (f64, f64)) {
    let mut cells = Vec::new();
    let mut y = 0.0;
    for (height, row) in rows {
        let mut x = 0.0;
        for (tag, w) in *row {
            cells.push(TitleBlockCell {
                tag: (*tag).to_string(),
                origin: Point2::new(x, y),
                size: (*w, *height),
            });
            x += w;
        }
        debug_assert!((x - width).abs() < 1e-9);
        y += height;
    }
    (cells, (width, y))
}

impl TitleBlockDefinition {
    /// The ISO default: 180 x 47 mm, fifteen fields.
    #[must_use]
    pub fn iso_default() -> Self {
        let (cells, size) = grid(
            &[
                (
                    11.75,
                    &[
                        ("TITLE_1", 110.0),
                        ("DRAWING_NUMBER", 40.0),
                        ("SHEET", 30.0),
                    ],
                ),
                (
                    11.75,
                    &[("TITLE_2", 110.0), ("REV", 20.0), ("DATE_OF_ISSUE", 50.0)],
                ),
                (
                    11.75,
                    &[
                        ("TITLE_3", 70.0),
                        ("DOCUMENT_TYPE", 40.0),
                        ("DOCUMENT_STATUS", 70.0),
                    ],
                ),
                (
                    11.75,
                    &[
                        ("DEPT", 30.0),
                        ("TECHNICAL_REFERENCE", 40.0),
                        ("CREATED_BY", 30.0),
                        ("CREATED_DATE", 25.0),
                        ("APPROVED_BY", 30.0),
                        ("APPROVED_DATE", 25.0),
                    ],
                ),
            ],
            180.0,
        );
        Self::from_cells(
            ISO_TITLE_BLOCK,
            DrawingStandardTypes::Iso,
            true,
            cells,
            size,
        )
    }

    /// The ANSI default: 7.74 x 2.5 in, seventeen fields. In an ISO drawing the project field
    /// is `PROJECT`, otherwise `PROJECT_FOLDER`.
    #[must_use]
    pub fn ansi_default(host: DrawingStandardTypes) -> Self {
        let i = 25.4;
        let project = if host == DrawingStandardTypes::Iso {
            "PROJECT"
        } else {
            "PROJECT_FOLDER"
        };
        let (cells, size) = grid(
            &[
                (
                    0.5 * i,
                    &[
                        ("SIZE", 1.0 * i),
                        ("CODE", 1.5 * i),
                        ("DWG_NO", 3.74 * i),
                        ("REV", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("SCALE", 2.58 * i),
                        ("WEIGHT", 2.58 * i),
                        ("SHEET", 2.58 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_3", 3.99 * i),
                        ("APPROVED_BY", 2.25 * i),
                        ("APPROVED_DATE", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_2", 3.99 * i),
                        ("CHECKED_BY", 2.25 * i),
                        ("CHECKED_DATE", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_1", 2.74 * i),
                        (project, 1.25 * i),
                        ("DRAWN_BY", 2.25 * i),
                        ("DRAWN_DATE", 1.5 * i),
                    ],
                ),
            ],
            7.74 * i,
        );
        Self::from_cells(
            ANSI_TITLE_BLOCK,
            DrawingStandardTypes::Asme,
            true,
            cells,
            size,
        )
    }

    fn from_cells(
        name: &str,
        standard: DrawingStandardTypes,
        reserved: bool,
        cells: Vec<TitleBlockCell>,
        size: (f64, f64),
    ) -> Self {
        let attributes = cells
            .iter()
            .enumerate()
            .map(|(i, c)| TitleBlockAttribute {
                id: i as u64 + 1,
                tag: c.tag.clone(),
                offset: Point2::new(c.origin.x + 2.0, c.origin.y + 2.0),
            })
            .collect();
        Self {
            name: name.to_string(),
            standard,
            reserved,
            cells,
            size,
            attributes,
            listed: true,
        }
    }

    /// Both default definitions, as every new drawing holds them; only the host standard's
    /// own default is listed.
    #[must_use]
    pub fn defaults_for(host: DrawingStandardTypes) -> Vec<Self> {
        let mut ansi = Self::ansi_default(host);
        let mut iso = Self::iso_default();
        ansi.listed = host == DrawingStandardTypes::Asme;
        iso.listed = host == DrawingStandardTypes::Iso;
        vec![ansi, iso]
    }

    /// Both default definitions of an ISO drawing.
    #[must_use]
    pub fn defaults() -> Vec<Self> {
        Self::defaults_for(DrawingStandardTypes::Iso)
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The standard the definition belongs to.
    #[must_use]
    pub fn standard(&self) -> DrawingStandardTypes {
        self.standard
    }

    /// The ruled cells.
    #[must_use]
    pub fn cells(&self) -> &[TitleBlockCell] {
        &self.cells
    }

    /// Width and height (mm).
    #[must_use]
    pub fn size_mm(&self) -> (f64, f64) {
        self.size
    }

    /// The placed attributes.
    #[must_use]
    pub fn attributes(&self) -> &[TitleBlockAttribute] {
        &self.attributes
    }

    /// The tags the definition accepts in [`Drawing::set_title_block_attributes`]: none for
    /// the reserved defaults, [`dynamic_tags`] of the drawing's standard for every other
    /// definition.
    #[must_use]
    pub fn supported_tags(&self, standard: DrawingStandardTypes) -> Vec<&'static str> {
        if self.reserved {
            Vec::new()
        } else {
            dynamic_tags(standard)
        }
    }

    fn is_default_name(name: &str) -> bool {
        names_equal_ignoring_case(name, ISO_TITLE_BLOCK)
            || names_equal_ignoring_case(name, ANSI_TITLE_BLOCK)
    }
}

/// A placement handle used to add or move title-block attributes (§9.3).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TitleBlockAttributeParameter {
    existing: Option<u64>,
    name: String,
    /// Sheet-space position (document unit).
    #[serde(with = "crate::serde_util::p2")]
    pub position: Point2,
}

impl TitleBlockAttributeParameter {
    /// The tag to add (fresh parameter) or the tag of the existing attribute.
    #[must_use]
    pub fn attribute_name(&self) -> &str {
        &self.name
    }

    /// Chooses the tag of a fresh parameter; the tag of an existing attribute is fixed.
    pub fn set_attribute_name(&mut self, name: &str) -> DrawingResult<()> {
        if self.existing.is_some() {
            return Err(DrawingError::bad_call(
                "the tag of an existing attribute cannot be changed",
            ));
        }
        self.name = name.to_string();
        Ok(())
    }
}

/// Input of [`Drawing::add_title_block`] (§9.4).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TitleBlockInput {
    /// Where the definition comes from.
    pub source: TitleBlockSourceTypes,
    /// The new name (rules per source).
    pub name: String,
    /// The definition to copy or import (empty: import every non-default block).
    pub origin_title_block: String,
    /// Template file (`.f2t`) of a reference source.
    pub reference_template_data_file: Option<DataFile>,
    /// Drawing file (`.f2d`) of a drawing-file source.
    pub reference_drawing_data_file: Option<DataFile>,
}

/// Name normalisation before the checks: leading and trailing spaces (spaces only) and every
/// line break are removed.
fn normalize_name(name: &str) -> String {
    name.chars()
        .filter(|c| *c != '\n' && *c != '\r')
        .collect::<String>()
        .trim_matches(' ')
        .to_string()
}

/// The next generated copy name: trailing digits counted up by one (leading zeros are not
/// kept), otherwise ` 1` appended.
fn bump_name(name: &str) -> String {
    let digits = name.len() - name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    if digits == 0 {
        return format!("{name} 1");
    }
    let (stem, number) = name.split_at(name.len() - digits);
    let next = number.parse::<u128>().map_or(1, |n| n + 1);
    format!("{stem}{next}")
}

/// Letter case ignored for ASCII letters only.
fn ascii_names_equal(a: &str, b: &str) -> bool {
    a.eq_ignore_ascii_case(b)
}

impl Drawing {
    fn listed_title_blocks(&self) -> impl Iterator<Item = &TitleBlockDefinition> {
        self.title_blocks.iter().filter(|t| t.listed)
    }

    /// Number of listed title-block definitions.
    #[must_use]
    pub fn title_block_count(&self) -> usize {
        self.listed_title_blocks().count()
    }

    /// The listed definition at a position.
    pub fn title_block_item(&self, index: usize) -> DrawingResult<&TitleBlockDefinition> {
        self.listed_title_blocks()
            .nth(index)
            .ok_or_else(rejected_index)
    }

    /// The definition with a name, compared without letter case.
    pub fn title_block_by_name(&self, name: &str) -> DrawingResult<Option<&TitleBlockDefinition>> {
        if name.is_empty() {
            return Err(DrawingError::bad_call(
                "the title block name must not be empty",
            ));
        }
        Ok(self.find_title_block(name).filter(|t| t.listed))
    }

    fn find_title_block(&self, name: &str) -> Option<&TitleBlockDefinition> {
        self.title_blocks
            .iter()
            .find(|t| names_equal_ignoring_case(&t.name, name))
    }

    /// A fresh input.
    #[must_use]
    pub fn create_title_block_input(&self) -> TitleBlockInput {
        TitleBlockInput::default()
    }

    /// Adds a definition copied from an existing one or imported from a file (§9.4). Returns
    /// the name of the created block (the first one of a bulk import).
    pub fn add_title_block(&mut self, input: &TitleBlockInput) -> DrawingResult<String> {
        match input.source {
            TitleBlockSourceTypes::Reference => {
                if input.reference_template_data_file.is_none() {
                    return Err(DrawingError::bad_call("a template file is required"));
                }
                if input.reference_drawing_data_file.is_some() {
                    return Err(DrawingError::bad_call(
                        "a drawing file needs the drawing-file source",
                    ));
                }
            }
            TitleBlockSourceTypes::DrawingFile => {
                if input.reference_drawing_data_file.is_none() {
                    return Err(DrawingError::bad_call("a drawing file is required"));
                }
                if input.reference_template_data_file.is_some() {
                    return Err(DrawingError::bad_call(
                        "a template file needs the reference source",
                    ));
                }
            }
            TitleBlockSourceTypes::Existing => {
                if input.origin_title_block.is_empty() {
                    return Err(DrawingError::bad_call(
                        "copying needs the name of an existing title block",
                    ));
                }
            }
        }
        match input.source {
            TitleBlockSourceTypes::Existing => self.copy_title_block(input),
            TitleBlockSourceTypes::Reference | TitleBlockSourceTypes::DrawingFile => {
                let file = input
                    .reference_template_data_file
                    .as_ref()
                    .or(input.reference_drawing_data_file.as_ref())
                    .ok_or_else(|| DrawingError::bad_call("a source file is required"))?;
                let expected = if input.source == TitleBlockSourceTypes::Reference {
                    "f2t"
                } else {
                    "f2d"
                };
                let source = crate::persistence::open_source_file(file, expected)?;
                self.import_title_blocks(&source, input)
            }
        }
    }

    /// Checks of a new name after normalisation, in order: illegal characters, the origin's
    /// own name, a reserved name, an existing name (ASCII letter case ignored).
    fn check_new_name(&self, name: &str, origin: Option<&str>) -> DrawingResult<()> {
        if name.is_empty() {
            return Err(DrawingError::bad_call("the title block name is empty"));
        }
        if name.chars().any(|c| ILLEGAL_NAME_CHARACTERS.contains(&c)) {
            return Err(DrawingError::bad_call(
                "the title block name contains a character that is not allowed",
            ));
        }
        if origin.is_some_and(|o| names_equal_ignoring_case(name, o)) {
            return Err(DrawingError::bad_call(
                "the new title block name repeats the original name",
            ));
        }
        if TitleBlockDefinition::is_default_name(name) {
            return Err(DrawingError::bad_call("the title block name is reserved"));
        }
        if self
            .title_blocks
            .iter()
            .any(|t| ascii_names_equal(&t.name, name))
        {
            return Err(DrawingError::bad_call(
                "a title block with this name already exists",
            ));
        }
        Ok(())
    }

    fn copy_title_block(&mut self, input: &TitleBlockInput) -> DrawingResult<String> {
        let origin = input.origin_title_block.as_str();
        let name = if input.name.is_empty() {
            let mut candidate = bump_name(&normalize_name(origin));
            while self
                .title_blocks
                .iter()
                .any(|t| ascii_names_equal(&t.name, &candidate))
            {
                candidate = bump_name(&candidate);
            }
            candidate
        } else {
            normalize_name(&input.name)
        };
        self.check_new_name(&name, Some(origin))?;
        let source = self
            .find_title_block(origin)
            .ok_or_else(|| DrawingError::bad_call("the original title block does not exist"))?
            .clone();
        self.title_blocks.push(TitleBlockDefinition {
            name: name.clone(),
            reserved: false,
            listed: true,
            ..source
        });
        Ok(name)
    }

    fn import_title_blocks(
        &mut self,
        source: &Drawing,
        input: &TitleBlockInput,
    ) -> DrawingResult<String> {
        let template = input.source == TitleBlockSourceTypes::Reference;
        let candidates: Vec<&TitleBlockDefinition> = if input.origin_title_block.is_empty() {
            source
                .title_blocks
                .iter()
                .filter(|t| !TitleBlockDefinition::is_default_name(&t.name))
                .filter(|_| source.standard() == self.standard())
                .collect()
        } else {
            let found = source
                .find_title_block(&input.origin_title_block)
                .filter(|t| !TitleBlockDefinition::is_default_name(&t.name));
            let Some(found) = found else {
                return Err(DrawingError::bad_call(if template {
                    "the template has no title block with this name"
                } else {
                    "the drawing file has no title block with this name"
                }));
            };
            if source.standard() != self.standard() {
                return Err(DrawingError::bad_call(
                    "the source file uses a different drawing standard",
                ));
            }
            vec![found]
        };
        if candidates.is_empty() {
            return Err(DrawingError::bad_call(
                "the source file has no title block that can be imported",
            ));
        }
        let mut names = Vec::new();
        for c in &candidates {
            let name = if !input.origin_title_block.is_empty() && !input.name.is_empty() {
                normalize_name(&input.name)
            } else {
                c.name.clone()
            };
            if name.is_empty() {
                return Err(DrawingError::bad_call("the title block name is empty"));
            }
            names.push(name);
        }
        for n in &names {
            self.check_new_name(n, None)?;
        }
        for (c, n) in candidates.into_iter().zip(&names) {
            self.title_blocks.push(TitleBlockDefinition {
                name: n.clone(),
                reserved: false,
                listed: true,
                ..c.clone()
            });
        }
        Ok(names[0].clone())
    }

    /// Lower-left corner of a definition placed on a sheet (paper mm): the block's
    /// bottom-right corner sits on the frame's inner bottom-right corner.
    pub(crate) fn title_block_origin(
        &self,
        sheet: SheetId,
        def: &TitleBlockDefinition,
    ) -> DrawingResult<Point2> {
        let f = self.sheet_frame(sheet)?;
        Ok(Point2::new(f.frame_hi.x - def.size.0, f.frame_lo.y))
    }

    /// The attributes of a definition as parameters, positioned on the active sheet.
    pub fn title_block_attributes(
        &self,
        name: &str,
    ) -> DrawingResult<Vec<TitleBlockAttributeParameter>> {
        let def = self
            .find_title_block(name)
            .ok_or_else(|| DrawingError::bad_call("the title block attributes cannot be read"))?;
        let origin = self.title_block_origin(self.active, def)?;
        Ok(def
            .attributes
            .iter()
            .map(|a| TitleBlockAttributeParameter {
                existing: Some(a.id),
                name: a.tag.clone(),
                position: self.from_paper(origin + a.offset.as_vector()),
            })
            .collect())
    }

    /// A fresh attribute parameter.
    #[must_use]
    pub fn create_title_block_attribute_parameter(&self) -> TitleBlockAttributeParameter {
        TitleBlockAttributeParameter {
            existing: None,
            name: String::new(),
            position: Point2::ORIGIN,
        }
    }

    /// Adds (fresh parameters) and moves (parameters from
    /// [`title_block_attributes`](Self::title_block_attributes)) attributes. The reserved
    /// default blocks refuse (`Ok(false)`). Entries are applied in order; an entry with a tag
    /// the block does not accept (or a moved attribute that no longer exists) stops the batch
    /// with `Ok(false)`, keeping the entries before it.
    pub fn set_title_block_attributes(
        &mut self,
        name: &str,
        attributes: &[TitleBlockAttributeParameter],
    ) -> DrawingResult<bool> {
        if attributes.is_empty() {
            return Err(DrawingError::bad_call("the attribute list is empty"));
        }
        if attributes
            .iter()
            .any(|a| a.existing.is_none() && a.name.is_empty())
        {
            return Err(DrawingError::bad_call("an attribute has no name"));
        }
        if is_reserved_block_name(name) {
            return Ok(false);
        }
        let Some(index) = self
            .title_blocks
            .iter()
            .position(|t| !name.is_empty() && names_equal_ignoring_case(&t.name, name))
        else {
            return Ok(false);
        };
        let def = &self.title_blocks[index];
        if def.reserved {
            return Ok(false);
        }
        let origin = self.title_block_origin(self.active, def)?;
        let mut next = def.attributes.iter().map(|a| a.id).max().unwrap_or(0) + 1;
        let updates: Vec<(Option<u64>, String, Point2)> = attributes
            .iter()
            .map(|a| {
                let paper = self.to_paper(a.position);
                (
                    a.existing,
                    a.name.clone(),
                    Point2::new(paper.x - origin.x, paper.y - origin.y),
                )
            })
            .collect();
        // The batch applies whole or not at all: it is built on a copy and kept only when
        // every entry succeeds.
        let standard = self.standard();
        let mut attrs = self.title_blocks[index].attributes.clone();
        for (existing, tag, offset) in updates {
            match existing {
                Some(id) => {
                    let Some(a) = attrs.iter_mut().find(|a| a.id == id) else {
                        return Ok(false);
                    };
                    a.offset = offset;
                }
                None => {
                    let Some(tag) = supported_tag(standard, &tag) else {
                        return Ok(false);
                    };
                    attrs.push(TitleBlockAttribute {
                        id: next,
                        tag: tag.to_string(),
                        offset,
                    });
                    next += 1;
                }
            }
        }
        self.title_blocks[index].attributes = attrs;
        Ok(true)
    }

    /// The definition used by a sheet.
    pub fn sheet_title_block(
        &self,
        sheet: SheetId,
    ) -> DrawingResult<Option<&TitleBlockDefinition>> {
        let s = self.sheet(sheet)?;
        Ok(self.find_title_block(&s.title_block))
    }

    /// Assigns a definition of this drawing to a sheet.
    pub fn set_sheet_title_block(&mut self, sheet: SheetId, name: &str) -> DrawingResult<()> {
        if name.is_empty() {
            return Err(DrawingError::bad_call("the title block has no name"));
        }
        let def = self
            .find_title_block(name)
            .ok_or_else(|| {
                DrawingError::bad_call("the title block is not defined in this drawing")
            })?
            .name
            .clone();
        self.sheet(sheet)?;
        self.mark_listed(&def);
        self.sheet_mut(sheet)?.title_block = def;
        Ok(())
    }

    /// Assigns a definition to every sheet.
    pub fn apply_title_block_to_all_sheets(&mut self, name: &str) -> DrawingResult<bool> {
        if name.is_empty() {
            return Err(DrawingError::bad_call("the title block has no name"));
        }
        let def = self
            .find_title_block(name)
            .ok_or_else(|| {
                DrawingError::bad_call("the title block is not defined in this drawing")
            })?
            .name
            .clone();
        self.mark_listed(&def);
        for s in &mut self.sheets {
            s.title_block = def.clone();
        }
        Ok(true)
    }

    fn mark_listed(&mut self, name: &str) {
        for t in &mut self.title_blocks {
            if t.name == name {
                t.listed = true;
            }
        }
    }

    /// The text shown for an attribute tag on a sheet: a design property of that name, else a
    /// value the drawing fills in itself (sheet number, scale, size, title, dates, author,
    /// model data).
    #[must_use]
    pub fn title_block_value(&self, sheet: SheetId, tag: &str) -> String {
        let property = |name: &str| self.reference.as_ref().and_then(|r| r.model.property(name));
        if let Some(v) = property(tag) {
            return v;
        }
        match tag {
            "SHEET" => {
                let i = self.sheet_index(sheet).map_or(0, |i| i + 1);
                format!("{i}/{}", self.sheets.len())
            }
            "DRAWN_BY" | "CREATED_BY" => self.author.clone(),
            "DRAWN_DATE" | "CREATED_DATE" => format_date(self.created),
            "MODIFIED_DATE" => format_date(self.modified),
            "MODEL_PART_NO" => property("PartNumber").unwrap_or_default(),
            "MODEL_PART_NAME" => property("PartName").unwrap_or_default(),
            "MODEL_MATERIAL" => property("Material").unwrap_or_default(),
            "MODEL_DESCRIPTION" => property("Description").unwrap_or_default(),
            "MODEL_MASS" => property("Mass").unwrap_or_default(),
            "SCALE" => self
                .sheet(sheet)
                .ok()
                .and_then(|s| s.content.views.iter().find(|v| v.parent.is_none()))
                .map(|v| format_scale(v.effective_scale))
                .unwrap_or_default(),
            "SIZE" => self
                .sheet(sheet)
                .map(|s| s.size.base_name().to_string())
                .unwrap_or_default(),
            "TITLE_1" => self
                .reference
                .as_ref()
                .map(|r| r.model.name())
                .unwrap_or_else(|| self.name.clone()),
            _ => String::new(),
        }
    }
}

/// A date (seconds since 1970-01-01 UTC) as `YYYY-MM-DD`; empty for no date.
#[must_use]
pub fn format_date(seconds: Option<i64>) -> String {
    let Some(secs) = seconds else {
        return String::new();
    };
    // Days to civil date (proleptic Gregorian calendar).
    let z = secs.div_euclid(86_400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02}")
}

/// A scale as a ratio: `1:2`, `5:1`, `1:1`. The number is rounded to six decimals and
/// shown whole when within 0.000001 of a whole number.
#[must_use]
pub fn format_scale(scale: f64) -> String {
    if scale <= 0.0 {
        return String::new();
    }
    let trim = |v: f64| {
        let r = (v * 1e6).round() / 1e6;
        if (r - r.round()).abs() <= 1e-6 {
            return format!("{}", r.round());
        }
        let t = format!("{r:.6}");
        t.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    if scale >= 1.0 {
        format!("{}:1", trim(scale))
    } else {
        format!("1:{}", trim(1.0 / scale))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::DrawingUnitTypes;

    #[test]
    fn defaults_and_lookup() {
        let d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        // A fresh drawing lists only its own standard's default.
        assert_eq!(d.title_block_count(), 1);
        assert_eq!(d.title_block_item(0).unwrap().name(), ISO_TITLE_BLOCK);
        assert!(d.title_block_by_name("iso_titleblock").unwrap().is_some());
        assert!(d.title_block_by_name("ansi_titleblock").unwrap().is_none());
        assert!(d.title_block_by_name("").is_err());
        assert!(d.title_block_item(1).is_err());
        let asme = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        assert_eq!(asme.title_block_count(), 1);
        assert_eq!(asme.title_block_item(0).unwrap().name(), ANSI_TITLE_BLOCK);
        assert_eq!(TitleBlockDefinition::iso_default().size_mm(), (180.0, 47.0));
        let (w, h) = TitleBlockDefinition::ansi_default(DrawingStandardTypes::Asme).size_mm();
        assert!((w - 7.74 * 25.4).abs() < 1e-9 && (h - 2.5 * 25.4).abs() < 1e-9);
        // The block's bottom-right corner sits on the frame's inner bottom-right corner.
        let def = d.title_block_item(0).unwrap();
        let o = d.title_block_origin(d.active_sheet(), def).unwrap();
        assert_eq!(o, Point2::new(410.0 - 180.0, 10.0));
        assert_eq!(TitleBlockDefinition::iso_default().attributes().len(), 15);
        let ansi = TitleBlockDefinition::ansi_default(DrawingStandardTypes::Asme);
        assert_eq!(ansi.attributes().len(), 17);
        let tag_of = |d: &TitleBlockDefinition, t: &str| d.cells().iter().any(|c| c.tag == t);
        assert!(tag_of(&ansi, "PROJECT_FOLDER"));
        let in_iso = TitleBlockDefinition::ansi_default(DrawingStandardTypes::Iso);
        assert!(tag_of(&in_iso, "PROJECT"));
        // Reserved defaults accept no tags; other blocks accept the 22 dynamic tags.
        assert!(ansi.supported_tags(DrawingStandardTypes::Asme).is_empty());
    }

    #[test]
    fn copy_rules() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut input = d.create_title_block_input();
        assert!(d.add_title_block(&input).is_err());
        input.origin_title_block = ISO_TITLE_BLOCK.into();
        let generated = d.add_title_block(&input).unwrap();
        assert_eq!(generated, "ISO_TITLEBLOCK 1");
        assert_eq!(d.add_title_block(&input).unwrap(), "ISO_TITLEBLOCK 2");
        input.origin_title_block = "ISO_TITLEBLOCK 2".into();
        // Trailing digits count up; existing names are skipped.
        assert_eq!(d.add_title_block(&input).unwrap(), "ISO_TITLEBLOCK 3");
        input.origin_title_block = ISO_TITLE_BLOCK.into();
        assert_eq!(bump_name("TB007"), "TB8");
        input.name = "iso_titleblock".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("repeats")
        );
        input.name = "Mine?".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("character")
        );
        input.name = "ansi_titleblock".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("reserved")
        );
        input.name = "iso_titleblock 1".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("already")
        );
        input.name = "  Com\npany  ".into();
        assert_eq!(d.add_title_block(&input).unwrap(), "Company");
        input.name = "\tTabbed".into();
        assert_eq!(d.add_title_block(&input).unwrap(), "\tTabbed");
        input.name = " \n ".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("empty")
        );
        // A copy of the unlisted other default is allowed and listed.
        input.origin_title_block = ANSI_TITLE_BLOCK.into();
        input.name = "Imperial".into();
        assert_eq!(d.add_title_block(&input).unwrap(), "Imperial");
        input.origin_title_block = "Nothing".into();
        input.name = "Other".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("does not exist")
        );
    }

    #[test]
    fn attributes_add_and_move() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut input = d.create_title_block_input();
        input.origin_title_block = ISO_TITLE_BLOCK.into();
        input.name = "Company".into();
        d.add_title_block(&input).unwrap();
        // Reserved defaults refuse.
        let attrs = d.title_block_attributes(ISO_TITLE_BLOCK).unwrap();
        assert!(
            !d.set_title_block_attributes(ISO_TITLE_BLOCK, &attrs)
                .unwrap()
        );
        let mut attrs = d.title_block_attributes("Company").unwrap();
        assert!(attrs[0].set_attribute_name("X").is_err());
        attrs[0].position = Point2::new(10.0, 10.0);
        let mut fresh = d.create_title_block_attribute_parameter();
        fresh.set_attribute_name("TITLE_1").unwrap();
        fresh.position = Point2::new(20.0, 20.0);
        assert!(
            d.set_title_block_attributes("Company", &[attrs[0].clone(), fresh.clone()])
                .unwrap()
        );
        let after = d.title_block_attributes("Company").unwrap();
        assert_eq!(after.len(), 16);
        assert!((after[0].position.x - 10.0).abs() < 1e-9);
        // A bad tag refuses the whole batch.
        let mut unknown = d.create_title_block_attribute_parameter();
        unknown.set_attribute_name("NOPE").unwrap();
        let mut scale = d.create_title_block_attribute_parameter();
        scale.set_attribute_name("scale").unwrap();
        assert!(
            !d.set_title_block_attributes("Company", &[scale.clone(), unknown, scale.clone()])
                .unwrap()
        );
        assert_eq!(d.title_block_attributes("Company").unwrap().len(), 16);
        // Tags match without letter case and may repeat; ISO takes CREATED_*, not DRAWN_*.
        let mut drawn = d.create_title_block_attribute_parameter();
        drawn.set_attribute_name("DRAWN_BY").unwrap();
        assert!(!d.set_title_block_attributes("Company", &[drawn]).unwrap());
        let mut created = d.create_title_block_attribute_parameter();
        created.set_attribute_name("CREATED_BY").unwrap();
        assert!(
            d.set_title_block_attributes("Company", &[scale.clone(), scale, created])
                .unwrap()
        );
        let after = d.title_block_attributes("Company").unwrap();
        assert_eq!(after.len(), 19);
        assert_eq!(after[16].attribute_name(), "SCALE");
        assert!(
            !d.set_title_block_attributes("iso_a3_sheet", &after[..1])
                .unwrap()
        );
        assert!(is_reserved_block_name("ansi_balloon_refline_24"));
        assert_eq!(dynamic_tags(DrawingStandardTypes::Iso)[3], "CREATED_BY");
        assert_eq!(
            dynamic_tags(DrawingStandardTypes::Asme)[21],
            "PROJECT_FOLDER"
        );
        // A missing block gives false.
        assert!(
            !d.set_title_block_attributes("Nowhere", &after[..1])
                .unwrap()
        );
        assert!(d.set_title_block_attributes("Company", &[]).is_err());
        let blank = d.create_title_block_attribute_parameter();
        assert!(d.set_title_block_attributes("Company", &[blank]).is_err());
    }

    #[test]
    fn assignment() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        assert!(d.set_sheet_title_block(a, "missing").is_err());
        d.set_sheet_title_block(a, "ansi_titleblock").unwrap();
        assert_eq!(
            d.sheet_title_block(a).unwrap().unwrap().name(),
            ANSI_TITLE_BLOCK
        );
        // Placing the other default lists it.
        assert_eq!(d.title_block_count(), 2);
        assert!(d.apply_title_block_to_all_sheets(ISO_TITLE_BLOCK).unwrap());
        assert_eq!(d.title_block_value(a, "SHEET"), "1/1");
        d.add_sheet(&crate::drawing::SheetInput::default()).unwrap();
        assert_eq!(d.title_block_value(a, "SHEET"), "1/2");
        assert_eq!(format_scale(1.0 / 3.0), "1:3");
        assert_eq!(format_scale(0.4), "1:2.5");
        assert_eq!(format_date(Some(0)), "1970-01-01");
        assert_eq!(format_date(Some(1_798_329_600)), "2026-12-27");
        assert_eq!(d.title_block_value(a, "SIZE"), "A3");
        assert_eq!(format_scale(0.5), "1:2");
        assert_eq!(format_scale(2.0), "2:1");
        assert_eq!(format_scale(1.0), "1:1");
    }
}

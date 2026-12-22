//! Title blocks (drawing spec §9): definitions held by the drawing, their attribute
//! placements, and assignment to sheets.
//!
//! Every drawing starts with the two default definitions `ISO_TITLEBLOCK` and
//! `ANSI_TITLEBLOCK`. Their names are reserved, they are never imported from another file and
//! their attributes cannot be changed. A definition is a ruled box drawn in the bottom-right
//! corner inside the sheet border, with one cell per attribute tag.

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
    /// The ISO default: 180 x 56 mm, fifteen fields.
    #[must_use]
    pub fn iso_default() -> Self {
        let (cells, size) = grid(
            &[
                (
                    14.0,
                    &[
                        ("TITLE_1", 110.0),
                        ("DRAWING_NUMBER", 40.0),
                        ("SHEET", 30.0),
                    ],
                ),
                (
                    14.0,
                    &[("TITLE_2", 110.0), ("REV", 20.0), ("DATE_OF_ISSUE", 50.0)],
                ),
                (
                    14.0,
                    &[
                        ("TITLE_3", 70.0),
                        ("DOCUMENT_TYPE", 40.0),
                        ("DOCUMENT_STATUS", 70.0),
                    ],
                ),
                (
                    14.0,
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

    /// The ANSI default: 7.5 x 2.5 in, seventeen fields. In an ISO drawing the project field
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
                        ("DWG_NO", 3.5 * i),
                        ("REV", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[("SCALE", 2.5 * i), ("WEIGHT", 2.5 * i), ("SHEET", 2.5 * i)],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_3", 3.75 * i),
                        ("APPROVED_BY", 2.25 * i),
                        ("APPROVED_DATE", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_2", 3.75 * i),
                        ("CHECKED_BY", 2.25 * i),
                        ("CHECKED_DATE", 1.5 * i),
                    ],
                ),
                (
                    0.5 * i,
                    &[
                        ("TITLE_1", 2.5 * i),
                        (project, 1.25 * i),
                        ("DRAWN_BY", 2.25 * i),
                        ("DRAWN_DATE", 1.5 * i),
                    ],
                ),
            ],
            7.5 * i,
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
        }
    }

    /// Both default definitions, as every new drawing has them.
    #[must_use]
    pub fn defaults_for(host: DrawingStandardTypes) -> Vec<Self> {
        vec![Self::ansi_default(host), Self::iso_default()]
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

    /// The tags the definition supports.
    #[must_use]
    pub fn supported_tags(&self) -> Vec<&str> {
        self.cells.iter().map(|c| c.tag.as_str()).collect()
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

fn normalize_name(name: &str) -> String {
    name.trim().to_string()
}

impl Drawing {
    /// Number of title-block definitions.
    #[must_use]
    pub fn title_block_count(&self) -> usize {
        self.title_blocks.len()
    }

    /// The definition at a position.
    pub fn title_block_item(&self, index: usize) -> DrawingResult<&TitleBlockDefinition> {
        self.title_blocks.get(index).ok_or_else(rejected_index)
    }

    /// The definition with a name, compared without letter case.
    pub fn title_block_by_name(&self, name: &str) -> DrawingResult<Option<&TitleBlockDefinition>> {
        if name.is_empty() {
            return Err(DrawingError::bad_call(
                "the title block name must not be empty",
            ));
        }
        Ok(self.find_title_block(name))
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

    fn check_new_name(&self, name: &str) -> DrawingResult<()> {
        if name.chars().any(|c| ILLEGAL_NAME_CHARACTERS.contains(&c)) {
            return Err(DrawingError::bad_call(
                "the title block name contains a character that is not allowed",
            ));
        }
        if TitleBlockDefinition::is_default_name(name) {
            return Err(DrawingError::bad_call("the title block name is reserved"));
        }
        if self.find_title_block(name).is_some() {
            return Err(DrawingError::bad_call(
                "a title block with this name already exists",
            ));
        }
        Ok(())
    }

    fn copy_title_block(&mut self, input: &TitleBlockInput) -> DrawingResult<String> {
        let origin = input.origin_title_block.as_str();
        let name = if input.name.is_empty() {
            let base = normalize_name(origin);
            let mut n = 1;
            loop {
                let candidate = format!("{base}_{n}");
                if self.find_title_block(&candidate).is_none() {
                    break candidate;
                }
                n += 1;
            }
        } else {
            let n = normalize_name(&input.name);
            if n.is_empty() {
                return Err(DrawingError::bad_call("the title block name is empty"));
            }
            if names_equal_ignoring_case(&n, origin) {
                return Err(DrawingError::bad_call(
                    "the new title block name repeats the original name",
                ));
            }
            n
        };
        self.check_new_name(&name)?;
        let source = self
            .find_title_block(origin)
            .ok_or_else(|| DrawingError::bad_call("the original title block does not exist"))?
            .clone();
        self.title_blocks.push(TitleBlockDefinition {
            name: name.clone(),
            reserved: false,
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
            self.check_new_name(n)?;
        }
        for (c, n) in candidates.into_iter().zip(&names) {
            self.title_blocks.push(TitleBlockDefinition {
                name: n.clone(),
                reserved: false,
                ..c.clone()
            });
        }
        Ok(names[0].clone())
    }

    /// Lower-left corner of a definition placed on a sheet (paper mm): bottom-right inside
    /// the border.
    pub(crate) fn title_block_origin(
        &self,
        sheet: SheetId,
        def: &TitleBlockDefinition,
    ) -> DrawingResult<Point2> {
        let s = self.sheet(sheet)?;
        let m = crate::render::border_margin_mm(self.standard());
        Ok(Point2::new(s.paper_mm.0 - m - def.size.0, m))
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
    /// [`title_block_attributes`](Self::title_block_attributes)) attributes in one step.
    /// Unknown tags and the reserved default blocks refuse the whole batch (`Ok(false)`).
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
        let index = self
            .title_blocks
            .iter()
            .position(|t| names_equal_ignoring_case(&t.name, name))
            .ok_or_else(|| DrawingError::bad_call("the title block does not exist"))?;
        let def = &self.title_blocks[index];
        if def.reserved {
            return Ok(false);
        }
        let tags = def.supported_tags();
        for a in attributes {
            match a.existing {
                Some(id) if !def.attributes.iter().any(|x| x.id == id) => return Ok(false),
                None if !tags.contains(&a.name.as_str()) => return Ok(false),
                _ => {}
            }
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
        let def = &mut self.title_blocks[index];
        for (existing, tag, offset) in updates {
            match existing {
                Some(id) => {
                    if let Some(a) = def.attributes.iter_mut().find(|a| a.id == id) {
                        a.offset = offset;
                    }
                }
                None => {
                    def.attributes.push(TitleBlockAttribute {
                        id: next,
                        tag,
                        offset,
                    });
                    next += 1;
                }
            }
        }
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
        for s in &mut self.sheets {
            s.title_block = def.clone();
        }
        Ok(true)
    }

    /// The text shown for an attribute tag on a sheet: a design property of that name, else a
    /// value the drawing knows (sheet number, scale, size, titles from the design name).
    #[must_use]
    pub fn title_block_value(&self, sheet: SheetId, tag: &str) -> String {
        if let Some(r) = &self.reference
            && let Some(v) = r.model.property(tag)
        {
            return v;
        }
        match tag {
            "SHEET" => {
                let i = self.sheet_index(sheet).map_or(0, |i| i + 1);
                format!("{i} / {}", self.sheets.len())
            }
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

/// A scale as a ratio: `1:2`, `5:1`, `1:1`.
#[must_use]
pub fn format_scale(scale: f64) -> String {
    if scale <= 0.0 {
        return String::new();
    }
    let trim = |v: f64| {
        let t = format!("{v:.3}");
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
        assert_eq!(d.title_block_count(), 2);
        assert!(d.title_block_by_name("iso_titleblock").unwrap().is_some());
        assert!(d.title_block_by_name("").is_err());
        assert!(d.title_block_item(2).is_err());
        assert_eq!(TitleBlockDefinition::iso_default().attributes().len(), 15);
        let ansi = TitleBlockDefinition::ansi_default(DrawingStandardTypes::Asme);
        assert_eq!(ansi.attributes().len(), 17);
        assert!(ansi.supported_tags().contains(&"PROJECT_FOLDER"));
        let in_iso = TitleBlockDefinition::ansi_default(DrawingStandardTypes::Iso);
        assert!(in_iso.supported_tags().contains(&"PROJECT"));
    }

    #[test]
    fn copy_rules() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut input = d.create_title_block_input();
        assert!(d.add_title_block(&input).is_err());
        input.origin_title_block = ISO_TITLE_BLOCK.into();
        let generated = d.add_title_block(&input).unwrap();
        assert_eq!(generated, "ISO_TITLEBLOCK_1");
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
        input.name = "iso_titleblock_1".into();
        assert!(
            d.add_title_block(&input)
                .unwrap_err()
                .message()
                .contains("already")
        );
        input.name = "  Company  ".into();
        assert_eq!(d.add_title_block(&input).unwrap(), "Company");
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
        let mut unknown = d.create_title_block_attribute_parameter();
        unknown.set_attribute_name("NOPE").unwrap();
        assert!(!d.set_title_block_attributes("Company", &[unknown]).unwrap());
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
        assert!(d.apply_title_block_to_all_sheets(ISO_TITLE_BLOCK).unwrap());
        assert_eq!(d.title_block_value(a, "SHEET"), "1 / 1");
        assert_eq!(d.title_block_value(a, "SIZE"), "A3");
        assert_eq!(format_scale(0.5), "1:2");
        assert_eq!(format_scale(2.0), "2:1");
        assert_eq!(format_scale(1.0), "1:1");
    }
}

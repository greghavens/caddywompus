//! Text blocks on sheets (spec §16).

use cw_math::Point2;
use serde::{Deserialize, Serialize};

use crate::drawing::{Drawing, EntityId, SheetId};
use crate::enums::{TextAlignmentTypes, TextBulletTypes};
use crate::error::{DrawingError, DrawingResult, rejected_index};
use crate::palette::{TextDataValue, display_text};
use crate::settings::Color;
use crate::units::drawing_length_unit_mm;
use crate::view::DrawingPoint;

/// Default text box width (mm): the width words wrap at. A single longer word runs past it.
pub const TEXT_BOX_WIDTH_MM: f64 = 10.0;
/// Default text box height (mm). It is not a limit: the box grows downward from its fixed
/// top-left corner as lines are added.
pub const TEXT_BOX_HEIGHT_MM: f64 = 5.0;
/// Line pitch of a text block as a multiple of the text height.
pub const TEXT_LINE_PITCH: f64 = 5.0 / 3.0;

/// One laid-out line of a text block.
#[derive(Clone, Debug, PartialEq)]
pub struct TextLine {
    /// The drawn characters.
    pub text: String,
    /// Baseline start of the line (paper mm), before alignment.
    pub baseline: Point2,
    /// Horizontal position of the line within the box: left edge, centre or right edge
    /// (paper mm) per the alignment.
    pub anchor: crate::render::TextAnchor,
}

/// Whole-block formatting. On an input, only the members that were set are applied; the
/// rest take document defaults.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TextStyle {
    height: Option<f64>,
    bold: Option<bool>,
    italic: Option<bool>,
    underlined: Option<bool>,
    alignment: Option<TextAlignmentTypes>,
    bullet: Option<TextBulletTypes>,
    color: Option<Color>,
    font_name: Option<String>,
}

fn check_alignment(value: TextAlignmentTypes) -> DrawingResult<()> {
    match value {
        TextAlignmentTypes::Mixed => Err(DrawingError::bad_call(
            "mixed alignment can only be read, not set",
        )),
        TextAlignmentTypes::Undefined => Err(DrawingError::bad_call(
            "undefined alignment can only be read, not set",
        )),
        _ => Ok(()),
    }
}

impl TextStyle {
    /// Text height in the drawing length unit (mm on ISO, inch on ASME); 0 when unset.
    #[must_use]
    pub fn height(&self) -> f64 {
        self.height.unwrap_or(0.0)
    }

    /// Sets the height; it must be positive.
    pub fn set_height(&mut self, value: f64) -> DrawingResult<()> {
        if value.is_nan() || value <= 0.0 {
            return Err(DrawingError::bad_call("the text height must be positive"));
        }
        self.height = Some(value);
        Ok(())
    }

    /// Bold.
    #[must_use]
    pub fn is_bold(&self) -> bool {
        self.bold.unwrap_or(false)
    }

    /// Sets bold.
    pub fn set_bold(&mut self, value: bool) {
        self.bold = Some(value);
    }

    /// Italic.
    #[must_use]
    pub fn is_italic(&self) -> bool {
        self.italic.unwrap_or(false)
    }

    /// Sets italic.
    pub fn set_italic(&mut self, value: bool) {
        self.italic = Some(value);
    }

    /// Underlined.
    #[must_use]
    pub fn is_underlined(&self) -> bool {
        self.underlined.unwrap_or(false)
    }

    /// Sets underlining.
    pub fn set_underlined(&mut self, value: bool) {
        self.underlined = Some(value);
    }

    /// Alignment; `Undefined` when unset.
    #[must_use]
    pub fn text_alignment(&self) -> TextAlignmentTypes {
        self.alignment.unwrap_or(TextAlignmentTypes::Undefined)
    }

    /// Sets the alignment; `Mixed` and `Undefined` are read-only values.
    pub fn set_text_alignment(&mut self, value: TextAlignmentTypes) -> DrawingResult<()> {
        check_alignment(value)?;
        self.alignment = Some(value);
        Ok(())
    }

    /// Bullet style; `Undefined` when unset.
    #[must_use]
    pub fn bullet_type(&self) -> TextBulletTypes {
        self.bullet.unwrap_or(TextBulletTypes::Undefined)
    }

    /// Sets the bullet style; `Undefined` is read-only.
    pub fn set_bullet_type(&mut self, value: TextBulletTypes) -> DrawingResult<()> {
        if value == TextBulletTypes::Undefined {
            return Err(DrawingError::bad_call(
                "undefined bullet style can only be read, not set",
            ));
        }
        self.bullet = Some(value);
        Ok(())
    }

    /// Explicit colour; `None` when unset.
    #[must_use]
    pub fn color(&self) -> Option<Color> {
        self.color
    }

    /// Sets or (on an input) clears the explicit colour.
    pub fn set_color(&mut self, value: Option<Color>) {
        self.color = value;
    }

    /// Font name; empty when unset.
    #[must_use]
    pub fn font_name(&self) -> &str {
        self.font_name.as_deref().unwrap_or("")
    }

    /// Sets the font name. Any string is accepted.
    pub fn set_font_name(&mut self, value: &str) {
        self.font_name = Some(value.to_string());
    }
}

/// Input for [`Drawing::add_text`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TextInput {
    /// The content.
    pub text_value: TextDataValue,
    /// Top-left corner of the text box (document unit).
    pub placement_point: Option<DrawingPoint>,
    /// Formatting; unset members take document defaults.
    pub text_style: TextStyle,
}

/// A text block.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Text {
    pub(crate) id: EntityId,
    pub(crate) content: TextDataValue,
    /// Top-left corner (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) position: Point2,
    /// Box size (paper mm).
    pub(crate) size: (f64, f64),
    /// Resolved style (every member set).
    pub(crate) style: TextStyle,
}

impl Text {
    /// The id.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The content.
    #[must_use]
    pub fn text_value(&self) -> &TextDataValue {
        &self.content
    }

    /// The style.
    #[must_use]
    pub fn text_style(&self) -> &TextStyle {
        &self.style
    }
}

impl Drawing {
    /// A fresh text input.
    #[must_use]
    pub fn create_text_input(&self) -> TextInput {
        TextInput::default()
    }

    /// Number of texts on a sheet.
    pub fn text_count(&self, sheet: SheetId) -> DrawingResult<usize> {
        Ok(self.sheet(sheet)?.content.texts.len())
    }

    /// The text at an index.
    pub fn text_item(&self, sheet: SheetId, index: usize) -> DrawingResult<EntityId> {
        self.sheet(sheet)?
            .content
            .texts
            .get(index)
            .map(|t| t.id)
            .ok_or_else(rejected_index)
    }

    /// A text by id.
    pub fn text(&self, id: EntityId) -> DrawingResult<&Text> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.texts.iter())
            .find(|t| t.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    fn text_mut(&mut self, id: EntityId) -> DrawingResult<&mut Text> {
        self.sheets
            .iter_mut()
            .flat_map(|s| s.content.texts.iter_mut())
            .find(|t| t.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// Resolves the property fields of content against the design: fails when the content has
    /// fields but the drawing has no design.
    fn check_fields(&self, value: &TextDataValue) -> DrawingResult<()> {
        if value.has_properties() && self.reference.is_none() {
            return Err(DrawingError::bad_call(
                "property fields could not be resolved: the drawing has no design reference",
            ));
        }
        Ok(())
    }

    /// The default style of new texts. The height stays unset: such a text follows the
    /// document's text height (the medium height of the text-height group), also after that
    /// setting changes.
    fn default_text_style(&self) -> TextStyle {
        let s = &self.settings.text_settings;
        TextStyle {
            height: None,
            bold: Some(false),
            italic: Some(false),
            underlined: Some(false),
            alignment: Some(TextAlignmentTypes::Left),
            bullet: Some(TextBulletTypes::None),
            color: None,
            font_name: Some(s.font.clone()),
        }
    }

    /// Places a text block.
    pub fn add_text(&mut self, sheet: SheetId, input: &TextInput) -> DrawingResult<EntityId> {
        if input.text_value.is_empty() {
            return Err(DrawingError::bad_call("the text value is empty"));
        }
        let Some(p) = input.placement_point else {
            return Err(DrawingError::bad_call(
                "the text box needs a placement point",
            ));
        };
        self.sheet(sheet)?;
        self.check_fields(&input.text_value)?;
        let mut style = self.default_text_style();
        let given = &input.text_style;
        // A given height is kept to four decimals of the drawing length unit.
        style.height = given.height.map(|h| (h * 1e4).round() / 1e4);
        style.bold = given.bold.or(style.bold);
        style.italic = given.italic.or(style.italic);
        style.underlined = given.underlined.or(style.underlined);
        style.alignment = given.alignment.or(style.alignment);
        style.bullet = given.bullet.or(style.bullet);
        style.color = given.color;
        style.font_name = given.font_name.clone().or(style.font_name);
        let id = EntityId(self.next());
        let text = Text {
            id,
            content: input.text_value.clone(),
            position: self.to_paper(p.coordinate()),
            size: (TEXT_BOX_WIDTH_MM, TEXT_BOX_HEIGHT_MM),
            style,
        };
        self.sheet_mut(sheet)?.content.texts.push(text);
        Ok(id)
    }

    /// Replaces the content of a text.
    pub fn set_text_value(&mut self, id: EntityId, value: &TextDataValue) -> DrawingResult<()> {
        if value.is_empty() {
            return Err(DrawingError::bad_call("the text value is empty"));
        }
        self.text(id)?;
        self.check_fields(value)?;
        self.text_mut(id)?.content = value.clone();
        Ok(())
    }

    /// Changes the style of a text through `edit`. Clearing the colour of an existing text
    /// is refused: a placed text always has an explicit or inherited colour.
    pub fn edit_text_style(
        &mut self,
        id: EntityId,
        edit: impl FnOnce(&mut TextStyle) -> DrawingResult<()>,
    ) -> DrawingResult<()> {
        let mut style = self.text(id)?.style.clone();
        let had_color = style.color.is_some();
        edit(&mut style)?;
        if had_color && style.color.is_none() {
            return Err(DrawingError::bad_call(
                "an existing text cannot reset its colour; set an explicit colour",
            ));
        }
        self.text_mut(id)?.style = style;
        Ok(())
    }

    /// Sets the colour of an existing text; `None` is refused.
    pub fn set_text_color(&mut self, id: EntityId, color: Option<Color>) -> DrawingResult<()> {
        let Some(c) = color else {
            return Err(DrawingError::bad_call(
                "an existing text cannot reset its colour; set an explicit colour",
            ));
        };
        self.text(id)?;
        self.text_mut(id)?.style.color = Some(c);
        Ok(())
    }

    /// The paragraphs of a text as drawn (property fields resolved against the design,
    /// bullets and numbers added), before wrapping.
    pub fn text_display_lines(&self, id: EntityId) -> DrawingResult<Vec<String>> {
        let t = self.text(id)?;
        let model = self.reference.as_ref().map(|r| r.model.clone());
        let shown = display_text(t.content.content(), &|name| {
            model.as_ref().and_then(|m| m.property(name))
        });
        let bullet = t.style.bullet_type();
        Ok(shown
            .split('\n')
            .enumerate()
            .map(|(i, line)| match bullet {
                TextBulletTypes::Bulleted => format!("\u{2022} {line}"),
                TextBulletTypes::Numbered => format!("{}. {line}", i + 1),
                TextBulletTypes::Lettered => {
                    format!("{}. {line}", crate::settings::alpha_label(i))
                }
                _ => line.to_string(),
            })
            .collect())
    }

    /// The text height of a text in the drawing length unit: its own height, or the
    /// document's medium text height when it has none.
    fn resolved_height(&self, t: &Text) -> f64 {
        t.style.height.unwrap_or_else(|| {
            self.settings
                .text_settings
                .text_height(crate::enums::TextHeightTypes::Medium)
        })
    }

    /// The style a text is drawn with: its own style with the height resolved.
    pub fn text_effective_style(&self, id: EntityId) -> DrawingResult<TextStyle> {
        let t = self.text(id)?;
        let mut style = t.style.clone();
        style.height = Some(self.resolved_height(t));
        Ok(style)
    }

    /// The text height of a text in paper millimetres.
    pub(crate) fn text_height_mm(&self, t: &Text) -> f64 {
        self.resolved_height(t) * drawing_length_unit_mm(self.standard())
    }

    /// The lines of a text as drawn: each paragraph wrapped at the box width (whole words;
    /// a word longer than the box stays on its own line), baselines one line pitch apart
    /// starting one text height below the box's top edge.
    pub fn text_layout(&self, id: EntityId) -> DrawingResult<Vec<TextLine>> {
        let t = self.text(id)?;
        let h = self.text_height_mm(t);
        let width = t.size.0;
        let font = t.style.font_name().to_string();
        let measure = |s: &str| {
            crate::render::text_width_mm(&font, t.style.is_bold(), t.style.is_italic(), s, h)
        };
        let (anchor, dx) = match t.style.text_alignment() {
            TextAlignmentTypes::Center => (crate::render::TextAnchor::Center, width / 2.0),
            TextAlignmentTypes::Right => (crate::render::TextAnchor::Right, width),
            _ => (crate::render::TextAnchor::Left, 0.0),
        };
        let mut lines = Vec::new();
        for paragraph in self.text_display_lines(id)? {
            let mut current = String::new();
            for word in paragraph.split(' ') {
                let candidate = if current.is_empty() {
                    word.to_string()
                } else {
                    format!("{current} {word}")
                };
                if !current.is_empty() && measure(&candidate) > width + 1e-9 {
                    lines.push(std::mem::take(&mut current));
                    current = word.to_string();
                } else {
                    current = candidate;
                }
            }
            lines.push(current);
        }
        Ok(lines
            .into_iter()
            .enumerate()
            .map(|(i, text)| TextLine {
                text,
                baseline: Point2::new(
                    t.position.x + dx,
                    t.position.y - h - h * TEXT_LINE_PITCH * i as f64,
                ),
                anchor,
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use crate::model::StaticModel;

    #[test]
    fn add_checks_and_defaults() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_text_input();
        assert!(d.add_text(s, &input).is_err());
        input.text_value.append_text("NOTE");
        assert!(
            d.add_text(s, &input)
                .unwrap_err()
                .message()
                .contains("placement")
        );
        input.placement_point = Some(DrawingPoint::create(Point2::new(20.0, 280.0)));
        assert!(input.text_style.set_height(0.0).is_err());
        assert!(
            input
                .text_style
                .set_text_alignment(TextAlignmentTypes::Mixed)
                .is_err()
        );
        assert!(
            input
                .text_style
                .set_text_alignment(TextAlignmentTypes::Undefined)
                .is_err()
        );
        assert!(
            input
                .text_style
                .set_bullet_type(TextBulletTypes::Undefined)
                .is_err()
        );
        assert_eq!(input.text_style.height(), 0.0);
        assert_eq!(
            input.text_style.text_alignment(),
            TextAlignmentTypes::Undefined
        );
        input.text_style.set_font_name("");
        let id = d.add_text(s, &input).unwrap();
        let t = d.text(id).unwrap();
        assert_eq!(t.size, (10.0, 5.0));
        assert_eq!(t.position, Point2::new(20.0, 280.0));
        // No height given: the text follows the document's medium text height.
        assert_eq!(t.text_style().height(), 0.0);
        assert_eq!(d.text_effective_style(id).unwrap().height(), 3.5);
        assert_eq!(t.text_style().font_name(), "");
        assert_eq!(d.text_count(s).unwrap(), 1);
        assert!(d.text_item(s, 1).is_err());
        // Colour: set, then clearing is refused.
        d.set_text_color(id, Some(Color::BLACK)).unwrap();
        assert!(d.set_text_color(id, None).is_err());
        assert!(d.set_text_value(id, &TextDataValue::new()).is_err());
    }

    #[test]
    fn property_fields_need_a_design() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_text_input();
        input.text_value.append_text("PN: ");
        input.text_value.append_property("Part Number");
        input.placement_point = Some(DrawingPoint::create(Point2::new(20.0, 20.0)));
        assert!(
            d.add_text(s, &input)
                .unwrap_err()
                .message()
                .contains("design")
        );
        let model = StaticModel::new("Bracket").with_property("Part Number", "BR-7");
        d.set_model_reference(model.into_ref(), None);
        let id = d.add_text(s, &input).unwrap();
        assert_eq!(d.text_display_lines(id).unwrap(), vec!["PN: BR-7"]);
    }

    #[test]
    fn layout_wraps_at_the_box_width_and_follows_the_document_height() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_text_input();
        input.text_value.append_text("AB CD EFGHIJKLMNOP\nX");
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 200.0)));
        let id = d.add_text(s, &input).unwrap();
        let lines = d.text_layout(id).unwrap();
        let texts: Vec<&str> = lines.iter().map(|l| l.text.as_str()).collect();
        // Two short words share a line; the long word runs past the box on its own; the
        // line break starts a new paragraph.
        assert_eq!(texts, vec!["AB", "CD", "EFGHIJKLMNOP", "X"]);
        assert!((lines[0].baseline.y - (200.0 - 3.5)).abs() < 1e-9);
        assert!((lines[1].baseline.y - lines[0].baseline.y + 3.5 * 5.0 / 3.0).abs() < 1e-9);
        // Changing the document's text height moves a text without its own height.
        d.document_settings_mut()
            .text_settings
            .set_text_height_group(crate::enums::TextHeightGroupTypes::Small)
            .unwrap();
        assert_eq!(d.text_effective_style(id).unwrap().height(), 2.5);
        // A given height is kept to four decimals.
        let mut fixed = d.create_text_input();
        fixed.text_value.append_text("Z");
        fixed.placement_point = Some(DrawingPoint::create(Point2::new(10.0, 10.0)));
        fixed.text_style.set_height(2.123456).unwrap();
        let f = d.add_text(s, &fixed).unwrap();
        assert_eq!(d.text(f).unwrap().text_style().height(), 2.1235);
    }

    #[test]
    fn unknown_property_shows_the_field_error_text() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        d.set_model_reference(
            StaticModel::new("Bracket")
                .with_property("Material", "")
                .into_ref(),
            None,
        );
        let mut input = d.create_text_input();
        input.text_value.append_property("Colour");
        input.text_value.append_text("/");
        input.text_value.append_property("Material");
        input.placement_point = Some(DrawingPoint::create(Point2::new(20.0, 20.0)));
        let id = d.add_text(s, &input).unwrap();
        assert_eq!(d.text_display_lines(id).unwrap(), vec!["####/"]);
    }
}
